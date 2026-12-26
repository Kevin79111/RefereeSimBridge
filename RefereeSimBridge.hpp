#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 裁判系统上位机模拟桥接模块：接收上位机通过 SharedTopic 下发的模拟裁判 Topic，转发发布到 robot_game_ref 与 sentry_ref，并可选同步底盘、发射与哨兵内部 Topic / Host-simulated referee bridge Module that receives simulated referee Topics via SharedTopic, publishes to robot_game_ref and sentry_ref, and optionally syncs internal chassis, launcher and sentry Topics
depends:
- id: QDU-Robomaster/Referee
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>

#include "Referee.hpp"
#include "RefereeWire.hpp"
#include "libxr_def.hpp"
#include "message.hpp"
#include "mutex.hpp"

/**
 * @brief 裁判系统上位机模拟桥接模块。
 *        Host-simulated referee bridge Module.
 *
 * @details 创建模拟输入 Topic（默认 `sim_robot_game_ref` 与 `sim_sentry_ref`），
 *          由 `SharedTopic`（例如挂在 `usb_otg_hs_cdc2` 上的 `decision_rx`）解包写入；
 *          回调中把收到的数据原样转发发布到 `robot_game_ref`（117 字节）和
 *          `sentry_ref`（310 字节），并可选同步更新电控内部使用的 `chassis_ref`、
 *          `launcher_ref` 与 `robot_game_internal`。
 *          Creates simulated input Topics (`sim_robot_game_ref` and `sim_sentry_ref`
 *          by default) fed by `SharedTopic` (for example `decision_rx` on
 *          `usb_otg_hs_cdc2`), forwards received payloads to `robot_game_ref` (117 bytes)
 *          and `sentry_ref` (310 bytes), and optionally syncs internal `chassis_ref`,
 *          `launcher_ref`, and `robot_game_internal` Topics.
 *
 * @note 在配置文件中本模块应排在 `QDU-Robomaster/Referee` 之后、对应的
 *       `xrobot-org/SharedTopic` 之前，确保输入 Topic 先被创建且目标 Topic 已就绪。
 *       Place this Module after `QDU-Robomaster/Referee` and before the receiving
 *       `xrobot-org/SharedTopic` in the XRobot config.
 */
class RefereeSimBridge
{
 public:
  /**
   * @brief 配置参数。
   *        Configuration parameters.
   */
  struct Param
  {
    const char* sim_autoaim_topic_name;    ///< 上位机模拟自瞄裁判输入 Topic 名
    const char* sim_sentry_topic_name;     ///< 上位机模拟哨兵裁判输入 Topic 名
    const char* autoaim_out_topic_name;    ///< 目标自瞄裁判输出 Topic 名
    const char* sentry_out_topic_name;     ///< 目标哨兵裁判输出 Topic 名
    const char* chassis_out_topic_name;    ///< 内部底盘裁判输出 Topic 名
    const char* launcher_out_topic_name;   ///< 内部发射裁判输出 Topic 名
    const char* internal_game_topic_name;  ///< 内部哨兵摘要输出 Topic 名
    bool sync_internal_topics;             ///< 是否同步发布内部裁判 Topic
    bool yield_to_real_referee;            ///< 真实 Referee 在线时是否让位
    uint16_t default_power_buffer_j;       ///< 底盘缓冲能量默认值（J）
    float default_bullet_speed_limit;      ///< 弹速上限默认值（m/s）
  };

  /**
   * @brief 构造 RefereeSimBridge，创建模拟输入 Topic 并注册转发回调。
   *        Construct RefereeSimBridge, create simulated input Topics and register
   *        forwarding callbacks.
   *
   * @param referee 现有 Referee 实例指针；为 `nullptr` 时不做真实裁判在线让位检测。
   *                Existing Referee instance pointer; `nullptr` disables real-referee
   *                yield checks.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  RefereeSimBridge(
      Referee* referee,
      const Param& param = {.sim_autoaim_topic_name = "sim_robot_game_ref",
                            .sim_sentry_topic_name = "sim_sentry_ref",
                            .autoaim_out_topic_name = "robot_game_ref",
                            .sentry_out_topic_name = "sentry_ref",
                            .chassis_out_topic_name = "chassis_ref",
                            .launcher_out_topic_name = "launcher_ref",
                            .internal_game_topic_name = "robot_game_internal",
                            .sync_internal_topics = true,
                            .yield_to_real_referee = true,
                            .default_power_buffer_j = 60U,
                            .default_bullet_speed_limit = 25.0f})
      : referee_(referee),
        sync_internal_topics_(param.sync_internal_topics),
        yield_to_real_referee_(param.yield_to_real_referee),
        default_power_buffer_j_(param.default_power_buffer_j),
        default_bullet_speed_limit_(param.default_bullet_speed_limit)
  {
    if (HasTopicName(param.sim_autoaim_topic_name) &&
        HasTopicName(param.autoaim_out_topic_name))
    {
      ASSERT(std::strcmp(param.sim_autoaim_topic_name, param.autoaim_out_topic_name) !=
             0);
      sim_autoaim_in_ = LibXR::Topic::CreateTopic<RefereeWire::RobotGameRefereePack>(
          param.sim_autoaim_topic_name, nullptr, true);
      autoaim_out_ = LibXR::Topic(
          LibXR::Topic::FindOrCreate<RefereeWire::RobotGameRefereePack>(
              param.autoaim_out_topic_name, nullptr, true));
      has_autoaim_channel_ = true;

      auto autoaim_cb = LibXR::Topic::Callback::Create(
          [](bool in_isr, RefereeSimBridge* self,
             const RefereeWire::RobotGameRefereePack& pack)
          {
            if (in_isr)
            {
              return;
            }
            self->OnSimAutoAim(pack);
          },
          this);
      sim_autoaim_in_.RegisterCallback(autoaim_cb);
    }

    if (HasTopicName(param.sim_sentry_topic_name) &&
        HasTopicName(param.sentry_out_topic_name))
    {
      ASSERT(std::strcmp(param.sim_sentry_topic_name, param.sentry_out_topic_name) != 0);
      sim_sentry_in_ = LibXR::Topic::CreateTopic<RefereeWire::RefereePackWire>(
          param.sim_sentry_topic_name, nullptr, true);
      sentry_out_ = LibXR::Topic(
          LibXR::Topic::FindOrCreate<RefereeWire::RefereePackWire>(
              param.sentry_out_topic_name, nullptr, true));
      has_sentry_channel_ = true;

      auto sentry_cb = LibXR::Topic::Callback::Create(
          [](bool in_isr, RefereeSimBridge* self,
             const RefereeWire::RefereePackWire& pack)
          {
            if (in_isr)
            {
              return;
            }
            self->OnSimSentry(pack);
          },
          this);
      sim_sentry_in_.RegisterCallback(sentry_cb);
    }

    if (sync_internal_topics_)
    {
      if (HasTopicName(param.chassis_out_topic_name))
      {
        chassis_out_ = LibXR::Topic(LibXR::Topic::FindOrCreate<Referee::ChassisPack>(
            param.chassis_out_topic_name, nullptr, true));
        has_chassis_out_ = true;
      }
      if (HasTopicName(param.launcher_out_topic_name))
      {
        launcher_out_ = LibXR::Topic(LibXR::Topic::FindOrCreate<Referee::LauncherPack>(
            param.launcher_out_topic_name, nullptr, true));
        has_launcher_out_ = true;
      }
      if (HasTopicName(param.internal_game_topic_name))
      {
        internal_game_out_ = LibXR::Topic(
            LibXR::Topic::FindOrCreate<Referee::RobotGameRefereePack>(
                param.internal_game_topic_name, nullptr, true));
        has_internal_game_out_ = true;
      }
    }
  }

  /**
   * @brief 获取已转发的 `sim_robot_game_ref` 帧数。
   *        Get the number of forwarded `sim_robot_game_ref` frames.
   */
  uint32_t GetAutoAimRxCount() const
  {
    return autoaim_rx_count_.load(std::memory_order_relaxed);
  }

  /**
   * @brief 获取已转发的 `sim_sentry_ref` 帧数。
   *        Get the number of forwarded `sim_sentry_ref` frames.
   */
  uint32_t GetSentryRxCount() const
  {
    return sentry_rx_count_.load(std::memory_order_relaxed);
  }

  /**
   * @brief 获取因真实裁判系统在线而被丢弃的模拟帧数。
   *        Get the number of simulated frames dropped because the real referee is online.
   */
  uint32_t GetDroppedCount() const
  {
    return dropped_count_.load(std::memory_order_relaxed);
  }

  /**
   * @brief 当前是否正在向真实物理裁判系统让位。
   *        Whether simulation is currently yielding to the real physical referee system.
   */
  bool IsYieldingToRealReferee() const
  {
    return yield_to_real_referee_ && referee_ != nullptr &&
           referee_->GetStatus() == Referee::Status::RUNNING;
  }

 private:
  static bool HasTopicName(const char* name)
  {
    return name != nullptr && name[0] != '\0';
  }

  void OnSimAutoAim(const RefereeWire::RobotGameRefereePack& pack)
  {
    if (!has_autoaim_channel_)
    {
      return;
    }
    if (IsYieldingToRealReferee())
    {
      dropped_count_.fetch_add(1U, std::memory_order_relaxed);
      return;
    }

    LibXR::Mutex::LockGuard lock(mutex_);
    // 复用成员缓冲区，避免大结构体占用 SharedTopic 接收线程栈空间。
    autoaim_buf_ = pack;
    autoaim_out_.Publish(autoaim_buf_);
    autoaim_rx_count_.fetch_add(1U, std::memory_order_relaxed);

    if (!sync_internal_topics_)
    {
      return;
    }

    Referee::RobotStatus rs{};
    rs.robot_id = pack.robot_status.robot_id;
    rs.robot_level = pack.robot_status.robot_level;
    rs.remain_hp = pack.robot_status.remain_hp;
    rs.max_hp = pack.robot_status.max_hp;
    rs.shooter_cooling_value = pack.robot_status.shooter_cooling_value;
    rs.shooter_heat_limit = pack.robot_status.shooter_heat_limit;
    rs.chassis_power_limit = pack.robot_status.chassis_power_limit;
    rs.bullet_speed_limit = default_bullet_speed_limit_;
    rs.power_gimbal_output = pack.robot_status.power_gimbal_output;
    rs.power_chassis_output = pack.robot_status.power_chassis_output;
    rs.power_launcher_output = pack.robot_status.power_launcher_output;

    if (has_chassis_out_)
    {
      chassis_buf_.rs = rs;
      chassis_buf_.power_buffer = default_power_buffer_j_;
      chassis_out_.Publish(chassis_buf_);
    }

    if (has_launcher_out_)
    {
      launcher_buf_.rs = rs;
      launcher_buf_.rb.healing_buff = pack.robot_buff.healing_buff;
      launcher_buf_.rb.cooling_acc = pack.robot_buff.cooling_acc;
      launcher_buf_.rb.defense_buff = pack.robot_buff.defense_buff;
      launcher_buf_.rb.vulnerability_buff = pack.robot_buff.vulnerability_buff;
      launcher_buf_.rb.attack_buff = pack.robot_buff.attack_buff;
      launcher_buf_.ld.bullet_type = pack.launcher_data.bullet_type;
      launcher_buf_.ld.launcherer_id = pack.launcher_data.launcherer_id;
      launcher_buf_.ld.bullet_freq = pack.launcher_data.bullet_freq;
      launcher_buf_.ld.bullet_speed = pack.launcher_data.bullet_speed;
      launcher_buf_.ph.chassis_pwr_buff = default_power_buffer_j_;
      launcher_buf_.ph.launcher_id1_17_heat = pack.launcher_17_heat;
      launcher_buf_.ph.launcher_42_heat = pack.launcher_42_heat;
      launcher_out_.Publish(launcher_buf_);
    }

    if (has_internal_game_out_)
    {
      internal_game_buf_.robot_status = rs;
      internal_game_buf_.game_status = pack.game_status;
      internal_game_buf_.sentry_info.exchanged_bullet_num =
          pack.sentry_info.exchanged_bullet_num;
      internal_game_buf_.sentry_info.exchanged_bullet_times =
          pack.sentry_info.exchanged_bullet_times;
      internal_game_buf_.sentry_info.exchanged_blood_times =
          pack.sentry_info.exchanged_blood_times;
      internal_game_buf_.sentry_info.could_risen_free = pack.sentry_info.could_risen_free;
      internal_game_buf_.sentry_info.could_risen_exchanged =
          pack.sentry_info.could_risen_exchanged;
      internal_game_buf_.sentry_info.risen_cost = pack.sentry_info.risen_cost;
      internal_game_buf_.sentry_info.current_state = pack.sentry_info.current_state;
      internal_game_buf_.sentry_info.own_mech_state = pack.sentry_info.own_mech_state;
      internal_game_buf_.bullet_17_remain = pack.bullet_17_remain;
      internal_game_buf_.sentry_pos.heavy_x = pack.sentry_pos.hero_x;
      internal_game_buf_.sentry_pos.heavy_y = pack.sentry_pos.hero_y;
      internal_game_buf_.sentry_pos.standard_3_x = pack.sentry_pos.standard_3_x;
      internal_game_buf_.sentry_pos.standard_3_y = pack.sentry_pos.standard_3_y;
      internal_game_buf_.sentry_pos.standard_4_x = pack.sentry_pos.standard_4_x;
      internal_game_buf_.sentry_pos.standard_4_y = pack.sentry_pos.standard_4_y;
      internal_game_buf_.robot_pos = pack.robot_pos;
      internal_game_out_.Publish(internal_game_buf_);
    }
  }

  void OnSimSentry(const RefereeWire::RefereePackWire& pack)
  {
    if (!has_sentry_channel_)
    {
      return;
    }
    if (IsYieldingToRealReferee())
    {
      dropped_count_.fetch_add(1U, std::memory_order_relaxed);
      return;
    }

    LibXR::Mutex::LockGuard lock(mutex_);
    sentry_buf_ = pack;
    sentry_out_.Publish(sentry_buf_);
    sentry_rx_count_.fetch_add(1U, std::memory_order_relaxed);

    if (!sync_internal_topics_)
    {
      return;
    }

    if (has_internal_game_out_)
    {
      internal_game_buf_.robot_status.robot_level = pack.robot_level;
      internal_game_buf_.robot_status.remain_hp = pack.remain_hp;
      internal_game_buf_.robot_status.max_hp = pack.max_hp;
      internal_game_buf_.robot_status.shooter_heat_limit =
          pack.self_shooter_barrel_heat_limit;
      internal_game_buf_.robot_status.shooter_cooling_value =
          pack.self_shooter_barrel_cooling_value;
      internal_game_buf_.game_status.game_progress = pack.game_progress & 0x0FU;
      internal_game_buf_.game_status.stage_remain_time = pack.stage_remain_time;
      internal_game_buf_.sentry_info.exchanged_bullet_num =
          std::min<uint16_t>(pack.exchanged_bullet_num, 2047U);
      internal_game_buf_.sentry_info.exchanged_bullet_times =
          std::min<uint16_t>(pack.exchanged_bullet_times, 15U);
      internal_game_buf_.sentry_info.exchanged_blood_times =
          std::min<uint16_t>(pack.exchanged_blood_times, 15U);
      internal_game_buf_.sentry_info.out_of_combat = pack.out_of_combat != 0U ? 1U : 0U;
      internal_game_buf_.sentry_info.team_bullet_allowance =
          std::min<uint16_t>(pack.team_allowance_left, 2047U);
      internal_game_buf_.sentry_info.current_state = pack.current_state & 0x03U;
      internal_game_buf_.sentry_info.own_mech_state = pack.own_mech_state != 0U ? 1U : 0U;
      internal_game_buf_.sentry_info.enhanced_state =
          pack.posture_strengthened != 0U ? 1U : 0U;
      internal_game_buf_.sentry_info.attack_time = pack.attack_pose_remain_s;
      internal_game_buf_.sentry_info.defend_time = pack.defence_pose_remain_s;
      internal_game_buf_.sentry_info.move_time = pack.move_pose_remain_s;
      internal_game_buf_.sentry_info.enhanced_attack_time =
          pack.strengthened_attack_remain_s;
      internal_game_buf_.sentry_info.enhanced_defend_time =
          pack.strengthened_defence_remain_s;
      internal_game_buf_.sentry_info.enhanced_move_time = pack.strengthened_move_remain_s;
      internal_game_buf_.bullet_17_remain = pack.bullet_17_remain;
      internal_game_buf_.outpost_r_hp = pack.outpost_r_hp;
      internal_game_buf_.outpost_b_hp = pack.outpost_b_hp;
      internal_game_buf_.ally_base_hp = pack.ally_base_hp;
      internal_game_buf_.enemy_base_hp = pack.enemy_base_hp;
      internal_game_buf_.damage_difference = pack.damage_difference;
      internal_game_buf_.ally_control_degree = pack.ally_control_degree;
      internal_game_buf_.enemy_control_degree = pack.enemy_control_degree;
      internal_game_buf_.sentry_pos.heavy_x = pack.heavy_x;
      internal_game_buf_.sentry_pos.heavy_y = pack.heavy_y;
      internal_game_buf_.sentry_pos.standard_3_x = pack.standard_3_x;
      internal_game_buf_.sentry_pos.standard_3_y = pack.standard_3_y;
      internal_game_buf_.sentry_pos.standard_4_x = pack.standard_4_x;
      internal_game_buf_.sentry_pos.standard_4_y = pack.standard_4_y;
      internal_game_out_.Publish(internal_game_buf_);
    }

    if (has_launcher_out_ && pack.self_shooter_barrel_heat_limit > 0U)
    {
      launcher_buf_.rs.robot_level = pack.robot_level;
      launcher_buf_.rs.remain_hp = pack.remain_hp;
      launcher_buf_.rs.max_hp = pack.max_hp;
      launcher_buf_.rs.shooter_heat_limit = pack.self_shooter_barrel_heat_limit;
      launcher_buf_.rs.shooter_cooling_value = pack.self_shooter_barrel_cooling_value;
      launcher_buf_.rb.cooling_acc = pack.self_cooling_buff;
      launcher_buf_.ph.launcher_id1_17_heat = pack.self_17mm_barrel_heat;
      launcher_out_.Publish(launcher_buf_);
    }
  }

  Referee* referee_;
  bool sync_internal_topics_;
  bool yield_to_real_referee_;
  uint16_t default_power_buffer_j_;
  float default_bullet_speed_limit_;

  bool has_autoaim_channel_ = false;
  bool has_sentry_channel_ = false;
  bool has_chassis_out_ = false;
  bool has_launcher_out_ = false;
  bool has_internal_game_out_ = false;

  LibXR::Mutex mutex_;
  LibXR::Topic sim_autoaim_in_;
  LibXR::Topic sim_sentry_in_;
  LibXR::Topic autoaim_out_;
  LibXR::Topic sentry_out_;
  LibXR::Topic chassis_out_;
  LibXR::Topic launcher_out_;
  LibXR::Topic internal_game_out_;

  RefereeWire::RobotGameRefereePack autoaim_buf_{};
  RefereeWire::RefereePackWire sentry_buf_{};
  Referee::ChassisPack chassis_buf_{};
  Referee::LauncherPack launcher_buf_{};
  Referee::RobotGameRefereePack internal_game_buf_{};

  std::atomic<uint32_t> autoaim_rx_count_{0U};
  std::atomic<uint32_t> sentry_rx_count_{0U};
  std::atomic<uint32_t> dropped_count_{0U};
};
