#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "Referee.hpp"
#include "RefereeSimBridge.hpp"
#include "crc.hpp"
#include "libxr_system.hpp"
#include "message.hpp"
#include "timebase.hpp"
#include "uart.hpp"

namespace
{
uint64_t g_now_us = 10000ULL;

class MockTimebaseInit : public LibXR::Timebase
{
 public:
  MockTimebaseInit()
  {
    ConfigureWrapRange(UINT64_MAX, UINT32_MAX);
    SetReady(true);
  }
};
}  // namespace

namespace LibXR
{
MicrosecondTimestamp Timebase::GetMicroseconds()
{
  return MicrosecondTimestamp(g_now_us);
}

MillisecondTimestamp Timebase::GetMilliseconds()
{
  return MillisecondTimestamp(static_cast<uint32_t>(g_now_us / 1000ULL));
}
}  // namespace LibXR

namespace
{

class MockUart : public LibXR::UART
{
 public:
  MockUart()
      : LibXR::UART(&rx_port_, &tx_port_), rx_port_(512), tx_port_(4, 512)
  {
    tx_port_ = WriteFun;
  }

  LibXR::ErrorCode SetConfig(Configuration, bool = false) override
  {
    return LibXR::ErrorCode::OK;
  }

  void PushRxBytes(const std::vector<uint8_t>& bytes)
  {
    auto queue = rx_port_.GetReadQueue(false);
    const auto ERR = queue.PushBatch(bytes.data(), bytes.size());
    assert(ERR == LibXR::ErrorCode::OK);
    queue.Publish();
  }

 private:
  static void WriteFun(LibXR::WritePort& port, bool in_isr)
  {
    while (true)
    {
      auto queue = port.GetWriteQueue(in_isr);
      if (queue.Empty())
      {
        break;
      }
      queue.PopWithWriter(
          queue.AvailableSize(),
          [](const uint8_t*, size_t first_size, const uint8_t*, size_t second_size)
          { return first_size + second_size; });
    }
  }

  LibXR::ReadPort rx_port_;
  LibXR::WritePort tx_port_;
};

std::vector<uint8_t> BuildRefereeFrame(uint16_t cmd_id,
                                       const std::vector<uint8_t>& payload)
{
  Referee::Header header{};
  header.sof = 0xA5U;
  header.data_length = static_cast<uint16_t>(payload.size());
  header.seq = 1U;
  header.crc8 = LibXR::CRC8::Calculate(&header, sizeof(header) - 1U);

  std::vector<uint8_t> frame(sizeof(header) + 2U + payload.size() + 2U);
  std::memcpy(frame.data(), &header, sizeof(header));
  frame[sizeof(header)] = static_cast<uint8_t>(cmd_id & 0xFFU);
  frame[sizeof(header) + 1U] = static_cast<uint8_t>((cmd_id >> 8U) & 0xFFU);
  if (!payload.empty())
  {
    std::memcpy(frame.data() + sizeof(header) + 2U, payload.data(), payload.size());
  }
  const uint16_t CRC16 = LibXR::CRC16::Calculate(frame.data(), frame.size() - 2U);
  frame[frame.size() - 2U] = static_cast<uint8_t>(CRC16 & 0xFFU);
  frame[frame.size() - 1U] = static_cast<uint8_t>((CRC16 >> 8U) & 0xFFU);
  return frame;
}

template <typename Data>
void FeedPackedPacket(LibXR::Topic::Server& server, const char* topic_name,
                      const Data& data)
{
  auto* handle = LibXR::Topic::Find(topic_name);
  assert(handle != nullptr);
  LibXR::Topic topic(handle);
  LibXR::Topic::PackedData<Data> packet{};
  const auto ERR = topic.PackData(data, packet);
  assert(ERR == LibXR::ErrorCode::OK);

  // 分块喂入，模拟 USB CDC 分包到达场景
  const auto* raw = reinterpret_cast<const uint8_t*>(&packet);
  const size_t TOTAL = sizeof(packet);
  for (size_t offset = 0; offset < TOTAL; offset += 64U)
  {
    const size_t CHUNK = std::min<size_t>(64U, TOTAL - offset);
    server.ParseData(LibXR::ConstRawData{raw + offset, CHUNK});
  }
}
}  // namespace

int main()
{
  MockTimebaseInit timebase_init;
  (void)timebase_init;
  LibXR::PlatformInit();

  MockUart uart;
  const Referee::Param REF_PARAM = {
      .task_stack_depth_uart = 1536,
      .baudrate = 115200,
      .referee_chassis_tp_name = "chassis_ref",
      .referee_launcher_tp_name = "launcher_ref",
      .referee_robot_game_tp_name = "robot_game_ref",
      .referee_radar_tp_name = "radar_ref",
      .thread_priority_uart = LibXR::Thread::Priority::MEDIUM,
  };
  Referee ref(uart, REF_PARAM, "sentry_ref");

  RefereeSimBridge bridge(&ref);
  assert(LibXR::Topic::Find("robot_game_internal") == nullptr);

  // 模拟 decision_rx (SharedTopic) 的 Topic::Server(512)
  LibXR::Topic::Server decision_server(512U);
  auto* sim_autoaim_handle = LibXR::Topic::Find("sim_robot_game_ref");
  auto* sim_sentry_handle = LibXR::Topic::Find("sim_sentry_ref");
  assert(sim_autoaim_handle != nullptr);
  assert(sim_sentry_handle != nullptr);
  decision_server.Register(sim_autoaim_handle);
  decision_server.Register(sim_sentry_handle);

  // 订阅目标输出 Topic，检查数据是否原样到达及内部 Topic 是否同步
  struct Capture
  {
    size_t autoaim_count = 0;
    size_t sentry_count = 0;
    size_t chassis_count = 0;
    size_t launcher_count = 0;
    Referee::RobotGameRefereePack autoaim{};
    Referee::SentryRefereePack sentry{};
    Referee::ChassisPack chassis{};
    Referee::LauncherPack launcher{};
  } cap{};

  auto autoaim_cb = LibXR::Topic::Callback::Create(
      [](bool, Capture* out, const Referee::RobotGameRefereePack& data)
      {
        out->autoaim = data;
        ++out->autoaim_count;
      },
      &cap);
  LibXR::Topic(LibXR::Topic::Find("robot_game_ref")).RegisterCallback(autoaim_cb);

  auto sentry_cb = LibXR::Topic::Callback::Create(
      [](bool, Capture* out, const Referee::SentryRefereePack& data)
      {
        out->sentry = data;
        ++out->sentry_count;
      },
      &cap);
  LibXR::Topic(LibXR::Topic::Find("sentry_ref")).RegisterCallback(sentry_cb);

  auto chassis_cb = LibXR::Topic::Callback::Create(
      [](bool, Capture* out, const Referee::ChassisPack& data)
      {
        out->chassis = data;
        ++out->chassis_count;
      },
      &cap);
  LibXR::Topic(LibXR::Topic::Find("chassis_ref")).RegisterCallback(chassis_cb);

  auto launcher_cb = LibXR::Topic::Callback::Create(
      [](bool, Capture* out, const Referee::LauncherPack& data)
      {
        out->launcher = data;
        ++out->launcher_count;
      },
      &cap);
  LibXR::Topic(LibXR::Topic::Find("launcher_ref")).RegisterCallback(launcher_cb);

  // 1) 上位机通过 usb_otg_hs_cdc2 发送 sim_robot_game_ref (117B)
  Referee::RobotGameRefereePack sim_aim{};
  sim_aim.robot_status.robot_id = 7U;
  sim_aim.robot_status.robot_level = 2U;
  sim_aim.robot_status.remain_hp = 350U;
  sim_aim.robot_status.max_hp = 400U;
  sim_aim.robot_status.shooter_cooling_value = 40U;
  sim_aim.robot_status.shooter_heat_limit = 240U;
  sim_aim.robot_status.chassis_power_limit = 100U;
  sim_aim.robot_status.power_gimbal_output = 1U;
  sim_aim.robot_status.power_chassis_output = 1U;
  sim_aim.robot_status.power_launcher_output = 1U;
  sim_aim.game_status.game_type = 1U;
  sim_aim.game_status.game_progress = 4U;
  sim_aim.game_status.stage_remain_time = 299U;
  sim_aim.bullet_17_remain = 180U;
  sim_aim.launcher_17_heat = 75U;
  sim_aim.launcher_data.bullet_speed = 23.5f;
  sim_aim.robot_buff.cooling_acc = 15U;
  sim_aim.robot_pos = {4.5f, 6.25f, 90.0f};
  sim_aim.shot_seq = 12U;
  sim_aim.hurt_seq = 3U;

  FeedPackedPacket(decision_server, "sim_robot_game_ref", sim_aim);

  assert(cap.autoaim_count == 1U);
  assert(std::memcmp(&cap.autoaim, &sim_aim, sizeof(sim_aim)) == 0);
  assert(bridge.GetAutoAimRxCount() == 1U);
  assert(cap.chassis_count == 1U);
  assert(cap.chassis.rs.robot_id == 7U);
  assert(cap.chassis.rs.chassis_power_limit == 100U);
  assert(cap.chassis.power_buffer == 60U);
  assert(cap.launcher_count == 1U);
  assert(cap.launcher.rs.shooter_heat_limit == 240U);
  assert(cap.launcher.rs.shooter_cooling_value == 40U);
  assert(cap.launcher.ph.launcher_id1_17_heat == 75U);
  assert(cap.launcher.ld.bullet_speed == 23.5f);
  assert(cap.launcher.rb.cooling_acc == 15U);
  assert(cap.autoaim.robot_status.remain_hp == 350U);
  assert(cap.autoaim.game_status.game_progress == 4U);

  // 2) 上位机通过 usb_otg_hs_cdc2 发送 sim_sentry_ref (310B)
  Referee::SentryRefereePack sim_sentry{};
  sim_sentry.referee_alive = 1U;
  sim_sentry.game_progress = 4U;
  sim_sentry.stage_remain_time = 250U;
  sim_sentry.robot_level = 3U;
  sim_sentry.remain_hp = 310U;
  sim_sentry.max_hp = 400U;
  sim_sentry.current_state = 2U;
  sim_sentry.bullet_17_remain = 160U;
  sim_sentry.ally_base_hp = 4800U;
  sim_sentry.enemy_base_hp = 4200U;
  sim_sentry.outpost_r_hp = 1500U;
  sim_sentry.outpost_b_hp = 900U;
  sim_sentry.damage_difference = -120;
  sim_sentry.heavy_x = 8.5f;
  sim_sentry.heavy_y = 3.25f;
  sim_sentry.self_17mm_barrel_heat = 90U;
  sim_sentry.self_shooter_barrel_heat_limit = 260U;
  sim_sentry.self_shooter_barrel_cooling_value = 50U;
  sim_sentry.self_cooling_buff = 20U;

  FeedPackedPacket(decision_server, "sim_sentry_ref", sim_sentry);

  assert(cap.sentry_count == 1U);
  assert(std::memcmp(&cap.sentry, &sim_sentry, sizeof(sim_sentry)) == 0);
  assert(bridge.GetSentryRxCount() == 1U);
  assert(cap.autoaim_count == 1U);
  assert(std::memcmp(&cap.autoaim, &sim_aim, sizeof(sim_aim)) == 0);
  assert(cap.sentry.ally_base_hp == 4800U);
  assert(cap.sentry.enemy_base_hp == 4200U);
  assert(cap.sentry.outpost_r_hp == 1500U);
  assert(cap.sentry.outpost_b_hp == 900U);
  assert(cap.sentry.damage_difference == -120);
  assert(cap.sentry.heavy_x == 8.5f);
  assert(cap.launcher_count == 2U);
  assert(cap.launcher.rs.shooter_heat_limit == 260U);
  assert(cap.launcher.ph.launcher_id1_17_heat == 90U);

  // 3) 真实 Referee 收到有效 0x0201 帧后，模拟桥自动让位
  Referee::RobotStatus real_rs{};
  real_rs.robot_id = 7U;
  real_rs.remain_hp = 400U;
  real_rs.max_hp = 400U;
  std::vector<uint8_t> rs_bytes(sizeof(real_rs));
  std::memcpy(rs_bytes.data(), &real_rs, sizeof(real_rs));
  uart.PushRxBytes(BuildRefereeFrame(
      static_cast<uint16_t>(Referee::CommandID::REF_CMD_ID_ROBOT_STATUS), rs_bytes));
  ref.FindHeader();
  assert(ref.ParseData());
  assert(ref.GetStatus() == Referee::Status::RUNNING);
  assert(bridge.IsYieldingToRealReferee());

  FeedPackedPacket(decision_server, "sim_robot_game_ref", sim_aim);
  FeedPackedPacket(decision_server, "sim_sentry_ref", sim_sentry);
  assert(cap.autoaim_count == 1U);
  assert(cap.sentry_count == 1U);
  assert(bridge.GetDroppedCount() == 2U);

  // 4) 真实 Referee 超时离线（>= 3000 ms）后，模拟桥自动恢复
  g_now_us += 3500000ULL;
  assert(ref.GetStatus() == Referee::Status::OFFLINE);
  assert(!bridge.IsYieldingToRealReferee());

  FeedPackedPacket(decision_server, "sim_sentry_ref", sim_sentry);
  assert(cap.sentry_count == 2U);
  assert(bridge.GetSentryRxCount() == 2U);

  // Older products can use a separate summary name for their sentry subscriber.
  const RefereeSimBridge::Param LEGACY = {
      .sim_autoaim_topic_name = "legacy_sim_aim",
      .sim_sentry_topic_name = "legacy_sim_sentry",
      .autoaim_out_topic_name = "legacy_aim",
      .sentry_out_topic_name = "legacy_sentry",
      .chassis_out_topic_name = nullptr,
      .launcher_out_topic_name = nullptr,
      .internal_game_topic_name = "robot_game_internal",
      .sync_internal_topics = true,
      .yield_to_real_referee = true,
      .default_power_buffer_j = 60,
      .default_bullet_speed_limit = 25.0f,
  };
  RefereeSimBridge legacy(&ref, LEGACY);
  Capture internal{};
  auto internal_cb = LibXR::Topic::Callback::Create(
      [](bool, Capture* out, const Referee::RobotGameRefereePack& data)
      {
        out->autoaim = data;
        ++out->autoaim_count;
      },
      &internal);
  LibXR::Topic(LibXR::Topic::Find("robot_game_internal")).RegisterCallback(internal_cb);
  LibXR::Topic(LibXR::Topic::Find("legacy_sim_aim")).Publish(sim_aim);
  assert(internal.autoaim_count == 1U);
  assert(std::memcmp(&internal.autoaim, &sim_aim, sizeof(sim_aim)) == 0);
  sim_sentry.exchanged_bullet_num = 2048U;
  sim_sentry.exchanged_bullet_times = 16U;
  sim_sentry.exchanged_blood_times = 12U;
  LibXR::Topic(LibXR::Topic::Find("legacy_sim_sentry")).Publish(sim_sentry);
  assert(internal.autoaim_count == 2U);
  assert(internal.autoaim.robot_status.robot_id == 7U);
  assert(internal.autoaim.robot_status.remain_hp == 310U);
  assert(internal.autoaim.sentry_info.exchanged_bullet_num == 2047U);
  assert(internal.autoaim.sentry_info.exchanged_bullet_times == 15U);
  assert(internal.autoaim.sentry_info.exchanged_blood_times == 12U);
  assert(internal.autoaim.red_base == 4800U);
  assert(internal.autoaim.our_outpose == 1500U);
  assert(internal.autoaim.sentry_pos.hero_x == 8.5f);
  assert(internal.autoaim.shot_seq == 12U && internal.autoaim.hurt_seq == 3U);

  std::puts("RefereeSimBridge host tests passed");
  return 0;
}
