# RefereeSimBridge

模拟桥接收上位机通过 `SharedTopic` 下发的 `sim_robot_game_ref`（117 字节，`Referee::RobotGameRefereePack`）与 `sim_sentry_ref`（310 字节，`Referee::SentryRefereePack`），分别原样转发到 `robot_game_ref` 与 `sentry_ref`，并可选同步 `chassis_ref` 和 `launcher_ref`。

默认由 `SentryProtocol` 和自瞄共用 `robot_game_ref`。模拟复活判断时，血量取自 `sim_robot_game_ref`。仅当旧配置需要单独的 117 字节摘要时，才将 `internal_game_topic_name` 设为不同的名称。该独立摘要也会同步 `sim_sentry_ref` 中的共有字段。

## 1. 使用约束

- 须在 `User/xrobot.yaml` 中置于 `QDU-Robomaster/Referee` 之后、对应的 `xrobot-org/SharedTopic`（例如 `decision_rx`）之前。
- 承载 `sim_sentry_ref` 的 `SharedTopic` 实例其 `buffer_size` **必须 >= 327**（310 字节负载 + 17 字节 LibXR Topic 帧头尾），建议设为 `512`。
- `yield_to_real_referee: true` 时，若真实物理 `Referee` 处于 `RUNNING` 状态，模块会自动丢弃模拟帧，避免双源互相覆盖。
- 正式上场有物理裁判系统时，仅需在 `User/xrobot.yaml` 中移除本实例与 `decision_rx` 中的 `sim_robot_game_ref`、`sim_sentry_ref` 即可恢复，无需修改 `QDU-Robomaster/Referee`。

## 2. 配置示例

```yaml
  - module: Kevin79111/RefereeSimBridge
    id: ref_sim
    args:
      - referee: '&ref'
      - param:
          sim_autoaim_topic_name: "sim_robot_game_ref"
          sim_sentry_topic_name: "sim_sentry_ref"
          autoaim_out_topic_name: "robot_game_ref"
          sentry_out_topic_name: "sentry_ref"
          chassis_out_topic_name: "chassis_ref"
          launcher_out_topic_name: "launcher_ref"
          internal_game_topic_name: nullptr
          sync_internal_topics: true
          yield_to_real_referee: true
          default_power_buffer_j: 60
          default_bullet_speed_limit: 25.0f

  - module: xrobot-org/SharedTopic
    id: decision_rx
    args:
      - uart: usb_otg_hs_cdc2
      - ramfs: ramfs
      - uart_name: "usb_otg_hs_cdc2"
      - buffer_size: 512
      - topic_configs: '{"chassis_data", "chassis_mode", "sentry_state", "sim_robot_game_ref", "sim_sentry_ref"}'
```

## 3. 主机单元测试

在 BSP 根目录运行：

```sh
python3 Modules/Kevin79111/RefereeSimBridge/tests/run_host_tests.py --libxr Middlewares/Third_Party/LibXR
```
