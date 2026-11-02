> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# Gazebo GPS 时间戳回拨与 EKF 紧急航向重置修复验收（2026-10-30）

## 结论

确认根因并完成修复：Gazebo GPS 桥把 `sensor_gps.timestamp_sample` 设为与 `timestamp` 相同，PX4 `VehicleGPSPosition` 按 `SENS_GPS0_DELAY`（默认 110 ms）回拨 `timestamp_sample`；EKF2 按该时间戳融合，高速机动时 GNSS 速度新息出现 `a·0.11` 的系统偏置，连续拒绝后触发 `tryYawEmergencyReset()`。在 launch 中设置 `PX4_PARAM_SENS_GPS0_DELAY=0` 后，2026-10-30 验证会话的 4 段 Offboard、最大 25.3 m/s²、83.9°、39.5 m/s 包线内未再出现速度融合拒绝、`cs_mag_fault`、飞行中 reset counter 变化或 Offboard 丢失。

本报告补上了 [2026-10-29 PN 调参复查](../guidance/2026-10-29-pn-tuning/offboard-ekf-reset-review.md) 中列为“尚未排除”的传感器时间对齐项。

## 时间戳语义

- `sensor_gps.timestamp` 是消息发布/到达时刻；`timestamp_sample` 是物理采样时刻。
- PX4 约定：`timestamp_sample == 0` 或 `timestamp_sample == timestamp` 表示驱动没有提供真实采样时刻；此时 `VehicleGPSPosition.cpp:167-169` 用 `SENS_GPS0_DELAY` 回拨，默认 110 ms（参数范围 0–300 ms）。
- `GZBridge.cpp:727-728` 把两者都设为 `hrt_absolute_time()`，因此触发上述回拨。
- EKF2 优先使用 `timestamp_sample` 作为融合时间（`EKF2.cpp:2647-2651`）。EKF2 的融合时间轴本身是滞后的：`_time_delayed_us` 取 IMU 缓冲最旧样本（`estimator_interface.cpp:113`），缓冲长度按 `EKF2_DELAY_MAX`（默认 200 ms）分配（`estimator_interface.cpp:586`）。因此“真实存在且时间戳正确的 110 ms 延迟”可以被正常处理；本问题不是数据延迟，而是数据没有延迟、时间戳却被回拨了 110 ms：

```text
真实 GPS：采样于 t-0.11 → 到达 t → 标记 timestamp_sample = t-0.11
          EKF 在 t-0.11 融合 v(t-0.11) → 新息 ≈ 0

仿真 GPS：采样于 t      → 到达 t → 被 PX4 标记 timestamp_sample = t-0.11
          EKF 在 t-0.11 融合 v(t) → 新息 ≈ a·0.11
```

15–20 m/s² 机动下 `a·0.11` 为 1.6–2.2 m/s，与故障日志中 2.3–2.9 m/s 的速度新息一致。位置同样有 `v·0.11` 的偏置；速度新息直接触发 EKF-GSF 的航向救援逻辑。

## 故障会话证据

两次故障会话都先确认了同一事实：`sensor_gps` 的差值恒为 0，`vehicle_gps_position` 的差值恒为 110.0 ms。GPS 速度与由位姿真值求得的速度做互相关，0 ms 偏移的 RMS 远小于 -110 ms 偏移：

| 会话 | ULog | 时长 | `vehicle_gps_position` 差值 | GPS 速度 vs 真值 RMS（0 / -110 ms） |
|---|---|---:|---:|---:|
| 2026-10-29 22:18 | `~/.ros/log/2026-10-29-22-18-13-801092-lazzy-201037/px4_rootfs/log/2026-10-30/03_18_32.ulg` | 119.58 s | 110 ms | 0.235 / 2.518 m/s（35–55 s） |
| 2026-10-29 22:40 | `~/.ros/log/2026-10-29-22-40-18-992527-lazzy-232941/px4_rootfs/log/2026-10-30/03_40_37.ulg` | 58.55 s | 110 ms | 0.130 / 1.409 m/s（20–50 s；最佳 +10 ms 为 0.070） |

2026-10-29 22:40 会话的事件链：

| ULog 绝对时间 | 事件 |
|---|---|
| 42.616–43.736 s | GNSS 速度 `test_ratio > 1` 连续 1.12 s，速度融合被拒绝；峰值 test ratio 27.1，新息约 2.3–2.9 m/s |
| 43.752 s | GSF 航向 100.1°→151.3°；主 EKF 115.6°，真值 114.4° |
| 43.768 s | `cs_mag_fault` 0→1；`reset_count_quat/pos_ne/vel_ne/vel_d` +1；`yaw_aligned_to_imu_gps`、`reset_vel_to_gps`、`reset_pos_to_gps` 置位 |
| 45.024 s | 第二次紧急航向重置，reset counter 再 +1 |
| 45.772 s | `offboard_control_signal_lost` 0→1 |
| 45.784 s | `nav_state` 14→2（POSCTL） |
| 52.088 s | `cs_mag_fault` 清除 |

同一会话的 guidance 日志在 43.77 s 出现 `attitude estimator reset`、`local estimator reset`、`fault latched: manually leave Offboard before re-entry`，`offboard_control_mode` 最后一条在 43.76 s。`cs_mag_fault` 由 `tryYawEmergencyReset()` 故意置位（`gps_control.cpp:417-422`），用于阻止磁罗盘把已经错误的航向再拉回去；ULog 中磁强 0.468–0.485 G、电池 15.3–15.68 V / remaining 0.50–0.73 / `warning=0`，罗盘和电池本身均正常。

2026-10-29 22:18 会话表现为同一模式：`test_ratio > 1` 共 350 个样本、峰值 30.1；`cs_mag_fault` 53.472–61.664 s；reset counter 在 53.48/54.6 s 上升；`nav_state` 14→2、`offboard_control_signal_lost` 置位发生在 55.5 s 附近。该会话在旧复查报告中记录为 53.472 s 航向重置、55.536 s 切 POSCTL，与本次 ULog 复核一致。

## 代码路径

| 位置 | 作用 |
|---|---|
| `GZBridge.cpp:727-728` | 仿真 GPS 的 `timestamp` 与 `timestamp_sample` 设为同一值 |
| `VehicleGPSPosition.cpp:147` | 无匹配设备时的默认延迟 `110_ms` |
| `VehicleGPSPosition.cpp:161-169` | 无设备 ID 时按实例匹配；`timestamp_sample == 0` 或 `== timestamp` 时回拨 `SENS_GPS0_DELAY` |
| `EKF2.cpp:2647-2651` | `timestamp_corrected` 为真时使用 `timestamp_sample` 作为融合时间 |
| `estimator_interface.cpp:113,586` | EKF 延迟融合时间轴与 IMU 缓冲长度（`EKF2_DELAY_MAX`，默认 200 ms） |
| `gps_control.cpp:109-124` | `isYawFailure()` + GNSS 速度/位置融合超时 → `tryYawEmergencyReset()` |
| `gps_control.cpp:402-460` | 紧急航向重置、yaw 对齐到 EKF-GSF、置 `mag_fault` |
| `gps_control.cpp:521-529` | `isYawFailure()`：GSF 与主 EKF 航向差 >25° |
| `common.h:394` | `EKFGSF_reset_delay = 1000000` µs（1 s） |
| `guidance_node.py:214-217` | local reset counter 变化 → `invalidate('local estimator reset')` |
| `guidance_node.py:137-153` | Offboard 中故障锁存，需人工切出后才能重新接管 |

`SENS_GPS0_DELAY` 的定义是“GPS 相对 IMU 的测量延迟；仅在驱动没有提供自身 `timestamp_sample` 修正时生效”，默认 110 ms、范围 0–300 ms（PX4 `docs/public/config/failsafe/parameters.json`）。仿真 GPS 的接收机延迟为 0，因此该值应设为 0。

## 修复

只修改 launch 的 PX4 参数覆盖，不修改 PX4 源码，也不改变 guidance 的重置锁存安全设计。`sitl.launch.py:271-275`：

```python
px4_parameter_overrides = {
    'PX4_PARAM_UXRCE_DDS_SYNCT': '0',
    # Gazebo GPS is sampled at publish time. Without this, PX4 back-dates
    # timestamp_sample by SENS_GPS0_DELAY (default 110 ms), which biases
    # GNSS velocity fusion during high-acceleration flight.
    'PX4_PARAM_SENS_GPS0_DELAY': '0',
    ...
}
```

生效路径与副作用：

- `rcS:229-236` 在 `param import` 之后遍历 `PX4_PARAM_*` 并执行 `param set`，因此该覆盖会压过默认值和存档值；与现有 `MPC_*` 覆盖使用同一机制。
- `EKF2_DELAY_MAX` 默认 200 ms，且是取所有传感器延迟的最大值；GPS 延迟改为 0 后仍为 200 ms，`_imu_buffer_length` 不变，不缩小 EKF 的延迟融合缓冲。
- 该设置只适用于“数据在发布时刻就是新鲜”的仿真 GPS。接真实接收机时应恢复接收机实际延迟，或按实测标定；若要在仿真中建模真实接收机的 110 ms 延迟，应在 bridge 里延迟数据本身，而不是只回拨时间戳。

## 验收

验证会话：`/home/lazzzy/.ros/log/2026-10-30-00-56-30-986920-lazzy-310672/`，ULog `px4_rootfs/log/2026-10-30/05_56_49.ulg`，时长 351.15 s。launch 使用 `world=baylands`、`enable_guidance=true`、默认 `pn_truth`、`enable_camera=true`、`enable_los_estimator=true`。

| 判据 | 结果 |
|---|---|
| `SENS_GPS0_DELAY` 实际值 | 0（`px4_parameters.actual.tsv`） |
| `sensor_gps` 差值 | 0 ms（完整 ULog 共 353 条） |
| `vehicle_gps_position` 差值 | 0 ms（完整 ULog 共 10725 条，min=median=max=0） |
| GNSS 速度 `test_ratio > 1` | 0 次，最大值 0.009 |
| `cs_mag_fault` / `cs_gnss_fault` / `cs_baro_fault` / `cs_rng_fault` | 全程未置位 |
| 飞行中 reset counter 变化 | 无；仅起飞前 4.444/4.756/5.572 s 的初始化重置 |
| `yaw_aligned_to_imu_gps` / `reset_vel_to_gps` | 全程未置位 |
| `reset_pos_to_gps` | 仅起飞前 4.444/4.756 s |
| `offboard_control_signal_lost` | 仅起飞前 5.752 s 清除；飞行中未置位 |
| guidance | 4 段 Offboard，无 `fault latched` |
| GPS 速度 vs 真值 | 0 ms RMS 0.109 m/s（max 0.370）；-110 ms RMS 1.183 m/s（max 2.994） |

Offboard 包线：

| 时间段 | 时长 | 最大速度 | 最大加速度 | 最大倾角 |
|---|---:|---:|---:|---:|
| 117.0–161.6 s | 44.7 s | 31.8 m/s | 25.3 m/s² | 83.9° |
| 192.9–222.4 s | 29.5 s | 39.3 m/s | 22.7 m/s² | 79.5° |
| 234.2–280.2 s | 46.0 s | 39.5 m/s | 22.0 m/s² | 80.4° |
| 288.6–357.6 s | 69.0 s | 39.4 m/s | 21.8 m/s² | 79.0° |

两次故障会话的包线约为 15–20 m/s²、75°，本次验证在更大加速度和倾角下仍未出现融合拒绝，因此不是“机动变小所以没触发”，而是触发条件被消除：没有连续 1 s 的速度融合失败，`tryYawEmergencyReset()` 的两个必要条件（GSF 偏差 >25° 且融合失败 >1 s）不成立。

## 边界与遗留

- 本次是多段人工 QGC Offboard 会话，未逐相位复跑两次故障会话的目标轨迹；结论限定在上述包线内，不外推到所有目标相位和所有操纵方式。
- GSF 在 43.752 s 的 51° 跳变是紧急重置的直接触发条件；其内部路径还叠加高动态/大倾角下 AHRS 的行为，日志不足以把 51° 完全归因于单一因素。`tryYawEmergencyReset()` 需要融合失败与航向偏差同时成立；110 ms 偏置直接造成前者。修复后若仍观察到无融合失败的 GSF 偏差，应作为大倾角下的 GSF 独立问题另行审查。
- `session-status.json` 中 `first_failure` 为 null；`camera ros_gz_bridge` 在关机阶段返回 -11（SIGSEGV），属于退出清理问题，与本报告的飞行故障无关。相关历史见 [ros_gz_bridge 退出段错误排查](2026-10-22-bridge-shutdown-analysis.md)。
- 真实硬件不应沿用 `SENS_GPS0_DELAY=0`；该值只对应零延迟的仿真 GPS。

## 原始记录

- 故障会话 A（2026-10-29 22:18）：`/home/lazzzy/.ros/log/2026-10-29-22-18-13-801092-lazzy-201037/px4_rootfs/log/2026-10-30/03_18_32.ulg`
- 故障会话 B（2026-10-29 22:40）：`/home/lazzzy/.ros/log/2026-10-29-22-40-18-992527-lazzy-232941/px4_rootfs/log/2026-10-30/03_40_37.ulg`
- 验证会话（2026-10-30 00:56）：`/home/lazzzy/.ros/log/2026-10-30-00-56-30-986920-lazzy-310672/px4_rootfs/log/2026-10-30/05_56_49.ulg`
- 复核使用的 ULog 消息：`sensor_gps`、`vehicle_gps_position`、`estimator_aid_src_gnss_vel`、`estimator_status_flags`、`estimator_status`、`estimator_event_flags`、`yaw_estimator_status`、`vehicle_local_position_groundtruth`、`vehicle_control_mode`、`vehicle_status`、`failsafe_flags`。
- GPS 速度与真值对比：对 `vehicle_gps_position` 的 `timestamp + offset` 线性插值 `vehicle_local_position_groundtruth.vx/vy/vz`，统计 NED 速度误差 RMS 与最大值；窗口在各表内注明。
