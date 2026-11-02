> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 制导中断与 EKF 航向重置复查（2026-10-29）

## 原会话的事件顺序

用户的 QGC 会话日志位于 `/home/lazzzy/.ros/log/2026-10-29-22-18-13-801092-lazzy-201037/`，ULog 为 `px4_rootfs/log/2026-10-30/03_18_32.ulg`。

| 仿真时间 | 证据 |
|---|---|
| 约32.8 s | 制导进入 `pn_truth` Offboard。|
| 48–53.4 s | `trajectory_setpoint` 多次接近30 m/s²；机体倾角约60–82°，角速度出现超过270°/s的峰值；GNSS水平速度创新比值多次大于1。|
| 53.472 s | `vehicle_local_position.heading_reset_counter`、位置和速度重置计数上升；`vehicle_attitude.quat_reset_counter` 上升；`estimator_status_flags.cs_mag_fault` 同时置位。|
| 约53.5 s | 制导收到局部估计器重置后清空旧输入和控制历史并锁定。旧日志显示 `missing or stale truth/control mode` 且 `control_mode_age_ms=null`，这是清空后的表现，不是模式消息丢失的证明。|
| 53.58 s | PX4 健康检查输出 `Compass needs calibration - Land now!` / `Compass 0 fault`。|
| 55.536 s | PX4 failsafe 将实际模式切为 PosCtl，用户选择仍为 Offboard。|

本机 PX4 源码 `src/modules/ekf2/EKF/aid_sources/gnss/gps_control.cpp::tryYawEmergencyReset()` 会在GNSS水平速度创新连续失败、备用航向与主航向差异较大时紧急重置航向，并在原先融合磁罗盘时标记 `mag_fault`。ULog与这个路径相符。**没有证据证明触发了 PX4 的机体角速度上限**；ULog 的270°/s是实际测得角速度。剧烈机动是强触发线索，传感器时间对齐或仿真模型误差在该工况下的作用尚未排除。

## 参数语义与修改

| 参数 | 类别、单位与参考 | 唯一来源和生效 |
|---|---|---|
| `accel_max=30` | 控制，NED运动加速度合模长上限，m/s² | `config/guidance.yaml`；PN名义输出一直受此限幅；数值未变 |
| `jerk_max=50` | 控制，相邻**实际发布**NED加速度的变化率上限，m/s³ | 同一YAML；之前默认关闭视场筛选时未执行，现用于发布前限幅 |
| `yaw_rate_max=1.5` | 控制，相邻**实际发布**航向指令的最短角差变化率上限，rad/s；不是机体角速度上限 | 同一YAML；之前默认关闭视场筛选时未执行，现用于发布前限幅 |
| `MPC_ACC_DECOUPLE` | PX4姿态/推力映射，0/1 | 已有模式监视器；本轮未改 |

限幅只参考上一次成功发布的轨迹及实际时间间隔。名义PN、PI参考、总加速度上限和PX4映射保持不变；PI积分使用实际发布值做回算。首次接管和位置保持后的首条轨迹仍无历史变化限制。开启FOV筛选的路径沿用已有完整约束复核；默认关闭FOV筛选时只新增这两项变化限制，不把视场/速度/推力检查标为已通过。输入重置仍会安全锁定；新日志保留 `local estimator reset` 原因，避免被清空后的“模式过期”误导。

## 验证

两次独立试验使用包内默认机体与默认 `guidance.yaml`，目标为200 m起点、10 m/s正弦运动靶机，起飞后释放目标以固定接管初态；default世界、无GUI，通过脚本接管22 s后发 Return 回起点。目标释放时机、世界与QGC人工会话不同，因此不能把它们称作QGC验收。

| 项目 | 第31次启动 | 第32次启动 |
|---|---:|---:|
| Offboard tracking样本 | 1103 | 1104 |
| Offboard fault / holding | 0 / 0 | 0 / 0 |
| 首次接近最短距离 | 0.09 m | 0.15 m |
| 最大速度 | 40.01 m/s | 40.02 m/s |
| 执行指令被变化限制的样本 | 320 | 322 |
| 最大实际加速度变化率 | 50 m/s³ | 50 m/s³ |
| 最大实际航向指令变化率 | 1.5 rad/s | 1.5 rad/s |
| 飞行窗口 `cs_mag_fault` / 航向重置 | 0 / 0 | 0 / 0 |
| Return后正常解除武装 | 是，74.792 s仿真时间 | 是，76.748 s仿真时间 |

原始记录：`/home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/pn-slew-default-moving-22s-r1/`、`.../pn-slew-default-moving-22s-r2/`。每次都有 `result.json`、`constraints.jsonl`、`truth.jsonl`、ULog、配置解析副本及哈希。最终构建成功；`colcon test-result --verbose` 汇总676项、0错误、0失败、64跳过。总启动账本32/300，余268。

这两次结果支持“限制指令突变后，此受控工况不再触发EKF重置”，并显示首次接近仍完成。它们不能证明所有目标相位、高速路径或QGC人工操作均不会触发估计器故障；用户将自行测试普通GUI/QGC路径。PX4源码、PN参数数值与用户数据未改动，未提交或推送。
