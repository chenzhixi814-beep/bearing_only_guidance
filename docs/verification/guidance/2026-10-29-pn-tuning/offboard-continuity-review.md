> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# Offboard 映射与中断复查（2026-10-29）

后续用户QGC会话复现了EKF航向重置；最新根因时间线、指令变化修复和两次22秒验证见 [EKF航向重置复查](offboard-ekf-reset-review.md)。本页以下启动计数和验证边界保留当时状态。

## 本次修改

| 项目 | 类型、单位与参考 | 唯一来源、生效步骤 |
|---|---|---|
| `acceleration_decoupled=false` | 制导控制模型；NED 运动加速度，不含重力 | `config/guidance.yaml`；保持原值，重启会话 |
| `MPC_ACC_DECOUPLE` | PX4 姿态/推力映射，0 或 1 | `px4_mapping_monitor.py` 根据已接受的实际 `nav_state` 设定；Land/Return/精确降落为1，其余模式为0；启动临时为1，首次模式消息后切换 |
| `offboard_mapping_ready` | 执行门控布尔值，无坐标系 | 参数读回0、模式消息新鲜且切换后经过1.2秒仿真时间；`guidance_node.py` 接收 |
| 真值空窗 | 消息新鲜度，仿真时间 | 快照年龄≤100 ms 才计算 PN；已接管时短暂缺快照改用当前 PX4 局部位置保持，最多从最后有效快照起算0.5秒；超时仍锁定 |
| 控制模式年龄 | 消息新鲜度，仿真时间 | 上限从600 ms改为1.2 s；PX4 ULog 的该消息平常每约504 ms一次，留出DDS传输余量 |

`VehicleStatus.nav_state_user_intention` 现在用于识别人工退出。PX4 failsafe 暂时把实际模式切成 PosCtl、但用户选择仍为 Offboard 时，制导故障锁保持，避免自动重接管循环。解除武装后即使 PX4 报告 Offboard 模式，也不因反馈停止而锁定。PX4 控制源码和默认 PN 参数未修改。

## 原故障与证据边界

用户会话日志：`/home/lazzzy/.ros/log/2026-10-29-21-28-21-567111-lazzy-85995/launch.log`；对应 ULog：`px4_rootfs/log/2026-10-30/02_35_46.ulg`。在连续制导的第一处“missing or stale truth/control mode”后，日志出现“Compass needs calibration - Land now!”与“Compass 0 fault”，随后 failsafe。ULog 在仿真时间451.432、453.664、455.872、458.032秒显示实际模式反复切至 PosCtl，而 `nav_state_user_intention` 始终为 Offboard。这证明原代码把 failsafe 切模误判为人工退出并循环重接管。旧日志没有逐路 ROS 接收时间，无法确定第一处空窗究竟是真值、模式还是调度延迟；新日志记录三路年龄。

只读追到本机 PX4 源码：`estimatorCheck.cpp` 的“Compass needs calibration”直接由 `estimator_status_flags.cs_mag_fault` 触发；`magnetometerCheck.cpp` 的“Compass 0 fault”也读取该故障状态。此版本 EKF 只有 `gps_control.cpp::tryYawEmergencyReset()` 会把 `mag_fault` 设为true：GNSS速度创新连续失败并触发紧急航向重置时，停止继续融合磁罗盘。原 ULog 中 `cs_mag_fault` 在仿真449.368秒置位；原制导缺输入日志约早0.1秒。因缺少这段的完整ROS输入与航向重置前创新时间线，不能判断二者的因果方向，也不能把告警直接解释为物理磁传感器坏了。健康检查未禁用或放宽；严重估计器故障仍可能强制退出 Offboard。

## 新会话验证

工作区构建通过；最终 `colcon test --packages-select bearing_only_guidance_sim` 与 `colcon test-result --verbose` 汇总675项、0错误、0失败、64跳过。安装脚本在新会话生效；当前没有遗留的 PX4 进程。启动校验失败的尝试仍按失败归档。

- 第22次启动：旧测试脚本假定整个会话的 `MPC_ACC_DECOUPLE=1`，在解锁前退出；修正为按实际模式核对。失败产物保留。
- 第23次启动：默认机体、default世界、零加速度 Offboard 悬停→Land。预热阶段与 Offboard 读回0，Land 读回1；正常解除武装。接地后最大倾角0.00014°、10秒漂移0 m、最大水平速度0.00022 m/s。记录：`experiment_data/pn_tuning_2026-10-29/flight-coupled-prewarm-neutral-land-r2/`。
- 第24次启动：零加速度 Offboard 持续20秒仿真时间，无罗盘告警、无模式中断；随后正常 Land，接地稳定。探针总体标志为失败，因为原3秒悬停高度漂移门限2 m在20秒观察中被超过（实际2.199 m），不能把它记为完整悬停验收。零加速度不是位置保持。记录：`experiment_data/pn_tuning_2026-10-29/flight-neutral-offboard-20s-r1/`。
- 第25次启动：诊断配置将总加速度上限设为5 m/s²，但一个 PN 字段仍大于总上限；启动校验在解锁前退出。失败产物保留。
- 第26次启动：测试专用 PN 配置，`legacy_forward_accel=1 m/s²`、`accel_max=5 m/s²`、PI修正上限2 m/s²，默认参数文件未改。8秒 Offboard 内405个 tracking 样本、0个 holding、0个 fault，切入时没有 mapping_wait；Return 模式读回1，43.12秒仿真时间后正常解除武装。记录：`experiment_data/pn_tuning_2026-10-29/flight-pn-bounded-return-r2/run/`，输入配置哈希见同目录 `guidance.yaml` 与 `result.json`。

第26次归档在 Return 后出现预览阶段输入/反馈过期信息；它不属于8秒 Offboard 窗口。随后补充了“未解锁时不锁定”的代码与单测，需以最终构建和测试记录为准。

这些试验验证了模式预热、新会话参数生效、低速落地和受限短时 PN 闭环。默认20 m/s²前向加速度下的长时连续制导、用户原QGC会话的罗盘故障原因及QGC按钮实操尚未验收。没有以受限试验替代默认工况结论。

本轮总启动计数26/300，剩余274。运行日志和原始失败attempt保留在上述目录及 `experiment_data/pn_tuning_2026-10-29/launches.jsonl`；未提交或推送。
