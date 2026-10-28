# 自定义机体偏航控制失效：弱效能过滤导致偏航行被清零

人工会话 `2026-10-27-04-42-51-858713-lazzy-702117` 的飞行阶段，航向估计已经有效，
但偏航控制器的力矩请求没有被分配到四电机的偏航差动。根因是本次自定义机体配置中
错误地将全部 `CA_ROTOR*_CT` 设置为 1，与本地 PX4 的效能过滤阈值不兼容。

## 证据与代码路径

- 启动时约 4.736 秒曾报告 `no heading reference`，约 7.064 秒已 READY。
  后续 `cs_yaw_align`、`heading_good_for_control` 有效，`cs_mag_fault` 未置位。
- 在 70–110 秒摇杆偏航居中时，期望偏航角速度不断增加至 3.49 rad/s，
  实际约 −0.03 rad/s，力矩请求增加但基本没有响应。
- 80–100 秒四电机平均输出约 0.1673、0.1682、0.1670、0.1685，
  没有与偏航请求对应的对角差动；偏航未分配力矩均值约 0.1807。
- `ActuatorEffectivenessRotors.cpp` 使用
  `moment = CT * (position × axis − KM * axis)`。
- 本地 PX4 `src/modules/control_allocator/ControlAllocator.cpp` 的
  `update_effectiveness_matrix_if_needed()` 中，在归一化前，将所有元素绝对值
  都不超过 **0.05** 的控制轴整行清零（约 569–590 行）。
- 当 CT=1、KM=±0.016 时，偏航行仅为 ±0.016，被整行清零。
  矩阵仍能控制滚转、俯仰和竖直推力，但无法分配偏航。

这是自定义分配参数的实现错误；继续增加偏航 PID 无法恢复一个已经被清零的控制轴。

## 修复

在自定义机体的 `allocation_parameters()` 中统一使用 CT=6.5，沿用 PX4 X500 的
共同效能尺度，保留 Gazebo 实际反扭矩系数和 PX4 KM=±0.016。
偏航行变为 ±0.104，超过过滤阈值；不改变物理电机推力、质量或惯量。
当前标准四旋翼使用归一化分配，共同尺度会被归一化消除，不能把 CT=6.5 当成新的物理推力常数。
本修复未修改 PID，也未修改外部 PX4 源码或降低弱效能阈值。

回归测试独立构造六轴四电机矩阵并应用本地 PX4 的弱效能规则：
旧配置过滤后秩为 3、偏航行为零；修正后秩为 4，正/负偏航产生相反的对角差动。
原始人工会话 ULog、模型和配置已另存独立目录，路径见
[诊断记录](artifacts/2026-10-27-yaw-allocation/diagnosis.json)。

修复需要重新构建并重启该仿真会话；新会话应读回四个 CT=6.5，KM 保持 ±0.016。
参数读回之外仍需检查小幅偏航执行响应，不把恢复分配等同于完成 PID 调参。

## 修复后的隔离飞行检查

独立 SITL、关闭制导、保留 K=0.28。三秒悬停窗口高度变化 −0.245 m，末端竖直速度
−0.089 m/s，通过原基础检查门槛。使用当时实际航向作为锚点，依次给 +10°、−10°、回中；
每步持续至少三秒，末端估计航向误差分别为 **0.1313°、0.0474°、0.0135°**。
ULog 中期望/实际航向与角速度曲线确认偏航方向正确、执行链路恢复。
未调整 PID，不把此次小幅工况通过当作全部包络内控制器已匹配。

![小幅偏航跟踪](artifacts/2026-10-27-yaw-allocation/yaw-tracking.png)

**整段飞行仍不验收通过**：偏航窗口结束并请求降落之后，PX4 时间约 50.816 秒出现
roll attitude failure；约 61.700 秒检测落地，63.704 秒解除武装。该降落阶段滚转问题
与本次已定位的偏航分配缺陷分开记录，尚未确定是否由占位接触几何或控制响应造成。
MCAP 可读取、ULog 可解析；期望姿态 ROS 输出仍缺流，实际/期望姿态对照使用 ULog，
离线数据完整性检查保持未通过，不掩盖这一限制。

原始修复试验（MCAP、完整 ULog、配置、参数请求/读回、驱动脚本、结果、校验清单）：
[/home/lazzzy/Projects/ros2_ws/experiment_data/performance_6to1_200kph/yaw_fix/20261027T094853.092832Z_hover_step_r01/](/home/lazzzy/Projects/ros2_ws/experiment_data/performance_6to1_200kph/yaw_fix/20261027T094853.092832Z_hover_step_r01/)。

构建成功，聚焦测试 **57 passed**，其中六项覆盖性能/自定义机体/首次接近回归。
全套 colcon 结果 565 tests、57 skipped、汇总 9 failures，仍为既有六个 pytest 断言
及三个失败套件，没有通过更改基线参数或布局消除它们。

[聚焦测试](artifacts/2026-10-27-yaw-allocation/focused-tests.txt) ·
[全套测试](artifacts/2026-10-27-yaw-allocation/colcon-test-result.txt) ·
[修复试验结果](artifacts/2026-10-27-yaw-allocation/result.json) ·
[参数读回](artifacts/2026-10-27-yaw-allocation/px4_parameters.verified.json) ·
[离线数据检查](artifacts/2026-10-27-yaw-allocation/offline-results.json)
