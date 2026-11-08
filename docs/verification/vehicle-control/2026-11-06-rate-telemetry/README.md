# 第一视角、角速率与时间轴验证（2026-11-06）

交付：[FPV_Rate_Tuning.pj4.xml](../../../../plotjuggler/FPV_Rate_Tuning.pj4.xml)。左侧 roll、pitch、yaw 三图，右上 image_fov，右下同步真值直线距离。每图蓝色目标、绿色 PX4 实际控制反馈、红色独立 Gazebo 真值，均为 FRD 机体系角速度，显示 deg/s。源码和运行入口均在当前 checkout 内处理；colcon 始终从 `/home/lazzzy/Projects/ros2_ws` 执行，启动 Codex 时的 cwd 不影响本次结果。

![真实 PJ 加载预览](FPV_Rate_Tuning.preview.png)

预览数据来自未解锁会话，目标非零不代表飞行跟踪误差，图片只验收面板、数据绑定与单位。

## 原因与修改

1. `truth_system.cpp` 原来将 `twist.angular` 写为 NaN。现采集同一步 `WorldAngularVelocity` 并转为世界 NED 写入 EntityState。`sim_truth` 用同一步姿态转为 FRD，独立发布 `angular_velocity_frd`，避免改变 EntityState 的世界系语义。角加速度与目标角速度仍未提供。
2. 外部 PX4 DDS 配置新增 `vehicle_rates_setpoint` 和 `vehicle_angular_velocity` 输出，各限 100 Hz。前者是飞控实际目标，不是重新按摇杆计算的近似值；后者是偏置修正、滤波后的控制反馈，不替代为 SensorCombined 原始陀螺。补丁归档于 `environment/patches/px4-rate-telemetry.patch`。
3. `plot_samples` 将原始 PX4 时间转为 ROS header，值保持 rad/s。PJ 九个单输入 Luau 变换仅执行 `math.deg(value)`，保留每条原始时间。距离取同步快照的相对位置模长，图片保留原图 header。
4. 本机 QSettings 的 `PluginConfig/Foxglove Bridge.use_timestamp` 原为 false，已改为 true；`MainWindow.useTimeOffset=false`。问题影响所有使用此连接的新旧布局，不是单个 XML 的横轴范围问题。备份为 `/home/lazzzy/.config/PlotJuggler/PlotJuggler4.conf.before-rate-tuning`，差异摘要见 `pj-time-settings.json`。三份 XML 不内嵌流连接设置，因此换机器或重置连接后仍须检查此项。
5. 更深一层：外部 PX4 `GZBridge::imuCallback` 原来给陀螺/加速度标记回调时的 HRT。现改用 Gazebo IMU 消息的 `header.stamp`，保持物理采样时间，精度转换为 µs，无效/零时间不发布。此项同时修正旧 IMU 曲线的上游语义。补丁为 `environment/patches/px4-imu-sample-time.patch`。
6. 旧布局 `IMU_Data*.pj4.xml` 的数值源已审计，原转换代码保留各自采样/控制时间；新增时间契约说明。camera_up 的电机转速指令上游没有采样时间，图标题改为 `RECEIPT time only`，明确不能测精确控制延迟。不能把它伪装成已完成物理采样时间修复。

## 时间与坐标契约

| 参数/数据 | 类别、单位、坐标/参考 | 唯一来源与生效步骤 |
|---|---|---|
| PX4 目标角速度 | 观测控制指令，rad/s，FRD x/y/z=p/q/r | VehicleRatesSetpoint.roll/pitch/yaw；timestamp 是生成时刻。DDS 配置重建 PX4 后重启 |
| PX4 实际反馈 | 观测，rad/s，FRD | VehicleAngularVelocity.xyz；timestamp_sample 继承物理 IMU 时间。plot_samples 重建 ROS 包后重启 |
| Gazebo 角速率真值 | 观测，rad/s；state 中世界 NED，独立话题为 FRD | PostUpdate WorldAngularVelocity + 同步姿态；独立物理真值，不依赖 PX4。重建插件后重启 |
| 九条 deg/s 曲线 | 显示，FRD | 各自 rad/s 输入乘 180/π，不重新打时间戳。重新加载布局 |
| distance | 显示，m，载机惯性质心到选中目标的三维直线距离 | 同步真值相对位置的模长；不进入角速率控制 |
| image_fov | 显示，保持相机坐标与原图采样时间 | 既有图像叠加输出；叠加等待不改变 header |
| use_timestamp | 显示解析，布尔 | 本机 PJ Foxglove 配置必须 true；停流、清空错误旧缓存后重新连接/采集 |

所有来源采用 Gazebo lockstep 的仿真时基，UXRCE_DDS_SYNCT=0，ROS 接收或墙钟时间不用于曲线横轴。**目标是指令生成时间，没有“目标物理采样时间”；反馈/真值则是采样时间。** 同一横轴坐标代表同一仿真时刻，但不同来源没有相同的采样网格。目标/反馈约 100 Hz，真值 50 Hz，不强行配对、补点或平移。数字滤波的相位延迟属于实际反馈链路，保留，不用时间轴校正去掩盖。

50 Hz 真值不能分辨超过其奈奎斯特频率的振荡，PJ 绘制连线不是额外采样。旧 FRD 加速度参考沿用当时可用姿态的转换，估计姿态容许最多 100 ms 历史；这属于既有坐标转换近似，不应被误认为精确的同步姿态重建。新角速率真值直接使用同一步物理姿态。

## 实测结果

- ROS 包与外部 PX4 已构建。源码脚本与安装副本一致；DDS 输出在新会话实际存在。
- 定向 colcon：`test_plot_samples` 15、`test_sim_truth` 26、`test_runtime` 14、`test_startup` 20，共 75 用例通过，0 failures/errors。见 `colcon-detail.log`。没有宣称全仓回归通过。
- 独立 ROS_DOMAIN_ID/GZ_PARTITION 的真实 Gazebo 测试：静止与非零三轴旋转共 2 场景通过；旋转命令 FLU `[.3,-.2,.4]` 对应 FRD `[.3,.2,-.4]`，并验证暂停、重置和实体删除。见 `gazebo-tests.log`。
- 250 ms 人工到达延迟：反馈仍为 1.234567 s，目标仍为 1.230000 s，没有用到达时刻替代。见 `delay-test.json` 与 `test/manual_body_rate_timestamp_delay.py`。
- 最终源头时间审计：收到 1508 个 Gazebo IMU 物理样本；576 个 PX4 反馈的 timestamp_sample 全部精确属于物理样本时间集合，0 不匹配。反馈输出同时核对值和 header；旧 `/sim/imu/gyro`、`/sim/imu/acceleration` 各 1423 对样本的值和物理时间均保持。见 `physical-sample-audit.json` 和可重跑的 `test/manual_body_rate_sample_time.py`。
- 最终实测目标/反馈接收约 100 Hz（按仿真时间计算），真值 50 Hz；实际统计区间和首末时间保存在上述 JSON，不能把它当成 PJ 刷新率。
- 实际 PJ 加载最终采样时间版本的 MCAP：图像、九条 deg/s 曲线、距离图均出现，左/右布局已目视检查。`pj-time-audit-layout.xml` 额外核对五个输入的 PJ 时间增量等于 header 时间增量，误差容限 1 µs；正确消息时间配置通过。关闭消息时间、使用 MCAP 接收时间的负对照在五个输入上均触发 `PJ_SAMPLE_INTERVAL_MISMATCH`，证明检查能识别错误配置。Luau 的 time 是主输入首点归零后的时间，检查保留其原点；正式布局不使用该测试逻辑，不重写横轴。
- 原始时间在同一时基的绝对位置另用 `/clock`、Gazebo 原始 stamp、PX4 sample stamp 和独立真值 stamp 核对，不只依赖时间增量测试。见 `clock-audit.json`（早期检查）及最终 `physical-sample-audit.json`。
- 最终验证会话未解锁，状态在采样期间全部为 DISARMED；两次会话均未发送解锁/飞行动作。初次会话停止时既有 los_estimator 抛 ExternalShutdownException；最终会话关闭不需要的 LOS 节点后重新验证。最终停止时 camera ros_gz_bridge 报退出码 -11，因此不能宣称会话退出完全干净；运行期间时间链路与图像验证通过，停止异常保留在 sitl-sample-time-v2.log，根因未在本轮定位。本次不修订这些退出行为，不把启动/绘图成功当作 yaw 飞行闭环验收。

## 如何使用与复现

本机已经完成构建。下一次按通常方法启动仿真，在 PJ 连接 Foxglove、启用消息时间戳、选择五个输入、清空旧缓存，再加载新 XML。完整选择列表见 [布局说明](../../../../plotjuggler/README.md)。旧两份布局也必须重新采集；旧缓存或已用错误时间导出的曲线不会被追溯修正。

另一 checkout：先应用项目既有 PX4 patch，再应用新增两份 patch，构建 `make px4_sitl_default`；从工作区根目录按包 README 构建 ROS。源码消息仍为 SI，只有 PJ 显示转换为 deg/s。未改 PID、ACRO 曲线、动力、惯量或相机外参。

保留源码、XML、两份外部补丁、报告和日志。`runtime*`、`pj-recording` 是本次原始验证会话/录制；`pj-physical-preview-v2` 是最终精简回放，保留全部收到的数值样本，仅对图像降采样保存三帧。`pj-preview` 与 `pj-physical-preview` 为中间验证数据。它们都只是复现产物，不是默认启动依赖，不提交二进制数据；本轮没有删除用户数据、提交或推送。`pj-preview-layout.xml` 及审计布局仅用于录制回放，正式飞行应加载 plotjuggler 目录中的新布局。
