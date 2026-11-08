# PlotJuggler 布局加载

启动仿真并连接 Foxglove Bridge，等有效输入到达后加载 `IMU_Data.pj4.xml` 或 `IMU_Data_camera_up.pj4.xml`。两份完整布局均保留六张三线对照图：蓝色导引期望、绿色 command、红色 Gazebo 实际加速度。

两份布局的 `speed` 页显示载机三维合速度 `sqrt(vN² + vE² + vD²)`，单位 m/s：蓝线为 PX4 估计速度，红线为 Gazebo 真值速度（base_link 惯性质心）。曲线由 PJ 内部 Luau transform 使用各自速度话题的三个分量计算，沿用输入消息采样时间；不新增 ROS 话题或控制参数。重新加载对应 layout 即可生效，无需重启仿真。估计与真值沿用现有 NED 速度字段；合速度不依赖坐标原点平移，也不是接近速度或水平速度。

非 armed + Offboard 时，绿色 command 是筛选后的开环预览，应与蓝线重合；它不是 PX4 执行记录。armed + Offboard 正常 tracking 且轨迹成功发布后，绿色曲线才代表实际发送指令。holding、fault 或输入无效时不发布新的 command 样本；PJ 可能仍保留旧点，请结合状态和时间戳阅读。

`/sim/guidance/constraints` 的 `command_source` 区分 `open_loop_preview`、`closed_loop_execution`、关闭 PI 时的 `open_loop_execution` 和 `unavailable`；`executed` 仅记录本周期成功发送的轨迹。缺曲线时检查 Bridge 话题选择、输入健康与连接状态，不需要为加载布局解锁或切模式。

配置或代码修改后需构建并启动新会话；单纯加载布局不需要重启。详细原理见 [加速度跟踪设计](../docs/design/acceleration_tracking.md)。

## 第一视角与角速率调参

加载 [FPV_Rate_Tuning.pj4.xml](FPV_Rate_Tuning.pj4.xml)：同一页左侧依次为 roll/pitch/yaw，右上为 `/sim/camera/up/image_fov`，右下为目标真值直线距离（m）。每个角速率图蓝色是 PX4 实际角速率目标、绿色是 PX4 控制器使用的角速度反馈、红色是 Gazebo 真值；三者都是机体 FRD 的 p/q/r，显示单位 deg/s，原 ROS 消息保持 rad/s。

连接 Foxglove Bridge 时选择以下五个话题，并**启用消息时间戳（Use message timestamp）**，再开始流、清空旧缓存、加载布局：

- `/sim/control/body_rates_setpoint`
- `/sim/estimate/custom_drone_0/angular_velocity_frd`
- `/sim/truth/custom_drone_0/angular_velocity_frd`
- `/sim/camera/up/image_fov`
- `/sim/evaluation/target/relative_position`

不要用原 `/state/twist/angular/*` 直接对照机体角速率：该字段现在提供的是世界 NED 角速度。FRD 角速率应选择上面的独立话题。

时间轴沿用旧布局的绝对源时间；三个来源都使用同一 Gazebo lockstep 仿真时基。反馈取 PX4 `timestamp_sample`，目标取 PX4 `timestamp`（指令生成时刻，目标没有物理采样时间），真值取 PostUpdate 的同一步采样时间。单输入 deg/s 变换不改时间戳，不人为平移曲线，也不把不同频率的数据强行配成同一时间点。摄像头沿用图像曝光/采样 header 时间，叠加与传输延迟不改变它；距离取同步真值快照时间。

2026-11-06 审计发现本机 Foxglove 配置 `use_timestamp=false`，会让**新旧布局**都使用 Bridge 消息时间，现已改为 true，同时保持 `MainWindow.useTimeOffset=false`。这项连接配置不封装在布局 XML 内；换机器、重置 PJ 配置或重新设置连接后仍须检查。已按错误时间读取的旧缓存不能通过重新加载布局自动修正，须停流、启用消息时间戳并清空后重新采集。不能据此认定所有历史飞行均错误，只能确认审计时持久配置存在风险。

旧 `IMU_Data_camera_up` 的电机转速指令来自无采样时间的 Gazebo 命令，仍只能用接收仿真时间，图标题已标记 `RECEIPT time only`，不可用它测精确控制延迟。控制参考曲线的时间代表指令生成，观测曲线代表采样，两者在同一时间轴比较时应保留真实响应延迟。FRD 加速度参考仍使用当时可用的姿态转换（估计姿态允许最多 100 ms 历史），这一坐标转换近似不是角速率新链路的采样时间保证。

本次已重建 ROS 包和外部 PX4；下一次正常启动仿真即可使用新链路。复现到另一 PX4 checkout 时，在已有 `environment/patches/px4.patch` 后应用 [px4-rate-telemetry.patch](../environment/patches/px4-rate-telemetry.patch)，运行 `make px4_sitl_default`，再按包 README 构建 ROS 工作区。

详细语义、验证结果与边界见 [角速率与时间轴验证](../docs/verification/vehicle-control/2026-11-06-rate-telemetry/README.md)。

源头时间修复：审计还发现 PX4 `GZBridge::imuCallback` 使用回调 HRT 时间标记 IMU，现已改为使用 Gazebo IMU 消息的 `header.stamp`（同一仿真时基，转换为 µs；无效/零时间不发布）。这也修正旧布局 IMU 及新反馈角速率的上游时间语义。另一 checkout 需一并应用 [px4-imu-sample-time.patch](../environment/patches/px4-imu-sample-time.patch) 后重建 PX4。低通滤波本身的相位延迟会保留，不能通过移动时间轴消除。
