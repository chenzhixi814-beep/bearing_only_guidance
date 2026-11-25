# SITL 启动终端输出详解

`ros2 launch bearing_only_guidance_sim sitl.launch.py` 的默认会话在终端显示配置摘要、进程与数据流状态以及告警。`[SESSION DATA]` 给出会话文件的真实位置。ROS launch 首行的路径是 ROS 日志入口。

| 阶段 | 消息和来源 | 如何解读或查阅详情 |
|---|---|---|
| 0 · 框架启动 | ROS launch 的日志路径和默认日志级别 | 进程日志汇总在会话目录的 `launch.log` |
| 1 · 会话准备 | launch 打印 `[SESSION DATA]`，写解析配置后打印两行 `[CONFIG]` 和 `[STARTING]` | `camera.resolved.json` 含相机配置与质心到光学原点的 FRD 杆臂。安装角以机体朝上为零，向机头为正。寻的头 FOV 是水平、垂直全角。图像频率是仿真配置的采样频率。制导与机体配置查 `guidance.resolved.yaml`，核心启用时还可查 `core.resolved.json` |
| 2 · 进程拉起 | launch 报各进程 PID，tf2_ros 输出相机静态外参 | Agent 先启动，Foxglove 通常约 1 秒后启动，其余主要进程约 2 秒后调度。进程编号全局递增，单个进程类型跳号正常 |
| 3 · PX4 与 Gazebo 引导 | PTY 中继 PX4 原版 ASCII 标志，以及 PX4 与 Gazebo 的启动信息、预检告警和 `pxh>` | 初始化参数回显、已知 SDF 与 EGL 提示和 DDS writer 成功列表可查 `px4_console.log`。可在提示符处运行 `ver all` 查看版本 |
| 4 · 数据流就绪 | 世界系统请求、目标生成、同步真值 `INITIALIZED` / `PARTIAL` / `VALID`，以及相机、测角、真值、C++ 配置与会话监控消息 | `PARTIAL` 可出现在模型尚未全部生成时。监控器在 `[WORLD AVAILABLE]` 后检查时钟、IMU、同步真值、绘图采样流和启用的桥接。参数读回验证成功后先打印 `[PX4 PARAMS]`，所有会话条件满足后打印 `[READY]` |
| 5 · 运行 | PX4 的解锁或起飞等状态变化，估计器等组件的退化告警，相机叠加节点的最近距离记录 | 跟随相机请求成功后一次性进程正常退出。最近距离以有效观测区间为依据，在解锁且处于 Offboard 的区间结束等事件上报告。区间内目标始终很远时，报告值也会很大 |
| 6 · 关停 | Ctrl+C 后的 `[SHUTDOWN]`、子进程退出及关停错误 | Agent 因 SIGINT 退出可属正常，QGC 可能在 SIGINT 超时后接收 SIGTERM。查 `session-status.json` 中的退出码和清理状态 |

ROS 2 的 ASCII 字样随 `[STARTING]` 输出。QGC 在 launch 收到其进程启动事件后显示。Gazebo 的字样随 PX4 发出的世界启动消息显示，PX4 的原版标志由固件自行输出。

制导后端也在进程启动时显示独立标识。ROS 2 制导节点显示 `[BACKEND] ROS 2 Offboard` 和 `OFFBOARD` 字样，板载入口显示 `[BACKEND] Onboard` 和 `ONBOARD` 字样。标识表示当前启动的指令来源。控制模式、后端就绪和接管状态仍由各自的状态输出报告。

并行进程的输出可能交错。`[READY]` 表示会话的基础数据流已就绪。跟踪可用状态和飞行效果各有独立验收条件。

`px4_console.log` 保存中继收到的原始 PTY 字节，含 ANSI 控制序列。`launch.log` 保存过滤后的 PX4 文本和其他进程日志。PX4 请求、读回、已验证值和悬停推力估计器（HTE）状态分别保存在 `px4_parameters.requested.json`、`px4_parameters.actual.tsv`、`px4_parameters.initial.verified.json` 和 `px4_hte.actual.txt`。

## 已知问题

启用相机时，关停可见 `parameter_bridge` 以 SIGSEGV（exit `-11`）退出，launch 报 `[SHUTDOWN ERROR] camera ros_gz_bridge`。已观察到所有进程退出后 `shutdown_complete=true`、`cleanup_complete=false`，会话的配置与 PX4 参数读回文件仍可读取。

先查该会话的 `launch.log` 和 `session-status.json` 中的 `shutdown_errors`。如需获取依赖版本和回溯，使用[桥接关停诊断脚本](../../bearing_only_guidance_sim/test/manual_camera_bridge_shutdown.py)，传入该会话的 `camera_bridge.yaml` 和独立的输出目录。
