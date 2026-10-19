# PX4 Gazebo 仿真：快速启动

从工作区根目录构建，沿用 ROS Lyrical/ament 的系统 Python 工具链：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

新增消息包或重新构建后，**必须在实际执行 launch 的终端重新运行 `source install/setup.bash`**。其他终端中的 source 不会更新当前终端。若出现 `No module named 'bearing_only_guidance_msgs'`，先执行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

启动前会用同一个 Python 解释器检查 ROS/Gazebo 导入、消息 CDR 类型支持和采样插件文件，最多等待 15 秒。失败会在启动 Agent/PX4/QGC/Bridge 前停止，并给出恢复命令。不会自动修改 Python 路径或用户 shell 配置。

默认启动 Agent、PX4/Gazebo GUI、QGC、Foxglove Bridge、两个目标和三路绘图真值。PlotJuggler 手动启动。首次安装 Bridge：

```bash
source /opt/ros/lyrical/setup.bash
./bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh
```

脚本在项目内安装官方 deb，保存实际版本、SHA256 和原始包；完成后重新构建。详见[环境复现](../docs/operations/environment_reproduction.md)。

| 参数 | 默认值 | 用途 |
|---|---|---|
| `px4_dir` | `/home/lazzzy/Projects/PX4-Autopilot` | PX4 源码 |
| `qgc_appimage` | `/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage` | QGC |
| `world` | `baylands` | PX4 worlds 中的世界，首次可能下载资源 |
| `target_config` | 安装目录 `config/targets.yaml` | 两个目标及 `tracked_target` |
| `enable_qgc` / `enable_bridge` / `enable_gui` | `true` | 各自独立关闭 |
| `enable_velocity_guidance` | `false` | 启用人工速度 Offboard，自动启用 seeker，要求 target_point |
| `guidance_speed` | `1.0` | 恒定追踪速率，有限正数，m/s |
| `enable_seeker` | `false` | 启用理想全空间测角（rad） |
| `world_timeout` | `600` | 世界服务等待上限，墙钟秒 |
| `init_timeout` | `30` | 世界出现后功能就绪等待上限，墙钟秒 |
| `imu_timeout` | `2` | PX4 IMU 时间戳不前进的墙钟超时；暂停时豁免，恢复后有一个超时周期的宽限 |
| `foxglove_port` | `8765` | Foxglove WebSocket 端口 |
| `camera_follow` | `false` | GUI 相机跟随；失败仅降级 |
| `qgc_display_backend` | `auto` | `auto`、`wayland`、`xcb` |
| `joystick_mapping` | 原 TX16S SDL 映射 | 显式覆盖手柄映射字符串 |

自动化精简运行示例（保留 Bridge）：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py world:=default enable_qgc:=false enable_gui:=false
```

启动日志区分 `[STARTED]` 与 `[READY]`。完整就绪要求 PX4 IMU、world 公共系统、有效 X500 同步真值快照、唯一 `/clock` 和已启用的 Bridge WebSocket 握手全部通过。创建目标失败、同名冲突、关键进程退出或初始化超时会结束会话。已有目标不会被复用或删除。暂停不产生新真值；运行时真值中断会报告原因。SITL 运行时若 Gazebo 仿真时间回退或真值时间段变化，监视器会立即报告重置并结束会话；当前 PX4 lockstep 配置不支持自动恢复，需重新启动整组 SITL。model-only 重置没有可供监视器可靠识别的事件，运行期间不要使用。

预检诊断保存在 `preflight.json` / `preflight.log`；启动前异常另存 `startup-error.log`。关键 Python 进程的完整输出同时显示在终端并写入 `launch.log`。`session-status.json` 保留首个非预期组件退出原因；Ctrl+C 为正常停止，后续信号退出不覆盖首个原因。

每次启动的 ROS 日志目录保存 `targets.resolved.yaml`、`launch.resolved.json`、`environment.json` 和 PX4 已有参数文件副本。所有组件使用同一解析配置；运行期间修改源码 YAML 不改变该次会话。按 Ctrl+C 关闭，PX4 进程组有有界 TERM/KILL 清理。

## PlotJuggler / Foxglove 兼容

三个实体各保留一个 `state` 话题。Bridge 默认仍在 `ws://localhost:8765`。PX4 原始 DDS 数据流不经真值采样插件，不被更名、限流或重写。

Bridge 仅向客户端开放 `/fmu/...`、`/sim/...`、`/seeker/...` 三类话题，并关闭 Bridge 自带的 sysinfo 通道；其他 ROS 话题继续在内部正常通信。`seeker` 已在允许范围内，但只有对应节点实际创建话题后才会出现在列表中；默认关闭的理想导引头可通过 `enable_seeker:=true` 启用。修改过滤配置后需重建并重启 Bridge，再在 PJ 中重新连接。

| 话题 | 类型 | 位置原点 |
|---|---|---|
| `/sim/truth/x500_0/state` | `simulation_interfaces/msg/EntityState` | EKF 参考建立时刻的 X500 真值位置 |
| `/sim/truth/target_point/state` | 同上 | Gazebo 世界原点 |
| `/sim/truth/target_drone/state` | 同上 | Gazebo 世界原点 |

三路消息来自同一快照；时间戳为实际 Gazebo 采样时刻，每仿真 20 ms 一条（物理步长兼容时）。三个实体的 `twist.linear` 均为 NED；两个目标的位置使用世界 NED 原点，X500 位置使用下述初始化参考原点。姿态为 FRD 到世界 NED 的 xyzw 四元数。角速度和加速度仍为 NaN。故障时停止发布有效样本，避免旧数据看起来还在更新。

PlotJuggler 先在 Sources 中连接 Foxglove Bridge、选中原话题，再载入 `plotjuggler/IMU_Data.pj4.xml`。当前布局保存的是曲线绑定，直接在没有数据源的空会话中使用 `--layout` 会提示 `No data is loaded`；这不代表 ROS 数据流中断。

X500 位置对比直接使用 `/sim/truth/x500_0/state`，原点是 EKF 建立局部参考时对应的 X500 真值位置（`gazebo_ekf_initial_ned`），不再取模型刚生成的首帧；原点数值只取 Gazebo 真值。节点等待有效 `ref_timestamp`，从有界真值历史中取样或插值后固定平移，不补偿 PX4 初始化误差。初始化期间保持静止；看到日志 `X500 comparison origin from Gazebo truth` 后补偿话题开始输出。真值历史不足或参考发生变化时停发并报告原因。已删除临时 `state_spawn_relative` 话题；PJ 的位置和速度都使用 `state`，姿态对比来源不变。原始世界位置仍在 `/sim/truth/snapshot.x500` 中。重建并重启会话后生效。

PlotJuggler 同屏监视 PX4 与 Gazebo 时，Foxglove 连接设置启用 **Use the timestamp in the message (if present)**，使用下述带 Header 的采样话题和统一仿真时间；更换时钟配置后清空旧缓存。`ros2 topic hz` 测的是墙钟接收频率，2× 仿真时约 100 Hz 是正常现象。

目标配置仍支持 `hover`、`line`、`circle`。直线到端点即采用返回速度；圆周从固定目标西侧开始。两个目标仅有可视模型，无碰撞或第二套飞控。运动由同一个 C++ Gazebo System 逐仿真步更新。

详见[接口约定](../docs/design/simulation_interfaces.md)、[数据流](../docs/operations/lyrical_plotting_and_simulation_dataflow.md)、[坐标定义](../docs/design/coordinate_frames.md)。既有手柄校准、桌面兼容和绘图经验保存在[历史本机操作记录](../docs/history/local_simulation_notes.md)，不作为本次验收结论。

抓流验收从项目源码目录运行（需先 source 工作区）：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_plotting_streams.py
# 仅当 launch 显式 enable_seeker:=true 时：
/usr/bin/python3 bearing_only_guidance_sim/test/probe_plotting_streams.py --expect-seeker
```

默认检查三路原真值与 PX4 IMU，不要求默认关闭的 seeker。支持 `--host localhost --port 8765 --duration 12`；输出消息计数、共同真值时间戳及错误原因，失败返回非零。暂停测试应单独执行，避免把预期停止采样判为抓流失败。抓流通过不等同于已人工检查 PlotJuggler 桌面曲线。

### PlotJuggler 采样时间轴（本地 SITL）

启动器固定传入 `PX4_PARAM_UXRCE_DDS_SYNCT=0`，在
`launch.resolved.json` 记录该设置。Gazebo lockstep 的 PX4 微秒时间不再经
DDS 转为主机时间。此参数可能保存到 SITL 的本机参数文件；退出本启动器后，
在 PX4 shell 执行 `param set UXRCE_DDS_SYNCT 1`、`param save` 并重启可恢复。
下次使用本启动器仍会设置为 0。此方案仅用于当前本地 SITL，真实飞控需单独设计时钟同步。

`plot_samples.py` 保留原 `/fmu` 数据，发布以下带 `header.stamp` 的数据：

| 话题 | 类型 | 采样时间（微秒） |
|---|---|---|
| `/sim/estimate/x500_0/position` | PointStamped | LocalPosition.timestamp_sample |
| `/sim/estimate/x500_0/velocity` | Vector3Stamped | LocalPosition.timestamp_sample |
| `/sim/estimate/x500_0/attitude` | QuaternionStamped | VehicleAttitude.timestamp_sample |
| `/sim/imu/gyro` | Vector3Stamped | SensorCombined.timestamp |
| `/sim/imu/acceleration` | Vector3Stamped | timestamp + accelerometer_timestamp_relative |

使用整数拆分秒和纳秒，不使用接收时间；原值不变，四元数仅从 wxyz 排列到 xyzw。
位置和速度必须各自三个轴均有效；非有限数、无效加速度相对时间、零或负采样时间不输出。
就绪检查等待全部五路输出。位置真值继续仅减去参考建立时刻的 Gazebo 真值位置，
初始化期间保持机体静止，估计误差保留。

加载仓库 `plotjuggler/IMU_Data.pj4.xml`。在 Foxglove Bridge 数据源中启用
消息时间戳（`use_timestamp=true`），停止旧流并清空旧缓存后重新连接；
不能混用之前的主机时间数据。横轴为从仿真零点起的秒数。
全部八个页面保留，姿态真值和角度公式现在使用同一个
`/sim/truth/x500_0/state.pose.orientation` 与其 Header 时间。
页面范围初始为 0–5 秒，开始流后使用跟随/自动缩放查看当前数据。

手动验收（先构建、source ROS 和工作空间）：
`python3 bearing_only_guidance_sim/test/manual_plot_sample_time.py`
检查当前静止 SITL 的 0.5×/1×/2× 和暂停恢复；退出时恢复 1×。
`python3 bearing_only_guidance_sim/test/manual_plot_sample_delay.py`
在隔离的 ROS domain 185 中延迟 250 ms 发送原始消息，确认输出采样时间不变。

### 虚拟测角与人工速度 Offboard

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_velocity_guidance:=true guidance_speed:=1.0
```

先手动起飞。输入有效后节点按仿真时间 50 Hz 发布仅 `velocity=true` 的心跳；连续超过 1 s，日志提示 `ready: switch to Offboard using the mode switch`，`/sim/guidance/status.ready=true`。
手动模式不发轨迹指令。用已配置的拨杆切入 Offboard，只有 PX4 同时报告 Offboard 和 armed 后才发速度指令；切回手动立即停止速度，输入有效时继续心跳，可再次接管。
节点不解锁、不起飞、不切换模式、不降落。当前没有到达判定、自动停止或减速，目标附近应人工切回。

控制只使用测角及 PX4 估计/控制状态。真值姿态产生 C 系测角；采样时刻的估计姿态将其恢复为局部 NED 单位方向，以默认 1 m/s 生成速度，由 PX4 闭合速度环。航向在每次接管时锁存估计值（rad）。位置、加速度、jerk 为 NaN，yawspeed=0。估计姿态保留 2 s，SLERP 括区最多 100 ms，不外推；等待右括点时使用最近仍新鲜且已匹配的观测。测角、姿态和速度最大年龄 0.5 s；控制模式为 0.6 s（本机 PX4 稳态每 504 ms 更新，用户已确认此例外）。
失效、非有限数、时间回退或时间段变化清缓存并停发心跳/速度；接管期间失效会锁定，需收到人工切回后的非 Offboard 状态，再重新准备接管。PX4 原有 Offboard 丢失处置保持有效。

PJ 先连接 Bridge，启用消息时间戳并选择 `/seeker/observation`、`/sim/guidance/*`、`/sim/evaluation/target_point/relative_position` 及已有估计/真值话题，再加载布局。原八页保留，新增：

| 页面 | 内容与单位 |
|---|---|
| guidance_seeker | q_beta_deg、q_alpha_deg（deg），有效性，LOS NED（无量纲） |
| guidance_velocity | NED 三轴期望速度（含手动阶段预览）、估计速度、真值速度（m/s） |
| guidance_status | ready、offboard_active、heartbeat_published、setpoint_published；observation_age（s） |
| guidance_target | 同快照目标减 X500 的世界 NED 三轴相对位置及范数距离（m） |

原始两角、三角函数及 PX4 航向始终使用 rad；仅 PJ 的 `math.deg` 派生曲线转换一次，原姿态角页继续使用 deg。无效测角为 NaN，不画成有效零值。LOS 使用选中观测采样时间，期望速度监视在输入有效时持续输出（包括手动和心跳准备阶段）、使用当前计算周期时间；状态使用当前周期时间，评估位置使用原快照时间。控制器不订阅评估位置或距离。

只读手动模式验收（不要在此抓流期间切模式）：
`python3 bearing_only_guidance_sim/test/manual_velocity_guidance.py --duration 20 --output /tmp/guidance.json`。
真实拨杆接管、飞行响应、距离变化与切回，以及 PJ 桌面视觉检查需另行人工验收。

本次构建、数学/控制测试与真实抓流结果见 [2026-10-19 验证记录](../docs/verification/2026-10-19-velocity-guidance.md)。Foxglove 可用 `probe_plotting_streams.py --expect-guidance` 同时检查新增监视流。

手动阶段 `/sim/guidance/velocity_setpoint` 也发布计算出的期望速度，便于 PJ 预先加载曲线。`status.setpoint_published` 仍只表示实际向 PX4 发送了轨迹指令；输入失效时预览停发。


### SITL 速度上限（30 m/s）

启动器将 `MPC_XY_VEL_MAX`（水平速度模长）、`MPC_Z_VEL_MAX_UP`（上升）和
`MPC_Z_VEL_MAX_DN`（下降）统一设为 30 m/s，并将 `MPC_XY_VEL_ALL`、
`MPC_Z_VEL_ALL` 设为 -1，防止综合速度参数覆盖上述值。环境覆盖记录在
`launch.resolved.json`。水平上限约束 XY 合速度，不是 X/Y 各自独立 30 m/s。
`guidance_speed` 仍单独决定期望速率，原默认值 1 m/s 不变，可显式使用 10 m/s。
加速度、倾角和推力限制不变，因此上限提高不等于实际速度能瞬时达到指令。
这些是用户指定的 SITL 实验值，超出 PX4 参数元数据的常规范围；可能保存到 SITL 参数文件。
恢复本次调整前上限可在 PX4 控制台执行 `param set MPC_XY_VEL_MAX 12`、
`param set MPC_Z_VEL_MAX_UP 3`、`param set MPC_Z_VEL_MAX_DN 1.5`；
本启动器下次运行仍会覆盖为 30 m/s。


### 公共插件与删除目标

公共时钟/真值/目标运动系统由启动器通过 Gazebo 的 world system 服务加载到 **world**，
不挂载在 target_drone、target_point、X500 或任何未来目标模型上。目标生成脚本只生成模型。
删除未跟踪的 target_drone 不影响红球测角、制导就绪或 `/clock`；删除当前跟踪目标则
观测无效、心跳和轨迹停发，Gazebo 继续运行，PX4 保留原有 Offboard 丢失处置。
快照增加三个实体的 `_valid` 标志；缺失实体数据填 NaN，对应单体监视流停发。
公共时钟/快照继续工作；会话监视器仍将 X500 真值或公共系统失效视为关键故障。
接口变更后需重建并重新 source 工作区，再重启整组仿真及重连 PJ，避免旧消息定义混用。

world 插件加载等待 Gazebo 原生 stats 中 iterations>0，再提交 system/add 请求；服务已公布不代表 world 实体已构造。错误挂载只输出诊断并停用该插件，不再抛出异常终止 Gazebo。
