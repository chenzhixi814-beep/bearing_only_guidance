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
| `enable_camera` | `true` | 启用机体正上方 50 Hz RGB 相机、桥接、静态 TF 和图像健康检查 |
| `enable_velocity_guidance` | `false` | 启用人工制导 Offboard，自动启用 seeker，要求 target_point |
| `guidance_method` | `velocity_los` | 启动时选择 `velocity_los` 或 `pn_truth` |
| `guidance_speed` | `1.0` | 仅速度模式：恒定追踪速率，有限正数，m/s |
| `pn_gain` | `3.0` | PN 导航系数，有限正数 |
| `pn_forward_accel` | `2.0` | 沿 LOS 加速度，有限正数，m/s² |
| `pn_accel_max` | `5.0` | 合成加速度模长上限，有限正数，m/s² |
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


## 机体上视 RGB 相机

正常启动默认启用。关闭：`ros2 launch bearing_only_guidance_sim sitl.launch.py enable_camera:=false`。
`enable_gui:=false` 只关闭 Gazebo 窗口，仍由现有 Sensors/ogre2 系统渲染相机；本次已在有显示环境、无 GUI 模式验证，未验证无 DISPLAY 的 EGL 部署。

配置为 `config/camera_up.yaml`：光心位于 FLU base_link 上方 0.15 m，固定随动，640×480 RGB8、50 Hz 仿真采样、90° 水平视场、0.1–1000 m 成像范围。安装角由同一文件的 `tilt_deg: 0.0` 配置，修改后重启仿真；0° 正上视，正角向机头，90° 正前视，负角向机尾，允许超过 90°，拒绝非有限值。配置单位为度，内部为 rad。C 系随安装角旋转，+X_C 对齐光轴；0° 时图像右方对应机体右方，下方对应机体前方；具体轴变换见 `docs/design/coordinate_frames.md`。不增加质量、碰撞体或关节。Gazebo `x500_0` 和原 PX4 入口保持不变，测角与制导共享该安装角，关闭图像相机时仍生效；理想测角保持零杆臂、全空间模型，不增加视场裁剪、像素检测或失视处理。

链路为 Gazebo → `ros_gz_bridge` 单向桥接 → ROS → Foxglove。接口：

| 话题 | 类型 | 坐标系 |
| --- | --- | --- |
| `/sim/camera/up/image_raw` | `sensor_msgs/msg/Image` | `camera_up_optical` |
| `/sim/camera/up/camera_info` | `sensor_msgs/msg/CameraInfo` | `camera_up_optical` |

两路保留同一 Gazebo 仿真采样时间戳；无畸变针孔内参 fx=fy=320、cx=320、cy=240（允许浮点误差）。桥接使用 SENSOR_DATA QoS，监视器为 best effort。静态 TF 为 FLU `base_link` → `camera_up_optical`，不把 FRD 数据直接标成 FLU。

每次启动在 ROS 会话日志目录保存 `camera.resolved.json`、`camera.environment.json`、`camera_bridge.yaml` 和 `camera_models/x500_base/model.sdf`。模型读取本机 PX4 的 x500_base，保留原动力学和传感器；原网格/材质通过符号链接复用，PX4 源码不会被修改。覆盖层优先于 PX4 资源目录。关闭相机时不生成覆盖层，也不启动新增进程或检查图像流。

相机开启时，预检要求 `ros_gz_bridge`、`tf2_ros` 和原模型可用。`init_timeout` 内必须收到有效 RGB 图像及同时间戳的有效内参；运行中超过 2 秒墙钟没有递增图像则结束会话。暂停期间豁免，恢复后有 2 秒宽限；桥接或静态 TF 进程退出也结束会话。详细原因在 `launch.log`，退出状态在 `session-status.json`。Ctrl+C 由 launch 统一清理。

### PJ4 同屏监视

保留原 `plotjuggler/IMU_Data.pj4.xml`，新布局为 `plotjuggler/IMU_Data_camera_up.pj4.xml`。按既有手动流程先连接 Foxglove Bridge，再载入新布局；`camera_up` 页上方为原生 2D 图像，下方为滚转/俯仰/航向和 NED 三轴估计速度。原有页面和变换保留。

Foxglove 连接选择图像、内参、`/sim/estimate/x500_0/attitude`、`/sim/estimate/x500_0/velocity` 及原布局所需话题。若使用原有 seeker/制导页面，应按原说明启动对应节点。开启 **Use the timestamp in the message (if present)**；大数组策略选 Skip，阈值 500，避免将像素展开为曲线（原生 Image 对象仍保留完整像素）。启用实时跟随，缓存 5 秒。新布局保存的是绑定，不能从空会话自动启动 Foxglove 数据源。

50 Hz 原始像素约 46.1 MB/s，5 秒约 230 MB，另有消息、显示和曲线开销；显示刷新率不等于采样率。修复前本机源流测得 50 Hz，但 ROS/Foxglove 接收约 25–29 Hz；该问题已通过下述 Fast DDS 共享内存配置修复，修复后 ROS 与 Foxglove 链路均实测 50 Hz。排查时分别比较 Gazebo 源和 ROS 接收，检查渲染负载、DDS 大消息传输和订阅端负载。没有收到图像时，先查看会话日志、`gz topic -l` 和 `ros2 topic info /sim/camera/up/image_raw --verbose`，再检查 `camera_bridge.yaml` 和覆盖模型。

从本仓库根目录、已 source ROS 与 workspace 后运行：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_camera.py --seconds 60 --gazebo --output /tmp/camera-probe.json
```

探针校验格式、内参、坐标帧、匹配时间戳和单调性，报告仿真/墙钟接收率、间隔分布和缺失的 20 ms 槽位；输出的成功退出表示消息结构通过，不代表达到 50 Hz 接收率。验证范围与未完成桌面验收见 `docs/validation/camera_up_2026-10-22.md`。


### 相机大消息的 Fast DDS 共享内存

相机开启时，启动文件为相机 ROS 桥接、Foxglove Bridge 和 session_monitor 设置
`FASTDDS_DEFAULT_PROFILES_FILE`，使用 `config/camera_fastdds.xml`：每个参与者的共享内存段为
64 MiB，同时保留 UDPv4 发现和通信。单帧 RGB 图像约 0.92 MB，默认约 0.5 MiB 的段可能产生严重丢帧。
该设置按进程生效，不修改系统共享内存大小；关闭相机时不注入。会话目录保存所用 XML 和环境配置。

修改后需要重新构建，并停止后重新启动 launch；已经运行的进程不会自动采用新环境。
PJ 无需此 DDS 配置，它通过 Foxglove WebSocket 接收。外部 `ros2 topic hz` 或图像探针若也使用
Fast DDS，建议在其终端设置同一个 profile，再运行工具：

```bash
export FASTDDS_DEFAULT_PROFILES_FILE=/home/lazzzy/Projects/ros2_ws/install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/config/camera_fastdds.xml
```

此前约 25–29 Hz 的性能记录来自默认 DDS 配置；不能作为启用此修复后的性能结论。


检查全部已发布的项目话题、PX4 输入/输出及 `/clock`（原始 CDR 订阅，避免逐像素转换）：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_topic_rates.py --seconds 30 --output /tmp/topic-rates.json
```

该工具报告墙钟频率、带时间戳数据的仿真频率与时间戳间隔分布；不自动把零消息或低频判为故障。
PX4 `dds_topics.yaml` 的 `rate_limit` 是发布上限，事件话题、未启用的传感器和受接管条件限制的指令可以没有消息。

## 真值比例导引（PN）

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_velocity_guidance:=true guidance_method:=pn_truth pn_gain:=3.0 pn_forward_accel:=2.0 pn_accel_max:=5.0
```

默认 `velocity_los` 保留 C 系测角 → 同采样时刻估计姿态 → 恒速 LOS 链路。PN 只支持静止 `target_point`，直接使用 `/sim/truth/snapshot` 同一采样时刻的位置和速度。模式在启动时固定；`guidance_speed` 不参与 PN。

令 `r=p_target−p_uav`、`v=v_target−v_uav`、`R=|r|`、`u=r/R`、`Vc=−u·v`、`u_dot=(v−u(u·v))/R`。命令为 `pn_gain*max(Vc,0)*u_dot + pn_forward_accel*u`，按向量模长限制到 `pn_accel_max`。`Vc≤0` 时只有沿 LOS 加速；静止起步、穿越目标后继续制导，不设置到达停止、碰撞或视场逻辑。此模式持续请求加速度，不保证恒速或速度始终沿 LOS；实际响应受 PX4 推力、倾角及动力学限制。不叠加重力，不修改 PX4 参数。

仍需操作者解锁、起飞并切入 Offboard；连续有效心跳超过 1 秒后 ready。PN 心跳仅 `acceleration=true`，轨迹位置、速度和 jerk 均为 NaN。有效样本不能晚于当前仿真时间且年龄不超过 0.5 秒；`R≤10⁻⁶ m` 时沿用仍新鲜的最近有效几何。输入失效、时钟回退、会话变化会清除准备状态，接管中故障后必须人工切出 Offboard 才允许重入；节点不自动切换模式。航向朝目标水平投影，近竖直时保持上一航向。

两种模式均发布 `/sim/guidance/los_rate_ned` 真值参考，带真值采样时间，frame 为 `gazebo_world_ned`，字段为 `azimuth`、`elevation`（rad）、`azimuth_rate`、`elevation_rate`（rad/s）和 `angle_rates_valid`。水平距离/R≤10⁻⁶ 时角速率为 NaN、valid=false，向量 PN 仍正常计算。诊断不改变速度模式的控制输入。

PN 的 `/sim/guidance/los_ned` 为真值单位 LOS；`/sim/guidance/acceleration_setpoint` 为限幅后的 NED 加速度预览（计算周期时间，m/s²），手动阶段也可观察。PN 不发布 `velocity_setpoint`。先连接 Foxglove 数据源，再加载 `plotjuggler/IMU_Data_camera_up.pj4.xml`：新增 `guidance_pn` 页面包含两个角速率、LOS、加速度及角速率有效标志，制导状态沿用 `guidance_status` 页面；保留原有页面和用户曲线绑定。

## 电机输出监视与推力参数

`motor_monitor.py` 随 SITL 启动，将 Gazebo `/x500_0/command/motor_speed` 转发为 `/sim/motors/speed_command`（`sensor_msgs/msg/JointState`）。`name` 为 motor_0～motor_3，`velocity[0]`～`velocity[3]` 单位 rad/s，表示发给电机模型的转速指令，不是实测转速、电功率或推力。原指令没有采样时间戳，因此 Header 明确采用收到指令时的 ROS 仿真时间；以最高 50 Hz 仿真频率发布最新新样本，输入停止时不重复刷新旧值。

在 Foxglove 数据源中选中该话题，重新加载 `plotjuggler/IMU_Data_camera_up.pj4.xml`，打开 `motor_speed` 页面查看四个电机。当前原版 X500 上限是 1000 rad/s，持续接近该值表示输出余量不足；修改模型或 PX4 上限后也要同步更新绘图标题/量程。该监视不依赖相机是否启用。

X500 动力学在外部 PX4 的 `Tools/simulation/gz/models/x500/model.sdf` 中。四个电机的 `motorConstant=8.54858e-06`，正常旋转时单电机推力大小约为 `F=motorConstant*omega²`，在 1000 rad/s 时约 8.55 N，四电机理想静态合计约 34.19 N。此值不是任意飞行姿态下的可用净加速度，倾斜、重力、气动与姿态控制余量都会影响响应。

想在相同转速下增大模拟推力，可以给四个电机的 `motorConstant` 同乘一个系数，例如 1.2；这表示换成更强的动力系统，不是单纯放宽制导限幅。`momentConstant` 关联的反扭矩也随推力变化，悬停所需输出和控制响应会改变，需复核悬停推力估计/`MPC_THR_HOVER` 与姿态控制表现。

若改最高转速，必须同时考虑四个 `maxRotVelocity` 和 PX4 空机配置中的 `SIM_GZ_EC_MAX1`～`SIM_GZ_EC_MAX4`（当前均 1000）；只提高一侧不能保证实际指令和模型上限同时提高。转速提高 10%，理想最大推力约提高 21%。`rotorVelocitySlowdownSim` 是仿真关节减速因子，不应用来增大推力。推力/模型更改需要重新启动仿真；当前任务只增加监视，没有修改这些动力学参数。
