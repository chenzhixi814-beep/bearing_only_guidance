> 历史文档：用于追溯旧实现，当前运行与配置请从[总入口](../README.md)查阅。

# SITL 运行细节与诊断

> 2026-10-31 注：本文“速度追踪”、30 m/s 速度上限、640×480/45° 相机等章节描述旧实现；当前默认以[仿真包 README](../../bearing_only_guidance_sim/README.md)、`config/guidance.yaml`、`config/camera_up.yaml` 为准。

日常启动命令、完整参数表和制导接管步骤见[仿真包 README](../../bearing_only_guidance_sim/README.md)。本页保留采样时间、相机传输、控制计算和模型参数细节。

本页 `plotjuggler/...`、`config/...` 路径均相对于仓库根目录；探针命令也从仓库根目录运行，并先 source ROS 与工作空间。

## PlotJuggler 采样时间轴（本地 SITL）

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

## 制导计算与数据时效

### 速度追踪

使用 `guidance_method:=pursuit`。`methods.pursuit.truth=true` 使用同步真值 LOS 与自身真值速度；false 使用滤波 LOS 与当前 PX4 估计速度。两者共用 speed=20 m/s、velocity_gain=3/s，以 `a=velocity_gain*(speed*u-v_own)` 计算加速度，再进入公共限幅、FOV、PI 与航向执行链路。LOS 输入不要求变化率或观测时刻速度有效，保留发布、观测及当前自身速度新鲜度检查；失视保持及恢复沿用公共链路。历史 LOS 默认 1 m/s、1/s 已改变，不能沿用旧飞行效果结论。详细配置与启动方法见[包 README](../../bearing_only_guidance_sim/README.md#统一速度追踪-pursuit)。

### 真值比例导航 PN

令 `r=p_target−p_uav`、`v=v_target−v_uav`、`R=|r|`、`u=r/R`、`Vc=−u·v`、`u_dot=(v−u(u·v))/R`。侧向需求为 N*max(Vc,0)*u_dot，前向由接近速度正误差产生，按[侧向优先分配](../design/pn_allocation.md)使用 YAML 共用 accel_max。`Vc≤0` 时只有沿 LOS 加速；名义公式在真值有效时持续计算，不设置到达停止或碰撞处理；开启视场筛选且实际失视时在 Offboard 内改为固定 PX4 局部位置保持，可见且指令可用时直接恢复。跟踪期间请求加速度，不保证恒速或速度始终沿 LOS；实际响应受 PX4 推力、倾角及动力学限制。不叠加重力；加速度实验按 guidance.yaml 固定映射参数并停止 HTE，启动后只读保存参数实值与 HTE 状态。

仍需操作者解锁、起飞并切入 Offboard；连续有效心跳超过 1 秒后 ready。PN 跟踪心跳为 `acceleration=true`，轨迹位置、速度和 jerk 均为 NaN；失视/筛选失败时改为 position 心跳和固定局部位置保持，速度、加速度、jerk 均为 NaN。有效加速度真值样本不能晚于当前仿真时间且年龄不超过 100 ms；`R≤10⁻⁶ m` 时沿用仍新鲜的最近有效几何。输入失效、时钟回退、会话变化会清除准备状态，接管中故障后必须人工切出 Offboard 才允许重入；节点不自动切换模式。航向朝目标水平投影，近竖直时保持上一航向。

两种模式均发布 `/sim/guidance/los_rate_ned` 真值参考，带真值采样时间，frame 为 `gazebo_world_ned`，字段为 `azimuth`、`elevation`（rad）、`azimuth_rate`、`elevation_rate`（rad/s）和 `angle_rates_valid`。水平距离/R≤10⁻⁶ 时角速率为 NaN、valid=false，向量 PN 仍正常计算。诊断不改变速度模式的控制输入。

PN 的 `/sim/guidance/los_ned` 为真值单位 LOS；`/sim/guidance/acceleration_setpoint` 为限幅后的 NED 加速度预览（计算周期时间，m/s²），手动阶段也可观察。PN 不发布 `velocity_setpoint`。先连接 Foxglove 数据源，再加载 `plotjuggler/IMU_Data_camera_up.pj4.xml`：新增 `guidance_pn` 页面包含两个角速率、LOS、加速度及角速率有效标志，制导状态沿用 `guidance_status` 页面；保留原有页面和用户曲线绑定。

## SITL 速度上限（30 m/s）

启动器将 `MPC_XY_VEL_MAX`（水平速度模长）、`MPC_Z_VEL_MAX_UP`（上升）和
`MPC_Z_VEL_MAX_DN`（下降）统一设为 30 m/s，并将 `MPC_XY_VEL_ALL`、
`MPC_Z_VEL_ALL` 设为 -1，防止综合速度参数覆盖上述值。环境覆盖记录在
`launch.resolved.json`。水平上限约束 XY 合速度，不是 X/Y 各自独立 30 m/s。
期望速率由 YAML 中 `methods.pursuit.speed`（20 m/s）或 `methods.parallel_truth.closing_speed` 分别决定；pursuit 的 truth 布尔值独立选择输入源。旧数值 launch 参数一律报错，使用 `guidance_config` 选择配置文件。
加速度、倾角和推力限制不变，因此上限提高不等于实际速度能瞬时达到指令。
这些是用户指定的 SITL 实验值，超出 PX4 参数元数据的常规范围；可能保存到 SITL 参数文件。
恢复本次调整前上限可在 PX4 控制台执行 `param set MPC_XY_VEL_MAX 12`、
`param set MPC_Z_VEL_MAX_UP 3`、`param set MPC_Z_VEL_MAX_DN 1.5`；
本启动器下次运行仍会覆盖为 30 m/s。

## 世界系统与目标删除

公共时钟、真值和目标运动由同一个 C++ 世界系统提供，挂载在 world。生成脚本只负责生成模型。系统加载先等待 Gazebo 原生 stats 的 iterations>0，再提交单次 30 秒 system/add 请求；超时后不自动重试，以免重复挂载。

当前每次只生成选中的目标。删除选中目标后，相应有效标志变为 false，数据填 NaN，测角失效、制导停发；世界系统本身仍可发布 clock 和其他实体真值。会话监视器检测到选中目标失效后会报告故障并关闭整组会话。X500 或公共系统失效同样属于关键故障。

接口定义更改后需重建并重新 source，再重启仿真及重连 PlotJuggler，避免混用旧消息定义。

## 机体上视 RGB 相机

正常启动默认启用。关闭：`ros2 launch bearing_only_guidance_sim sitl.launch.py enable_camera:=false`。
`enable_gui:=false` 只关闭 Gazebo 窗口，仍由现有 Sensors/ogre2 系统渲染相机；本次已在有显示环境、无 GUI 模式验证，未验证无 DISPLAY 的 EGL 部署。

配置为 `config/camera_up.yaml`：光心位于 FLU base_link 原点，固定随动；默认 640×480 RGB8、50 Hz 仿真采样、90° 水平视场、0.1–1000 m 成像范围，分辨率与视场从配置读取。安装角由同一文件的 `tilt_deg: 45.0` 配置，修改源码配置后需重新构建并重启仿真；0° 正上视，正角向机头，90° 正前视，负角向机尾，允许超过 90°，拒绝非有限值。配置单位为度，内部为 rad。C 系随安装角旋转，+X_C 对齐光轴；0° 时图像右方对应机体右方，下方对应机体前方；具体轴变换见[坐标约定](../design/coordinate_frames.md)。不增加质量、碰撞体或关节。Gazebo `x500_0` 保持不变；加速度实验直接运行已经构建的 PX4 二进制，并通过会话脚本固定悬停推力映射，显式空性能配置且关闭制导时保留原入口与 HTE；默认自定义机体即使人工飞行也使用会话标定入口，测角与制导共享该安装角，关闭图像相机时仍生效；测角采用同一零杆臂有限视场，后方/画面外无效，边缘裕量违约可诊断；不包含像素检测。

链路为 Gazebo → `ros_gz_bridge` 单向桥接 → ROS → Foxglove。接口：

| 话题 | 类型 | 坐标系 |
| --- | --- | --- |
| `/sim/camera/up/image_fov` | `sensor_msgs/msg/Image` | `camera_up_optical` |
| `/sim/camera/up/camera_info` | `sensor_msgs/msg/CameraInfo` | `camera_up_optical` |

两路保留同一 Gazebo 仿真采样时间戳；无畸变正方形像素针孔内参随配置计算：fx=fy=width/(2tan(horizontal_fov/2))，cx=width/2，cy=height/2；默认值为 320、320、240（允许浮点误差）。桥接使用 SENSOR_DATA QoS，监视器为 best effort。静态 TF 为 FLU `base_link` → `camera_up_optical`，不把 FRD 数据直接标成 FLU。

每次启动在 ROS 会话日志目录保存 `camera.resolved.json`、`camera.environment.json`、`camera_bridge.yaml` 和 `camera_models/x500_base/model.sdf`。模型读取本机 PX4 的 x500_base，保留原动力学和传感器；原网格/材质通过符号链接复用，PX4 源码不会被修改。覆盖层优先于 PX4 资源目录。关闭相机时不生成覆盖层，也不启动新增进程或检查图像流。

相机开启时，预检要求 `ros_gz_bridge`、`tf2_ros` 和原模型可用。`init_timeout` 内必须收到有效 RGB 图像及同时间戳的有效内参；运行中超过 2 秒墙钟没有递增图像则结束会话。暂停期间豁免，恢复后有 2 秒宽限；桥接或静态 TF 进程退出也结束会话。详细原因在 `launch.log`，退出状态在 `session-status.json`。Ctrl+C 由 launch 统一清理。

### PJ4 同屏监视

保留原 `plotjuggler/IMU_Data.pj4.xml`，新布局为 `plotjuggler/IMU_Data_camera_up.pj4.xml`。按既有手动流程先连接 Foxglove Bridge，再载入新布局；`camera_up` 页上方为原生 2D 图像，下方为滚转/俯仰/航向和 NED 三轴估计速度。原有页面和变换保留。

Foxglove 连接选择图像、内参、`/sim/estimate/x500_0/attitude`、`/sim/estimate/x500_0/velocity` 及原布局所需话题。若使用原有 seeker/制导页面，应按原说明启动对应节点。开启 **Use the timestamp in the message (if present)**；大数组策略选 Skip，阈值 500，避免将像素展开为曲线（原生 Image 对象仍保留完整像素）。启用实时跟随，缓存 5 秒。新布局保存的是绑定，不能从空会话自动启动 Foxglove 数据源。

50 Hz 原始像素约 46.1 MB/s，5 秒约 230 MB，另有消息、显示和曲线开销；显示刷新率不等于采样率。修复前本机源流测得 50 Hz，但 ROS/Foxglove 接收约 25–29 Hz；该问题已通过下述 Fast DDS 共享内存配置修复，修复后 ROS 与 Foxglove 链路均实测 50 Hz。排查时分别比较 Gazebo 源和 ROS 接收，检查渲染负载、DDS 大消息传输和订阅端负载。没有收到图像时，先查看会话日志、`gz topic -l` 和 `ros2 topic info /sim/camera/up/image_fov --verbose`，再检查 `camera_bridge.yaml` 和覆盖模型。

从本仓库根目录、已 source ROS 与 workspace 后运行：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_camera.py --seconds 60 --gazebo --output /tmp/camera-probe.json
```

探针校验格式、内参、坐标帧、匹配时间戳和单调性，报告仿真/墙钟接收率、间隔分布和缺失的 20 ms 槽位；输出的成功退出表示消息结构通过，不代表达到 50 Hz 接收率。验证范围与未完成桌面验收见[相机验证记录](../verification/camera-fov/2026-10-22-camera-up.md)。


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

## 电机输出监视与推力参数

`motor_monitor.py` 随 SITL 启动，将 Gazebo `/x500_0/command/motor_speed` 转发为 `/sim/motors/speed_command`（`sensor_msgs/msg/JointState`）。`name` 为 motor_0～motor_3，`velocity[0]`～`velocity[3]` 单位 rad/s，表示发给电机模型的转速指令，不是实测转速、电功率或推力。原指令没有采样时间戳，因此 Header 明确采用收到指令时的 ROS 仿真时间；以最高 50 Hz 仿真频率发布最新新样本，输入停止时不重复刷新旧值。

在 Foxglove 数据源中选中该话题，重新加载 `plotjuggler/IMU_Data_camera_up.pj4.xml`，打开 `motor_speed` 页面查看四个电机。当前原版 X500 上限是 1000 rad/s，持续接近该值表示输出余量不足；修改模型或 PX4 上限后也要同步更新绘图标题/量程。该监视不依赖相机是否启用。

X500 动力学在外部 PX4 的 `Tools/simulation/gz/models/x500/model.sdf` 中。四个电机的 `motorConstant=8.54858e-06`，正常旋转时单电机推力大小约为 `F=motorConstant*omega²`，在 1000 rad/s 时约 8.55 N，四电机理想静态合计约 34.19 N。此值不是任意飞行姿态下的可用净加速度，倾斜、重力、气动与姿态控制余量都会影响响应。

想在相同转速下增大模拟推力，可以给四个电机的 `motorConstant` 同乘一个系数，例如 1.2；这表示换成更强的动力系统，不是单纯放宽制导限幅。`momentConstant` 关联的反扭矩也随推力变化，悬停所需输出和控制响应会改变，需复核悬停推力估计/`MPC_THR_HOVER` 与姿态控制表现。

若改最高转速，必须同时考虑四个 `maxRotVelocity` 和 PX4 空机配置中的 `SIM_GZ_EC_MAX1`～`SIM_GZ_EC_MAX4`（当前均 1000）；只提高一侧不能保证实际指令和模型上限同时提高。转速提高 10%，理想最大推力约提高 21%。`rotorVelocitySlowdownSim` 是仿真关节减速因子，不应用来增大推力。推力/模型更改需要重新启动仿真；当前任务只增加监视，没有修改这些动力学参数。

## 抓流工具

`test/probe_plotting_streams.py` 检查主机真值与公共 `/sim/truth/target/state`，红球和靶机使用同一入口：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_plotting_streams.py --duration 12
# 已启用 seeker 时追加 --expect-seeker；已启用制导时追加 --expect-guidance。
```

探针要求 Foxglove Bridge 开启，支持 `--host localhost --port 8765`。暂停期间没有新样本，应在非暂停状态抓流。返回成功表示数据结构与消息流通过，不等于已人工检查绘图。完整单目标功能验收使用 README 的 opt-in Gazebo/PX4 测试。

LOS 记录使用现有记录器：

```bash
/usr/bin/python3 bearing_only_guidance_sim/scripts/record_guidance_comparison.py --session-dir /absolute/session/log/directory --output /tmp/guidance.jsonl
```

额外 `.los.jsonl` 保存估计器字段和有效标志；无效浮点数为 null。旧 manual_guidance_node.py 随 velocity_los 删除。历史实验仍见[速度制导验收](2026-10-19-velocity-guidance.md)。显式闭环冒烟工具为 `test/manual_los_flight.py METHOD OUTPUT [--loss-recovery]`；该工具会解锁、起飞及切入 Offboard，只用于独占的 SITL 会话。

加速度实验现在要求 X500 SDF 标定与推力线性化成组启用；模型标定约 0.296013 的悬停值替代旧 0.6。设置 THR_MDL_FAC=1、四路 SIM_GZ_EC_MIN=0，再停止 HTE。配置、实际读回和待做的空中接口测试见 [执行链路验证](../verification/vehicle-control/2026-10-25-execution-chain.md)。
