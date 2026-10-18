> 历史记录：以下为同步采样改造前的本机操作与数据流记录，不作为当前接口或本次验收依据。当前文档见[接口约定](../design/simulation_interfaces.md)。

# Lyrical 实时绘图与 PX4 仿真数据流

本文记录本仓库在 Lyrical ROS 2、PX4 SITL、Gazebo 和 PlotJuggler 4 环境中的接口现状与绘图操作。**当前已实现**仅指仓库和本机配置已经存在的部分；导引头、纯方位跟踪、制导和 Offboard 控制节点都属于**后续设计**。

## 1. 当前验证状态

| 项目 | 状态 | 证据/说明 |
|---|---|---|
| 本机 ROS 2 发行版 | 已确认 | `/opt/ros/lyrical`，`ros2` 可运行 |
| PX4 DDS topic 配置 | 已检查 | `/home/lazzzy/Projects/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml` |
| PlotJuggler 4 与 Foxglove 数据源、ROS CDR Parser | 已安装 | 插件位于 `/opt/plotjuggler4/lib/plotjuggler/plugins/` |
| 原 PlotJuggler ROS 2 数据源 | 当前不兼容 | 启动日志明确显示 Lyrical 没有对应 `.pjros2` 二进制（内置项支持 Humble、Iron、Jazzy、Rolling） |
| 测试话题 | 已发布 | `/plotjuggler_test`，`std_msgs/msg/Float64`，约 20 Hz 正弦值；`ros2 topic hz` 实测约 20 Hz |
| Foxglove Bridge | 项目内已配置 | 官方 Lyrical deb 解压到 `bearing_only_guidance_sim/third_party/foxglove_bridge_lyrical/`；一键启动器管理 Bridge 进程，监听 `8765` |
| PlotJuggler 实际连接并绘出测试曲线 | 已通过 | 用户确认 `/plotjuggler_test.data` 曲线持续变化 |
| PX4 IMU 曲线 | 已通过 | Agent 已收到 PX4 Client；`/fmu/out/sensor_combined` 实测约 250 Hz，gyro 与 accelerometer 消息有效；PlotJuggler 已绘出字段，用户确认曲线看起来正常 |
| 一键启动与退出 | 已验证 | 项目内 Bridge、Agent、PX4–Gazebo、QGC 由同一 `ros2 launch` 管理；PlotJuggler 按需手动运行，关闭窗口不影响仿真 |

## 2. 实时绘图链路

优先用 PlotJuggler 自带的 Foxglove Bridge 数据源连接 Foxglove Bridge。这样绕过本机 ROS 2 插件因缺少 Lyrical 构建而加载失败的问题。Foxglove Bridge 在此处承担 ROS 2 到 Foxglove WebSocket 的数据桥接；PlotJuggler 的 Foxglove Bridge 数据源接收消息，ROS CDR Parser 根据 ROS 消息定义解析字段。

```mermaid
flowchart LR
  R[ROS 2 节点 / PX4 DDS topics] -->|ROS 2 DDS| B[foxglove_bridge]
  B -->|Foxglove WebSocket\nws://localhost:8765| P[PlotJuggler 4\nFoxglove Bridge 数据源]
  P --> C[ROS CDR Parser]
  C --> V[时间序列曲线]
```

### 2.1 安装与启动

本机已安装 PlotJuggler 4 和所需插件。Foxglove Bridge 的官方 Lyrical 软件包由项目安装脚本下载到 `bearing_only_guidance_sim/third_party/`。新机器首次构建前执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
source /opt/ros/lyrical/setup.bash
./bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh
```

正常使用时，直接运行第 6 节的一键仿真命令，Agent 和 Foxglove Bridge 由启动器管理，PlotJuggler 按需手动打开。仅在单独排障或重做测试话题验证时，可手动运行项目内的 Bridge：

```bash
source /opt/ros/lyrical/setup.bash
bridge_prefix=/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/bearing_only_guidance_sim/third_party/foxglove_bridge_lyrical/opt/ros/lyrical
AMENT_PREFIX_PATH="$bridge_prefix:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$bridge_prefix/lib:$bridge_prefix/lib/x86_64-linux-gnu:$LD_LIBRARY_PATH" "$bridge_prefix/lib/foxglove_bridge/foxglove_bridge" --ros-args -p port:=8765
```

Foxglove Bridge 默认地址为 `ws://localhost:8765`，一键入口可通过 `foxglove_port:=端口` 修改。

### 2.2 先验证独立测试话题

本节记录已通过的独立验证。重做时**先不要启动仿真**。在终端 A 按 2.1 启动 Bridge，在终端 B 执行下面的 20 Hz 正弦测试发布器：

```bash
source /opt/ros/lyrical/setup.bash
python3 -c 'import math,time,rclpy; from std_msgs.msg import Float64; rclpy.init(); n=rclpy.create_node("plotjuggler_test"); p=n.create_publisher(Float64,"/plotjuggler_test",10); t=n.create_timer(.05,lambda:p.publish(Float64(data=math.sin(time.monotonic())))); rclpy.spin(n)'
```

在终端 C 检查 ROS 本地数据速率：

```bash
source /opt/ros/lyrical/setup.bash
ros2 topic hz /plotjuggler_test
```

预期约为 `20 Hz`。这只验证 ROS 话题确有数据，不代表 PlotJuggler 已连接成功。

在 PlotJuggler 4 中：

1. 在左侧 **Sources** 的数据源下拉框选择 **Foxglove Bridge**，点右侧箭头打开连接设置。
2. 地址填写 `ws://localhost:8765` 并连接；在话题列表中选中 `/plotjuggler_test` 后确认。
3. 在数据树中展开 `/plotjuggler_test`，将 `data` 拖到图表区。
4. 确认曲线随时间连续变化，再分别检查 Bridge 的 channel/连接状态与 PlotJuggler 数据树。

只有屏幕上的曲线实际更新，才算通过“Lyrical → Foxglove Bridge → PlotJuggler”验证。原 `ros2-topic-subscriber` 插件加载失败提示是已知兼容性问题；测试链路使用 Foxglove Bridge 数据源时，应分别检查该数据源和 ROS CDR Parser 是否加载。

## 3. 仿真数据流

PX4 SITL 的 `gz_bridge` 在 PX4 侧连接 Gazebo Transport 与 PX4 内部的 uORB。Gazebo 传感器数据进入 PX4；PX4 的执行器输出通过桥接插件送回 Gazebo 模型。MAVLink 则由 PX4 连接 QGroundControl 等地面站。另一路 uXRCE-DDS Client 连接本机 Micro XRCE-DDS Agent，将配置选出的 uORB 话题暴露为 ROS 2 DDS 话题。

```mermaid
flowchart LR
  subgraph G[Gazebo 仿真]
    S[IMU / 其他传感器]
    M[机体动力学与执行器]
    S -->|Gazebo Transport| GB
    GB[gz_bridge]
    GB -->|电机/执行器命令| M
    M -->|传感器测量| GB
  end
  GB -->|uORB 消息| U[PX4 uORB]
  U -->|uORB 执行器输出| GB
  U <-->|uORB 订阅/发布| X[uXRCE-DDS Client]
  X <-->|UDP 8888，XRCE-DDS| A[本机 MicroXRCEAgent]
  A <-->|DDS topics| R[ROS 2 节点]
  R -->|ROS 2 DDS| F[Foxglove Bridge]
  F -->|WebSocket 8765| P[PlotJuggler]
  U <-->|MAVLink| Q[QGroundControl]
```

图中双向含义：Gazebo/PX4 之间有传感器与控制两条方向相反的数据流；uXRCE-DDS Client/Agent 建立 XRCE 会话，话题可按发布和订阅两种方向映射；ROS 2/PX4 的 `/fmu/out` 是 PX4 向 ROS 发布，`/fmu/in` 是 ROS 向 PX4 发布。Foxglove Bridge 是 ROS 2 到 WebSocket 可视化客户端的转发通道，PlotJuggler 在此工作流里是观察端，不是 PX4 控制器。

### 3.1 各协议承载的内容

| 接口/协议 | 在本项目中的用途 | 方向与边界 |
|---|---|---|
| Gazebo Transport | 仿真插件、Gazebo 传感器和模型间的 Gazebo 消息 | PX4 `gz_bridge` 与 Gazebo 之间有输入和输出 |
| uORB | PX4 内部模块之间的发布/订阅总线 | PX4 内部；经桥接映射到外部接口 |
| MAVLink | PX4 与 QGC 地面站遥测、状态和地面站控制 | 本机启动器中的 QGC 路径；不等于 `/fmu/*` DDS 话题 |
| uXRCE-DDS | 轻量 XRCE Client 与本机 Agent 的会话/传输 | PX4 端 uXRCE-DDS Client ↔ 主机 Agent；不是 ROS 2 节点本身 |
| ROS 2 DDS | ROS 节点间的标准 topic 通信 | PX4 `/fmu/out` 发布、`/fmu/in` 订阅；双向能力由不同话题实现 |
| Foxglove WebSocket | 把 ROS 话题送入 PlotJuggler 的 WebSocket 协议 | 本操作流程为 ROS 2 → Foxglove Bridge → PlotJuggler |

## 4. 本机 PX4 DDS 话题

表格来自本机 PX4 `dds_topics.yaml`、随仓库的 `px4_msgs/msg/*.msg` 和 2026-10-15 SITL 运行时检查。当前配置在 `/fmu/out` 中列出了 `sensor_combined`、`vehicle_attitude`、`vehicle_local_position`、`vehicle_odometry` 等；`vehicle_angular_velocity` 单独话题被注释。`/fmu/in` 配置了 Offboard 模式、位置/姿态/速率 setpoint 和 VehicleCommand 等输入。配置中的话题名可能会因消息版本在运行时增加 `_vN` 后缀，例如 `vehicle_local_position_v1`；以 `ros2 topic list` 实际名称为准。2026-10-15 实测 `/fmu/out/sensor_combined` 无后缀，约 250 Hz。

| ROS 2 topic | 本机消息类型 | 主要字段与单位 | 坐标系/时间戳 | 配置角色 |
|---|---|---|---|---|
| `/fmu/out/sensor_combined` | `px4_msgs/msg/SensorCombined` | `gyro_rad[3]`（rad/s）；`accelerometer_m_s2[3]`（m/s²，IMU 比力）；积分周期和 clipping 位 | IMU FRD 机体系 XYZ；`timestamp` 为 PX4 启动后微秒；加速度采样时间由相对时间字段表达 | PX4 发布；本机配置未设 `rate_limit` |
| `/fmu/out/vehicle_attitude` | `px4_msgs/msg/VehicleAttitude` | `q[4]`、`delta_q_reset[4]`、reset counter | Hamilton 四元数顺序 `(w,x,y,z)`，从 FRD body 到 NED earth；`timestamp` 与 `timestamp_sample` 为启动后微秒 | PX4 发布；配置 rate limit 50 Hz |
| `/fmu/out/vehicle_attitude_groundtruth` | `px4_msgs/msg/VehicleAttitude` | `q[4]` 为 Gazebo 真值姿态；reset 字段未赋值，不用于真值比较 | 与估计值同为 `(w,x,y,z)`、FRD body 到 NED earth；由 PX4 `gz_bridge` 从 Gazebo pose 转换 | 本机新增 DDS 导出；配置 rate limit 50 Hz，重启仿真后可用 |
| `/fmu/out/vehicle_local_position_v1`（运行时名称） | `px4_msgs/msg/VehicleLocalPosition` | `x,y,z` (m)、`vx,vy,vz` (m/s)、`ax,ay,az` (m/s²)、有效性标志及 reset counter | 本地 NED；z 向下（负值常对应高于原点）；启动后微秒 | PX4 发布；配置 rate limit 50 Hz |
| `/fmu/out/vehicle_odometry` | `px4_msgs/msg/VehicleOdometry` | `position[3]` (m)、`q[4]`、`velocity[3]` (m/s)、`angular_velocity[3]` (rad/s)、frame enum 和方差 | `pose_frame` 可为 NED/FRD；`velocity_frame` 单独指定；消息带 `timestamp` 和 `timestamp_sample` | PX4 发布；配置 rate limit 100 Hz |
| `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | position/velocity/acceleration/attitude/body_rate/thrust_and_torque/direct_actuator 布尔选择 | `timestamp` 使用 PX4 启动后微秒；具体控制参考系由选定 setpoint 类型定义 | ROS 发布，PX4 订阅 |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/msg/TrajectorySetpoint` | 位置、速度、加速度、yaw/yawspeed 等 | NED；按消息定义的 `NaN` 表示未控制维度；时间为 PX4 启动后微秒 | ROS 发布，PX4 订阅 |
| `/fmu/in/vehicle_attitude_setpoint_v1`（运行时名称） | `px4_msgs/msg/VehicleAttitudeSetpoint` | `q_d[4]` 期望姿态、`thrust_body[3]` 归一化机体推力、yaw 移动速率 | `q_d` 是期望姿态四元数；`thrust_body` 是 FRD，四旋翼常以负 z 代表向上需求；时间为 PX4 启动后微秒 | ROS 发布，PX4 订阅 |
| `/fmu/in/vehicle_command` | `px4_msgs/msg/VehicleCommand` | command、param1..7、target/source system/component、confirmation、from_external | 命令具体参数由对应 command 定义；`timestamp` 是 PX4 启动后微秒 | ROS 发布，PX4 订阅 |

### 4.1 QoS

在本机 PX4 `uxrce_dds_client/utilities.hpp` 中，PX4 对外 **data writer** 使用 `BEST_EFFORT`、`TRANSIENT_LOCAL`、`KEEP_LAST`（配置 depth 为 0）；PX4 对外 **data reader** 使用 `BEST_EFFORT`、`VOLATILE`、`KEEP_LAST`，深度由队列配置给出。2026-10-15 对 `/fmu/out/sensor_combined` 的 `ros2 topic info --verbose` 实测发布端为 `BEST_EFFORT`、`TRANSIENT_LOCAL`、深度 1；ROS CLI 订阅兼容并收到数据。服务使用单独的可靠 QoS，不应套用到普通话题表。

ROS 订阅者需能与 PX4 的 best-effort 发布者匹配；订阅 QoS 要求 `RELIABLE` 时不能匹配 `BEST_EFFORT` 发布者。诊断时运行：

```bash
ros2 topic info /fmu/out/sensor_combined --verbose
ros2 topic hz /fmu/out/sensor_combined
ros2 topic echo /fmu/out/sensor_combined --once
```

注意，ROS CLI 或 PlotJuggler 观察者自己的 QoS 兼容，不证明数据已经过 uXRCE Agent，也不证明 Foxglove WebSocket 客户端已经订阅成功。

## 5. 后续数据边界（设计，不是现成功能）

| 数据 | 允许进入的模块 | 禁止/隔离边界 |
|---|---|---|
| PX4 自身估计状态、姿态、速度、加速度 | 后续机载纯方位跟踪与控制模块 | 只用自身状态；明确各字段 NED、FRD 或 BODY_FRD 语义及估计有效标志 |
| Gazebo 目标/无人机真值位姿 | 后续模拟导引头、独立真值计算/评估 | 不得输入机载跟踪、导引律或控制链；只供理想观测生成与独立评估 |
| 模拟导引头方位/高低角 `q_beta`,`q_alpha` | 后续机载跟踪模块 | 在机体系 `C` 中表达，不带目标距离或真值角速率 |
| 跟踪输出 `q_lamda`,`q_gama` 与角速率 | 后续制导律 | 固定地面制导系 `F`；由机载估计姿态解耦，不与真值量混用 |
| Offboard setpoint | 后续控制适配器 → PX4 `/fmu/in` | 遵守 Offboard 模式、持续发布、时间戳、FRD/NED 以及有效性约定；增加状态/超时保护 |
| 曲线与日志 | PlotJuggler/记录器 | 只观察/记录数据；不能作为控制或真值回流通道 |

已有坐标系决定和数据隔离约定见[坐标系说明](../design/coordinate_frames.md)及[仿真需求草案](../design/simulation_requirements_draft.md)。本仓库现在没有模拟导引头、纯方位跟踪、比例导引或 Offboard 控制节点，不能用本指南推断这些功能已经实现。

## 6. 仿真运行时检查与 IMU 绘图

当前启动器会依次启动 Agent、Foxglove Bridge、PX4–Gazebo 和 QGC；这些进程由同一个 `ros2 launch` 会话管理。Gazebo 默认为自由视角，需要跟随 X500 时加 `camera_follow:=true`。项目内 Bridge 安装一次后，在工作区运行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

若 package 未变化且已经构建，可跳过 build。启动终端显示 PX4/Gazebo 输出及简短状态；Agent、Bridge、QGC 的详细输出保存在终端提示的本次 `launch.log`。Bridge 端口可连接且真正收到 IMU 消息后才会显示相应就绪提示；PX4 首次编译时可能要等待。另开终端确认 PX4 发布：

```bash
source /opt/ros/lyrical/setup.bash
ros2 topic list | rg '^/fmu/'
ros2 topic hz /fmu/out/sensor_combined
ros2 topic echo /fmu/out/sensor_combined --once
```

需要绘图时，另开终端运行 `plotjuggler4`；Wayland 显示异常时可用 `QT_QPA_PLATFORM=xcb plotjuggler4`。在 **Sources** 中选择 **Foxglove Bridge**，连接 `ws://localhost:8765`，在连接窗口中选中 `/fmu/out/sensor_combined` 后确认，再拖入 IMU 字段。话题选择为空会展示全部已发现话题；本机约 70 个频道的逐批订阅可能让 IMU 数据延迟约 25 秒才出现。已保存的布局可用 `plotjuggler4 --layout /path/to/layout` 加载。关闭 PlotJuggler 窗口后仿真继续运行；在启动终端按 `Ctrl+C` 才结束受管的 PX4、Gazebo、Agent、Bridge 和 QGC。

2026-10-15 实际运行结果：Agent 收到 PX4 Client，`/fmu/out/sensor_combined` 频率约 250 Hz；一次消息显示 gyro、accelerometer 均有有效非零测量；Foxglove Bridge 已发布该 topic 的 channel；用户在 PlotJuggler 确认 IMU 曲线看起来正常。PlotJuggler 的 Foxglove Bridge 数据树字段为：

- `/fmu/out/sensor_combined.gyro_rad[0]`、`[1]`、`[2]`；单位 rad/s，FRD 的 X/Y/Z 轴。
- `/fmu/out/sensor_combined.accelerometer_m_s2[0]`、`[1]`、`[2]`；单位 m/s²，FRD 的 X/Y/Z 轴；这是 IMU 比力，不能直接当作机体前向平动加速度。
- 姿态估计和真值比较：同时订阅 `/fmu/out/vehicle_attitude` 与 `/fmu/out/vehicle_attitude_groundtruth`。将各自的四元数转换成滚转、俯仰、航向后比较；航向跨越 ±180° 时还需角度解缠。直接叠加 `q[0]`～`q[3]` 容易误判：`q` 与 `-q` 代表相同姿态。若必须比较分量，按 `timestamp_sample` 配对、归一化，并在点积 `q_est · q_true < 0` 时把真值四个分量同时取反。姿态误差可用 `2 acos(|q_est · q_true|)` 计算，单位为弧度。
- 可再加 `/fmu/out/vehicle_local_position_v1.x`、`.y`、`.z`；单位 m，NED。该状态估计在未解锁、未完成初始化或估计无效时可能没有可用值，先核对有效标志。

2026-10-16 在 Baylands / Gazebo Sim 10.5 的 X500 静止状态下，按最近 `timestamp_sample` 配对两条姿态消息，用 `2 acos(|q_est · q_true|)` 计算夹角：起初中位数约 22.4°。本机 PX4 的 `gz_bridge/server.config` 已将 Gazebo 磁力计明确设为 ENU/Tesla 模式，`GZBridge.cpp` 将传感器 FLU/Tesla 转为 PX4 机体 FRD/gauss，X500 磁力计 SDF 噪声也改用 Tesla 单位；重新编译并启动后，夹角降至约 9.2°。进一步发现 SITL 保存了旧的 `CAL_MAG0_XOFF=-0.03234`、`YOFF=-0.00313`、`ZOFF=0.08934` gauss；在已解除武装的当前 SITL 中将这三个偏移清零后，5 秒内 247 条估计值对应的夹角中位数约 0.19°，范围约 0.11°～0.49°。本次只验证了静止状态；转动或飞行时仍应按采样时间配对，并检查估计器重置事件。

随后一次掉头后的实时抽样中，两话题各收到 496 条消息；13 个抽样配对的四元数点积约为 `-0.999973`～`-0.999976`，实际姿态夹角约 `0.80°`～`0.84°`，估计与真值航向分别约 `-96.9°` 与 `-97.7°`。这次逐分量曲线反向来自四元数符号表示，不能解释为机头方向相反；`quat_reset_counter` 在该次 10 秒抽样中保持为 1。

数组显示路径在 PlotJuggler 树中可能采用点号加索引或方括号，按插件实际展开结果选择字段。绘出后核对传感器曲线随仿真推进更新，不要只看静止值或一次 `echo`。

### 6.1 前推时 IMU X 为负的实测核对

2026-10-15 根据本机 PX4 ULog `09_48_31.ulg`，将同一时段的 `manual_control_setpoint.pitch`、`sensor_combined.accelerometer_m_s2[0]`、`vehicle_attitude.q` 和 `vehicle_local_position_groundtruth` 按 PX4 时间戳对齐。使用姿态旋转矩阵 `R_NB`，由独立真值的 NED 平动加速度 `a_N` 计算机体前向平动加速度 `a_Bx = (R_NBᵀ a_N)_x`，再计算预期 IMU 比力 `f_Bx = (R_NBᵀ(a_N-g_N))_x`，其中 `g_N=[0,0,+9.80665] m/s²`。下表为逐秒平均，单位 m/s²；数值经过取整。

| PX4 启动后秒数 | 右杆前后指令 `pitch` | 前向平动加速度 `a_Bx` | 重力投影 `(R_NBᵀg_N)_x` | 预测比力 `f_Bx` | 实测 IMU X |
|---:|---:|---:|---:|---:|---:|
| 1722 | +0.77 | +1.50 | +1.76 | −0.26 | −0.25 |
| 1723 | +0.76 | +0.88 | +1.31 | −0.44 | −0.39 |
| 1724 | +0.25 | −1.00 | −0.64 | −0.36 | −0.41 |
| 1725 | −0.04 | −2.09 | −1.90 | −0.19 | −0.17 |
| 1726 | −0.88 | −2.57 | −2.71 | +0.14 | +0.07 |

`1724–1725 s` 已是前向减速，但 IMU X 仍为负；两个量在变姿态时没有相同的过零点。预测与实测的符号和量级一致，也与 PX4 `gz_bridge` 中的 **FLU → FRD** 转换及 X500 IMU 安装方向一致。这段证据不支持“IMU X 轴反向”的判断。这里使用的是仿真真值，仅用于诊断；后续机载算法不可读取该真值。若算法需要导航系平动加速度，可先观察 `/fmu/out/vehicle_local_position_v1.ax/ay/az`（NED、估计量），再依据算法定义决定是否旋转到机体系或制导系；不可把它与 IMU 比力混用。

> **启动器说明：** `sitl.launch.py` 的 PX4 启动命令是 `make px4_sitl gz_x500`。按 `Ctrl+C` 会结束本次启动器管理的进程；手动打开的 PlotJuggler 需自行关闭。不要同时手动启动第二个 PX4 SITL 或占用 8888/8765 端口的 Agent/Bridge 实例。

## 7. 故障定位

| 现象 | 分段检查 | 处理方向 |
|---|---|---|
| `/plotjuggler_test` 无数据 | `ros2 topic info --verbose`、`ros2 topic hz` | 检查是否 source Lyrical、发布器是否仍运行、topic 名与类型是否一致 |
| 测试数据存在，Foxglove Bridge 未启动 | 启动器日志、`ss -ltnp | rg 8765` | 检查项目内 Bridge 是否已安装并重建、端口是否占用、launch 参数是否正确 |
| Bridge 在监听，PlotJuggler 无连接/频道 | 检查 PlotJuggler Foxglove Bridge 数据源连接 URL `ws://localhost:8765`；Bridge 日志是否出现新 client | 不要用 ROS 2 原生 subscriber 插件报错判断 WebSocket；单独确认 Foxglove 数据源插件存在且加载成功 |
| 连接且频道出现，但无数值 | 查看该 topic 的 schema/message encoding 与 ROS CDR Parser 状态 | 确认 Parser 插件被加载、数据树选择字段、测试消息为数值类型 |
| 测试曲线正常，PX4 topic 不存在 | Agent 输出、SITL uXRCE Client、`ros2 topic list` | 先确认 `MicroXRCEAgent udp4 -p 8888`，再确认 PX4 uXRCE client 的 UDP 地址/端口与 agent 对应 |
| PX4 topic 出现但没频率/数据 | `ros2 topic hz`、`echo --once`、PX4 日志 | 检查 SITL 是否仍运行、传感器是否更新、`dds_topics.yaml` 是否映射且发布者实际订阅该 uORB topic |
| ROS 能 `echo`，PlotJuggler 无 PX4 曲线 | `ros2 topic info --verbose` QoS、Bridge 的 channel 列表、Parser 与数组字段 | 排查 best-effort QoS 匹配和数组字段路径；不要把 ROS 可见等同于 PlotJuggler 曲线通过 |
| Agent 已连接但 DDS 话题不匹配 | PX4 与工作区 `px4_msgs` 版本、消息定义和 topic 名 | 对齐 PX4 `dds_topics.yaml` 生成配置与 ROS 消息版本；避免只靠同名 topic 假定序列化兼容 |

## 8. 参考

- [PX4 Simulation](https://docs.px4.io/main/en/simulation/)
- [PX4 Gazebo Simulation](https://docs.px4.io/main/en/sim_gazebo_gz/)
- [PX4 uXRCE-DDS](https://docs.px4.io/main/en/middleware/uxrce_dds)
- [PX4 Real-Time uORB Plotting](https://docs.px4.io/main/en/debug/plotting_realtime_uorb_data)
- [Foxglove ROS 2 Bridge 安装与启动](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2)
- [PlotJuggler 官方插件](https://github.com/PlotJuggler/pj-official-plugins)
