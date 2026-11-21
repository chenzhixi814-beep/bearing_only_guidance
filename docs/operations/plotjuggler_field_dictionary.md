# PJ 数据变量词典

本文按数据类别列出变量的意义、源头和流向。表中路径为 ROS 消息字段，数组从 0 开始。NED 的 x/y/z 为北/东/下；FRD 为前/右/下。所有加速度单位为 m/s²。当前飞机参考点为 `base_link` 惯性质心。

## 加速度

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/guidance/acceleration_setpoint` → `vector/x,y,z` | NED PN 参考加速度，m/s²，不是融合后实际加速度 | PN 侧向优先预算分配 | guidance_node → Foxglove Bridge → PJ |
| `/sim/guidance/acceleration_setpoint_frd` → `vector/x,y,z` | 上一向量在当前机体 FRD 的分量 | 上一向量与当前姿态，按 `Rᵀa` 旋转 | guidance_node → Bridge → PJ |
| `/sim/truth/custom_drone_0/acceleration_ned` → `vector/x,y,z` | 飞机实际运动加速度，世界 NED | Gazebo 物理步 link 加速度，补偿到惯性质心 | truth_system → TruthSnapshot.custom_drone.acceleration.linear → sim_truth → Bridge → PJ |
| `/sim/truth/custom_drone_0/acceleration_frd` → `vector/x,y,z` | 同一实际运动加速度在当前机体 FRD 的分量 | 同一步 NED 实际加速度与真值姿态，按 `Rᵀa` 旋转 | sim_truth → Bridge → PJ |
| `/sim/imu/acceleration` → `vector/x,y,z` | FRD 加速度计比力 | PX4 SensorCombined.accelerometer_m_s2 | plot_samples → Bridge → PJ |


## 主机位置、速度和姿态

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/truth/custom_drone_0/state` → `pose/position/x,y,z` | 主机位置，m；以 EKF 建参考时刻的真值位置为原点 | Gazebo 同步质心位置 → 初始化原点平移 | truth_system → snapshot → sim_truth → Bridge → PJ |
| 同上 → `twist/linear/x,y,z` |主机NED 速度，m/s，原点平移不改变它 | Gazebo 同一步质心速度，含杆臂速度项 | 同上 |
| 同上 → `pose/orientation/x,y,z,w` | FRD 到 NED 的 Hamilton 四元数，无量纲 | Gazebo 姿态由 FLU/ENU 转为 FRD/NED | 同上 |
| 同上 → `acceleration/linear/x,y,z` | 世界 NED 实际运动加速度，与独立 acceleration_ned 话题同源 | Gazebo 同一步物理加速度 | 同上 |
| 同上 → `twist/angular/x,y,z` | 世界 NED 角速度，rad/s；不是机体 p/q/r | Gazebo 同一步 WorldAngularVelocity，ENU→NED | 同上 |
| 同上 → `acceleration/angular/x,y,z` | 未提供的角加速度，NaN | 当前接口留空 | 同上；不作为有效曲线 |
| `/sim/estimate/custom_drone_0/position` → `point/x,y,z` | PX4 估计局部 NED 位置，m | VehicleLocalPosition.x/y/z；位置有效才转发 | PX4 → DDS → plot_samples → Bridge → PJ |
| `/sim/estimate/custom_drone_0/velocity` → `vector/x,y,z` | PX4 估计 NED 速度，m/s | VehicleLocalPosition.vx/vy/vz；速度有效才转发 | 同上 |
| `/sim/estimate/custom_drone_0/attitude` → `quaternion/x,y,z,w` | PX4 估计 FRD 到 NED 姿态 | VehicleAttitude.q（原始 wxyz → ROS xyzw） | 同上 |
| `/sim/imu/gyro` → `vector/x,y,z` | FRD 陀螺角速度，rad/s | SensorCombined.gyro_rad | PX4 → DDS → plot_samples → Bridge → PJ |
| PJ `attitude/{truth,estimate}/{roll_deg,pitch_deg,yaw_deg}` | 滚转、俯仰、偏航，deg | 对应真值/估计四元数转欧拉角 | PJ 布局处理器 → 姿态图，无对应 ROS 话题 |

## 目标和同步快照

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/truth/target/state` → `pose/position/x,y,z` | 唯一选中目标的世界 NED 位置，m | Gazebo 实际应用的目标位姿 | truth_system → snapshot → sim_truth → Bridge → PJ |
| 同上 → `twist/linear/x,y,z` | 目标 NED 速度，m/s | 运动目标同一步解析轨迹导数；固定目标为零 | 同上 |
| 同上 → `pose/orientation/x,y,z,w` | 目标 FRD 到世界 NED 姿态 | 同一步目标位姿 | 同上 |
| 同上 → `twist/angular/*`, `acceleration/*` | 未提供，NaN；主机新增加速度不改变目标数据 | 当前接口留空 | 同上 |
| `/sim/evaluation/target/relative_position` → `vector/x,y,z` | 目标减主机的世界 NED 相对位置，m | 同一步快照的两者位置相减，任一无效停发 | sim_truth → Bridge → PJ |
| PJ `target_distance` | 目标距离，m | 上述相对位置的三维模长 | PJ 布局处理器 → 距离图 |
| `/sim/truth/snapshot` → `custom_drone,target_point,target_drone` | 各实体的 EntityState，字段同上述 state；世界原点，无主机初始化平移 | Gazebo 同一步 PostUpdate | truth_system → sim_truth、sim_seeker、真值跟踪控制、Bridge |
| 同上 → `custom_drone_valid,target_point_valid,target_drone_valid` | 实体是否有效，未选目标 false | 实体存在性及状态有效性检查 | 上述消费者；先查标志再读数值 |
| 同上 → `run_id,epoch` | 插件生命周期、世界重置段标识 | truth_system | 测角、LOS、跟踪控制继承；禁止跨段配对 |

## 测角设备和 LOS

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/seeker/observation` → `q_beta,q_alpha` | C 系两角，rad；C 轴为光轴深度/图像向上/图像向右 | 真值相对位置 → 光心杆臂补偿 → 当前姿态及相机安装变换 → 测角 | sim_seeker → los_estimator、Bridge → PJ |
| 同上 → `valid,status,reason` | 测角有效性、状态码与原因 | 目标/主机有效性、正深度和测角设备视场检查 | 同上 |
| 同上 → `run_id,epoch` | 观测所属时间段 | 输入 snapshot | 同上 |
| `/sim/guidance/los_estimate` → `los_ned[0..2]` | 滤波 NED 单位视线，无量纲 | 两角 + 采样时刻 PX4 姿态 → 解耦 → α–β 角滤波 | los_estimator → LOS 跟踪控制、Bridge → PJ |
| 同上 → `los_rate_ned[0..2]` | 单位视线的 NED 时间导数，1/s | 滤波角度与角速率链式计算 | 同上 |
| 同上 → `azimuth,elevation` | NED 方位角、高低角，rad | 滤波视线；北向零，向东/向上为正 | 同上 |
| 同上 → `azimuth_rate,elevation_rate` | 上述角的速率，rad/s | α–β 滤波状态 | 同上 |
| 同上 → `velocity_at_observation[0..2],velocity_stamp` | 观测前最近 NED 本机速度 m/s，及速度采样时间 | PX4 VehicleLocalPosition 历史 | 同上 |
| 同上 → `los_valid,rate_valid,velocity_valid` | 视线、速率、匹配速度各自是否可用 | 估计器独立检查 | 同上；三个标志分别使用 |
| 同上 → `status,reason,run_id,epoch,publish_stamp` | 状态、原因、时间段和处理发布时间 | 估计器状态机、输入观测、仿真时钟 | 同上 |
| `/sim/guidance/los_ned` → `vector/x,y,z` | 本周期用于导引的单位视线 | 真值几何或 LOS 估计输入 | guidance_node → Bridge → PJ |
| `/sim/guidance/los_rate_ned` → `azimuth,elevation,azimuth_rate,elevation_rate,angle_rates_valid` | 两角 rad、两速率 rad/s 及速率有效性 | 真值方法取同步几何参考；LOS 方法取估计值 | guidance_node → Bridge → PJ |

C 系 beta=atan2(-z,x)，alpha=atan2(y,hypot(x,z))。NED 方位=atan2(u_E,u_N)，高低=atan2(-u_D,hypot(u_N,u_E))。近竖直时角速率可能无效。

## 跟踪控制状态和诊断

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/guidance/status` → `ready` | 是否准备好接管 | 输入和准备条件检查 | guidance_node → Bridge → PJ |
| 同上 → `offboard_active` | 当前 Offboard 接管状态 | 控制模式与跟踪控制状态机 | 同上 |
| 同上 → `heartbeat_published,setpoint_published` | 心跳/轨迹是否成功发布；不证明飞机已经跟随 | ROS 发布确认 | 同上 |
| 同上 → `observation_age` | 当前控制时间减输入采样时间，s | 仿真时钟与输入时间 | 同上 |
| 同上 → `state,reason` | preview/tracking/holding/fault、执行原因 | 跟踪控制状态机 | 同上 |
| `/sim/guidance/constraints` → `data` | JSON，需解析后绘图 | PN、姿态生成和发布确认 | guidance_node |
| JSON `nominal,unsaturated,guidance_reference,pn_allocation` | PN NED 净加速度参考与分配；m/s²，不是实现值 | 同一次 PN 公式 | 诊断 JSON |
| JSON `attitude_mode,blend_weight,blend_weight_effective` | 配置模式、配置/有效权重 | 唯一 guidance.yaml | 诊断 JSON |
| JSON `q_pn,q_center` | 参考姿态，FRD→NED wxyz；pn 模式 center=null | 姿态生成 | 诊断 JSON |
| JSON `optical_error_rad,centering_correction_rad` | 最终目标光轴误差、PN 到居中修正角；rad | 姿态几何，不是实际图像误差 | 诊断 JSON |
| JSON `desired_tilt_rad,desired_thrust` | 最终目标倾角 rad、归一化推力 | 三模式生成 | 诊断 JSON |
| JSON `executed` | 发布成功后姿态/推力或保持位置；不证明 PX4 接受 | 发布确认 | 诊断 JSON |
| JSON `limited,degenerate,thrust_policy` | PN 推力限幅、比力退化、pn/max 策略；center limited=false 是策略选择 | 姿态生成 | 诊断 JSON |
| JSON `state,execution_reason,cycle_compute_ms` | 运行状态、原因、墙钟计算耗时 | 节点 | 诊断 JSON |

旧 selector、execution 包络、solver、FOV 与 PI 字段已删除。状态与估计有效性独立查看 GuidanceStatus、LosEstimate。

## 图像和电机

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/camera/up/image_fov` → `data,height,width,encoding,step,is_bigendian` | 原始图像字节、尺寸 px、编码、行步长和字节序 | Gazebo 相机 | camera_fov_overlay → Bridge → PJ 图像面板 |
| `/sim/camera/up/image_fov` → 同上 | 带黄色测角设备视场框的图像 | 原图 + camera_up.yaml 的 seeker_fov | camera_fov_overlay → Bridge → PJ |
| `/sim/camera/up/camera_info` → `height,width,distortion_model,d,k,r,p,binning_x,binning_y,roi` | 图像尺寸、畸变、内参/校正/投影矩阵及裁剪元数据 | Gazebo 相机及共享相机配置 | ros_gz_bridge → Bridge → 客户端 |
| `/sim/motors/speed_command` → `name[0..3],velocity[0..3]` | 四电机名称和转速命令 rad/s，不是实测转速或功率 | Gazebo `/custom_drone_0/command/motor_speed` | motor_monitor → Bridge → PJ |
| 同上 → `position,effort` | 未填充，空数组 | 当前监视接口 | 同上 |

## 共同元数据与使用

- `header/stamp`：ROS 仿真秒/纳秒。真值为物理采样时刻，估计为 PX4 timestamp_sample，IMU 加速度用 timestamp 加相对采样偏移，预期量为控制周期时间；电机例外，为接收时仿真时间。
- `header/frame_id`：向量坐标系。真值 NED 为 gazebo_world_ned，初始化平移后主机 state 为 gazebo_ekf_initial_ned，估计和控制为 local_ned，机体为 base_link_frd。原点平移不影响向量，但世界与 PX4 局部坐标仍需标定后才能作精确误差结论。
- NaN / JSON null：不可用，不是零；停发后 PJ 末值不代表新样本。真值实体需检查 valid，LOS 三组有效标志分别检查。
- 仿真采样率、墙钟接收率和 PJ 刷新率是不同的量。

构建并在启动终端重新 source install/setup.bash 后重启仿真。PJ 连接 `ws://localhost:8765`，选择所需话题、启用消息时间戳、清空旧数据并加载仓库布局，在 `acceleration_comparison` 页查看四类加速度。悬停时实际运动加速度应接近零；自由落体 NED 下向加速度应接近重力加速度。

源码入口：[真值物理采样](../../bearing_only_guidance_sim/src/truth_system.cpp)、[真值监视输出](../../bearing_only_guidance_sim/scripts/sim_truth.py)、[ROS 导引及预期量输出](../../bearing_only_guidance_sim/src/core_nodes.cpp)、[跟踪控制计算](../../bearing_only_guidance_core/src/guidance.cpp)、[PX4 转发](../../bearing_only_guidance_sim/scripts/plot_samples.py)。设计契约见[仿真接口](../design/simulation_interfaces.md)，启动见[包 README](../../bearing_only_guidance_sim/README.md)。

PJ 两份布局的 `acceleration_comparison` 页面：左列 NED、右列 FRD；每列从上到下为 x、y、z 轴，每张图叠加该轴预期加速度（蓝）与实际运动加速度（红），单位 m/s²。

## 加速度跟踪流向

## attitude 指令模式

## 角速率环调参（2026-11-06）

| 话题 / 字段 | 类型、单位与坐标 | 唯一数据源 / 时间 |
|---|---|---|
| `/sim/control/body_rates_setpoint/vector/x,y,z` | 观测控制器目标，rad/s，FRD p/q/r | `/fmu/out/vehicle_rates_setpoint` 的 roll/pitch/yaw；PX4 timestamp 为生成时刻 |
| `/sim/estimate/custom_drone_0/angular_velocity_frd/vector/x,y,z` | 观测实际反馈，rad/s，FRD p/q/r；不是原始陀螺 | `/fmu/out/vehicle_angular_velocity.xyz`；timestamp_sample 为采样时刻 |
| `/sim/truth/custom_drone_0/angular_velocity_frd/vector/x,y,z` | 观测真值，rad/s，FRD p/q/r | 同一步 WorldAngularVelocity 由 ENU→NED，再用同一步姿态转 FRD；保持 snapshot 时间 |
| PJ `body_rates/{target,feedback,truth}/{x,y,z}_deg_s` | 仅显示，deg/s，FRD | 每条独立 `math.deg(value)`，不修改输入时间；无对应 ROS 话题 |

角速度是刚体旋转向量，三个机体系通道不是欧拉角时间导数；WorldAngularVelocity 与姿态属于同一物理步，参考点平移不改变刚体角速度。无效真值不伪造零值。目标/反馈 DDS 发布上限各 100 Hz，真值物理采样 50 Hz；实际接收频率及 PJ 刷新频率另计。启动后的控制器 PID 参数不受这些显示和观测改动影响。

本机 PJ 的消息时间戳设置及旧布局问题见 [布局说明](../../plotjuggler/README.md#第一视角与角速率调参)。


`acceleration_command_ned/frd` 为未接管预览或 tracking 发布成功后的 PN 参考。FRD 使用当前可用姿态旋转，仅用于观测。实际控制以 `/fmu/in/vehicle_attitude_setpoint_v1` 为准；保持时只发位置轨迹。詳见[模式说明](../design/command_modes.md)。
