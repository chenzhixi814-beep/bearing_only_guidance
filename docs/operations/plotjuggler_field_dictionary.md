# PJ 数据变量词典

本文按数据类别列出变量的意义、源头和流向。表中路径为 ROS 消息字段，数组从 0 开始。NED 的 x/y/z 为北/东/下；FRD 为前/右/下。所有加速度单位为 m/s²。当前飞机参考点为 `base_link` 惯性质心。

## 加速度

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/guidance/acceleration_setpoint` → `vector/x,y,z` | NED 预期运动加速度；有选用解时取 selected，否则取 nominal，是预览量 | 导引公式 → 模长限幅 → 可选约束筛选 | guidance_node → Foxglove Bridge → PJ |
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
| `/sim/truth/snapshot` → `custom_drone,target_point,target_drone` | 各实体的 EntityState，字段同上述 state；世界原点，无主机初始化平移 | Gazebo 同一步 PostUpdate | truth_system → sim_truth、sim_seeker、真值制导、Bridge |
| 同上 → `custom_drone_valid,target_point_valid,target_drone_valid` | 实体是否有效，未选目标 false | 实体存在性及状态有效性检查 | 上述消费者；先查标志再读数值 |
| 同上 → `run_id,epoch` | 插件生命周期、世界重置段标识 | truth_system | 测角、LOS、制导继承；禁止跨段配对 |

## 导引头和 LOS

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/seeker/observation` → `q_beta,q_alpha` | C 系两角，rad；C 轴为光轴深度/图像向上/图像向右 | 真值相对位置 → 光心杆臂补偿 → 当前姿态及相机安装变换 → 测角 | sim_seeker → los_estimator、Bridge → PJ |
| 同上 → `valid,status,reason` | 测角有效性、状态码与原因 | 目标/主机有效性、正深度和导引头视场检查 | 同上 |
| 同上 → `run_id,epoch` | 观测所属时间段 | 输入 snapshot | 同上 |
| `/sim/guidance/los_estimate` → `los_ned[0..2]` | 滤波 NED 单位视线，无量纲 | 两角 + 采样时刻 PX4 姿态 → 解耦 → α–β 角滤波 | los_estimator → LOS 制导、Bridge → PJ |
| 同上 → `los_rate_ned[0..2]` | 单位视线的 NED 时间导数，1/s | 滤波角度与角速率链式计算 | 同上 |
| 同上 → `azimuth,elevation` | NED 方位角、高低角，rad | 滤波视线；北向零，向东/向上为正 | 同上 |
| 同上 → `azimuth_rate,elevation_rate` | 上述角的速率，rad/s | α–β 滤波状态 | 同上 |
| 同上 → `velocity_at_observation[0..2],velocity_stamp` | 观测前最近 NED 本机速度 m/s，及速度采样时间 | PX4 VehicleLocalPosition 历史 | 同上 |
| 同上 → `los_valid,rate_valid,velocity_valid` | 视线、速率、匹配速度各自是否可用 | 估计器独立检查 | 同上；三个标志分别使用 |
| 同上 → `status,reason,run_id,epoch,publish_stamp` | 状态、原因、时间段和处理发布时间 | 估计器状态机、输入观测、仿真时钟 | 同上 |
| `/sim/guidance/los_ned` → `vector/x,y,z` | 本周期用于导引的单位视线 | 真值几何或 LOS 估计输入 | guidance_node → Bridge → PJ |
| `/sim/guidance/los_rate_ned` → `azimuth,elevation,azimuth_rate,elevation_rate,angle_rates_valid` | 两角 rad、两速率 rad/s 及速率有效性 | 真值方法取同步几何参考；LOS 方法取估计值 | guidance_node → Bridge → PJ |

C 系 beta=atan2(-z,x)，alpha=atan2(y,hypot(x,z))。NED 方位=atan2(u_E,u_N)，高低=atan2(-u_D,hypot(u_N,u_E))。近竖直时角速率可能无效。

## 制导状态和诊断

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/guidance/status` → `ready` | 是否准备好接管 | 输入和准备条件检查 | guidance_node → Bridge → PJ |
| 同上 → `offboard_active` | 当前 Offboard 接管状态 | 控制模式与制导状态机 | 同上 |
| 同上 → `heartbeat_published,setpoint_published` | 心跳/轨迹是否成功发布；不证明飞机已经跟随 | ROS 发布确认 | 同上 |
| 同上 → `observation_age` | 当前控制时间减输入采样时间，s | 仿真时钟与输入时间 | 同上 |
| 同上 → `state,reason` | preview/tracking/holding/fault、执行原因 | 制导状态机 | 同上 |
| `/sim/guidance/constraints` → `data` | JSON 文本，下面各行为 JSON 键，普通 String 不自动形成 ROS 子字段 | 制导计算、筛选和发布确认 | guidance_node → Bridge / record_guidance_comparison；JSON 需解析后绘图 |
| JSON `unsaturated,nominal,nominal_yaw` | 限幅前/后 NED 加速度 m/s²、名义航向 rad | 导引公式和模长限幅 | 诊断 JSON |
| JSON `guidance_reference,selected,candidate,preview_source` | 制导参考（PJ 蓝线，筛选后/PI 前）、最终 float32 候选、诊断候选、预览来源；解为 N/E/D 加速度加航向 | StaticSelector/执行门 | 诊断 JSON |
| JSON `execution.{input_feasible,output_feasible,projected,float32_adjusted,scale,limit_reasons,fallback}` | 最终执行门：输入/输出是否满足未饱和映射、倾角、推力、accel_max；`projected` 不含普通 float32 舍入；零向量 `scale=1`；原因含 mapping_invalid/tilt/thrust_min/thrust_max/command_norm/float32；fallback none/radial/hold | acceleration_tracking.limit_command + guidance_node | 诊断 JSON |
| JSON `nominal_mapping_valid,nominal_mapping_reason,fov_retry_used,execution_seed_{feasible,checks,reason}` | 原始名义映射的独立检查；FOV 重试是否使用投影种子及其检查；不覆盖 `nominal_feasible/nominal_checks` | guidance_node | 诊断 JSON |
| JSON `execution_constraints_checked,execution_validation` | tracking/preview 为 true/bool；holding/mapping_wait 为 false/null；不能用加速度包络概括位置保持或中性交接 | guidance_node | 诊断 JSON |
| JSON `executed.{interface,position,acceleration,yaw,jerk_bypass}` | 成功发布的控制接口（tracking/holding/mapping_wait）、保持位置 m、加速度指令 m/s²、航向 rad、是否绕过正常 jerk 限制；不是实际运动，也不代表 PX4 已接收/执行 | PX4 轨迹 ROS 发布确认 | 诊断 JSON |
| JSON `source,closing_speed_source,run_id,epoch,method` | 输入来源、接近速度来源、时间段和方法 | 导引输入 | 诊断 JSON |
| JSON `method_parameters,common_parameters` | 实际算法与公共配置快照 | guidance.yaml、机体标定和会话配置合并 | 诊断 JSON |
| JSON `mode,enable_fov_constraints,constraints_checked` | 选择器模式、筛选开关、是否检查 | 配置和执行路径 | 诊断 JSON |
| JSON `stamp_ns,source_stamp_ns,control_stamp_ns,command_dt_s` | 输入时间 ns、控制时间 ns、距上次发布的间隔 s | 输入、仿真时钟、执行历史 | 诊断 JSON |
| JSON `range_m,speed_m_s` | 距离 m（LOS 为 null）、本机速度模长 m/s | 导引输入 | 诊断 JSON |
| JSON `saturation_ratio,allocation_limited,nominal_at_accel_limit` | `saturation_ratio` 当前为 null（legacy 整体缩放已删除）；`allocation_limited` 表示侧向/前向需求被额度削减；`nominal_at_accel_limit` 表示名义指令到达上限 | 导引限幅 | 诊断 JSON |
| JSON `pn_allocation` | 当前唯一 `priority_allocation` 律的公式名、增益、accel_max、接近速度、前向需求/分配、侧向原始/分配、rate_radial 和分配受限情况 | pn_math.pn_acceleration（priority_allocation） | 诊断 JSON |
| JSON `reason,feasible,nominal_feasible,selected_feasible,corrected` | 筛选原因、可行性、是否修正；未检查为 null | StaticSelector | 诊断 JSON |
| JSON `residuals` | 深度/视场、加速度、倾角、推力、速度、jerk、航向约束余量，非负表示满足 | static_constraints.constraints | 诊断 JSON |
| JSON `desired_tilt_rad,desired_thrust,attitude_model` | 指令映射期望倾角 rad、归一化推力及模型说明 | PX4 加速度到姿态/推力的数学映射 | 诊断 JSON |
| JSON `actual,desired,candidate_projection,nominal_desired` | 当前/期望/候选/名义姿态下的视场投影；actual 不是加速度 | 相机几何投影；LOS actual 仅含 visible | 诊断 JSON |
| 上述投影内 `depth,pixel,visible,margin_ok,margin_px` | 单位方向光轴深度、导引头虚拟平面像素、可见、裕量合格、左/右/上/下像素裕量 | camera_up 几何 | 诊断 JSON |
| JSON `actual_loss,solver_failure,state,execution_reason` | 实际失视、筛选失败、执行状态和原因 | 筛选及门控 | 诊断 JSON |
| JSON `elapsed_ms,cycle_compute_ms` | 选择器、周期计算的墙钟耗时 ms | perf_counter | 诊断 JSON |

`mapping_wait` 的 `executed.acceleration` 为零加速度，不是制动或位置保持；恢复后的第一条 tracking 指令以该实际发送值为变化限制参考。

## 图像和电机

| 话题 / 变量 | 意义 | 数据源头 | 数据流向 |
|---|---|---|---|
| `/sim/camera/up/image_fov` → `data,height,width,encoding,step,is_bigendian` | 原始图像字节、尺寸 px、编码、行步长和字节序 | Gazebo 相机 | camera_fov_overlay → Bridge → PJ 图像面板 |
| `/sim/camera/up/image_fov` → 同上 | 带黄色导引头视场框的图像 | 原图 + camera_up.yaml 的 seeker_fov | camera_fov_overlay → Bridge → PJ |
| `/sim/camera/up/camera_info` → `height,width,distortion_model,d,k,r,p,binning_x,binning_y,roi` | 图像尺寸、畸变、内参/校正/投影矩阵及裁剪元数据 | Gazebo 相机及共享相机配置 | ros_gz_bridge → Bridge → 客户端 |
| `/sim/motors/speed_command` → `name[0..3],velocity[0..3]` | 四电机名称和转速命令 rad/s，不是实测转速或功率 | Gazebo `/custom_drone_0/command/motor_speed` | motor_monitor → Bridge → PJ |
| 同上 → `position,effort` | 未填充，空数组 | 当前监视接口 | 同上 |

## 共同元数据与使用

- `header/stamp`：ROS 仿真秒/纳秒。真值为物理采样时刻，估计为 PX4 timestamp_sample，IMU 加速度用 timestamp 加相对采样偏移，预期量为控制周期时间；电机例外，为接收时仿真时间。
- `header/frame_id`：向量坐标系。真值 NED 为 gazebo_world_ned，初始化平移后主机 state 为 gazebo_ekf_initial_ned，估计和控制为 local_ned，机体为 base_link_frd。原点平移不影响向量，但世界与 PX4 局部坐标仍需标定后才能作精确误差结论。
- NaN / JSON null：不可用，不是零；停发后 PJ 末值不代表新样本。真值实体需检查 valid，LOS 三组有效标志分别检查。
- 仿真采样率、墙钟接收率和 PJ 刷新率是不同的量。

构建并在启动终端重新 source install/setup.bash 后重启仿真。PJ 连接 `ws://localhost:8765`，选择所需话题、启用消息时间戳、清空旧数据并加载仓库布局，在 `acceleration_comparison` 页查看四类加速度。悬停时实际运动加速度应接近零；自由落体 NED 下向加速度应接近重力加速度。

源码入口：[真值物理采样](../../bearing_only_guidance_sim/src/truth_system.cpp)、[真值监视输出](../../bearing_only_guidance_sim/scripts/sim_truth.py)、[导引及预期量](../../bearing_only_guidance_sim/scripts/guidance_node.py)、[PX4 转发](../../bearing_only_guidance_sim/scripts/plot_samples.py)。设计契约见[仿真接口](../design/simulation_interfaces.md)，启动见[包 README](../../bearing_only_guidance_sim/README.md)。

PJ 两份布局的 `acceleration_comparison` 页面：左列 NED、右列 FRD；每列从上到下为 x、y、z 轴，每张图叠加该轴预期加速度（蓝）与实际运动加速度（红），单位 m/s²。

## 加速度跟踪流向

| 变量 / 话题 | 意义、源头与流向 |
|---|---|
| `/sim/guidance/acceleration_feedback_ned` | IMU FRD 比力经采样同步姿态旋转、加重力与低通后的 NED 运动加速度；base_link 惯性质心；原测量时间；进入 PI 误差 |
| `/sim/guidance/acceleration_command_ned` | 未接管为筛选后开环预览；接管 tracking 成功发布后为实际 NED 指令；保持/故障无新样本；控制时间 |
| `/sim/guidance/acceleration_command_frd` | 同一 command 以与蓝色参考一致的姿态转 FRD；用于显示，不回流控制 |
| `constraints.acceleration_tracking` | 反馈时间/年龄、采样参考、误差、PI、积分、限幅及反算、提交状态；来自节点跟踪器 |

原导引期望与 Gazebo 实际加速度含义不变。公式与状态处理见 [加速度跟踪设计](../design/acceleration_tracking.md)。

## attitude 指令模式

constraints.command_mode 标明接口；guidance_reference 为 NED 参考运动加速度（m/s²），不能作为已执行加速度。executed.interface=attitude_tracking 时 quaternion 为 FRD→NED wxyz、thrust 为归一化推力、limited/degenerate 为推力限幅/近零比力标志。实际发出的指令直接记录 `/fmu/in/vehicle_attitude_setpoint_v1`，此模式未接管且输入有效时，通过 acceleration_command_ned/frd 发布筛选后的参考预览；tracking 时在姿态消息成功发布后发布本次转换前的加速度参考（m/s²）；FRD 需有可用的当前实际姿态。参考不代表推力限幅后或实际实现的加速度，仍不写 executed.acceleration。见[模式说明](../design/command_modes.md)。

## 角速率环调参（2026-11-06）

| 话题 / 字段 | 类型、单位与坐标 | 唯一数据源 / 时间 |
|---|---|---|
| `/sim/control/body_rates_setpoint/vector/x,y,z` | 观测控制器目标，rad/s，FRD p/q/r | `/fmu/out/vehicle_rates_setpoint` 的 roll/pitch/yaw；PX4 timestamp 为生成时刻 |
| `/sim/estimate/custom_drone_0/angular_velocity_frd/vector/x,y,z` | 观测实际反馈，rad/s，FRD p/q/r；不是原始陀螺 | `/fmu/out/vehicle_angular_velocity.xyz`；timestamp_sample 为采样时刻 |
| `/sim/truth/custom_drone_0/angular_velocity_frd/vector/x,y,z` | 观测真值，rad/s，FRD p/q/r | 同一步 WorldAngularVelocity 由 ENU→NED，再用同一步姿态转 FRD；保持 snapshot 时间 |
| PJ `body_rates/{target,feedback,truth}/{x,y,z}_deg_s` | 仅显示，deg/s，FRD | 每条独立 `math.deg(value)`，不修改输入时间；无对应 ROS 话题 |

角速度是刚体旋转向量，三个机体系通道不是欧拉角时间导数；WorldAngularVelocity 与姿态属于同一物理步，参考点平移不改变刚体角速度。无效真值不伪造零值。目标/反馈 DDS 发布上限各 100 Hz，真值物理采样 50 Hz；实际接收频率及 PJ 刷新频率另计。启动后的控制器 PID 参数不受这些显示和观测改动影响。

本机 PJ 的消息时间戳设置及旧布局问题见 [布局说明](../../plotjuggler/README.md#第一视角与角速率调参)。
