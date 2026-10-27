# 仿真接口约定

## 已实现：同步真值

`guidance_truth_system` 由 `load_world_system.py` 通过 Gazebo 的 `/world/<world>/entity/system/add` 服务挂载到 **world 实体**。插件拒绝挂载到任何模型；目标生成脚本只创建可视模型，不承载公共设施。在 `PreUpdate` 执行存在的运动目标轨迹，在物理计算后的 `PostUpdate` 读取同一步状态，发布 `/sim/truth/snapshot`（`bearing_only_guidance_msgs/msg/TruthSnapshot`）。`/clock` 的生命周期仅依赖 world，与任何目标或载机模型无关。`/sim/truth/status` 提供 INITIALIZED、VALID、PARTIAL（各实体有效标志）或 RESET（reliable/transient-local/depth 1）。该链路无需 PX4 DDS groundtruth 扩展。

启动时由 `target` 或 YAML `tracked_target`（默认 `target_drone`）选择唯一目标，写入 `targets.resolved.yaml`；未选目标不生成，其快照有效标志始终为 false。主机与所选目标都有效才就绪，所选目标丢失由会话监视器判为故障。

每个快照携带 `x500_valid`、`target_point_valid`、`target_drone_valid`。缺失或异常实体只影响其自身标志；对应 EntityState 保留本步 Header，数值字段全 NaN，绝不复用旧值或伪造零值。其他实体继续有效采样，整个 world 即使没有模型也仍然发布时钟与无效实体快照。

采样按仿真时间 20 ms 截止点调度，使用实际物理步时间，步长不整除时有至多一步量化误差；不补造遗漏样本。墙钟传输延迟不会改写采样时间。暂停不新增样本；重置递增 `epoch`，清空轨迹/采样时间并重新发现实体；插件重启改变 `run_id`。消费者只能在相同 `(run_id, epoch)` 内配对，且仍应检查采样时间新鲜度。

快照 header 与三个 EntityState header 完全相同。`header.frame_id=gazebo_world_ned`，原点是 Gazebo 世界原点，轴为 NED，单位 m、m/s。姿态为机体 FRD 到世界 NED 的 Hamilton 四元数，geometry_msgs 顺序 xyzw。未知角速度及线/角加速度填 NaN。

X500 的位置参考点为物理 `base_link` 惯性参数中的质心，姿态保留 base_link 轴（FLU 转 FRD）。位置加上旋转后的惯性偏移；速度使用 Gazebo link 的偏移点速度 API，包含角速度叉乘杆臂项。当前 X500 的惯性偏移为零；这里不把包含旋翼的整机多刚体质心冒充 base_link 质心。若将来模型改变，需要重新确认该机体系参考点。

固定目标位置取实际模型位姿，速度零。运动目标位置取实际应用的位姿，速度取同一系统本步执行的解析轨迹导数，**不使用静态可视模型默认速度组件**。新 `straight` 向西无限前进；`sine` 按周期弧长表反解进度、沿曲线近似保持名义速度并面向速度方向。两者的捷径中心线以固定地面起飞点为参考，主机移动不改变参考。旧往返 `line` 折返点采用离开端点的单侧速度，瞬时不连续；圆周速度与圆切线一致。参考公式仍在 `target_drone_trajectory.py`，真实 C++ 系统由集成测试核对。

`sim_truth` 将选中目标的同一 EntityState 发布到公共 `/sim/truth/target/state`，不再创建 `/sim/truth/target_point/state` 或 `/sim/truth/target_drone/state`。`/sim/evaluation/target/relative_position` 使用同一世界快照中的选中目标位置减 X500 位置，保持原 Header，红球和靶机都可用。选中目标无效时停发公共状态；目标或 X500 无效时停发相对位置，不使用 EKF 补偿后的主机位置混算。旧 `/sim/evaluation/target_point/relative_position` 也不再发布，评估统一使用公共接口。X500 的位置按下述初始化参考原点平移，采样时间保留。聚合和拆分输出均为 reliable、volatile、keep-last 10。

用于 PJ 位置对比的 `/sim/truth/x500_0/state`（`EntityState`）直接采用补偿位置，删除临时 `state_spawn_relative` 话题。原点改为 **EKF 建立局部参考的仿真时刻对应的 X500 真值位置**，不再采用模型刚生成的首帧。节点等待 PX4 局部位置中的有效全局参考，以 `ref_timestamp` 选择真值历史样本；不足整采样点时线性插值，括区最大 40 ms，历史最多 3000 个样本。原点的三轴数值只取 Gazebo 真值，不使用 PX4 的估计位置或参考经纬高计算平移。

当前本机 Gazebo lockstep 的 HRT 与仿真时钟同步，且 DDS 序列化只改写 `timestamp` / `timestamp_sample`，不改写 `ref_timestamp`，因此这里将原始微秒 `ref_timestamp` 直接对应到 Gazebo 采样时间。这是当前 SITL 的约束，不可直接用于实机或其他时钟配置。`ref_timestamp` 标识水平参考建立时刻；本阶段假设位置初始化期间机体静止，高度参考对应同一静止位置，不声称它也是单独的高度初始化时间戳。

输出位置为 `p_world_ned - p_truth_at_reference`，`header.frame_id=gazebo_ekf_initial_ned`。时间戳、姿态、速度和其他字段保留输入值。原点建立前或无法找到真值括区时不输出补偿数据；不会退回首帧、最近到达样本或外推。新 run/epoch 清空历史和参考，EKF 参考时刻变化后停发并要求重启；原点一旦确定保持固定。日志打印采用的真值原点、参考仿真时间及时间段。原始世界真值仍在 `/sim/truth/snapshot.x500` 中，所选目标的 `state` 保持世界原点。PJ 三轴位置、速度统一使用 `/sim/truth/x500_0/state`；平移不改变速度分量。

## 理想虚拟导引头

默认不启动。`enable_seeker:=true` 启用 `sim_seeker`，仅订阅聚合快照，并按同一配置快照的 `tracked_target` 选择目标。只检查 X500 与所选目标的有效性；删除其他目标不影响测角。所选目标缺失时持续输出带原采样时间的无效观测，制导停止心跳/轨迹，会话监视器随后关闭故障会话。输出 `/seeker/observation`：

| 字段 | 约定 |
|---|---|
| `header.stamp` | 原输入采样时间 |
| `header.frame_id` | `body_guidance_c`，已定义的机体制导系 C |
| `run_id`、`epoch` | 输入时间段标识 |
| `q_beta`、`q_alpha` | 弧度；按 C 系两角定义，几何无效为 NaN |
| `valid` | 几何有效时 true |
| `status`、`reason` | VALID=0；保留 NOT_IMPLEMENTED=1；INVALID_GEOMETRY=2 并附原因 |

QoS 为 reliable、volatile、keep-last 10。输出没有目标位置、速度、距离、真值姿态或角速率。该节点不发布 PX4 控制命令。下游必须检查有效性、时间段及采样时间，不能把可靠传输等同于新鲜数据。

## 时钟与未实现边界

唯一 ROS `/clock` 发布者是 Gazebo 采样系统，发布物理更新的仿真时间；所有本项目 ROS 节点使用 `use_sim_time=true`。不要同时启动其他 clock bridge，监视器检测多源后会结束会话。

uORB 原始时间字段通常为 PX4 启动后微秒。DDS 客户端可能根据时间同步偏移转换为 ROS 端的时间基准；不能从字段名或消息注释推断其仍是启动后时间。Gazebo 时间独立，重置时可回退。本机启动器设 `UXRCE_DDS_SYNCT=0`，在 Gazebo lockstep 下统一采样时钟；位置比较按上述真值参考平移。实机或不同配置仍需显式时间和空间标定。可选 PX4 groundtruth 速度来自外部桥接代码的位置差分，不是本接口物理 link 速度。

精确离线评估入口为 [`aligned_evaluator.py`](../../bearing_only_guidance_sim/scripts/aligned_evaluator.py)。它读取归一化 JSONL 真值/估计记录、显式时间分段映射与空间标定，输出独立 JSONL 误差记录；不会订阅、改写或重发布既有曲线。映射段必须按已知初始化条件或独立标定产生，不能通过整段估计轨迹拟合得到。缺失段、超出标定区间、真值插值区间过大、PX4 重置计数不匹配及跨 `(run_id, epoch)` 配对均拒绝给出有效误差。接口和记录格式见 [`aligned_evaluator.md`](aligned_evaluator.md)。目前尚无经独立标定的本机时间映射和 `T_NG` 数值，故工具不会自行生成可用于实验结论的标定。

当前已实现无噪声/延迟、零杆臂的有限矩形视场测角、NED 速度接口基线、三类同步真值加速度制导和目标相对位置评估。相机安装与视场参数共享，支持即时视场诊断/筛选；详见 [即时约束设计](static_fov_guidance.md)。遮挡、固定 F 系冻结、自动减速和预测控制留待后续。

Gazebo link 的位姿与偏移点速度采用[官方 Link API](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Link.html)，速度检查在 PreUpdate 中启用。


## 速度制导与监视接口

`velocity_guidance.py` 仅订阅 `/seeker/observation`、`/fmu/out/vehicle_attitude`、`/fmu/out/vehicle_local_position_v1`、`/fmu/out/vehicle_control_mode`。从 `q_alpha=α`、`q_beta=β` 重建 `ℓ_C=[cosα cosβ,sinα,−cosα sinβ]`，按 `R_NB_est R_BC` 恢复 NED，并输出 `v_d=methods.velocity_los.speed × ℓ_N`。无目标真值或距离输入。

姿态缓存 2 s；在观测采样时刻 SLERP（最短四元数弧，括区 ≤100 ms，不外推）。测角、姿态和速度 ≤0.5 s，控制模式 ≤0.6 s（适配 PX4 Commander 的约 504 ms 稳态周期）；时间回退、观测段变化、姿态重置、无效速度或非有限数清空缓存，停发心跳/速度。接管中故障锁定到收到非 Offboard 模式，随后重新准备。50 Hz 仿真时钟心跳先于轨迹，连续 >1 s 才 ready；手动仅心跳，Offboard 且 armed 且 ready 才发轨迹。

| 话题 | 类型 / 时间 / 单位 |
|---|---|
| `/sim/guidance/los_ned` | Vector3Stamped；匹配观测采样时间；local_ned，无量纲 |
| `/sim/guidance/velocity_setpoint` | Vector3Stamped；输入有效时发布期望速度，包含手动阶段预览；当前计算周期时间；local_ned，m/s |
| `/sim/guidance/status` | GuidanceStatus；当前周期 Header；ready、offboard_active、heartbeat_published、setpoint_published、observation_age（s，缺失为 NaN）、reason、state |
| `/sim/evaluation/target/relative_position` | Vector3Stamped；原同步真值 Header；gazebo_world_ned，m；当前选中目标减主机；控制器不读取 |

`/fmu/in/offboard_control_mode` 只有 velocity=true；`/fmu/in/trajectory_setpoint` 的 position、acceleration、jerk 全 NaN，velocity=NED，yaw=目标水平投影航向，近竖直保持上一航向（rad），yawspeed=0。时间戳为当前仿真时间微秒；不发 VehicleCommand。发布与模式约束参考 [PX4 Offboard](https://docs.px4.io/main/en/flight_modes/offboard)。

world 插件加载等待 Gazebo 原生 stats 中 iterations>0，再提交 system/add 请求；服务已公布不代表 world 实体已构造。错误挂载只输出诊断并停用该插件，不再抛出异常终止 Gazebo。


### 相机安装角配置

`bearing_only_guidance_sim/config/camera_up.yaml` 的 `tilt_deg` 默认 45.0，修改后重启仿真。0° 正上视，正角向机头，90° 正前视，负角向机尾；允许超过 90°，拒绝非有限值。launch 读取一次并将同一解析配置传给测角、制导，两端不依赖图像相机是否开启。C 随安装角 θ 旋转：FRD 中 X_C=(sinθ,0,−cosθ)、Y_C=(−cosθ,0,−sinθ)、Z_C=(0,1,0)；光学轴为 X_O=+Z_C、Y_O=−Y_C、Z_O=X_C。Gazebo 与四元数静态 TF 使用相同安装关系。现有话题、消息字段和 frame 名称保持不变；测角采用零杆臂有限矩形视场模型，目标中心在后方或画面外无效；边缘裕量违约单独标记。完整变换见 [坐标系约定](coordinate_frames.md#5-机体制导系-c-与固定制导系-f)。


### 可配置真值 PN

`guidance_method=velocity_los|pn_truth|pursuit_truth|parallel_truth`（默认前者），沿用 `enable_guidance` 开关。三类真值方法使用 `TruthSnapshot` 中选中目标的世界 NED 同步几何；不使用 seeker 或估计姿态作为加速度计算输入。实际可见且 armed+Offboard 时直接执行加速度，心跳 acceleration=true，position/velocity/jerk=NaN，无重力补偿项。失视或 static_filter 无可用候选时固定 PX4 局部位置与航向保持，心跳 position=true，velocity/acceleration/jerk=NaN；继续计算并自动重试。必要输入故障仍锁存。

新增 `/sim/guidance/los_rate_ned`：`bearing_only_guidance_msgs/msg/LosRateNed`，Header 为真值采样时间、`gazebo_world_ned`。两模式均可发布，仅作真值评估参考。设 ρ=hypot(r_N,r_E)：

- azimuth=atan2(r_E,r_N)，elevation=atan2(−r_D,ρ)，单位 rad。
- azimuth_rate=(r_N v_E−r_E v_N)/ρ²。
- ρ_dot=(r_N v_N+r_E v_E)/ρ，elevation_rate=(−ρ v_D+r_D ρ_dot)/R²，单位 rad/s。
- ρ/R≤10⁻⁶ 时两个 rate 为 NaN、angle_rates_valid=false；角度仍保留，向量控制不受角度奇异性影响。

PN 侧向需求为 N*max(−u·v,0)*(v−u(u·v))/R。当前在线采用固定前向项与合成后的整体缩放；[侧向优先分配](pn_allocation.md)候选在固定点试飞后暂时停用。PN 的 los_ned 为世界真值单位 LOS（采样时间、gazebo_world_ned）；acceleration_setpoint 为限幅后预览（当前计算时间、local_ned，NED 轴，m/s²）。不发 velocity_setpoint。两种坐标标签的 NED 轴约定一致，加速度不依赖原点平移。

真值缓存只选时间≤当前仿真时刻且加速度方法年龄≤100 ms 的最近有效几何。R≤10⁻⁶ m 不产生新几何，旧样本仍按原采样时间过期；穿过后正常继续，不设置到达半径。run_id/epoch 改变、时间回退及失效沿用人工重新接管机制。配置、限制和启动命令见包 README 的“真值比例导引”。


单目标监视以独立 Gazebo stats 判定暂停；clock 和有效快照分别要求时间戳在 2 秒墙钟内推进，恢复宽限 2 秒。READY 同时要求主机、选中目标和时间流有效。`/sim/truth/status` 在原因变化时报告具体实体失效原因，不逐帧输出。退出记录的 `first_failure` 不被关闭覆盖；`component_exits` 持续记录关闭期间退出码，`shutdown_errors` 保存异常退出（包括 -11）。`stopped` 不等价于正常退出。

旧 YAML 缺少 `motion.scenario` 时补默认值。新轨迹的 x/y 由 start_distance/route_offset 解析，旧 hover/line 的 x/y 来自 position，circle 起点由中心和半径决定，z 均来自 position.z。S 曲线采用弧长查表近似名义速度；默认八组合的 1 cm / 0.1% 精度门槛不适用于任意自定义曲线。

真值加速度执行状态见 GuidanceStatus.state（preview/tracking/holding/fault）。VehicleLocalPosition 用于固定位置保持；100 ms 新鲜度与 xy_valid/z_valid 检查，禁止用 Gazebo 世界位置替代。/sim/guidance/constraints 区分 selected/candidate/executed、实际失视与求解失败，源时间和控制时间分别记录。
