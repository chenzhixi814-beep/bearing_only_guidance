# 仿真接口约定

绘图字段、加速度物理含义和布局绑定统一查阅 [PlotJuggler 字段词典](../operations/plotjuggler_field_dictionary.md)；本文保留生产端设计与同步契约。

## 已实现：同步真值

`guidance_truth_system` 由 `load_world_system.py` 通过 Gazebo 的 `/world/<world>/entity/system/add` 服务挂载到 **world 实体**。插件拒绝挂载到任何模型；目标生成脚本只创建可视模型，不承载公共设施。在 `PreUpdate` 执行存在的运动目标轨迹，在物理计算后的 `PostUpdate` 读取同一步状态，发布 `/sim/truth/snapshot`（`bearing_only_guidance_msgs/msg/TruthSnapshot`）。`/clock` 的生命周期仅依赖 world，与任何目标或载机模型无关。`/sim/truth/status` 提供 INITIALIZED、VALID、PARTIAL（各实体有效标志）或 RESET（reliable/transient-local/depth 1）。该链路无需 PX4 DDS groundtruth 扩展。

启动时由 `target` 或 YAML `tracked_target`（默认 `target_drone`）选择唯一目标，写入 `targets.resolved.yaml`；未选目标不生成，其快照有效标志始终为 false。主机与所选目标都有效才就绪，所选目标丢失由会话监视器判为故障。

每个快照携带 `custom_drone_valid`、`target_point_valid`、`target_drone_valid`。缺失或异常实体只影响其自身标志；对应 EntityState 保留本步 Header，数值字段全 NaN，绝不复用旧值或伪造零值。其他实体继续有效采样，整个 world 即使没有模型也仍然发布时钟与无效实体快照。

采样按仿真时间 20 ms 截止点调度，使用实际物理步时间，步长不整除时有至多一步量化误差；不补造遗漏样本。墙钟传输延迟不会改写采样时间。暂停不新增样本；重置递增 `epoch`，清空轨迹/采样时间并重新发现实体；插件重启改变 `run_id`。消费者只能在相同 `(run_id, epoch)` 内配对，且仍应检查采样时间新鲜度。

快照 header 与三个 EntityState header 完全相同。`header.frame_id=gazebo_world_ned`，原点是 Gazebo 世界原点，轴为 NED，单位 m、m/s。姿态为机体 FRD 到世界 NED 的 Hamilton 四元数，geometry_msgs 顺序 xyzw。主机线加速度取同一步 Gazebo 物理值并补偿到惯性质心，拆分为 NED/FRD 监视话题；主机角速度取同一步 WorldAngularVelocity 并转为世界 NED，另输出机体 FRD 角速度供角速率环比较；角加速度及目标角速度/加速度仍填 NaN。

主机的位置参考点为物理 `base_link` 惯性参数中的质心，姿态保留 base_link 轴（FLU 转 FRD）。位置加上旋转后的惯性偏移；速度使用 Gazebo link 的偏移点速度 API，包含角速度叉乘杆臂项。当前主机的惯性偏移以会话生成的模型为准；这里不把包含旋翼的整机多刚体质心冒充 base_link 质心。若将来模型改变，需要重新确认该机体系参考点。

固定目标位置取实际模型位姿，速度零。运动目标位置取实际应用的位姿，速度取同一系统本步执行的解析轨迹导数，**不使用静态可视模型默认速度组件**。新 `straight` 向西无限前进；`sine` 按周期弧长表反解进度、沿曲线近似保持名义速度并面向速度方向。两者的捷径中心线以固定地面起飞点为参考，主机移动不改变参考。旧往返 `line` 折返点采用离开端点的单侧速度，瞬时不连续；圆周速度与圆切线一致。参考公式仍在 `target_drone_trajectory.py`，真实 C++ 系统由集成测试核对。

`sim_truth` 将选中目标的同一 EntityState 发布到公共 `/sim/truth/target/state`，不再创建 `/sim/truth/target_point/state` 或 `/sim/truth/target_drone/state`。`/sim/evaluation/target/relative_position` 使用同一世界快照中的选中目标位置减主机位置，保持原 Header，红球和靶机都可用。选中目标无效时停发公共状态；目标或主机无效时停发相对位置，不使用 EKF 补偿后的主机位置混算。旧 `/sim/evaluation/target_point/relative_position` 也不再发布，评估统一使用公共接口。主机的位置按下述初始化参考原点平移，采样时间保留。聚合和拆分输出均为 reliable、volatile、keep-last 10。

用于 PJ 位置对比的 `/sim/truth/custom_drone_0/state`（`EntityState`）直接采用补偿位置，删除临时 `state_spawn_relative` 话题。原点改为 **EKF 建立局部参考的仿真时刻对应的主机真值位置**，不再采用模型刚生成的首帧。节点等待 PX4 局部位置中的有效全局参考，以 `ref_timestamp` 选择真值历史样本；不足整采样点时线性插值，括区最大 40 ms，历史最多 3000 个样本。原点的三轴数值只取 Gazebo 真值，不使用 PX4 的估计位置或参考经纬高计算平移。

当前本机 Gazebo lockstep 的 HRT 与仿真时钟同步，且 DDS 序列化只改写 `timestamp` / `timestamp_sample`，不改写 `ref_timestamp`，因此这里将原始微秒 `ref_timestamp` 直接对应到 Gazebo 采样时间。这是当前 SITL 的约束，不可直接用于实机或其他时钟配置。`ref_timestamp` 标识水平参考建立时刻；本阶段假设位置初始化期间机体静止，高度参考对应同一静止位置，不声称它也是单独的高度初始化时间戳。

输出位置为 `p_world_ned - p_truth_at_reference`，`header.frame_id=gazebo_ekf_initial_ned`。时间戳、姿态、速度和其他字段保留输入值。原点建立前或无法找到真值括区时不输出补偿数据；不会退回首帧、最近到达样本或外推。新 run/epoch 清空历史和参考，EKF 参考时刻变化后停发并要求重启；原点一旦确定保持固定。日志打印采用的真值原点、参考仿真时间及时间段。原始世界真值仍在 `/sim/truth/snapshot.custom_drone` 中，所选目标的 `state` 保持世界原点。PJ 三轴位置、速度统一使用 `/sim/truth/custom_drone_0/state`；平移不改变速度分量。

## 理想虚拟导引头

默认启动，可用 `enable_seeker:=false` 关闭（LOS 方法或 LOS 估计器启用时会强制开启）。`enable_seeker:=true` 启用 `sim_seeker`，仅订阅聚合快照，并按同一配置快照的 `tracked_target` 选择目标。只检查主机与所选目标的有效性；删除其他目标不影响测角。所选目标缺失时持续输出带原采样时间的无效观测，制导停止心跳/轨迹，会话监视器随后关闭故障会话。输出 `/seeker/observation`：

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

当前已实现无噪声/延迟、零杆臂的有限矩形视场测角、独立 LOS 估计器、两类 LOS 加速度制导、三类同步真值加速度制导和目标相对位置评估。相机安装与视场参数共享，支持即时视场诊断/筛选；详见 [即时约束设计](static_fov_guidance.md)。遮挡、固定 F 系冻结、自动减速和预测控制留待后续。

Gazebo link 的位姿与偏移点速度采用[官方 Link API](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1Link.html)，速度检查在 PreUpdate 中启用。


## LOS 估计器与制导接口

`los_estimator.py` 仅订阅 `/seeker/observation`、`/fmu/out/vehicle_attitude` 和 `/fmu/out/vehicle_local_position_v1`。纯计算类为 `los_estimator_core.LosEstimator`，不依赖 ROS。相机安装配置与导引头相同。

输出 `/sim/guidance/los_estimate`（LosEstimate，local_ned）：header 为测角采样时间，publish_stamp 为状态处理时间，继承 run_id/epoch；包含滤波单位视线、其导数、NED 方位/高低角及其速率、观测时刻匹配速度及时间戳。视线、速率、速度分别检查有效标志；无效浮点字段为 NaN，JSON 为 null。没有距离、目标速度、姿态或控制指令。

估计器仿真 50 Hz 处理，滤波只在新观测成功匹配后更新。SLERP 不外推，姿态括区≤100 ms；速度取观测前≤100 ms 的最近样本；等待和处理延迟均计入观测的 100 ms 年龄。重复观测仅第一次生效，未来样本等待时钟。时钟/输入回退、run_id/epoch 变化及 PX4 重置清历史并输出 RESET。

α–β 定义：azimuth=atan2(u_E,u_N)，elevation=atan2(-u_D,hypot(u_N,u_E))；第二帧以实际 dt 初始化速率，此后使用 alpha=0.85、beta≈0.182144335206（50 Hz 连续有效观测下，角速率相对真实连续导数的 −3 dB 带宽约 2 Hz），角速率修正 beta×残差/dt。方位环绕 ±π，导数由滤波角度和速率链式构造，与视线正交。dt 超过 100 ms 或水平分量≤1e-3 后重初始化；竖直区域仍保留解耦视线，但两种角速率与导数无效。

LOS 制导仅订阅 LosEstimate、PX4 当前局部位置/速度和控制模式；真值方法仅订阅 TruthSnapshot、局部位置及控制模式。两者接入公共 acceleration_tick，复用名义公式、约束选择、位置保持和发布确认。tracking/preview 候选在发布前经过始终生效的最终执行门（`limit_command` 径向包线恢复，不重新分配侧向/前向）；holding 发布位置、mapping_wait 发布中性零加速度，二者不走加速度执行门。LOS 的实际可见性来自估计器状态，约束预测采用滤波视线和当前估计速度。pursuit 的阻尼使用当前速度；`pn`（truth=false）的接近速度近似为观测时刻速度点乘滤波视线，诊断来源 v_own_dot_u，距离为 null。

普通失视和等待速率保持并自动恢复。LOS输入超时、RESET、无效数据或轨迹发布超过100 ms在接管中锁定；真值方法的短暂快照空窗先位置保持，超过最后有效快照0.5秒后锁定。人工真正切出 Offboard 后可重入；PX4 failsafe 的临时切模不清锁。保持位置/航向需当前有效且≤100 ms。控制模式≤1.2 s，轨迹发布间隔≤100 ms。SITL 真值继续生成模拟测角和时钟；这不等于 LOS 节点读取真值。local_ned 与 gazebo_world_ned 曲线在显式时间和旋转标定前不能直接作误差相减。

完整字段、启动参数与 3 个方法名（5 种输入/执行组合）说明见[包 README](../../bearing_only_guidance_sim/README.md)。

单目标监视以独立 Gazebo stats 判定暂停；clock 和有效快照分别要求时间戳在 2 秒墙钟内推进，恢复宽限 2 秒。READY 同时要求主机、选中目标和时间流有效。退出记录的 first_failure 不被关闭覆盖，component_exits 持续记录关闭期间退出码，shutdown_errors 保存异常退出；component_states 记录每个受管组件的 pending/scheduled/running/exited/start_failed/canceled 状态，pending_components 列出未终止组件。stopped 只表示已请求关闭，shutdown_complete=true 才表示全部受管组件已退出；二者与 clean_shutdown 独立。

### 可选姿态制导输入

`command_mode=attitude` 的 tracking 使用 `/fmu/in/vehicle_attitude_setpoint_v1`（px4_msgs/VehicleAttitudeSetpoint），q_d 为 FRD→NED wxyz，thrust_body=[0,0,−u]；OCM 仅 attitude=true。holding 复用位置轨迹且 OCM 仅 position=true。两接口不在同一 tracking 周期混发。见[模式说明](command_modes.md)。
