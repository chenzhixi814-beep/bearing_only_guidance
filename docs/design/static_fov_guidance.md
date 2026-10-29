# 同步真值三类制导与即时矩形视场约束

2026-10-26。实现入口为 `guidance_node.py`，数学实现为 `static_constraints.py`。

## 统一几何

`camera_up.yaml` 为唯一相机参数源。启动时复制到会话目录，仿真光心和 TF 平移由 position_flu_m 指定（默认 CAD 顶点零位置）；最终模型质心解析为 body_com_flu_m，真值视场检查使用质心到光心杆臂；安装角同时用于 Gazebo 传感器、光学 TF、测角/方向还原、seeker 视场和命令约束。0° 朝上、90° 朝前、负角朝尾。

C 轴在 FRD 中为 `(sin t,0,-cos t)`、`(-cos t,0,-sin t)`、`(0,1,0)`。C 坐标分别为深度、图像向上、图像向右。无畸变针孔：`fx=w/(2tan(hfov/2))`，`fy=h/(2tan(vfov/2))`；hfov/vfov 分别来自配置 seeker_fov.horizontal_fov_deg / vertical_fov_deg（完整视场，deg），进入上述三角函数前转换成 rad，主点 `(w/2,h/2)`。投影 `px=w/2+fx*Cz/Cx`，`py=h/2-fy*Cy/Cx`。实际图像边界采用半开区间 `[0,w)×[0,h)`；裕量边界包含在可行区内。seeker 深度非正或图像外无效；裕量违约仍产生有效测角，reason 标注违约。

验收对象为目标中心，不要求居中，也不要求轮廓全部可见。不建模遮挡、畸变或识别。图像相机关闭时，seeker 与约束仍遵循同一虚拟相机模型。

## 三种名义加速度

设 `u` 为同步真值相对位置的单位向量，`v` 为本机速度，`vt` 为目标速度，`s` 为 YAML 中分别配置的 speed / closing_speed，`kv` 为 velocity_gain。

- 纯追踪 `pursuit_truth`：`a=kv*(s*u-v)`。
- PN pn_truth：默认旧版固定前向；`law=priority_allocation` 时保持 N*max(Vc,0)*u_dot 侧向需求，按[侧向优先分配](pn_allocation.md)提供接近速度正误差所需前向余量。
- 平行接近 `parallel_truth`：`a=kv*(vt+s*u-v)`。

三者合加速度模长均按 `guidance.yaml:accel_max` 限幅。加速度与航向接口交给 PX4 姿态/推力内环；所有有效速度设定值均置 NaN，避免叠加速度环。航向取 LOS 水平投影，竖直 LOS 保持航向；首次竖直时取该快照机体航向。`pursuit_los` 与 `pn_los` 也使用公共加速度筛选；实际可见性取自估计器状态，筛选使用滤波视线和当前估计速度。

三方法均明确标记 `synchronous_gazebo_truth`，同一快照提供相对几何和两机速度。仅用时间戳不晚于控制周期的快照；加速度真值年龄不超过 100 ms。真值有效时不因模式、实际失视或筛选失败停止计算；是否执行独立判断。纯方位估计和可实现性分析留到下一阶段。这里“平行接近”是目标速度匹配的速度误差律，不表示存在瞬时恒方位或保证拦截。

## PX4 映射与约束

核对本机 PX4 `src/modules/mc_pos_control/PositionControl/{PositionControl,ControlMath}.cpp`；其 `_accelerationControl()` 在耦合设置下使用期望 body-z ∝ `(-aN,-aE,g-aD)`，解耦时最后分量为 g。归一化总推力 `T=(g-aD)*hover/g/body_z_D`。body-x 从 yaw 水平参考和 body-z 的叉积得到，body-y=body-z×body-x。

候选必须在倾角、最小/最大推力饱和前满足上限，因此采用未饱和映射与 PX4 一致。加速度实验启动覆盖对应 MPC 参数，并在会话启动包装脚本中停止 HTE；该 PX4 版本没有 MPC_USE_HTE 参数。加速度实验使用已构建的 PX4 二进制，实验参数写入隔离在会话 px4_rootfs 中，不修改上游源码；普通人工飞行 保留原 make 入口和 HTE。飞行中修改映射参数会使这些结论失效。仅讨论空中加速度模式，不涵盖起飞/落地状态机的推力处理。

使用当前 LOS，在候选期望姿态下检查正深度和水平/垂直矩形视场裕量，采用不除深度的齐次不等式。另检查合加速度、倾角、总推力、当前速度。速度超限使状态不可行；速度位于上限时要求 `v·a≤0`。同时检查 `|v+a·dt|≤speed_max`；保留三维包络，不分配逐轴速度、不增加超速恢复。

相邻加速度指令按实际发布间隔 dt 检查 jerk_max×dt 与 yaw_rate_max×dt。首条和从保持恢复的首条没有变化参考，允许阶跃；速度前向检查首条使用名义周期 20 ms。只有实际发布的加速度进入历史，预览与位置保持不进入；退出、进入保持、会话重置时清除。重复控制时间不发布新轨迹；发布间隔超过 100 ms 按输入故障处理。离线积分模型显式记录自身执行历史。

## 选择与故障

`guidance.yaml` 的全局布尔值 `enable_fov_constraints` 默认 false，统一控制三种真值方法，修改后重启。关闭时仅按 `accel_max` 限幅后直接执行名义指令，不调用选择器、优化器或约束复核；实际视场仅作诊断，不影响指令、接管或发布历史。目标出画面、深度非正或速度超筛选包络均不进入保持。无效/停更真值及既有输入故障处理仍生效。每方法不再支持 `constraint_mode`。

开启时每周期先验证名义指令，可行则原样采用。否则使用四维 SLSQP（aN,aE,aD,yaw），最小化对名义指令的平方偏差，加 0.1 倍对上一指令的平方偏差；yaw 用最短角差。没有强制居中项，无预测窗口，无额外控制状态层。

求解成功不代表可用：重新计算全部约束（残差数值容差 1e-7，像素边界舍入 1e-9 px），拒绝 NaN、超时、不满足约束或求解失败的候选。仅可沿用当前 LOS、速度和变化条件下复核通过的上一条指令。static_filter 无可用候选或求解超时进入固定位置保持，心跳继续，后续周期继续求解和重试；不锁存。必要输入无效仍沿用原输入故障锁存与人工切出 Offboard 重入机制。

开关开启时使用 `static_filter` 实际采用筛选结果，并要求 armed+Offboard 且当前目标可见才执行加速度。可见性仅用当前实际姿态的目标正深度与图像边界，不要求居中或额外裕量；5% 裕量仅约束候选期望姿态。不提供独立 preview 筛选模式，手动阶段的 preview 状态仅表示持续计算、零轨迹。心跳准备在后台持续进行；armed+Offboard 直接执行，不重新等待 ready。节点不解锁、不起飞、不切模式。启动打印并在 `guidance.resolved.yaml` 保存最终开关值。

预算为 18 ms，为复核和其他计算留约 2 ms；诊断同时记录选择器耗时和整个计算周期耗时。Python/SLSQP 及普通操作系统调度不提供硬实时保证，deadline 检查是协作式检查；不能承诺线程在截止时刻被强制打断。

**当前即时几何可行不保证姿态过渡持续可见。** 暂不添加姿态响应、延迟补偿、非零杆臂、预测控制或纯方位状态估计。

## 验证边界

参数化测试覆盖安装角、分辨率、宽高比、水平视场、图像边界、后方目标、竖直视线、映射、指令修正、无解、假成功、迟到和求解异常、重新验证上一指令、人工门控。静态扫描与理想积分模型仅为离线诊断；实际 PX4 闭环必须人工接管并通过只读记录器采集实际/期望像素裕量、失视、饱和、修正和耗时。

评估在距离≤10 m 或仿真 120 s 结束。评估距离不进入纯追踪/平行接近的名义控制；PN 采用真值几何与侧向优先分配。评估终止不自动切模式或降落。操作定义参照 [PX4 Offboard 文档](https://docs.px4.io/main/en/flight_modes/offboard)。

## 执行状态与固定位置保持

`GuidanceStatus.state` 及 JSON `state` 为 preview/tracking/holding/fault。手动阶段零 PX4 轨迹，仍计算名义加速度、名义航向和投影。armed+Offboard 时不增加速度、倾角、持续可见时间或零起步门槛：关闭筛选直接执行限幅后的名义指令，开启筛选要求可见且候选可用。

仅在开启筛选时，实际失视（含首次尚未可见）或 static_filter 无候选时进入 holding，捕获新鲜 PX4 VehicleLocalPosition 的 x/y/z 与 heading 并固定；要求 xy_valid/z_valid、坐标和航向有限、采样年龄≤100 ms，不使用 Gazebo 世界位置。保持期间仍检查局部输入新鲜有效，但不刷新保持目标。位置心跳 position=true，仅 position/yaw 有效，velocity/acceleration/jerk 为 NaN；恢复时 acceleration=true，仅 acceleration/yaw 有效，position/velocity/jerk 为 NaN。两种接口均 yawspeed=NaN。

恢复可见且指令可用就在下周期直接切回 tracking；再次失视重新捕获位置。人工切出或解除 armed 停止轨迹并清空执行历史。保持意味着飞控减速后定点，不是瞬停；静止目标仍在图像外时持续保持，不搜索或扫描航向。

JSON 分开记录 source_stamp_ns/control_stamp_ns、nominal_yaw、selected（计算选用）、candidate（筛选诊断）、executed（实际发布，未发布为 null）。actual_loss 与 solver_failure 分别统计。关闭时 `constraints_checked=false`，`feasible/nominal_feasible/selected_feasible` 为 null，余量为空，不误报可行；保留未限幅公式 `unsaturated`、限幅后 `nominal` 与实际发布 `executed`。未饱和姿态模型只在映射参数一致且未饱和时适用，不预测实际姿态过渡；JSON 序列化异常仅跳过该周期诊断。

启动日志保留 px4_parameters.requested.json、读取运行实值的 px4_parameters.actual.tsv 及 px4_hte.actual.txt；元数据范围不能证明请求的 30 已裁剪为 20/8/4。参数读取不发送解锁或模式命令。离线比较仍为理想积分、无可行候选时终止的数学实验，不模拟 PX4 位置保持闭环。

视频流 video_fov 只决定 Gazebo、CameraInfo 与 PJ 完整画面范围；所有导引头观测及制导约束使用 seeker_fov。叠框直接使用 seeker_fov 投影到 video_fov 图像，不再保留独立参考框参数。两者安装旋转与光心相同。
