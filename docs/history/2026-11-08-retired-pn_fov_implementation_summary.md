> 历史实现：2026-11-08 起停止作为当前运行说明。当前实现见[姿态三模式](../design/command_modes.md)。

# 视场约束下比例导引的当前实现原理

> 2026-11-04 注：本文描述 2026-10-26 的旧实现（`acceleration_legacy`、`law` 选择器、旧增益）。当前实现以 `pn_configuration.md`、`pn_allocation.md` 和源码为准；本文仅作历史设计记录。

本文按 2026-10-26 当前源码整理，说明已经实现的计算链路及其边界。

当前方案：**比例导引生成名义加速度 → 按相机视场和飞行能力筛选加速度与航向 → PX4 内环执行**。

当前 `guidance.yaml` 中 `enable_fov_constraints: false`，因此默认不执行约束筛选。改为 `true` 并重启后，启用下述即时筛选。

## 1. 比例导引生成名义指令

所有位置、速度和加速度均采用 NED 坐标系（北、东、下）。同一 Gazebo 真值快照提供两机位置与速度。

定义目标相对位置、相对速度及距离：

$$
\boldsymbol r=\boldsymbol p_t-\boldsymbol p,
\qquad
\boldsymbol v_r=\boldsymbol v_t-\boldsymbol v,
\qquad
R=\|\boldsymbol r\|.
$$

单位视线、接近速度和单位视线导数为：

$$
\boldsymbol u=\frac{\boldsymbol r}{R},
\qquad
V_c=-\boldsymbol u^{\mathsf T}\boldsymbol v_r,
\qquad
\dot{\boldsymbol u}
=\frac{(\boldsymbol I-\boldsymbol u\boldsymbol u^{\mathsf T})\boldsymbol v_r}{R}.
$$

其中，接近速度为正表示距离缩小；单位视线导数与单位视线垂直，表示视线在固定 NED 系中的变化。

当前在线调用的是 `acceleration_legacy()`：

$$
\boldsymbol a_{\mathrm{raw}}
=N\max(V_c,0)\dot{\boldsymbol u}+a_f\boldsymbol u.
$$

第一项是抑制视线转动的 PN 侧向项，第二项是沿视线的固定前向加速度。即使接近速度非正，固定前向项仍存在。

合成后按模长整体缩放：

$$
s=\min\left(1,\frac{a_{\max,\mathrm{PN}}}{\|\boldsymbol a_{\mathrm{raw}}\|}\right),
\qquad
\boldsymbol a_{\mathrm{nom}}=s\boldsymbol a_{\mathrm{raw}}.
$$

原始加速度为零时取缩放比例为 1。整体缩放会同时减小侧向项与前向项。

当前配置：PN 增益为 3，固定前向加速度为 5 m/s²，PN 合加速度上限为 10 m/s²。名义 yaw 朝向 LOS 的水平投影；近竖直 LOS 时保持原航向，首次则使用快照中的机体航向。

代码位置：

- [pn_math.py](../../bearing_only_guidance_sim/scripts/pn_math.py)：`geometry()`（第 9 行）、`acceleration_legacy()`（第 100 行）。
- [guidance_node.py](../../bearing_only_guidance_sim/scripts/guidance_node.py)：`truth_tick()`（第 352 行）负责在线调用及名义航向生成。

**注意：`pn_math.py` 中另一个 `acceleration()` 当前未被在线 PN 链路调用。配置中的接近速度反馈参数也暂未参与当前 PN 指令。**

## 2. 加速度、姿态和视场之间的耦合

相机固定在机体上。四旋翼执行加速度指令时需要倾斜，机体倾斜又会改变相机朝向。因此，当前能看到目标，并不表示执行名义 PN 指令后仍能看到目标。

程序对每个候选加速度和 yaw，先按 PX4 饱和前的映射计算期望姿态与推力。默认 `acceleration_decoupled: false`（保留制导耦合映射），期望机体下轴为：

$$
\boldsymbol b_{3d}
=\frac{(-a_N,-a_E,g-a_D)^{\mathsf T}}
{\|(-a_N,-a_E,g-a_D)^{\mathsf T}\|}.
$$

再结合候选 yaw 构造完整的期望姿态矩阵。归一化总推力为：

$$
T=\frac{(g-a_D)T_{\mathrm{hover}}}{g\,b_{3d,D}}.
$$

加速度指令本身不额外叠加重力；重力在上述姿态与推力映射中处理。映射使用的参数必须与 PX4 实际参数一致。解耦模式 `true` 则将上述方向中的 g-a_D 替换为 g。解耦模式下，理想未限幅水平加速度为输入的 (1-a_D/g) 倍；现有反馈控制可减小误差，但并非解析逆映射，必须重新验证同时进行水平/垂直机动时的制导效果。

代码位置：[static_constraints.py](../../bearing_only_guidance_sim/scripts/static_constraints.py) 的 `acceleration_attitude()`（第 140 行）。

这里计算期望姿态用于筛选，最终仍发布加速度和 yaw，由 PX4 内环生成并跟踪姿态与推力。

## 3. 矩形视场约束

当前相机采用零杆臂、无畸变、正方形像素的针孔模型。相机 C 系向量的三个分量记为：

$$
(d,h,w)=(\text{光轴深度},\text{图像向上},\text{图像向右}).
$$

设期望姿态矩阵将机体 FRD 方向变换到 NED，相机安装矩阵将 FRD 方向变换到 C 系，则当前世界系 LOS 在候选姿态下为：

$$
\boldsymbol u_C=\boldsymbol R_{CB}\boldsymbol R_{NB,d}^{\mathsf T}\boldsymbol u.
$$

由其分量计算像素投影：

$$
p_x=\frac{W}{2}+f\frac{w}{d},
\qquad
p_y=\frac{H}{2}-f\frac{h}{d}.
$$

焦距由水平完整视场计算：

$$
f=\frac{W}{2\tan(\mathrm{HFOV}/2)}.
$$

设左右每侧裕量为像素数 m_x，上下每侧裕量为像素数 m_y，定义：

$$
k_x=\frac{W/2-m_x}{f},
\qquad
k_y=\frac{H/2-m_y}{f}.
$$

筛选器使用不除以深度的齐次不等式：

$$
d\geq 10^{-6},
\qquad
-k_xd\leq w\leq k_xd,
\qquad
-k_yd\leq h\leq k_yd.
$$

这样可以避免优化迭代在零深度附近发生投影除零。**目标只需处于带裕量的矩形区域内，不要求居中。**

当前相机参数为安装角 45°、640×480、水平完整视场 90°；每侧裕量为对应图像尺寸的 5%，即左右各 32 px、上下各 24 px。

代码位置：

- [camera_up.yaml](../../bearing_only_guidance_sim/config/camera_up.yaml)：统一相机配置。
- [camera_up.py](../../bearing_only_guidance_sim/scripts/camera_up.py)：`CameraModel`（第 46 行）、`coordinates()`、`project()`。
- [guidance_math.py](../../bearing_only_guidance_sim/scripts/guidance_math.py)：`camera_axes()` 定义安装旋转。
- [static_constraints.py](../../bearing_only_guidance_sim/scripts/static_constraints.py)：`constraints()`（第 252 行）实现候选姿态下的视场不等式。
- [sim_seeker.py](../../bearing_only_guidance_sim/scripts/sim_seeker.py)：`observation()`（第 16 行）实现有限视场测角。目标在画面外或相机后方时测角无效；仅进入边缘裕量区时测角仍有效，但标记裕量违约。

## 4. 指令筛选与约束优化

启用筛选后，先检查名义指令。满足全部约束就原样通过；否则以三轴加速度和 yaw 为四维变量，通过 SLSQP 搜索修正指令。

当前代价函数为：

$$
\begin{aligned}
J={}&\|\boldsymbol a-\boldsymbol a_{\mathrm{nom}}\|^2
+\operatorname{wrap}(\psi-\psi_{\mathrm{nom}})^2\\
&+0.1\left[
\|\boldsymbol a-\boldsymbol a_{\mathrm{prev}}\|^2
+\operatorname{wrap}(\psi-\psi_{\mathrm{prev}})^2
\right].
\end{aligned}
$$

最后一组仅在存在上一条实际发布指令时加入。角度差折回到最短角差。

该代价尽量保留 PN 的制导意图，并兼顾相邻指令平滑，没有图像居中项。加速度平方差与航向平方差直接数值加权，尚未无量纲化。

| 约束 | 具体检查 |
| --- | --- |
| 视场 | 正深度及带裕量的矩形视场 |
| 加速度 | 三轴合加速度模长上限 |
| 姿态与推力 | 期望倾角上限、归一化总推力上下限 |
| 速度 | 当前速度及一步速度的三维模长包络 |
| 边界加速度 | 当前速度达到上限时，不允许继续向外加速 |
| 指令变化 | 相邻加速度差及 yaw 最短角差 |

一步速度检查为：

$$
\|\boldsymbol v+\boldsymbol a\Delta t\|\leq V_{\max}.
$$

速度到达上限时另要求：

$$
\boldsymbol v^{\mathsf T}\boldsymbol a\leq 0.
$$

存在上一条实际发布指令时，变化约束为：

$$
\|\boldsymbol a-\boldsymbol a_{\mathrm{prev}}\|
\leq j_{\max}\Delta t,
\qquad
|\operatorname{wrap}(\psi-\psi_{\mathrm{prev}})|
\leq \dot\psi_{\max}\Delta t.
$$

当前速度已经超限时，所有候选都会被拒绝；尚无专门的超速恢复策略。

求解器返回成功后仍需独立复核全部约束，并在 18 ms 接受预算内完成。失败时，只允许沿用在当前 LOS、速度和变化条件下重新复核通过的上一条指令。求解失败不能证明数学上不存在可行解。

代码位置：[static_constraints.py](../../bearing_only_guidance_sim/scripts/static_constraints.py) 的 `constraints()`（第 252 行）、`verify()`（第 311 行）和 `select()`（第 327 行）。

## 5. 实际执行与失视保持

手动阶段持续计算，但不发布轨迹。armed 且处于 Offboard 时：

1. 当前目标可见且筛选有可用指令：发布加速度和 yaw。
2. 实际目标出画面，或没有可用候选：捕获当前 PX4 局部位置与航向，切换到固定位置保持。
3. 后续重新可见且筛选成功：直接恢复加速度制导。

实际可见性按当前实际姿态、正深度和图像边界判断，不额外要求 5% 裕量；5% 裕量约束候选期望姿态。

保持期间继续计算与重试，没有目标搜索或扫描航向策略。保持意味着飞控减速后定点，并非瞬时停止。

只有成功发布的加速度指令才进入历史。进入保持、退出 Offboard 等情况会清空历史，因此首次执行和恢复首条指令没有相邻变化约束。

代码位置：[guidance_node.py](../../bearing_only_guidance_sim/scripts/guidance_node.py) 的 `truth_tick()`，其中第 449 行附近为执行与保持分支；`published()`（第 491 行）记录实际发布历史。

关闭 `enable_fov_constraints` 时，不调用筛选器；实际失视和超出筛选速度包络不触发上述保持。真值失效等原有输入故障处理仍然生效。

## 6. 当前实现的边界

当前方案已经把加速度、机体倾斜和相机朝向之间的耦合纳入了指令筛选，但还有以下边界：

- 检查的是当前 LOS 在候选期望姿态下的几何可行性，没有姿态过渡、目标运动和延迟的预测窗口，因此不能保证执行全过程持续可见。
- PN 直接使用同步真值计算距离、接近速度和视线导数，尚不是由有限视场测角估计这些量的纯方位闭环。
- 不建模遮挡、图像识别、畸变和非零杆臂；验收对象为目标中心，并不保证目标轮廓全部可见。
- Python/SLSQP 的截止检查为协作式检查，不提供硬实时强制中断。

## 7. 推荐代码阅读顺序

1. `guidance_node.py::truth_tick()`：总调用链。
2. `pn_math.py::geometry()`、`acceleration_legacy()`：名义 PN。
3. `static_constraints.py::acceleration_attitude()`：加速度到姿态、推力的映射。
4. `static_constraints.py::constraints()`：视场与能力约束。
5. `static_constraints.py::select()`：直接通过、优化修正和后备复核。
6. `guidance_node.py::truth_tick()` 的执行分支及 `published()`：保持、恢复和历史更新。

配置见 [guidance.yaml](../../bearing_only_guidance_sim/config/guidance.yaml)。更多执行细节见 [即时视场设计说明](2026-11-08-retired-static_fov_guidance.md)。PN 公式现由 `methods.<method>.law` 选择：默认仍为 `acceleration_legacy()` 的固定前向、合成后整体缩放；`law=priority_allocation` 时使用本页的侧向优先分配，两者由 `pn_acceleration()` 分派。
