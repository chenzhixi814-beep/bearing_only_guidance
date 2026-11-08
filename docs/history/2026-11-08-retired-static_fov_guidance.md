> 历史实现：2026-11-08 起停止作为当前运行说明。当前实现见[姿态三模式](../design/command_modes.md)。

# 静态 FOV 加速度筛选

本阶段仅验证当前几何在候选期望姿态下的 FOV 数学可行性。入口为
`bearing_only_guidance_sim/scripts/static_constraints.py:StaticSelector`，执行链为
`guidance_node.py:Guidance.tick`。不包含飞行能力、姿态过渡或持续可见保证。

## 输入、参考与配置

| 参数或输入 | 类别 | 单位、坐标及参考 | 唯一来源与生效 |
|---|---|---|---|
| 名义加速度 | 控制 | m/s²，世界 NED，不额外叠加重力 | 原 PN／pursuit／parallel_truth 名义律；每周期 |
| 航向 | 控制 | rad，NED 北零、东正 | `guidance.yaml:align_yaw_to_target`；目标方位或接管航向；重启 |
| `enable_fov_constraints` | 控制 | bool | `guidance.yaml`；重启 |
| `acceleration_decoupled` | 控制 | bool，饱和前 PX4 姿态映射 | `guidance.yaml` 及原 PX4 映射核对；重启 |
| `acceleration_tracking.enabled` | 控制 | bool，PI 加速度补偿 | `guidance.yaml`；重启 |
| 相机安装角、裕量 | 观测及筛选 | 配置 deg、每侧像素 | `camera_up.yaml`；重启 |
| 光心杆臂 | 观测及筛选 | 质心到光心，机体 FRD，m | 原机体／相机解析链；重启 |
| `solver_budget_ratio`／`solver_maxiter` | 求解 | 20 ms 周期的墙钟预算比例／迭代数 | `guidance.yaml`；重启 |

名义律仍有原 `accel_max` 分配／限幅，PI 仍有自己的补偿、积分、抗饱和与执行限幅。
公共 `accel_max` 同时构成 FOV 优化的球形约束。`jerk_max`、`yaw_rate_max` 暂保留配置兼容，但本阶段指令路径不使用。
机体能力字段仍供 PI、PX4 和原配置校验使用，FOV 筛选不读取其上限。

## 数学问题

固定本周期航向 ψ，仅优化三轴加速度：

`min_a 0.5 * ||a - a_nominal||²`。

名义可行时原样返回；否则以名义加速度为起点执行含球形预算约束的 SLSQP。
无上一指令软惩罚、后备或变化率约束，优化器不改变航向。
不对一般三维非线性问题声称全局最近解。

耦合映射 `body_z ∝ (-aN,-aE,g-aD)`；解耦映射最后分量为 g。
按原 PX4 叉积规则和固定 ψ 构造 FRD→NED 的旋转 R。
当前几何为光心 LOS 时使用 `R.T @ sight`；质心相对位置模式使用
`R.T @ relative_position - lever_frd`，然后归一化。相机轴保持原安装角定义。

共同约束为：

- `accel_max - ||a|| >= 0`（m/s²）

相机坐标 `(depth,up,right)` 的约束为：

- `depth - 1e-6 >= 0`
- `hx*depth ± right >= 0`
- `hy*depth ± up >= 0`

`hx=(width/2-margin_x_px)/fx`，`hy=(height/2-margin_y_px)/fy`。
FOV 余量为归一化齐次坐标，非像素距离；所有余量及加速度模长检查使用统一绝对容差 `1e-7`，按各自余量单位解释。
边界包含，不要求目标居中或整个轮廓可见。

非有限输入、零光心距离、退化或非正常朝上的姿态是数学定义域错误，单独报告，
不是 FOV 无解证明。局部求解失败只表示未找到候选。
SLSQP 返回后重新计算全部 FOV 和预算余量；及时且验证合格的未收敛候选可用，
原因标记 `feasible but unconverged`，不称最近解。
检查共享墙钟截止时间；检查是协作式的，不提供硬实时中断保证。

## 执行与故障

模拟 seeker 失锁时位置保持，观测及估计恢复有效后恢复制导。
真值有效时，不论实际可见性如何，开启 FOV 就执行完整筛选；关闭则直接绕过。
仅当原始名义映射无效、实际目标可见且其他输入有效时，用 `limit_command(raw)` 生成投影种子重试一次；两次调用共享同一绝对 deadline，重试优化目标是投影种子。正常路径不重试；种子检查单列 `execution_seed_*`，不覆盖 `nominal_feasible/nominal_checks`。未找到候选、超时、定义域错误或最终验证失败时位置保持。
输入、反馈故障、时间重置及人工退出仍沿用原规则。

开启 PI 时，筛选参考经过原 PI 及其自身限幅后复核 FOV。
最终执行门在发布前用完整物理包络复核 wire 三分量（未饱和映射/倾角/推力/accel_max），FOV 开启时再复核量化后的视场及航向；任一失败进入 holding。普通 float32 舍入只记 `float32_adjusted`，不算物理投影。此后不加 jerk／航向变化限幅。
只有轨迹发布成功后 `published()` 才确认 PI 状态。
实际失视本身不清空真值制导；真正保持、故障及退出仍清空控制状态。
执行历史仅为发布遥测，不参与筛选。

## 验证及限制

测试覆盖解析二维最近解、已知可行候选比较、边界、安装角、杆臂、耦合／解耦、
定义域、假成功、未收敛可行和超时，以及输入来源、FOV 和三个独立控制开关组合。
运行与诊断见 [操作说明](../design/../operations/loss_and_fov.md)。

最终执行门检查的是未饱和耦合映射、倾角、推力上下限和 `accel_max`；PX4 `_velocityControl()` 的竖直优先水平余量、姿态跟踪、电机/角速率饱和仍是残余。公共预算内的指令不等于实际飞行可达。
构建和软件测试通过不证明飞行闭环有效。实际 PJ 显示、首次接近最短距离、失视和饱和
应在用户后续受控仿真中，以相同工况与参数快照单独验收。
