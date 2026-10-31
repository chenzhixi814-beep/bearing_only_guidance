# 文档索引

PJ 分类变量的意义、源头与流向统一查阅 [PlotJuggler 字段词典](operations/plotjuggler_field_dictionary.md)。

日常构建与启动请先看[仿真包快速启动](../bearing_only_guidance_sim/README.md)。后续问题分析和手动调整记录集中在[待办清单](todo_list.md)。

当前设计与运行约定从 `design/`、`operations/` 阅读；实验过程与当时结论从 `verification/` 阅读，原始证据在 `verification/artifacts/`。当前默认使用自定义机体，导引头与制导开启（默认 `pn_truth`），LOS 估计器开启，具体参数及选择方式见仿真包 README。历史报告保留当时状态，不代表当前实现；近期 PN 方案处置可先看 [2026-10-26 决策记录](verification/2026-10-26-pn-allocation-decision.md)。

## 设计与接口 · `design/`

| 文档 | 用途与状态 |
|---|---|
| [仿真接口约定](design/simulation_interfaces.md) | 当前真值接口、采样时间、坐标与 QoS；包含理想测角、人工速度 Offboard 与独立评估接口 |
| [单目纯方位制导分析](design/monocular_bearing_only_guidance.md) | 重新评估指令层级、30° 安装和带裕量视场内接近方案；穿越仅作扩展讨论，未验证控制实现 |
| [同步真值三制导与即时视场约束](design/static_fov_guidance.md) | 统一相机、有限视场、PX4 映射、SLSQP 筛选与验证边界 |
| [速度追踪、比例导引与平行接近的区别](design/guidance_methods_comparison.md) | 数学公式、几何关系、数值例子及三类名义制导及速度接口基线 |
| [坐标系与视线角定义](design/coordinate_frames.md) | 坐标变换和已确定约定，含仍需确认的设计项 |
| [Gazebo/PX4 坐标关系源码复核](design/2026-10-18-navigation-frame-source-review.md) | 逐条解释机体轴、两种姿态真值、EKF 初始化、位置原点及地球模型边界 |
| [仿真需求草案](design/simulation_requirements_draft.md) | 目标场景、数据边界和未来闭环需求；讨论稿，不代表全部已实现 |
| [精确评估记录与标定格式](design/aligned_evaluator.md) | 评估记录、时间对齐与标定格式 |
| [自定义无人机结构参数](design/custom_drone_parameters.md) | 结构尺寸、坐标与模型参数记录 |
| [PN 侧向优先与前向余量分配](design/pn_allocation.md) | 新版候选、参数与诊断；采用状态见近期决策记录 |
| [视场约束下比例导引实现原理](design/pn_fov_implementation_summary.md) | PN 与视场约束实现说明 |

## 运行与环境 · `operations/`

| 文档 | 用途 |
|---|---|
| [配置生效、算法回归与飞行评价](operations/configuration_testing.md) | 用户配置传递、固定算法输入、实际会话参数快照及运行方法 |
| [当前测试用例清单](operations/test_inventory.md) | 自动化测试逐项说明、参数化数量、运行开关及手动探针边界 |
| [SITL 运行细节与诊断](operations/sitl_runtime_details.md) | 采样时间、相机/DDS、制导计算、速度上限、探针和电机模型参数 |
| [当前仿真数据流](operations/lyrical_plotting_and_simulation_dataflow.md) | PX4、Gazebo、ROS、Bridge 与 PJ 的数据流和阅读入口 |
| [环境复现与只读检查](operations/environment_reproduction.md) | 环境清单、外部 PX4 补丁、Bridge 安装和验证命令 |

文档中的项目命令按各自说明从源码或工作区根目录执行，不以文档所在目录为工作目录。

## 验证与历史实验 · `verification/`

按日期倒序分组；每份记录的测试范围、限制和结论以原文为准。

| 日期 | 记录 |
|---|---|
| 2026-10-30 | [Gazebo GPS 时间戳回拨与 EKF 紧急航向重置修复](verification/2026-10-30-gps-delay-ekf-reset.md) |
| 2026-10-28 | [配置与算法测试分离验证](verification/2026-10-28-configuration-testing.md) |
| 2026-10-28 | [配置合并与加载验证](verification/2026-10-28-config-consolidation.md) |
| 2026-10-27 | [默认自定义机体参数与无解锁启动复核](verification/2026-10-27-default-airframe.md) |
| 2026-10-27 | [自定义机体质量属性与电机几何接入](verification/2026-10-27-custom-airframe.md) |
| 2026-10-27 | [自定义 STL 渲染与质心对齐](verification/2026-10-27-mesh.md) |
| 2026-10-27 | [6:1 / 200 km/h 等效模型实现与验收停点](verification/2026-10-27-performance.md) |
| 2026-10-27 | [自定义机体偏航分配诊断与修复](verification/2026-10-27-yaw-allocation.md) |
| 2026-10-26 | [LOS 估计器与五种制导验证](verification/2026-10-26-los-estimator.md) |
| 2026-10-26 | [GitHub 旧版 PN 与当前飞行配置对比](verification/2026-10-26-pn-version-comparison.md) |
| 2026-10-26 | [新版 PN 重新启用](verification/2026-10-26-pn-reactivated.md) |
| 2026-10-26 | [PN 在线绕圈与诊断序列化缺陷](verification/2026-10-26-pn-orbit.md) |
| 2026-10-26 | [临时切回旧版 PN 公式](verification/2026-10-26-pn-legacy.md) |
| 2026-10-26 | [当前固定前向 PN 与前向误差反馈 PN：飞行日志对比](verification/2026-10-26-pn-law-comparison.md) |
| 2026-10-26 | [PN 飞行掉高度排查](verification/2026-10-26-pn-flight-diagnosis.md) |
| 2026-10-26 | [PN 侧向优先分配验证](verification/2026-10-26-pn-allocation.md) |
| 2026-10-26 | [固定点绕行后的 PN 方案处置](verification/2026-10-26-pn-allocation-decision.md) |
| 2026-10-26 | [单一 YAML 视场约束开关验证](verification/2026-10-26-fov-switch.md) |
| 2026-10-25 | [真值持续计算、可见执行与固定位置保持验证](verification/2026-10-25-visibility-hold.md) |
| 2026-10-25 | [2026-10-25 三类制导与即时视场约束验证](verification/2026-10-25-static-guidance.md) |
| 2026-10-25 | [2026-10-25 制导执行链路修正](verification/2026-10-25-execution-chain.md) |
| 2026-10-24 | [公共目标接口与 PlotJuggler 布局修复](verification/2026-10-24-unified-target-plotting.md) |
| 2026-10-24 | [2026-10-24 Ctrl+C 退出修复与验收](verification/2026-10-24-shutdown.md) |
| 2026-10-24 | [两种目标统一制导验收](verification/2026-10-24-guidance-targets.md) |
| 2026-10-23 | [单目标与精灵3场景验证（2026-10-23）](verification/2026-10-23-single-target.md) |
| 2026-10-23 | [真值 PN 验证（2026-10-23）](verification/2026-10-23-pn-truth.md) |
| 2026-10-22 | [上视相机实施验证 — 2026-10-22](verification/2026-10-22-camera-up.md) |
| 2026-10-22 | [相机安装角验证（2026-10-22）](verification/2026-10-22-camera-tilt.md) |
| 2026-10-22 | [ros_gz_bridge 退出段错误排查](verification/2026-10-22-bridge-shutdown-analysis.md) |
| 2026-10-19 | [2026-10-19 公共基础设施归属 world 与目标删除回归](verification/2026-10-19-world-owned-infrastructure.md) |
| 2026-10-19 | [2026-10-19 理想测角与人工速度 Offboard 验证](verification/2026-10-19-velocity-guidance.md) |
| 2026-10-18 | [位置补偿原点核对](verification/2026-10-18-position-origin-inspection.md) |
| 2026-10-18 | [PJ 采样时间轴验证](verification/2026-10-18-plot-sample-time.md) |
| 2026-10-18 | [EKF 参考时刻真值平移修复验收](verification/2026-10-18-ekf-reference-origin-fix.md) |
| 2026-10-16 | [启动报错修复验收记录](verification/2026-10-16-startup-repair.md) |
| 2026-10-16 | [2026-10-16 实施收尾 / 后续接手](verification/2026-10-16-handoff.md) |

原始日志、JSON、截图、复现配置与分析脚本见 [证据目录](verification/artifacts/)。其中 [2026-10-22 相机证据](verification/artifacts/2026-10-22-camera-up/)和[桥接退出诊断证据](verification/artifacts/2026-10-22-bridge-shutdown/)分别配套对应报告；其余证据按日期和场景查找。

验收记录反映执行当时的事实。用户后来确认遥控器操作和 PJ 曲线监视未发现新问题，该补充记录见[待办清单的当前依据](todo_list.md#当前依据与调整约束)。

## 历史记录 · `history/`

- [本机操作与桌面兼容记录](history/local_simulation_notes.md)：保留手柄、Qt、绘图等既有经验；部分内容描述旧实现。
- [同步采样改造前的数据流](history/lyrical_dataflow_before_sync.md)：仅用于追溯，当前接口以 `design/` 和 `operations/` 文档为准。

## 参考资料 · `references/`

- [2026-10-22 上视固定相机视觉观察综述](references/2026-10-22-upward-camera-visual-observation-review.md)：公开研究与观察边界。

- [真值 PN：NED 三轴加速度计算详解](references/2026-10-23-pn-ned-acceleration-walkthrough.md)：纯文本公式逐步解释相对运动、LOS 变化率、三轴加速度、整体限幅、数值例子与 PX4 发布。

- [速度制导节点配置与算法逐步讲解](references/2026-10-22-velocity-guidance-code-walkthrough.md)：从 `VelocityGuidance(Node)` 进入，解释节点配置、Python 语法、输入检查、姿态插值和完整制导流程。
- [纯方位目标跟踪及捷联导引头视线角速率提取方法研究](<references/(匿评)纯方位目标跟踪及捷联导引头视线角速率提取方法研究.pdf>)：论文参考材料，不作为当前实现或验收结论。

## 维护约定

- 待办分析保留在 `todo_list.md`，完成后补充实际修改、验证证据和剩余限制。
- 当前接口与运行说明更新到对应主题目录；不要用历史笔记替代当前约定。
- 新验收说明放在 `verification/`，原始结果放在 `verification/artifacts/`，保留日期和场景名称。
- 移动文档时同时更新 Markdown 引用；参考资料保留原文件，不在分类时改写内容。
