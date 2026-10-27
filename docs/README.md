# 文档索引

日常构建与启动请先看[仿真包快速启动](../bearing_only_guidance_sim/README.md)。后续问题分析和手动调整记录集中在[待办清单](todo_list.md)。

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

## 运行与环境 · `operations/`

| 文档 | 用途 |
|---|---|
| [SITL 运行细节与诊断](operations/sitl_runtime_details.md) | 采样时间、相机/DDS、制导计算、速度上限、探针和电机模型参数 |
| [当前仿真数据流](operations/lyrical_plotting_and_simulation_dataflow.md) | PX4、Gazebo、ROS、Bridge 与 PJ 的数据流和阅读入口 |
| [环境复现与只读检查](operations/environment_reproduction.md) | 环境清单、外部 PX4 补丁、Bridge 安装和验证命令 |

文档中的项目命令按各自说明从源码或工作区根目录执行，不以文档所在目录为工作目录。

## 验收记录 · `verification/`

| 记录 | 用途 |
|---|---|
| [三类制导与即时视场约束验证](verification/2026-10-25-static-guidance.md) | 离线可行域/对照、未解锁 SITL、回归与待人工闭环项目 |
| [公共目标接口与 PJ 布局修复](verification/2026-10-24-unified-target-plotting.md) | 红球/靶机共用绘图接口，布局恢复正负向检查 |
| [单目标与精灵3场景验证](verification/2026-10-23-single-target.md) | 八种组合、同步轨迹误差、单目标数据流和外观渲染 |
| [启动修复验收记录](verification/2026-10-16-startup-repair.md) | 启动环境修复、自动化检查、实际抓流与当时的验收边界 |
| [初始化参考点平移验收](verification/2026-10-18-ekf-reference-origin-fix.md) | 修正首帧原点选择，保留单个 X500 state；实际 SITL 采样验证 |
| [初次实施交接记录](verification/2026-10-16-handoff.md) | 首轮实施的历史状态与后续接手线索 |
| [原始结果数据](verification/artifacts/) | 抓流计数、暂停检查、端口检查和测试统计 JSON |

验收记录反映执行当时的事实。用户后来确认遥控器操作和 PJ 曲线监视未发现新问题，该补充记录见[待办清单的当前依据](todo_list.md#当前依据与调整约束)。

## 历史记录 · `history/`

- [本机操作与桌面兼容记录](history/local_simulation_notes.md)：保留手柄、Qt、绘图等既有经验；部分内容描述旧实现。
- [同步采样改造前的数据流](history/lyrical_dataflow_before_sync.md)：仅用于追溯，当前接口以 `design/` 和 `operations/` 文档为准。

## 参考资料 · `references/`

- [真值 PN：NED 三轴加速度计算详解](references/2026-10-23-pn-ned-acceleration-walkthrough.md)：纯文本公式逐步解释相对运动、LOS 变化率、三轴加速度、整体限幅、数值例子与 PX4 发布。

- [速度制导节点配置与算法逐步讲解](references/2026-10-22-velocity-guidance-code-walkthrough.md)：从 `VelocityGuidance(Node)` 进入，解释节点配置、Python 语法、输入检查、姿态插值和完整制导流程。
- [纯方位目标跟踪及捷联导引头视线角速率提取方法研究](<references/(匿评)纯方位目标跟踪及捷联导引头视线角速率提取方法研究.pdf>)：论文参考材料，不作为当前实现或验收结论。

## 维护约定

- 待办分析保留在 `todo_list.md`，完成后补充实际修改、验证证据和剩余限制。
- 当前接口与运行说明更新到对应主题目录；不要用历史笔记替代当前约定。
- 新验收说明放在 `verification/`，原始结果放在 `verification/artifacts/`，保留日期和场景名称。
- 移动文档时同时更新 Markdown 引用；参考资料保留原文件，不在分类时改写内容。

- [2026-10-19 虚拟测角与人工速度 Offboard 验证](verification/2026-10-19-velocity-guidance.md)

- [2026-10-19 world 公共基础设施与目标删除回归](verification/2026-10-19-world-owned-infrastructure.md)

- [2026-10-24 Ctrl+C 退出验证](verification/2026-10-24-shutdown.md)：GitHub 基线、PTY/阶段矩阵、六组未解锁制导、依赖关闭崩溃栈。

- [真值可见执行与固定位置保持验证](verification/2026-10-25-visibility-hold.md)

- [2026-10-25 执行链路修正与分层验收](verification/2026-10-25-execution-chain.md)：统一 YAML、模型推力标定、发布历史与人工阶跃工具；区分参数读回和空中闭环结果。

- [PN 侧向优先与前向余量分配](design/pn_allocation.md)：暂时停用的新版候选、参数与诊断。
