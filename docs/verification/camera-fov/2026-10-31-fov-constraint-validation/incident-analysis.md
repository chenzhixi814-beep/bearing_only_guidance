> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-31 FOV-on 执行异常分析

数据：data/sessions/2026-10-31-04-22-46-668182-lazzy-1492171（on）与 04-25-54-790609-lazzy-1506478（off）。MCAP 中 /sim/guidance/constraints 离线解码。脚本及统计保存在 data/analysis/。

两次 resolved 制导配置除 FOV 开关和生成模型路径外一致，目标配置一致；人工接管初态尚未证明严格一致。方法均为 pn_truth，PI 开启，不是 pn_los。

## 证据

On：711 条执行阶段诊断中，158 tracking；391 holding/nominal，142 holding/tracking final constraints failed；20 mapping_wait。142 条 holding 最终复核失败全部有负 jerk 余量，其中一条还违反 bottom。391 条 nominal 保持不能仅从 reason 推断原因，应参考 execution_reason 和实际可见性。

Off：1209 条中 1171 tracking、38 mapping_wait，没有 holding。521 条 tracking 显式经过 command change limited。

On 的首个记录到的最终失败样本：控制时间 131.720 s，dt=0.016 s，jerk_max=50 m/s³，所以允许加速度变化 0.8 m/s²；jerk 余量 -2.40438866 m/s²，表示请求变化约 3.2044 m/s²。目标实际可见且 margin_ok，最终预测的四个图像边界也均为正。该周期不是目标先失视导致保持，而是最终指令变化超限导致保持。

## 因果解释与边界

选择器先限制制导参考；PI 随后改动加速度。On 对改后的指令重新复核，超出 jerk 则拒绝并保持；Off 会在发布前限制指令变化，因此继续 tracking。保持又清空 PI 控制与 selector 历史，可造成下一次恢复阶跃并再次拒绝。记录支持最终拒绝是主要执行阻碍；尚不能仅由现有字段区分每次 PI 比例、积分、反馈匹配及周期抖动的贡献。

此次不绕过最终视场检查、不放宽 jerk、不关闭 PI；仅增加 tracking_proposal（最终复核前指令、上一指令、参考、dt）和 tracking_before_hold（PI 原诊断快照）。原 acceleration_tracking 字段保留原有保持后状态，避免破坏消费者。MCAP 的 constraints 消息自动包含新增字段。

## 下一次手动复现

构建并 source 后，新会话 record_data:=true，保持本次配置和接管方式，先低速复现 FOV-on。出现 tracking/holding 抖动后及时人工退出 Offboard，正常结束会话。保留完整目录，不清空。无需故意失视或修改增益。新增字段用于确定应如何协调 PI 修正和最终变化限制；不得在 FOV 最终检查后直接裁剪指令。

统计按消息周期计数，不是独立事故次数；两次观察时长不同，不能直接拿总样本数比较成功率。本分析不是实机安全验收，也未证明全部保持周期都由同一个原因造成。

## 后续会话 04-39-54：PI 中间量确认与局部修复

该次确为 pn_truth、FOV-on。执行诊断 1493 条：116 tracking、93 最终复核拒绝 holding、1235 actual target lost holding、49 mapping_wait。94 条最终失败诊断全部 jerk 为负（含一条 mapping_wait），两条同时 top 为负。状态转换 246 次，采样区间 51.56–86.34 仿真秒，含不同阶段，不能当固定振荡频率。

51.56 s 发布 a_D≈-20；51.58 s 反馈 a_D≈0.0233，PI 修正≈-3.2037，提案 a_D≈-23.2037。dt=.02，允许变化1，实际变化3.2037，拒绝后进入位置保持；51.60 s 又 tracking；51.62 s 再拒绝。此时图像余量充足。证明起始抖动有明确的控制接口往返切换原因，并非纯粹机体增益问题。

修复：仅在 FOV-on 的 PI 路径，对 PI 输出复用 limit_command_change 后再进行完整 verify；任何 FOV、推力、倾角等复核仍失败就保持，不在最终验证后裁剪。PI commit 继续使用实际发布量做反算。新增 change_limited_command 字段。不修改配置、增益、制导公式或 jerk 阈值。

验证：106 个加速度跟踪与执行映射测试通过，包含连续12周期大PI误差仍受变化限制的回归，以及收窄视场后最终不可行仍保持的测试。工作区构建通过；未飞行验证。仍存在过靶后的真实失视/保持，不能承诺本修复消除所有抖动或完成动态FOV保证。

## 关闭 PI 后 04-59-31 会话

resolved：FOV=true，PI enabled=false，align_yaw_to_target=true，pn_truth。完整执行诊断：771 tracking；1358 actual target lost holding；265 waiting for first visibility holding；2 solver deadline holding；68 mapping_wait。没有 tracking final constraints failed。

接近初段目标位于正上方，水平偏差为厘米量级，但航向仍由 atan2(east,north) 计算，水平LOS阈值仅1e-6。32.96–36 s tracking 航向指令累计最短角变化约4.743 rad（包含保持前后变化，非实际机体角变化），横向加速度最大约0.7184 m/s²。33.06 s 名义 yaw 变化余量 -0.3715 rad，候选求解超时后进入 holding，33.08 s 再 tracking。因此近竖直 LOS 的航向不适定是独立于 PI 的剩余问题。

首次 actual target lost 在36.70 s，COM距离0.1636 m，实际上升速度27.91 m/s，朝上光心投影深度为负。光心相对COM有杆臂，故COM尚略低于目标也可能已经失视。保持点为PX4 local NED [−0.06860,0.01602,−199.08545]，不是世界真值坐标，不能直接将其当世界高度精确比较。此后近距穿越、制动、再见恢复与早期接口抖动应分开评价。

下一轮最小实验建议：仅将 align_yaw_to_target 改 false，保持PI关闭/FOV开启，复用现有首次Offboard航向锁存。无需新增近竖直航向状态机。结果不能解决高速过靶任务终止与制动问题。此次仅诊断，不改生产配置。
