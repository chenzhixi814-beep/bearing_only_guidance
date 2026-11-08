# 本次 QGC 自动调参失败诊断

来源：运行中的会话 `data/sessions/2026-11-06-11-55-55-869984-lazzy-1234667`，ULog `px4_rootfs/log/2026-11-06/02_56_13.ulg`。只读复制到 `data/analysis/2026-11-06-autotune/flight-snapshot.ulg` 后分析；快照末尾可能不完整，但此次自动调参的状态序列完整。没有停止会话、修改参数或重新触发调参。

## 直接失败原因

本机 `mc_autotune_attitude_control.cpp` 在 yaw 状态要求五个模型参数方差都小于50，并已运行超过5秒，才能进入 yaw_pause；任一辨识状态持续超过20秒则失败。时间均为仿真 HRT 秒，不是墙钟时间。

| 状态 | 首次记录时间，s | 结果 |
|---|---:|---|
| INIT | 438.200 | 初始化 |
| ROLL | 442.256 | 447.352进入ROLL_PAUSE，辨识通过 |
| PITCH | 449.432 | 454.528进入PITCH_PAUSE，辨识通过 |
| YAW | 456.608 | 未进入YAW_PAUSE |
| FAIL | 476.680 | yaw约20.072 s后失败 |
| IDLE | 478.760 | 结束流程 |

FAIL时五个方差约 `[592.09, 593.40, 10.16, 41.42, 22.06]`，前两项仍高于50。状态未经过VERIFICATION/APPLY/TEST，所以不是新参数闭环试飞失败。

## 同期证据与排除范围

取456.608～476.680 s：

- nav_state恒为2（Altitude），arming_state恒为2（ARMED），没有切模式。
- manual_control_setpoint的roll、pitch、yaw均为0；代码检查的roll/pitch干预门限为0.05，因此没有该类手动中断证据。
- 已记录四个电机归一化命令范围约0.112～0.216，均未触及0/1；分配器101个记录均 torque_setpoint_achieved=true，四个实际电机的actuator_saturation均为0。未启用输出通道的饱和标志不用于判断四旋翼饱和。
- 总yaw目标范围约−51.07～+51.36 deg/s，实际PX4反馈约−55.95～+56.11 deg/s；激励不是完全没有让yaw运动。只凭幅度不能判断动态辨识是否充分。
- MC_AT_SYSID_AMP=0.7，MC_AT_APPLY=1。本次没有进入等待上锁应用或应用状态；日志快照中没有自动调参开始之后的PID参数更新。roll/pitch辨识通过不等于其候选增益已保存。

这组证据确认的是**yaw模型辨识未收敛而超时**，不是模型不收敛的唯一物理根因。候选包括当前yaw动态/滤波与辨识激励的匹配程度、数据有效信息量、已有闭环振荡等。不能只根据FAILED文字就归因于P太大、推力饱和或激励太弱，也不应通过放宽收敛门限强行通过。

## 下一步

保留当前已稳定的roll/pitch。先按现有角速率调参协议，用yaw正负20 deg/s、保持1秒再回中的重复工况，处理当前回中振荡；以实际目标、反馈、真值和饱和记录评价。若继续研究自动调参，先记录当前yaw K/P/I/D及MC_YAW_TQ_CUTOFF、辨识幅值等快照，一次只改一个因素后比较收敛方差。现有yaw已发生明显运动，不直接套用“增加激励”的泛化建议。

PX4官方也要求自动调参前已有足够稳定的基础控制；自动辨识失败可退回手动调参：[Multicopter Auto-Tuning](https://docs.px4.io/v1.17/en/config/autotune_mc)。本次QGC自动调参实际处于Altitude，姿态环参与，不能与之前纯ACRO角速率试验混为同一工况。

原始日志及本地快照仅供复现，报告需保留；本轮未修改飞控控制参数、未提交或推送。

## 已辨识的roll/pitch候选参数

详见 [候选值JSON](roll-pitch-candidates.json)。QGC参数页读取的是当前生效参数，不是失败流程中尚未应用的候选结果。可以在PJ加载日志副本ULog，选择autotune_attitude_control_status，查看state=3（roll）和6（pitch）结束前的kc/ki/kd/att_p。

本版本copyGains先保存上一轮的_kid，再重新计算并发布当轮状态，因此复原内部保存的候选采用进入PAUSE之前的最后一个active记录：roll为447.248 s，pitch为454.424 s。PAUSE里的重新计算值略有不同，不应宣称它们就是精确的内部缓存。按源码转换为parallel形式：K=1，P=kc，I=kc×ki，D=kc×kd；姿态P=att_p。

| 参数 | Roll | Pitch |
|---|---:|---:|
| MC_*RATE_K | 1 | 1 |
| MC_*RATE_P | 0.0709301 | 0.0708887 |
| MC_*RATE_I | 0.0957000 | 0.0956768 |
| MC_*RATE_D | 0.00140312 | 0.00140283 |
| MC_ROLL_P / MC_PITCH_P | 6.5 | 6.5 |

这些候选没有经过本轮完整自动流程的最终校验、应用或飞行验收；本次仅提取供查看，未写入飞控。注意kc不是直接写到MC_*RATE_K，ki/kd也不是可直接抄入QGC的I/D数值。
