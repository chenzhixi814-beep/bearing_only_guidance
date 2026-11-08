# PX4 静态参数策略

2026-11-08 起姿态 tracking 不经过 PX4 加速度转换。删除动态 monitor、mapping_wait 和 ready 话题；MPC_ACC_DECOUPLE 在启动时固定请求 1，initial 精确读回，不随 Offboard/Land/Return 改写。

启动保留悬停推力、推力上下限、倾角、电机模型与 FD 请求/读回证据。姿态 tracking 固定 FD_FAIL_R/P=0；位置 holding 和 Land/Return 仍由 PX4 位置链执行。启动成功不能证明落地/返航行为通过，当前结果见[本轮报告](../verification/guidance/2026-11-08-pn-attitude.md)。旧动态策略的历史报告不作为本策略验收证据。
