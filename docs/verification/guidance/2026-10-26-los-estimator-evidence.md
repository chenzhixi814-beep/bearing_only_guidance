> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# LOS 估计器验证证据

本目录为 2026-10-26 新实验，不覆盖历史实验记录。完整结论见[LOS 估计器报告](2026-10-26-los-estimator.md)。

- `pursuit_los/`、`pn_los/`：固定目标、约 5 秒加速度 Offboard 闭环。
- `loss-recovery/`：首次开启约束的失视/恢复试飞。
- `final-loss-recovery/`：补齐重复/缺流边界后复跑，保存状态转换采样时间。
- `pn_truth/`：真值闭环回归子集。
- `lifecycle-required/`、`lifecycle-optional/`：处理节点退出的必需/旁路策略。
- `initial-startup/`：首轮目标位置和 GCS 启动条件排查，未飞行，保留失败原因。

各试飞保存 result.json、launch.log、原约束 JSONL 和解析配置/推力参数摘录。未保存临时 PX4 rootfs、ULog、环境快照和缓存；完整飞行性能评估不在本次验收范围。闭环工具见 `bearing_only_guidance_sim/test/manual_los_flight.py`；只应在独占 SITL 中显式运行，会解锁、起飞、切入 Offboard 并请求降落。测试专用 COM_RC_IN_MODE=4、NAV_DLL_ACT=0 仅写入会话 rootfs，未改变项目默认策略。
