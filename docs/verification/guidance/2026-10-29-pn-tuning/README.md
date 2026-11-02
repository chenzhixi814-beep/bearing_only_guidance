> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PN 调参 campaign 产物（2026-10-29）

**状态：工具与协议已就绪，尚未执行调参飞行。** 本目录当前只有冻结的 campaign manifest 与本说明；
原始 trial、ULog 和生成模型写入 `experiment_data/pn_tuning_<date>/`，不纳入版本库。

- `campaign.json`：场景矩阵（P0/S10/S20/N10/N20）、接管容差、70/30 损失、参数网格、判决门限与工具哈希占位。
- 协议与命令：[PN 调参协议](../../../design/pn_tuning_protocol.md)。
- 工具：`scripts/vehicle_bounds.py`、`test/manual_los_flight.py`（移动目标/释放门/接管门控）、
  `scripts/analyze_tuning_campaign.py`；`truth_system.cpp` 增加 `/sim/target/release` 门。
- 下一步：先做 Phase 1 姿态响应与悬停门槛，再跑 Phase 2 律 A/B；baseline 后把 `d_ref/t_ref` 与
  `allowed_campaign_shas` 写入冻结 manifest，并在 `tool_hashes` 填入最终提交的 SHA-256。
- 未验证：移动目标闭环、视觉/噪声鲁棒性、实机飞行；本目录不构成飞行验收。
