# 板载证据索引

本页说明当前声明分别由哪份文档支撑，以及原始证据是否还在工作区。原始日志被 Git 忽略；上一轮清理后，部分历史目录已不可恢复。

本目录的 6 份审计参考文档早于滚动 24 小时窗口，属于板载安全/部署追溯的显式例外；它们不是新的实验结论，状态以 2026-11-20 报告为准。

## 当前证据

| 声明 | 现行文档 | 原始证据状态 |
|---|---|---|
| 2026-11-20 实机台架：串口 921600、PX4 识别、300 s control、900 s B02 通过 | [board_test_run_2026-11-20.md](testing/board_test_run_2026-11-20.md) | `artifacts/verification/*20261120d*` 仍在本地（Git 忽略） |
| control 发送审计（本地写出，不证明 PX4 采用） | [control_tx_audit_2026-11-20.md](testing/control_tx_audit_2026-11-20.md) | 同上 |
| 时间同步阈值、ODOMETRY 年龄、心跳与锁存机制 | [time_sync.md](time_sync.md)、[control_runtime.md](control_runtime.md)、[test_summary_2026-11-16.md](test_summary_2026-11-16.md) | 2026-11-16 汇总保留；`artifacts/logs/time-sync-*` 未保留 |
| 部署身份与哈希链 | [testing/deployment_identity_20261118.md](testing/deployment_identity_20261118.md) | `artifacts/verification/read-only-20261118-*` 未保留 |
| 代码审查：延迟 SET ACK、TIMESYNC int64 溢出 | [code_review_2026-11-14.md](code_review_2026-11-14.md) | `artifacts/logs/review-20261114` 未保留 |
| 板端配置与仿真名义值对齐 | [testing/config_alignment_2026-11-19.md](testing/config_alignment_2026-11-19.md) | 配置 JSON 仍在仓库 |
| 风险登记与上飞门槛 | [risk_register.md](risk_register.md) | 结论来自源码与历史日志；原文在 Git 历史 |
| 当前二进制与源码哈希 | [artifacts/build/runtime-provenance.json](../artifacts/build/runtime-provenance.json) | 2026-11-21 重建：ARM64 SHA256 `76b4399ae311b03057a97082716184f13eab65be6d9ff1c3030e112bdfb5fc35`；58 个源码和 1477 个依赖文件哈希匹配。`board_test_run_2026-11-20` 中的 `6ed34f86…` 是 11-20 历史程序 |

## 已移除但可从 Git 恢复

以下文档不在当前工作区，内容仍可从 `96518e8` 读取：

```bash
git show 96518e8:rk3588_onboard/docs/<path>
```

- `runtime_logic_and_risk_review_2026-11-19.md`（完整风险评审，770 行）
- `runtime_verification_2026-11-13.md`
- `telemetry_verification_2026-11-13.md`
- `hezi_v002_uart_verification_2026-11-16.md`
- `time_sync_hezi_v002_verification_2026-11-16.md`
- `vision_interface_verification_2026-11-16.md`
- `vision_standby_check_2026-11-16.md`
- `control_runtime_verification_2026-11-16.md`
- `unified_runtime_verification.md`
- `testing/board_test_commands_2026-11-19.md`（已被 `TEST_COMMANDS.md` 取代）
- `testing/offline_evidence_loop_verification_2026-11-19.md`
- `testing/offline_report_verification_2026-11-19.md`

## 不可恢复

以下路径曾由被删文档引用，但原始文件不在 Git，也不在当前工作区：

- `artifacts/logs/time-sync-20261114/`
- `artifacts/logs/review-20261114/`
- `artifacts/verification/read-only-20261118-*`
- `artifacts/verification/state-match-20261117/`
- `artifacts/verification/control-diagnostic-20261117/`
- `artifacts/verification/baud-921600-20261117/`
- `artifacts/packages/time-sync-verified-20261114/`

如果外部备份仍存在，应单独归档；不要把 Markdown 恢复误认为原始日志已恢复。
