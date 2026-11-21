# 板载测试与日志判读

hezi 上电自动运行；测试保持其运行，不重复启动、不默认停止。

- [手动测试用例](manual_cases.md)：命令、前置条件、判读和结果模板。
- [日志字段手册](log_reference.md)：字段、用例编号及分析命令。
- [控制发送审计（2026-11-20）](control_tx_audit_2026-11-20.md)。
- [板载测试执行（2026-11-20）](board_test_run_2026-11-20.md)。
- [测试指令总表](../../TEST_COMMANDS.md)。

原始数据保留在 `artifacts/verification/`，不覆盖旧会话。B02 下载日志后执行 `tools/report_stability.py 飞控目录 视觉目录` 生成 `B02-report.md`；已有报告不覆盖，可用 `--output` 指定新文件。

串口 921600 的[手动更新与回退](upgrade_921600.md)。
