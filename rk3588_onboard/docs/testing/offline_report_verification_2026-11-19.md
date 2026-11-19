# 2026-11-19 离线报告复算

本轮使用既有归档在电脑上运行报告和回归测试。验证范围为禁发证据、收包匹配数据一致性和遥测健康统计。

|会话|报告结论|归档复算|
|---|---|---|
|[60 秒禁发原始会话](../../artifacts/verification/state-match-20261117/state-match-log-batch-20261117-01/)|证据不足|启动 20 秒后收包匹配 1,991/1,991，保存的 2,884 个视觉帧全部无目标。2,286 条匹配可复算，均一致。编码和整帧写出各保存 0 条，退出摘要报告漏写 108 条，独立总数未知。|
|[300 秒禁发原始会话](../../artifacts/verification/state-match-20261117/state-match-20261117-01/)|证据不足|启动 20 秒后收包匹配 13,939/13,942，保存的 14,113 个视觉帧全部无目标。14,183 条匹配可复算，均一致，另有 2 条缺少原始样本。编码和整帧写出各保存 0 条，退出摘要报告漏写 837 条，独立总数未知。|
|[900 秒 B02 原始归档](../../artifacts/verification/manual-01/)|未通过|稳态里程计接收 99.42 Hz，同步有效率 98.18%，检查通过 85,899/87,490（98.18%）。通过检查的样本接收年龄中位数 7.28 ms，P95 10.02 ms。同步失效段持续 4.993 s 和 10.992 s。|

900 秒归档在板端单调时间 562.113 s 记录的 RTT 为 16.57 ms，低于 20 ms 门槛。以上一个接受响应的偏移和漂移预测本次偏移，观测值减预测值约为 −6.74 ms。归档的响应与连续性段变化支持残差越界这一推断，触发原因属于历史复算推断。[同步原始记录](../../artifacts/verification/manual-01/manual-01-flight/events.log)

发送配置以各 control 目录的 `control.resolved.json` 为准，退出码取同名 `.exit`。历史会话使用的构建仍需当次身份记录关联。11 月 18 日核验的是当时盘上的程序及清单。[构建身份核验](deployment_identity_20261118.md)

保留原始归档、解析配置和退出记录。下列报告和输入哈希仅用于复算，与原始归档同在 Git 忽略目录。

- [60 秒报告](../../artifacts/verification/offline-report-20261119-tiAGYx/control-60s.md)
- [300 秒报告](../../artifacts/verification/offline-report-20261119-tiAGYx/control-300s.md)
- [900 秒 B02 报告](../../artifacts/verification/offline-report-20261119-tiAGYx/B02-900s.md)
- [输入 SHA256](../../artifacts/verification/offline-report-20261119-tiAGYx/inputs.sha256)
