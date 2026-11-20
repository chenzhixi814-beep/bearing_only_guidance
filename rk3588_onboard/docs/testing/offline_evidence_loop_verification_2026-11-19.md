# 2026-11-19 板载离线证据链验证

## 范围

本轮在开发电脑上完成，使用既有归档、PTY 模拟串口/视觉和合成日志；**没有连接板卡、没有部署、没有运行 SITL 或实机飞行**。本轮只改日志字段、离线报告和测试，不改共享核心、控制律、状态机、时间链或发送门控。

## 运行时日志字段

- `control_stop` 新增 `encoded_total`、`serial_total`、`sent_total`、`priming_total`，由退出摘要写入，计数独立于异步队列。`serial_total` 在完整帧写入串口 fd 后计数，包含写完后因过期、状态连续性或锁存被拒绝的帧；`sent_total`/`priming_total` 只统计通过写后检查的帧。`serial_total` 只证明本地 `write()` 完成，不证明 PX4 接收或采用。
- `control_cycle` 新增 `display_reason`、`estimator_status`、`estimate_forwarded`、`observation_stamp`、`los_valid`、`rate_valid`、`velocity_valid`；`reason` 保持共享核心原文。
- `observation_match` 新增 `phase="udp_receive"`、`target_valid`。

## 验证结果

| 项目 | 结果 |
|---|---|
| 本机构建 + 全量 CTest | 21/21 通过，总耗时 324.31 s |
| 报告回归 | control 28 项 + stability 4 项，共 32 项通过 |
| PTY 控制链路 | 禁发 `serial_total=0`、启用 `serial_total=101` 且与 `sent_total` 一致；`control_stop` 总数与逐条记录一致（允许漏写下界） |
| C++ 写后拒绝 | 模拟完整写出回调后因锁存/过期被拒绝：`serial_total=60`、`sent_total=59` |
| 视觉控制链路 | priming、人工接管、tracking、失视保持、观测超时、间隔恢复通过；`observation_match.phase/target_valid` 和估计器状态已断言 |
| 60 s 禁发归档 | 结论仍“证据不足”（108 漏写、无 totals）；新增显示核心状态 `preview`、故障记录和显示原因；`serial_total` 显示未知 |
| 300 s 禁发归档 | 结论仍“证据不足”（837 漏写、无 totals、2 缺样本）；新增故障记录可见 |
| 900 s B02 归档 | 仍“未通过”；99.42 Hz、同步有效率 98.18%、失效段 4.993 s/10.992 s 不变 |
| 启用模式 PTY 报告 | `--scope enabled` 可审计本地编码/写出；测试 harness 未保存 `.exit` 且会话含锁存故障，因此判“证据不足/需复核”，不是飞行采用证据 |

## 历史报告口径

- 60 s/300 s 旧日志没有独立总数，逐条计数只是下界；继续判“证据不足”是正确的，没有补造 totals。旧日志也没有 `serial_total`，报告显示未知，不推断实际整帧写出数。
- 旧日志的 `display_reason` 不存在，报告回退显示 `reason`（核心原文）；因此仍能看到历史“ready: switch to Offboard”文本，但同页已显示 `tx_enabled`、核心状态和故障记录，不再把它当成发送许可。
- B02 的同步/年龄/失效段统计沿用既有 `analyze_time.py`/`report_stability.py`；本轮没有改这些指标。

## 日志漏写观察

新运行的 PTY 会话 `control_stop.log_dropped` 为 0～6 条（队列满均为 0）；历史同类会话为 1～5 条。逐条日志存在漏写。`control_stop` 可提供编码总数、串口整帧写出总数及通过写后检查的写出计数；逐条记录仍是下界。

## 构建产物

- ARM64 静态程序：`rk3588_onboard/artifacts/build/onboard_runtime_aarch64`
- SHA256：`4c18b0359236b53f3cb2099b5584f46944a1070ad1caa96ab45cd5c964ffc2c8`
- 本机测试程序：`rk3588_onboard/artifacts/build/runtime/onboard_runtime`

## 边界

本报告只证明日志字段、离线报告判定和本机/PTY 回归；`serial_total` 是本地串口整帧写出计数，不证明 PX4 接收/采用，也不证明实机有效目标、故障注入飞行效果或飞行闭环。实机配置、PX4 有效性、视觉视场门控、20 Hz→100 Hz 和飞行验收仍未做。
