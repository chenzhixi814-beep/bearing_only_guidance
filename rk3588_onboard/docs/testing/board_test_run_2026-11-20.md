# 2026-11-20 板载测试执行报告

本文按 [TEST_COMMANDS.md](../../TEST_COMMANDS.md) 逐项执行板端用例，记录结果和证据路径。会话编号统一使用 `-20261120d-01` 后缀。

## 环境

- 板卡：`root@192.168.1.164`，aarch64，`/dev/ttyS9` 921600 bit/s。
- 程序：`/root/rk3588_onboard/bin/onboard_runtime_aarch64`，SHA256 `6ed34f86629a3be4deb9aae7614e1ce43b8537ac8fabfccd297ef2c82553edd2`；旧程序备份在 `/root/rk3588_onboard/backups/`。
- 飞控：PX4（autopilot=12, type=2），`base_mode=29`，`armed=0`，`landed=on_ground`。
- hezi 视觉保持运行；control/vision 期间 UDP 12345 独占。
- 所有 control 会话 `flight_mode` 记录中 `armed=true` 与 `offboard=true` 均为 0 次。

## 结果总表

表中「表明正常的功能」列说明该用例通过后可以确认的软件能力；未列出的能力（有效目标跟踪、PX4 采用、飞行闭环）本轮未验证。

| 文档项 | 用例 | 结果 | 表明正常的功能 | 关键证据 |
|---|---|---|---|---|
| §2 | `control --help` | 通过 | 程序入口自检可用；帮助输出不打开串口，并正确说明发送许可与采样核实两个前置 | 退出 0，列出三个独立状态与发送前置 |
| §3.1 | `mavlink` 10 s / `time-telemetry` 60 s | 通过 | 串口识别 PX4、身份心跳收发、TIMESYNC + ODOMETRY 时间链路采集正常 | `px4_fresh=1`、`armed=0`；两段退出 0 |
| §3.2 | `run` 300 s | 通过 | 300 秒 ODOMETRY 连续接收、飞控时间到板端时间的动态映射、同步质量判定、消息间隔设置与退出恢复均正常 | 99.70 Hz、同步 100%、最长间隔 16.71 ms、恢复读回完整 |
| §3.3 | `vision` 严格 60 s | 通过 | hezi UDP 收包、协议校验、帧号/时间检查正常；近似采集时间拒绝规则生效 | 3001 帧全部 `approximate_time_not_enabled`，漏写 0 |
| §3.3 | `vision` 近似 60 s | 时间接纳通过，目标接纳证据不足 | 近似时间接纳开关正常（同一数据流严格拒绝、近似接纳）；有效目标处理未验证 | `eligible_observations` 0→3001；帧全部 `target_lost`（待机无目标） |
| §4.1 | `control` 300 s（hold + 许可 + 视觉） | 通过（本地写出层面） | 发送许可门控、逐周期发送决策、候选/终态审计、84 位置设定值编码与本地整帧写出、写后校验、100 ms 时效、停机取消均正常 | 14,297 帧 `complete+accepted`，0 写错误，0 漏写 |
| §4.2 | hold 30 s | 通过 | 无目标位置保持的候选产生、编码与持续写出链路正常 | 798 帧写出，0 错误 |
| §4.2 | no-hold 30 s | 通过 | 无目标且未开保持时正确不产生候选、不写出，并记录 `no_observation`；许可打开不等于写出 | `tx_enabled=true`，0 帧写出，原因 `no_observation` |
| §4.5 | 本机 CTest 回归 | 通过 | 无许可零写出、缺采样核实入口拒绝、断连/编码/停机终态、报告判定均符合预期 | 6/6 |
| §5.1 | 60 s 双路短烟测 | 通过 | `run` 与 `vision` 可并行、分别独占串口与 UDP，互不干扰；短窗口接收与恢复正常 | 双路退出 0；飞控 99.72 Hz、同步 100% |
| §5.2 | 900 s B02 | 通过 | 15 分钟飞控/视觉连续接收、时间映射、同步保持与结束恢复正常 | 报告结论「通过」：飞控 99.74 Hz、视觉 50.00 Hz、漏写 0 |
| §7 | 离线入口 | 通过 | 离线回放复用同一核心且与 Python oracle 一致；inspect/time-inspect/preview/time-preview 诊断入口可用 | replay 对 oracle 2,604 事件零差异；其余入口输出符合判据 |

## 明细

### §3.1 串口与时间链路

- 基础探测：`px4_fresh=1`，`RX HEARTBEAT ... armed=0`，退出 0。
- `time-telemetry` 60 s：退出 0，心跳与 ODOMETRY 持续新鲜。
- 证据：`artifacts/verification/time-telemetry-20261120d-01/`。

### §3.2 `run` 300 s

- 运行 300.011 s，退出 0；ODOMETRY 29,869 条，接收跨度 299.57 s，平均 99.70 Hz。
- 稳态窗口（第 20 s 起 280.011 s）：27,918 条，99.70 Hz；同步有效率 100%（27,918/27,918）；最长接收间隔 16.71 ms；样本年龄中位 4.95 ms、P95 7.55 ms、最大 11.55 ms。
- 恢复证据：`MANAGED id=331 known=1 dirty=0`，`RESULT stage=restore ack=0 interval_received=1`，无 `RESTORE_REQUIRED`。
- 证据：`artifacts/verification/run-20261120d-01/`。

### §3.3 `vision`

| 配置 | 会话 | 结果 |
|---|---|---|
| `vision_hezi_v1.json`（严格） | `vision-strict-20261120d-01` | datagrams 3001、protocol_valid 3001、逐帧 3001、`log_dropped=0`；3001 帧全部 `approximate_time_not_enabled`，`eligible_observations=0`，退出 0。拒绝规则生效。 |
| `vision_hezi_v1_approximate.json`（近似） | `vision-approx-20261120d-01` | datagrams 3001、protocol_valid 3001、逐帧 3001、`log_dropped=0`；`eligible_observations=3001`，帧原因全部 `target_lost`，退出 0。时间接纳通过；有效目标接纳因待机无目标记为证据不足。 |

证据：`artifacts/verification/vision-strict-20261120d-01/`、`vision-approx-20261120d-01/`。

### §4.1 `control` 300 s

- 退出 0，`log_dropped=0`；周期 15,001（约 50 Hz）。
- 发送决策：可发送候选 14,298；阻断原因 `sync_invalid` 685、`heartbeat_stale` 16、`odometry_stale` 1、`target_lost` 1（均为启动/待机阶段）。
- 写出：`complete + accepted` 14,297；停机 `cancelled/runtime_stopping` 1（tx 14,298，84 帧，`bytes_accepted=0`）；`partial`/`error`/写后拒绝 0。
- 计数：`sent_total = serial_total = control_tx_frames = 14,297 ≤ serial_tx_frames = 14,891`；`write_errors = partial_writes = deadline_misses = 0`。
- 时延（仅观测）：take→整帧写完 P50 0.082 ms、P95 0.125 ms、max 0.351 ms。
- 报告：`report_control.py --scope enabled` 结论「需复核」，唯一复核项为「保存的视觉帧全部无目标」；无「未通过」「证据不足」。
- 证据：`artifacts/verification/control-send-20261120d-01/`；报告 `artifacts/verification/reports-20261120d/control-send-20261120d-01-report.md`。

### §4.2 无目标保持对照

| 会话 | 配置 | 周期 | 写出 | 阻断原因 |
|---|---|---|---|---|
| `control-hold-20261120d-01` | `control_hold_bench.json` | 1501 | `complete+accepted` 798，`cancelled/runtime_stopping` 1，0 错误，`log_dropped=0` | 可发送 799；启动 `sync_invalid` 654、`heartbeat_stale` 48 |
| `control-no-hold-20261120d-01` | `control_dry_run.json` | 1500 | 0 帧；`control_tx_frames=0`；`tx_enabled=true` | `no_observation` 799；启动 `sync_invalid` 655、`heartbeat_stale` 46 |

两次均退出 0，串口仍发送心跳/TIMESYNC/间隔管理（`serial_tx_frames` 852/54）。

### §4.5 自动回归

`ctest -R '^(onboard_control_contract|serial_control_pipeline|serial_control_transport_fault|onboard_vision_control_pipeline|onboard_vision_control_report|onboard_control_report)$'`：**6/6 通过**，包含无许可零写出、缺采样核实拒绝、断连/编码/停机终态和报告判定。

### §5.1 60 s 短烟测

- 飞控 `smoke-20261120d-01-flight`：60.012 s，退出 0；稳态 40.012 s、3,990 条、99.72 Hz、同步 100%、最长间隔 17.15 ms；恢复读回完整。
- 视觉 `smoke-20261120d-01-vision`：datagrams 3001、protocol_valid 3001、逐帧 3001、`log_dropped=0`；严格配置下全部 `approximate_time_not_enabled`（预期），退出 0。
- 证据：`artifacts/verification/smoke-20261120d-01-flight/`、`smoke-20261120d-01-vision/`。

### §5.2 B02 900 s

`report_stability.py` 结论：**通过**。

- 飞控：900.02 s，稳态 99.74 Hz，同步有效率 100%，最长间隔 17.38 ms；重复时间戳 0、时间倒退 0、估计重置 0；恢复设置已读回确认。
- 视觉：50.00 Hz，datagrams/protocol_valid/逐帧均为 45,001，接收跨度 899.999 s，最长相邻间隔 21.70 ms，`log_dropped=0`。
- 待机无有效目标（`eligible_observations=0`），B02 只验证连续接收、时间映射和恢复。
- 证据：`artifacts/verification/b02-20261120d-01-flight/`、`b02-20261120d-01-vision/`；报告 `artifacts/verification/reports-20261120d/b02-20261120d-01-report.md`。

### §7 离线入口

| 入口 | 结果 |
|---|---|
| `replay` | 三组夹具（`math_estimator` 1464、`guidance` 575、`truth_guidance` 565 事件）与 Python oracle 逐事件一致，0 差异，退出 0 |
| `inspect` | `frames=45216`、`px4_system=1`，退出 0 |
| `time-inspect` | `type=summary`、`records=30159`，退出 0 |
| `preview` | 周期输出 `core_input_ready=false`、`physical_control_tx=0` |
| `time-preview` | `type=time_preview`、`records=30159` |

## 边界

- 本轮没有有效目标输入，所有写出来自无目标位置保持；未验证跟踪控制、姿态帧载荷或目标失视后的保持。
- 整帧写出只证明操作系统接受了字节；PX4 是否接收/采用、飞行闭环仍未验证。
- 全程未解锁、未进入 Offboard；运行时未发送解锁或切模式命令。
- B02 与 `run` 只验证接收、时间映射和恢复；视觉严格配置全部拒绝近似时间，是当前 hezi 数据流的实际状态。

## 证据归档

```text
rk3588_onboard/artifacts/verification/
├── time-telemetry-20261120d-01/
├── run-20261120d-01/
├── vision-strict-20261120d-01/
├── vision-approx-20261120d-01/
├── control-send-20261120d-01/
├── control-hold-20261120d-01/
├── control-no-hold-20261120d-01/
├── smoke-20261120d-01-flight/
├── smoke-20261120d-01-vision/
├── b02-20261120d-01-flight/
├── b02-20261120d-01-vision/
└── reports-20261120d/
    ├── control-send-20261120d-01-report.md
    └── b02-20261120d-01-report.md
```
