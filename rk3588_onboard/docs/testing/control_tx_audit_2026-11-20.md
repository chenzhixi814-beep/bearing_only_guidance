# 2026-11-20 control 发送审计与测试口径

## 变更

`control` 的发送判定不变：打开串口不等于发送；`--enable-control-tx` 是显式发送许可，`--sample-verified` 是硬前置。测试计划不再单独安排"禁发测试"，台架和自动测试统一打开串口并授予许可，实际是否写出由 `control.jsonl` 回答。

三个独立状态：

1. 串口是否打开；
2. 是否授予控制设定值发送许可；
3. 该调度周期是否具备发送条件（`control_cycle.tx_block_reason`）。

## 日志

`control.resolved.json` 增加 `log_version=2`。新增记录：

- `control_cycle`：每周期一条，`cycle_id`、`tx_id`（有候选时）、`tx_block_reason`、链路/估计器/发送队列状态。
- `control_candidate`：候选在最终组帧前结束的终态（`expired`、`encoding_error`、`framing_error`、`overwritten`、`cleared_no_output`、`fault_cleared`、`reset`）。
- `control_write`：最终组帧后的终态（`complete`/`partial`/`error`/`cancelled`）、`bytes_accepted`、`errno`、最终载荷、`post_write`、时延。
- `control_ready`：首次就绪时间，用于区分启动等待与就绪后故障。
- `control_transport`：每秒串口侧计数；`control_stop` 增加 `control_tx_frames`/`serial_tx_frames`。

计数关系：`sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。

## 验证（本机）

- 完整 22 项 CTest 通过。
- `serial_control_pipeline`：位置 PTY，许可与无许可两种场景；逐帧比对抓帧与 `control_write` 载荷；无许可零写出且 `tx_block_reason=tx_disabled`；缺少 `--sample-verified` 时入口拒绝且不创建会话。
- `onboard_control_contract`：候选过期、system 不匹配保留、权限阻断、候选终态与计数关系。
- `onboard_vision_control_pipeline`：82 帧 `attitude`/`thrust` 与 84 帧 `coordinate_frame` 载荷记录；保留失视和停供回归。
- `onboard_vision_control_report`：稳定视觉会话（无故障注入、无日志漏写）跑通 `report_control.py --scope enabled`，报告正文为「启用发送本地证据检查通过」。
- `onboard_control_report`：v2 启动阶段 `sync invalid` 不计复核、就绪后同一原因计入复核；`cancelled` 按原因判定；载荷矛盾判「未通过」。

## 设备与边界

本轮未部署板卡、未连接飞控。整帧写出只证明操作系统接受了字节；PX4 接收、采用和飞行闭环需要各自的证据。旧会话（`log_version` 缺失或 1）仍可用 `--scope inhibited` 复查，新字段显示「未记录」。
