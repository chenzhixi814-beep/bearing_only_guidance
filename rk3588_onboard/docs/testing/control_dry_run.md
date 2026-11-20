# 新飞控：control 联合台架（发送许可已开）

本用例验证同一个 control 进程的飞控状态接入、同步、视觉 UDP 接收、核心周期调度和本地设定值写出。室内 hezi 待机时，不验收有效目标时间匹配或 PX4 执行控制。

## 配置和范围

- [control_hold_bench.json](../../config/control_hold_bench.json)：`allow_unobserved_hold=true`，无视觉目标时也会产生位置保持写出，用于本台架。
- [control_dry_run.json](../../config/control_dry_run.json)：只差 `allow_unobserved_hold=false`，用于核对"无目标不写位置保持帧"。

两者都是仿真/台架夹具，不是实机标定；truth=false，camera_tilt_rad=0.1745 rad（10°）是仿真相机安装角。对齐来源见 [config_alignment_2026-11-19.md](config_alignment_2026-11-19.md)。

|设置|含义与生效|
|---|---|
|921600 bit/s|串口通信；本次命令启动生效|
|ODOMETRY 100 Hz|观测请求频率，不保证实际接收频率|
|核心50 Hz|编译时固定周期，不是实际写出频率|
|allow_unobserved_hold=true|控制策略，配置加载生效；无观测时允许位置保持|
|--enable-control-tx|授予本地设定值写出许可；实际写出由日志回答|
|--sample-verified|声明已核实采样语义；与许可同时为发送前置|

## 手动执行

先确认旧 run、vision、control 都已结束：`pgrep -af '[o]nboard_runtime'`。保留 hezi，飞控未解锁。control 自己独占串口和视觉 UDP，不同时运行独立 vision 或 run。

用 Termius SFTP 将配置上传至 `/root/rk3588_onboard/configs/control_hold_bench.json`。保留现有 vision_hezi_v1.json。会话目录须为新目录；重测时统一更换编号，不覆盖旧日志。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_hold_bench.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/new-fc-control-send-01 \
  --sample-verified --odometry-hz=100 --enable-control-tx \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/new-fc-control-send-01.console.log 2>&1
rc=$?
echo "$rc" > /root/rk3588_onboard/logs/new-fc-control-send-01.exit
echo "control台架结束，退出码：$rc"
```

另一个 SSH 窗口观察：

```sh
tail -n 10 -f /root/rk3588_onboard/logs/new-fc-control-send-01/control.jsonl
```

## 判读及归档

- `control.resolved.json`：`log_version=2`、`enable_control_tx=true`、`allow_unobserved_hold=true`、`sample_verified=true`、`strict_timesync_address=false`；包含 vision 配置。
- `control_cycle`：每个调度周期一条。`tx_block_reason=null` 表示有许可且产生候选；无目标保持阶段通常仍为 `null`。核对 `input_age_ns` 不超过 100 ms、`skipped_cycles` 和 `late_cycles`。
- `control_write`：`result=complete` 且 `post_write=accepted` 表示串口接受整帧；`bytes_accepted == frame_bytes`；无目标保持写出的是位置帧（84）。
- `control_sent`：按 `tx_id` 对应 `control_write`；`priming_only=false` 表示执行类写出。
- `control_ready`：启动就绪时间；启动阶段的心跳/同步/里程计故障与就绪后故障分开判读。
- `control_transport`：核对 `write_errors=0`、`partial_writes=0`、`deadline_misses=0`；`control_tx_frames <= serial_tx_frames`。
- `vision_summary`：receive_hz约50，协议正确；待机允许 new_frames=0、eligible_observations=0。
- 本用例没有有效视觉观测，因此 `attitudes`/姿态帧为零是预期；姿态帧由视觉 PTY 用例覆盖。周期正常不等于完成时间匹配或算法闭环。
- `control_stop.result=0`、退出码 0、`log_dropped=0`；`transport_event` 中检查原间隔恢复和读回结果。

通过 SFTP 下载完整 `new-fc-control-send-01` 文件夹及同级 console.log、exit。B02 报告工具不适用于 control 日志；使用 `report_control.py --scope enabled`。保留原始文件，不补造退出码。
