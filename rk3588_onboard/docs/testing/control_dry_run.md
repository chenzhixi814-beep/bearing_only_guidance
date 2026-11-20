# 新飞控：control 联合接收禁发测试

本用例验证同一个 control 进程的飞控状态接入、同步、视觉 UDP 接收和核心周期调度。室内 hezi 待机时，不验收有效目标时间匹配、跟踪制导或 PX4 执行控制。

## 配置和范围

配置为 [control_dry_run.json](../../config/control_dry_run.json)，其仿真相关参数已与 `guidance.yaml`/`camera_up.yaml`/`custom_drone.yaml` 对齐：tilt 10°、gain 6、closing_speed 100、closing_speed_gain 3、forward_accel_min 5、target_loss_hold_timeout 1 s、blend_weight 0；仍显式关闭 allow_unobserved_hold。它仍是仿真/台架夹具，不是实机标定，只用于本禁发诊断；不得把此文件作为启用控制发送的依据。truth=false，camera_tilt_rad=0.1745 rad（10°）是仿真相机安装角，不是实机安装角标定。现有视觉配置不改，暂行60ms不改。`control_hold_bench.json` 与仿真参数的唯一差异是显式打开 allow_unobserved_hold，用于无目标位置保持台架。对齐来源和验证记录见 [config_alignment_2026-11-19.md](config_alignment_2026-11-19.md)。

|设置|含义与生效|
|---|---|
|921600 bit/s|串口通信；本次命令启动生效|
|ODOMETRY 100 Hz|观测请求频率，不保证实际接收频率|
|核心50 Hz|编译时固定周期，不是控制发送频率|
|allow_unobserved_hold=false|控制策略，配置加载生效；无观测时不要求位置保持|
|不加 --enable-control-tx|控制发送关闭；身份心跳、同步与间隔交互仍发送|

## 手动执行

先确认旧 run、vision、control 都已结束：`pgrep -af '[o]nboard_runtime'`。保留 hezi，飞控未解锁。control 自己独占串口和视觉 UDP，不同时运行独立 vision 或 run。

用 Termius SFTP 将配置上传至 `/root/rk3588_onboard/configs/control_dry_run.json`。保留现有 vision_hezi_v1.json。会话目录须为新目录；重测时统一更换编号，不覆盖旧日志。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_dry_run.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/new-fc-control-dry-01 \
  --sample-verified --odometry-hz=100 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/new-fc-control-dry-01.console.log 2>&1
rc=$?
echo "$rc" > /root/rk3588_onboard/logs/new-fc-control-dry-01.exit
echo "control诊断结束，退出码：$rc"
```

另一个 SSH 窗口观察：

```sh
tail -n 10 -f /root/rk3588_onboard/logs/new-fc-control-dry-01/control.jsonl
```

## 判读及归档

- control.resolved.json：enable_control_tx=false、allow_unobserved_hold=false、sample_verified=true、strict_timesync_address=false；包含 vision 配置。
- control_cycle：tx_enabled=false，初始化完成后周期记录持续，input_age_ns/1000000 为飞控状态年龄（ms），要求不超过现有100ms门槛；核对实际周期和 skipped_cycles，不能只看配置50Hz。
- vision_summary：receive_hz约50，协议正确；待机允许 new_frames=0、eligible_observations=0，不要求 engaged=true 或 tracking。
- 初始化可能有 sync invalid、heartbeat stale；判读时区分初始化和稳定阶段。稳定阶段重复出现故障需复核。
- 不应有 control_sent；control_stop.result=0，退出码0，检查log_dropped。transport_event 中检查原间隔恢复和读回结果。
- 本用例没有有效视觉观测，不因周期正常就声称完成时间匹配或算法闭环。禁发也不能验证正常发送时的核心执行行为。

通过 SFTP 下载完整 new-fc-control-dry-01 文件夹及同级 console.log、exit。B02报告工具不适用于control日志；需单独分析。保留原始文件，不补造退出码。
