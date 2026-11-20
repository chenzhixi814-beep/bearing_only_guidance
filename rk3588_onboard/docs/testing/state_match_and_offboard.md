# 统一状态匹配与未解锁位置保持台架

## 配置与生效

共享 StateBuffer 按同一采样括号插值姿态（SLERP）、NED位置（m）和NED速度（m/s），纳秒时间域，保留2秒，不外推；跨epoch或超过100ms的括号不匹配。LOS使用统一状态的姿态和速度。旧的独立姿态/速度输入接口仍兼容；ODOMETRY接口走统一缓存。位置或速度非有限时对应结果不可用。

[vision_hezi_v1_approximate.json](../../config/vision_hezi_v1_approximate.json) 显式允许协议声明的近似采集时间，不放宽有效位、帧号或100ms有效期。60ms是暂行时间约定，不代表曝光时间已独立校准。control_hold_bench.json只打开无目标保持，其余仿真相关参数与 control_dry_run.json 相同；它不是姿态推力飞行标定。历史归档中的板端文件名为 `vision_hezi_approximate.json`。

## A 厂家入口验收

先vision运行60秒。新图像帧号应递增；相同帧号对应改变时间会被same_frame_conflict拒绝。协议允许重复发送，但应保持帧号及时间一致。flags=0x0E表示无目标、时间有效且近似、完成时间有效。未修复帧号时，不绕过规则开展正式视觉匹配验收。

## B 匹配诊断（300秒，不发送）

先确认没有其他run/vision/control占用端口。hezi保持运行，飞控未解锁。上传配置至/root/rk3588_onboard/configs/；程序备份后替换固定入口，不启动并行副本。每次使用新目录编号。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
 /root/rk3588_onboard/configs/control_dry_run.json /dev/ttyS9 300 921600 \
 /root/rk3588_onboard/logs/state-match-01 --sample-verified --odometry-hz=100 \
 --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
 > /root/rk3588_onboard/logs/state-match-01.console.log 2>&1
rc=$?
echo "$rc" > /root/rk3588_onboard/logs/state-match-01.exit
```

control.jsonl中observation_match独立于目标有效性；记录采集时刻、括号时间、fraction、epoch、插值q/position/velocity。目标无效仍然只送失视状态，不伪造目标。启动20秒后合格新帧应匹配成功，比例0～1；若无有效括号则no_valid_bracket，不外推。不应出现control_sent。日志漏写时不能宣称逐帧完整。

## C 位置保持发送（300秒，未解锁）

使用上述命令，将配置改为control_hold_bench.json，会话改为hold-send-01，增加--enable-control-tx。发送需同时具备该许可与--sample-verified；许可不解锁、不切模式，实际写出由control_write回答。保持点从当前有效位置和航向锁存一次，不能随新里程计漂移。control_encoded包含目标、NED位置、航向rad、frame=1、mask=2552；control_write按tx_id记录最终帧、写结果和时延，control_sent引用同一tx_id。完整写出约50Hz，并不表示PX4执行。该会话的报告使用 `--scope enabled`。

在QGC MAVLink控制台先记录：

```sh
param show COM_OF_LOSS_T
param show COM_OBL_RC_ACT
listener vehicle_local_position 1
listener vehicle_status 1
```

本地位置必须有效；不修改估计器条件或失效参数以强行切换。发流超过1秒后检查：

```sh
listener offboard_control_mode 5
```

position应为true且时间持续更新。随后用户手动申请Offboard，再检查：

```sh
listener vehicle_status 1
listener trajectory_setpoint 5
```

检查实际模式及accepts_offboard_setpoints；trajectory_setpoint位置和航向应与板端一致。进入接受设定值模式之前该主题不更新不能直接判接收失败。未解锁切换被拒绝时保存原因，接收单独判读，模式采用记未完成；不解锁、不绕过检查。当前核心仅armed且Offboard才engaged，因此本测试不证明执行态闭环。

退出时先人工恢复原模式，再正常停止程序；检查控制停发、恢复间隔读回、退出0。故障锁存后按control_runtime.md人工重新准备，不能仅重连就宣称恢复。

## 日志与报告

SFTP下载完整会话目录及同级console.log和exit。电脑在仓库根目录运行：

```sh
# A/B 只接收会话（不授予发送许可）
python3 rk3588_onboard/tools/report_control.py 会话目录 --scope inhibited --output 新报告路径.md
# C 启用发送会话
python3 rk3588_onboard/tools/report_control.py 会话目录 --scope enabled --output 新报告路径.md
```

报告将 `observation_match` 计为 UDP 收包时的里程计括号检查。逐帧观察 `vision_frame.target_valid`，单独判读图像是否带有效目标。启用模式只审计本地编码/写出、发送间隔和故障记录，不证明 PX4 接收或采用。归档 60 秒会话的稳态匹配为 1,991/1,991，保存的 2,884 帧均为无目标。60 秒和 300 秒会话的日志均有漏写，退出记录缺少独立编码和写出总数，禁发证据判为不足。[归档复算](offline_report_verification_2026-11-19.md)

报告不会覆盖旧文件。PX4端listener证据另存文本，与会话一同归档；程序报告不能自行证明PX4采用。独立离线复核应以同段原始ODOMETRY重算括号和插值结果。正式测试应保留完整帧号、有效位和时间类型证据。
