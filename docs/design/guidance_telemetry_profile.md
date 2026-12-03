# 跟踪控制遥测 profile 与状态依赖拆分

> 历史记录。当前板载程序的串口诊断入口见[完整通信检测](../../rk3588_onboard/TEST_COMMANDS.md#mavlink-check)。

## 状态接口

`Guidance::tracking(TrackingState)` 接收采样时间（ns，与 tick 同域）、三轴 NED 速度（m/s）、NED 航向（rad）、有效标志和估计器连续性计数。`Guidance::hold_position(HoldState)` 接收独立采样时间、局部 NED 位置（m）、航向、有效标志和连续性计数。两个新类型默认无效，向量和航向默认 NaN；调用者不得把未知采样时间、有效性或重置计数补为已知。重置计数的固定顺序仍为 xy、z、vxy、vz、heading。

正常 LOS 跟踪使用观测时刻速度计算接近速度 `v_observation · los`，使用当前速度进行原 PN 加速度分配。两者独立检查，100 ms 时效不变。跟踪不读取保持位置缓存。LOS、姿态、航向、实际控制模式和速度的原有检查仍保留。真值模式仍使用同步快照。

目标丢失时，在原 3 s 宽限内重复最后成功发布的姿态与推力；不刷新最后有效 LOS 时间。宽限后检查保持位置缓存的最新样本（不回找更早的有效位置），要求位置、航向有效、有限且不超过 100 ms，然后一次锁存目标。之后每周期仍检查当前保持位置有效性和时效，保持目标本身不随本机移动。无可用保持位置则故障，不生成占位目标。保持过程不要求跟踪运动状态持续更新。

位置或运动状态的已知重置计数变化、时间倒退继续全局失效；即使当前在跟踪，也不能忽略保持状态报告的重置。故障解除仍要求实际离开 Offboard，且用户不再请求 Offboard。

兼容入口 `position(LocalState)` 按原字段分发至两个新入口。旧完整有效输入的冻结数学/跟踪控制参考不变。ROS 回调、板端适配器和 JSON 事件回放均支持拆分入口。回放新增 `tracking` 与 `hold_position` 事件，字段分别为 `stamp, velocity/position, heading, valid, reset_counters`，旧 `local` 事件继续可用。板端缺位置有效性时只令保持无效；时间、速度有效性、航向、重置元数据未知时仍拒绝完整适配，标准 MAVLink 本身不会凭空获得这些元数据。

代码入口：[核心](../../bearing_only_guidance_core/src/guidance.cpp)、[接口](../../bearing_only_guidance_core/include/bearing_only_guidance_core/guidance.hpp)、[板端适配](../../rk3588_onboard/include/rk3588_onboard/core_adapter.hpp)、[ROS 适配](../../bearing_only_guidance_sim/src/core_nodes.cpp)。

## 串口与消息配置

|参数|类别、单位、参考|唯一来源与生效|
|---|---|---|
|SER_TEL1_BAUD=460800|通信 bit/s，8N1，无硬件/软件流控|PX4 保存、重启；命令行波特率须一致|
|MAV_0_RATE=12000|通信 B/s，该链路各流共享|PX4 保存、重启，按设备确认映射|
|31：100 Hz|观测，Hamilton wxyz，FRD→NED；角速度 rad/s|`telemetry.h` 跟踪控制 profile，临时 SET_MESSAGE_INTERVAL|
|32：50 Hz|观测，NED，m / m/s，局部估计器原点|同一 profile，不删字段|
|1、245、111：1 Hz|健康、落地、同步诊断，不作为位置有效性|同一 profile；同步原质量阈值不变|
|心跳|身份、模式状态|PX4 原频率；板端 1 Hz|
|控制台 1 Hz|显示|不是采样或接收频率|

`guidance-telemetry device seconds baud new_session_directory [managed_ids_file]` 为显式新命令；原心跳、telemetry 和 telemetry-readback 命令保留。旧波特率 57600、115200 仍可用，新增 460800。打开后独立读回 termios 波特率及流控标志，失败则关闭并报错。

先用 QGC `mavlink status` 与参数确认 TELEM1 设备，不能根据 instance 编号推断参数组。`managed_ids_file` 为此设备 `mavlink status streams` 周期流消息 ID，每项一个十进制数。未收到但已配置的周期流也应纳入清单。程序另外合并前 10 秒收到的本飞控消息；仅靠被动采样不能证明发现全部低频/暂时无数据流。转发来源单独记录，不纳入流管理。心跳、参数/任务/命令响应、STATUSTEXT、事件、已知按需流受到保护；它们不能通过清单传入关闭。不同消息共享同一个流或非标准服务时，应先核对实现。

每项先 GET(510)，必须取得接受 ACK、非零且可由 float 精确表示的原间隔，再 SET(511)。原间隔 -1 表示关闭，可以精确恢复。高频仅保留 31/32，低频保留 1/245/111，其余受管理流请求 -1。未知/拒绝/超时跳过并保留 CSV 原响应。成功与失败均记录逐项请求/结果。SET 发出前标记可能生效，包括部分写入及 ACK 丢失；退出时完成已排队帧，再逐项恢复。恢复期限随管理项数增长，每项预留 ACK 时间。断开或恢复失败输出 `RESTORE_REQUIRED` 且退出非零。ACK 接受仅表示命令被接受，不能代替独立读回。

从退出会话 `MANAGED id=...` 生成完整 ID 文件，用 `guidance-readback` 加该文件独立查询，包含之前关闭而不再能通过收包发现的流。对照原 `original` 值和新查询结果；所有实际修改项都必须覆盖。SIGKILL/断电不能保证恢复，保留原始清单和日志以人工恢复。

## 未解锁采集与验收

先检查 `/proc/*/fd` 无 ttyS9 占用，不停止用户会话。保持 hezi/看护停止，不发送控制。示例（板端，目录必须新建）：

```sh
./mavlink_probe_aarch64 guidance-telemetry /dev/ttyS9 450 460800 /root/rk3588_onboard/logs/RUN/continuous ./telem1-ids.txt
./mavlink_probe_aarch64 guidance-readback /dev/ttyS9 120 460800 /root/rk3588_onboard/logs/RUN/readback ./managed-ids.txt
```

拉回 rx.bin、CSV、events 和控制台，复制同构建的 crc-extra.json。运行 `analyze.py SESSION`。`PROFILE_READY` 后首个完整 300 s 窗口用于验收：31 实收及生产时间独立推进至少 90 Hz，32 至少 45 Hz；新样本 P95 间隔分别 ≤20/40 ms，最大间隔（含窗口边界）≤100 ms。重复生产时间戳不算新样本，时间回退单独报告，不降低核心阈值。分析器还给出 TIMESYNC 接受/有效次数，以及同步有效时由原始生产时间推算的数据年龄；同步不稳定时年龄覆盖率下降，不能声称核心输入已可用。

线路理论容量为 460800/10=46080 B/s；12000 B/s 是共享发送预算；配置频率、实收频率、新样本频率和核心输入可用性必须分开报告。先用 uORB 确认源更新率，不自动调整估计器。保存开始、运行中、结束前的 QGC status/streams 快照。连续测试结束后再做断开/重连及恢复测试。

未达验收目标或恢复失败时恢复已验证 57600、4000 B/s：QGC 设置两参数、`param save`、用户重启，按设备核对运行配置；板端使用备份探针和 57600。不得自动尝试其他档位或放宽同步阈值。通信验收不等同估计器有效性契约、解锁启动或飞行闭环验收。
