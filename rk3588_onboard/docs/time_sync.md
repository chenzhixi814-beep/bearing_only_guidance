# 飞控采样时间与 RK3588 动态时间同步

本页说明时间链路；run/time-*诊断不发控制。当前统一程序固定在 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，配置/会话用configs/logs；旧time_sync/releases布局属于历史。v1视觉接口已接入，实际控制由显式启用的control负责。[2026-11-16并行同步检查](time_sync_hezi_v002_verification_2026-11-16.md)和[RTT/覆盖/样本年龄解释](test_summary_2026-11-16.md)为本轮证据。

## 代码阅读入口

|顺序|文件|重点函数与职责|
|---|---|---|
|1|[clock.h](../include/rk3588_onboard/clock.h)|onboard_now_ns：读取板端单调ns|
|2|[timesync.h](../include/rk3588_onboard/timesync.h)|reply：估计偏移/漂移；valid：质量；offset/map：查询与换算|
|3|[telemetry.h](../src/telemetry_internal.h)|发送1 Hz请求、处理111响应、调用同步函数；串口唯一所有者|
|4|[odometry.h](../include/rk3588_onboard/odometry.h)|update：解码331并生成映射；log：冻结该条时间及质量|
|5|[time_match.hpp](../include/rk3588_onboard/time_match.hpp)|ingest：缓存；match：按观测时刻匹配姿态与速度|
|6|[runtime.cpp](../src/runtime.cpp)|time-inspect/time-preview：消费时间日志，演示匹配，不重新同步或发送控制|

数据顺序：串口TIMESYNC → 动态时钟状态 → ODOMETRY采样时间映射 → timing.jsonl → TimeMatcher。阅读注释时区分“本次响应被接受”“同步可用”“样本可匹配”和“核心控制就绪”，四者不是同一个标志。

## 数据与时间含义

|字段/配置|类别、单位|来源与生效|
|---|---|---|
|received_ns|接收计时，ns|接收程序 CLOCK_MONOTONIC；不是曝光或采样时间|
|sample_us_px4|观测，µs|ODOMETRY(331).time_usec 原样保存；上游 PX4 v1.15.4 用 timestamp_sample 填充，厂家固件在本轮通过3组内部值与MAVLink逐值比对，具体固件与证据见验收记录|
|offset_ns|时间映射，ns|连续 TIMESYNC，定义为 PX4−RK3588|
|sample_ns|观测，板端单调 ns|原始 µs×1000−offset；仅在语义核实、同步有效且数据可匹配时提供|
|epoch|连续性标识|同步失效、远端回退或里程计重置时分段；缓存不得跨段匹配。里程计估计重置只清匹配缓存，不丢弃时钟同步|
|请求周期|通信|time-telemetry 临时请求 ODOMETRY 20 Hz、TIMESYNC 约1 Hz；不是生产端采样率|
|串口/带宽|通信 bit/s、B/s|沿用现场 PX4 与板端命令行；程序不保存持久参数|

当前31/32不做字段解码，其time_boot_ms不能代替采样时间。共享核心已改为统一里程计接口，使用全局epoch，不再要求独立有效位或五项计数；quality不作为门槛，位置/速度可用性分别检查。

## 命令

仓库根构建：

```sh
sh rk3588_onboard/tools/mavlink_probe/build.sh
sh rk3588_onboard/tools/build_runtime.sh
```

板端执行（会话目录必须不存在，父目录先创建）：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink time-telemetry /dev/ttyS9 330 460800 /root/rk3588_onboard/logs/RUN
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink time-readback /dev/ttyS9 15 460800 /root/rk3588_onboard/logs/RUN-readback
```

`--sample-verified`：仅在核实实际固件把 time_usec 用作采样时间后增加。默认仍解析并记录原始 ODOMETRY，但 sample_ns 为空、reason=sample_semantics_unverified。

`--legacy-timesync`：仅为已观察到 TIMESYNC 扩展目标地址异常的旧厂家固件显式启用。仍核对已识别 PX4 sysid/compid 和本次请求 ts1，异常地址写入 events.log；默认严格检查目标地址。

`--odometry-hz=100`：把本会话 ODOMETRY 请求从默认20 Hz提高到100 Hz。每帧约245字节，需至少24500 B/s再加其他流开销；460800链路建议实测30000 B/s预算。它只改变临时请求，不会修改 MAV_0_RATE；预算须在QGC核对。

临时调流必须先查到接受 ACK 和可恢复的非零原间隔。返回0时跳过 SET。若现场通过 QGC 临时建立 ODOMETRY 流，须在验收后由 QGC 关闭，并核对流表；不把默认间隔0猜成已知原值。

退出恢复采用 SET 后 GET 读回，读回不符时报 RESTORE_REQUIRED，避免旧 SET ACK 冒充恢复成功。SIGKILL/断电仍无法保证恢复，保留原间隔记录。

## 时间记录与匹配

探针额外写 `timing.jsonl`，含同步记录和逐条里程计记录；原始字节、CSV、events 继续保留。`mapped_candidate_ns` 在同步有效时给出公式换算候选，即便采样语义未核实；它不能用于有效匹配，正式 `sample_ns` 仍为空。非有限浮点以 null 表示。映射使用该条接收时有效的偏移，后续偏移更新不改写历史时间。

```sh
# 离线检查，可在输入末尾追加合成 observation 请求。
./onboard_runtime_aarch64 time-inspect - < timing.jsonl
# 跟随完整 JSON 行；不从文件读取时间重做 TIMESYNC。
./onboard_runtime_aarch64 time-preview /root/rk3588_onboard/time_sync/sessions/RUN/timing.jsonl
```

合成匹配请求格式：`{"type":"observation","sample_ns":123000000,"now_ns":150000000}`。这里 sample_ns 是未来视觉曝光时间的接口，占位测试不是接入了真实相机。TimeMatcher 返回匹配状态、插值姿态及观测前最近速度，始终 core_input_ready=false、physical_control_tx=0。

匹配要求同步有效、不跨epoch、观测年龄≤100 ms、姿态有包围样本；不外推姿态。无右侧样本时等待；同一epoch及reset_counter下，先比较原始time_usec拒绝重复，再做动态映射；相同/倒退样本不刷新年龄。当前时刻查询往往需等待下一帧，所以 time-preview 显示 waiting_right_sample 可以是正常状态。

匹配器的3秒有效期只由 `accepted=true` 的同步响应续期；请求、拒绝响应和缺少接受标志的记录均不能续期。尚未接受过响应时，即使本机时间接近0也保持不可用。

同步门槛：RTT≤20 ms、至少5次合格响应、3秒无合格响应失效、预测残差>5 ms或远端时钟回退重新积累；不修改两端系统时钟。极端整数使用宽中间值检查，不以放宽门槛掩盖质量问题。

初始版本只对offset平滑，在本机实测连续漂移下产生滞后并反复重置。当前使用alpha-beta估计offset与频率差（alpha=1/2、beta=1/4，第二样本初始化斜率），两次响应之间按频率差预测偏移。5 ms仍检查预测残差，RTT、5样本与3秒门槛不变；原始基线和修正版本分开归档。

## 验证入口

- CTest `onboard_time_contract`：正负偏移、极值、失效、分段、时间匹配及语义开关。
- `python3 rk3588_onboard/test/test_time_pipeline.py`：独立模拟PX4串口、动态同步、ODOMETRY映射及延迟ACK恢复检查。
- 既有 telemetry、guidance profile 和核心回放测试继续运行。

板端连续采集至少5分钟，记录实际收包与新样本频率、RTT、偏移、有效覆盖率、数据年龄和退出读回，再测断线重连。未有独立硬件时钟真值时不宣称绝对同步精度，更不代表飞行验收。

本轮仍使用未解锁诊断探针，收到本飞控 armed 心跳会退出采集并恢复间隔。同步函数和匹配接口本身不依赖解锁状态；未来实飞应由正式板载运行层调用，不能把本次探针验收当成已接通飞行运行层。
