# 板载程序测试与日志字段手册

本文对应当前统一程序 `onboard_runtime_aarch64`，用于手动熟悉功能及核对测试结果。命令中的路径采用固定板端布局 `/root/rk3588_onboard/bin/`、`configs/`、`logs/`。

已实现v1视觉UDP及可选控制发送；本轮实机只验证待机数据流、串口和时间链路，未做有效目标或实际控制验收。详见[本轮汇总](../test_summary_2026-11-16.md)。通信通过、时间映射通过和算法离线回放通过，都不等于实机闭环或飞行验收通过。本文不修改算法、消息频率默认值或飞控持久参数。

## 1. 测试前准备

### 1.1 区分电脑与板卡终端

```text
电脑终端
├── 编译、scp上传、分析拉回的日志
└── ssh root@192.168.1.164
    └── 板卡终端 root@rk3588-buildroot:...
        ├── 运行ARM64程序
        └── 查看板端日志
```

除明确标为“电脑执行”的命令外，以下测试都在板卡SSH终端执行：

```bash
cd /root/rk3588_onboard/bin
mkdir -p /root/rk3588_onboard/logs
```

每个采集命令使用一个不存在的新会话目录。如果示例目录已经存在，更换编号，不删除已有记录。多行命令末尾的 `\` 是续行符；参数间必须有空格，例如不能将 `--legacy-timesync --odometry-hz=100` 连写成一个参数。

### 1.2 先确认串口没有竞争

飞控保持未解锁；同一时刻只运行一个串口测试程序。查看厂家进程与串口持有者：

```bash
pgrep -af '[h]ezi'
for f in /proc/[0-9]*/fd/*; do
    target=$(readlink "$f" 2>/dev/null)
    if [ "$target" = /dev/ttyS9 ]; then
        echo "$f -> $target"
    fi
done
```

发现持有者时先核对进程及本轮操作范围，不自动停止用户会话。当前hezi v002已实测释放ttyS9，可保持运行；仅历史占用版本可能需要处理看护和业务进程，不把停止hezi或`pkill -9`当作默认步骤。

`flock` 是协作锁，`TIOCEXCL` 不会驱逐已打开设备的进程。因此“程序能运行”不能证明串口无冲突。历史对比：未释放时15秒只收455条ODOMETRY且查询超时；释放后15秒收到1489条且读回10000µs。这是排查串口竞争的实测证据，不是每次必须达到相同条数的固定断言。

### 1.3 参数语义与当前基线

|参数或状态|类别|单位、参考与含义|来源与生效|
|---|---|---|---|
|`/dev/ttyS9`|通信|RK3588端串口路径，不是飞控端设备名|命令行，启动生效|
|`460800`|通信|bit/s；8N1、无流控|命令行设置板端串口，两端须一致|
|运行时长|运行管理|板端单调时间秒，不是仿真秒|命令行；结束后还可能有恢复耗时|
|`--odometry-hz=100`|观测请求|ODOMETRY临时目标100Hz，即10000µs|仅在取得可恢复原间隔后尝试设置；退出恢复|
|`--sample-verified`|观测语义|确认当前固件ODOMETRY.time_usec来自采样时刻|显式命令行；本项目已有该固件核实记录，不能对其他固件盲用|
|`--legacy-timesync`|协议兼容|放宽当前厂家固件异常目标字段；仍检查来源和请求匹配等|显式命令行，默认关闭|
|显示约1Hz|显示|终端刷新频率|内部显示周期，不是采样或接收频率|
|NED位置/速度|观测|北、东、下；m、m/s；PX4局部估计器原点|飞控消息，不能用默认有效标志补齐控制契约|

当前已验证链路为460800；ODOMETRY开机流配置为100Hz。100Hz消息流开机配置与 `MAV_0_RATE` 带宽预算是不同设置。读回100Hz不保证实际收包或新采样达到100Hz。

## 2. 手动测试用例

### T01 程序启动与帮助（不打开串口）

```bash
./onboard_runtime_aarch64 --help
echo $?
```

应列出模式并返回0。这只验证程序能够在板端加载执行。

### T02 飞控心跳收发（独占串口）

```bash
./onboard_runtime_aarch64 mavlink /dev/ttyS9 10 460800
echo $?
```

预期持续收到PX4心跳、`armed=0`、`px4_fresh=1`，发送心跳计数增加。QGC开启且消息经路由到本接口时，也可能看到地面站心跳；关闭QGC可做对照。此模式没有四类采集日志，只输出终端信息。发送计数不能单独证明飞控已收到。

### T03 实时遥测、时间同步与内部时间处理（独占串口）

```bash
./onboard_runtime_aarch64 run /dev/ttyS9 60 460800 \
  /root/rk3588_onboard/logs/run-test-01 \
  --sample-verified --legacy-timesync --odometry-hz=100
echo $?
```

前约10秒被动观察，随后执行消息间隔查询/设置和约1Hz TIMESYNC交互。至少5个接受样本且最后接受响应距今小于3秒，同步才可用。原间隔未知时跳过设置，程序仍可能退出0。

预期：PX4未解锁、ODOMETRY实际接收接近目标频率；同步经过初始化后出现 `valid=1`；`timing.jsonl` 中逐渐出现 `reason=ready`、非空 `sample_ns`。需要分析全会话及稳态窗口，不只截取末尾一行。

`live_diagnostic` 经常为 `waiting_right_sample`：当前用“现在”做查询，缺少采样时刻晚于查询时间的右样本。不是等待导引头，也不是自动宣告同步失败。程序直接从内存接收同步与里程计记录，日志是旁路输出。

### T04 独立读回消息间隔（独占串口，不设置频率）

```bash
./onboard_runtime_aarch64 mavlink time-readback /dev/ttyS9 15 460800 \
  /root/rk3588_onboard/logs/readback-01
echo $?
tail -n 15 /root/rk3588_onboard/logs/readback-01/events.log
```

预期 `ack=0 interval_received=1 original=10000`、`known=1 dirty=0`。查询模式不设置消息间隔，不主动进行时间同步。`target=50000` 是该模式打印的默认目标值，不代表已写入20Hz。

若 `ack=-1 interval_received=0 original=0`，查询未完成；即使 `STOP result=0` 也不能判通过。查询响应成功与实际收包频率分别验收。

### T05 Ctrl+C正常退出与恢复（独占串口）

```bash
./onboard_runtime_aarch64 run /dev/ttyS9 300 460800 \
  /root/rk3588_onboard/logs/interrupt-01 \
  --sample-verified --legacy-timesync --odometry-hz=100
echo $?
```

运行超过25秒后按一次Ctrl+C，等恢复完成及提示符返回。检查：

```bash
tail -n 20 /root/rk3588_onboard/logs/interrupt-01/events.log
```

应有 `CLEANUP`、恢复SET及后续GET核对、最终 `dirty=0`，无 `RESTORE_REQUIRED`。即使目标与原值都是100Hz，也会记录恢复流程。再执行T04，独立核对原间隔。Ctrl+C由程序捕获，正常退出可返回0；不是必须返回130。不要用SIGKILL、断电代替正常退出测试。

### T06 离线时间日志检查（不打开串口）

使用T05已生成的文件：

```bash
./onboard_runtime_aarch64 time-inspect - < /root/rk3588_onboard/logs/interrupt-01/timing.jsonl
echo $?
```

`-` 表示标准输入，`<` 把文件作为输入。应输出 `type=summary`、记录条数并返回0。真实采集日志没有观测查询时，通常不输出匹配结果；解析成功不代表已经验收真实视觉匹配。

### T07 历史日志跟随预览及过期检查（不打开串口）

采集结束超过3秒后：

```bash
./onboard_runtime_aarch64 time-preview /root/rk3588_onboard/logs/interrupt-01/timing.jsonl
```

应周期输出 `type=time_preview`，记录数不再增加、查询时间增加、`reason=sync_invalid`。这是历史同步相对于当前时间过期，不代表采集当时失败。观察后Ctrl+C，再 `echo $?`，预期0。若文件正在增长，会继续处理新完整行；不要把其他运行或重启前的单调时间当作本次实时输入。

### T08 其他模式：离线算法回放、原始消息检查与预览

这些模式需要完整JSON配置，不会由编译自动生成。电脑上的测试夹具为仓库根目录下：

```text
bearing_only_guidance_core/test/fixtures/
├── resolved.json
└── guidance.events.jsonl
```

需要测试时手动上传至板端 `/root/rk3588_onboard/configs/`，仍使用原文件名。这是测试夹具，不是实机标定配置。文件已上传后可执行：

```bash
./onboard_runtime_aarch64 replay /root/rk3588_onboard/configs/resolved.json \
  < /root/rk3588_onboard/configs/guidance.events.jsonl \
  > /root/rk3588_onboard/logs/replay-output.jsonl \
  2> /root/rk3588_onboard/logs/replay-codec.jsonl
echo $?

./onboard_runtime_aarch64 inspect /root/rk3588_onboard/configs/resolved.json \
  < /root/rk3588_onboard/logs/interrupt-01/rx.bin
echo $?

./onboard_runtime_aarch64 preview /root/rk3588_onboard/configs/resolved.json \
  /root/rk3588_onboard/logs/interrupt-01/rx.bin
```

回放stdout为算法结果，stderr为测试编码；`test_packet_hex` 是编码字节，不是已发给飞控。已有同名输出文件时重定向会覆盖，重跑应更换输出名。`inspect` 统计文件帧及身份；`preview` 跟随原始文件并显示诊断，Ctrl+C退出。该预览中的读者时间不能冒充原始接收时间或传感器采样时间。

基础遥测可使用 `mavlink telemetry` / `telemetry-readback`，原参数为“设备、时长、波特率、新会话目录”；高频动态流管理会管理更多流，不作为入门默认测试，见[历史通信操作说明](../../tools/mavlink_probe/README.md)及[高频方案](../../../docs/design/guidance_telemetry_profile.md)。这些命令统一在主程序的 `mavlink` 子命令下运行，不再部署独立探针。

## 3. 终端输出字段

### 3.1 心跳模式

```text
RX HEARTBEAT sys=1 comp=1 autopilot=12 type=2 armed=0
STATS bytes=250178 frames=1441 heartbeat=20 tx_heartbeat=10 px4_fresh=1
STOP bytes=250178 frames=1441 heartbeat=20 tx_heartbeat=10
```

|字段|解释|
|---|---|
|`RX HEARTBEAT`|收到校验通过的心跳|
|`sys` / `comp`|发送方系统与组件编号；当前PX4为1/1|
|`autopilot` / `type`|自驾仪/设备类型；12为PX4，type=2为四旋翼；地面站常为autopilot=8、type=6|
|`armed`|这条心跳base_mode中的解锁位；只能用已识别飞控的字段判断飞控解锁|
|`bytes`|累计读到的原始字节，含错误或不完整数据|
|`frames`|累计解析出的CRC有效消息数，包含其他类型及来源|
|`heartbeat`|累计收到的全部心跳数量，不仅PX4|
|`tx_heartbeat`|本程序累计完成发送的心跳数量|
|`px4_fresh`|是否近3秒内收到已识别PX4心跳|
|`STATS` / `STOP`|周期统计 / 退出统计；计数不是Hz|

地面站心跳的 `armed=1` 不代表飞机已解锁。看到地面站消息只证明该消息被送到了本接口，不说明所有端口流量都被转发。

### 3.2 SUMMARY及消息新鲜度

|字段|解释|
|---|---|
|`elapsed`|本程序经过的单调时间，s|
|`px4`|`fresh`：心跳新鲜；`TIMEOUT`：未识别或心跳超时；`STOPPING`：发现错误、停止处理|
|`hb_age_ms`|最新飞控心跳距当前的接收年龄，ms；未识别时为-1|
|`frames`|累计CRC有效帧数，包含不同消息与来源|
|`gcs_hb`|累计地面站类型心跳数|
|`tx_frames`|累计完成发送的MAVLink帧；含心跳、同步、查询/设置，不是控制指令数|
|`id331_count=…_age_ms=…`|ODOMETRY累计接收数及最近接收年龄；整段是两个量合并显示|
|`id32` / `id245` / `id1`对应count/age|局部位置、扩展状态、系统状态的同类统计|
|`local_position=未收到/估计器可能未就绪`|尚未收到相应位置消息，提示而非故障原因的最终判定|

按类型计数只纳入识别后PX4主组件的消息。CSV含识别前的数据，按sysid/compid统计可能比SUMMARY或MANAGED更多。

详细行的 `age_ms` 是板端用户态接收年龄，不是曝光/采样年龄或端到端延迟。显示 `fresh` 还要求心跳新鲜且未错误停止；331/32年龄需小于1000ms，245/1小于3000ms。这是显示阈值，不是控制输入有效性验收标准。

### 3.3 HEARTBEAT、局部位置、落地及系统状态

|字段|解释|
|---|---|
|`base_mode`|基础模式位图，非单个模式编号；`armed`从中提取|
|`custom_mode`|PX4专用模式编码；当前输出原值，不猜测模式名称|
|`system_status`|原始系统状态枚举；0为UNINIT，不能独立判断可起飞或通信故障|
|`autopilot`、`type`、`armed`|与心跳模式同义|
|`landed_state` / `landed`|0未定义；1地面on_ground；2空中in_air；3起飞takeoff；4降落landing|
|`vtol_state`|垂直起降状态原始枚举；0未定义，不等同故障|
|`present`、`enabled`、`health`|SYS_STATUS原始位图：存在、启用、健康，每位对应一类传感器/子系统，不是计数或评分|

当前 `id331 age_ms=… fresh` 不展开姿态等数据，需查看timing.jsonl。位图含义需结合协议定义、固件及对应存在/启用位解释，不能拿健康位替代位置有效标志。

### 3.4 内部时间诊断与离线输出

|字段|解释|
|---|---|
|`type`|`live_diagnostic`实时回调诊断；`time_preview`时间文件跟随；`match`离线观测查询结果；`summary`读完汇总|
|`now_ns`|本次查询使用的板端单调时间，ns；live用触发记录接收时刻，time-preview用当前时刻|
|`observation_ns`|希望匹配的观测时刻，已在板端时间域；当前实时诊断用now占位，不是真实导引头曝光|
|`matched`|该次时间/几何查询是否成功，不等于制导就绪|
|`reason`|见下一表|
|`core_input_ready`|当前固定false，完整制导输入尚未接通|
|`seeker_connected` / `control_connected`|live诊断中固定false，表示对应模块未接入，不是自动硬件探测|
|`physical_control_tx`|当前路径固定0，表示没有真实控制发送，不是硬件测量计数|
|`records`|已摄入的sync/odometry记录数，不含合成observation请求|
|成功时的`epoch`|连续性段号，不跨段匹配|
|成功时的`q`|Hamilton四元数[w,x,y,z]，对应观测时刻姿态|
|成功时的`velocity` / `velocity_sample_ns`|NED速度m/s及其板端采样时间；取不晚于观测的最近有效样本，不做速度插值|

|匹配reason|解释|
|---|---|
|`sync_invalid`|同步未建立、过期或时间检查不通过|
|`future_observation`|观测时间为负或晚于now|
|`observation_expired`|观测年龄超过100ms|
|`missing_left_sample`|没有不晚于观测的左样本|
|`waiting_right_sample`|没有不早于观测且不晚于now的右侧飞控姿态样本；不是等待导引头|
|`sample_gap`|包围样本距观测过远|
|`time_matched_only`|查询成功，仅代表时间/几何匹配|

姿态在同段左右样本间SLERP插值，不向外外推。历史文件的sync_valid=true不保证当前查询有效：匹配器仍检查距最后接受同步响应是否小于3秒。

## 4. 采集文件及字段

```text
logs/会话目录/
├── rx.bin          原始接收字节（含错误与不完整帧）
├── messages.csv    每条CRC有效消息的元数据及部分解码字段
├── events.log      身份发现、请求、ACK、同步、退出恢复事件
└── timing.jsonl    每行一条同步或ODOMETRY时间记录
```

终端stdout/stderr不会自动写成console.log；需要时在命令末尾加 `> /root/rk3588_onboard/logs/会话名.console.log 2>&1`，该文件应在新会话目录之外，避免目录尚未创建而重定向失败。此时终端不滚动输出，可用第二个SSH窗口 `tail -f` 查看，原窗口Ctrl+C结束程序。

### 4.1 messages.csv

|列|解释|
|---|---|
|`rx_monotonic_ms`|完整有效消息被解析时的板端单调时间，ms；不是生产采样时间|
|`seq`|发送方MAVLink序号，8位循环；同来源多种消息共用，不是图像帧号|
|`sysid` / `compid`|消息发送方系统/组件|
|`mavlink_version`|实际消息帧版本1或2|
|`msgid`|消息类型编号|
|`px4`|解析当时是否匹配已识别PX4主组件；识别前同来源记录也可能是0|
|`producer_time_ms`|保留CSV列以兼容日志工具；当前留空，31/32已停止字段解码|
|`values`|分号分隔的解码字段；未实现详细解码的消息可为空，不代表没有载荷|

values字段：心跳、245、1见终端字段表；31、32只保留帧元信息，`producer_time_ms`与`values`均为空。244含 `message_id/interval_us`，77含 `command/result/target_system/target_component`，分别为间隔响应与命令ACK。331详细字段在timing.jsonl，CSV的values可为空。

序号缺口不能直接换算成物理链路丢包率，可能涉及其他消息、路由、重排、串口争抢等。CRC有效也不等于消息经过签名认证。

### 4.2 events.log

|事件|字段与解释|
|---|---|
|`START`|`monotonic_ms`板端开始时刻ms；`device/baud`串口；`identity=PX4_sys/191`使用发现的飞控sysid和板端组件191；`passive_ms`被动观察ms；`duration`设定时长s|
|`CLOCK_POLICY`|`algorithm=alpha_beta_v1`是时钟偏移/漂移跟踪算法，不是LOS滤波状态；`sample_verified/legacy_timesync`选项；`odometry_interval_us`本次目标间隔|
|`PX4_ID`|发现的PX4系统与主组件编号|
|`SEND`|`at`板端单调ms；`command=510`查询、511设置；`id`目标消息；`interval`设置时为µs，查询时0只是占位；`stage=query/set/restore`|
|`RESULT`|`at`同上；`id/stage`对象与阶段；`ack`命令结果；`interval_received`是否有符合条件的间隔响应；`original`保存的原间隔µs|
|`PROFILE_READY`|查询/设置遍历完成，不保证所有项成功；`managed`管理清单数量|
|`TIMESYNC_ADDRESS`|`target_system/target_component`实际响应目标字段；`legacy_allowed`是否启用兼容，不是自动说明该包被接受|
|`TIMESYNC`|时间同步处理记录，字段见下表；也可能记录PX4发来的请求，因此不能把所有行都算成功响应|
|`CLOCK_DRIFT`|`ppb`偏移变化率，数值单位ns/s，1ppb=1ns/s；`epoch`连续段|
|`CLEANUP`|`at`进入退出恢复的单调时刻ms，不是恢复已完成|
|`MANAGED`|各消息最终状态，字段见下表|
|`STOP`|`monotonic_ms`记录结束时刻；`frames`有效帧数；`result`当时错误状态，后续关串口/关文件仍可能失败|
|`ARMED_ABORT`|收到已识别PX4解锁心跳，中止测试并尝试恢复；不发送解除解锁|
|`SERIAL_DISCONNECTED`|设备报错/挂断；物理UART信号线断开不一定出现此事件|
|`RESTORE_REQUIRED`|`id/original_interval_us`仍需核对恢复的项目；不能宣称恢复完成|

`ack=0` 是MAV_RESULT_ACCEPTED；`ack=-1`表示未取得匹配ACK，不是飞控明确拒绝。其他非零ACK应按MAV_RESULT枚举解释。`interval_received=1`在恢复GET阶段要求读回与保存原值相同；单有SET ACK不能证明实际恢复。

|MANAGED字段|解释|
|---|---|
|`id`|管理消息类型|
|`target`|请求目标间隔µs；查询模式只显示，不执行设置|
|`original`|保存的原间隔µs；0表示不可用/未知，不能作为可靠恢复值；-1为明确停止流|
|`known`|是否取得成功ACK及符合条件的原间隔|
|`dirty`|是否还有可能已生效但未核实恢复的设置；0也可能只是从未设置|
|`received`|身份识别后累计收到该类型消息数|

|TIMESYNC字段|解释|
|---|---|
|`at_ms` / `received_ns`|处理消息时的板端单调ms / ns（分别采时，不要求简单逐位相等）|
|`accepted`|这一次响应是否通过请求匹配及质量检查；请求本身不是接受样本|
|`samples`|当前质量段接受样本数|
|`rtt_ns`|最近接受响应的往返耗时ns；拒绝行可能仍带旧值|
|`offset_remote_minus_local_ns`|锚点附近估计偏移：PX4−RK3588，ns；不是绝对日期差的错误提示|
|`valid`|当前至少5个样本、时钟未倒退、最后接受响应距今小于3秒|
|`epoch`|质量或状态连续性段编号；几何重置也可能只换段而保留同步|

RTT超过20ms会拒绝并重建同步；远端时间倒退或偏移预测残差超过5ms等也会重建。采用近似对称链路假设，valid不等于已用外部真值验证绝对同步精度。

### 4.3 timing.jsonl

共同字段：

|字段|解释|
|---|---|
|`type`|`sync`或`odometry`|
|`received_ns`|这条消息处理时的板端单调接收时刻ns|
|`epoch`|连续段编号|
|`sync_valid`|该时刻同步映射是否可用|
|`offset_ns`|ns；sync记录为同步状态锚点偏移，odometry记录为该接收时刻实际使用/查询的动态偏移；无效时不可依赖|
|`rtt_ns`|最近接受同步响应的往返时间，ns；无效时可能保留旧值|

sync另有 `accepted`，同events中的接受标志。odometry另有：

|字段|解释|
|---|---|
|`sample_us_px4`|消息原始time_usec，µs；仅当前固件已核实来自timestamp_sample|
|`sample_ns`|通过语义、几何、同步、时间检查的正式板端采样时刻ns；不合格为null|
|`mapped_candidate_ns`|仅时间公式换算的候选值；即使语义未核实也可能有值，不能替代正式sample_ns|
|`reason`|接受或拒绝原因，见下表|
|`system` / `sequence`|PX4 sysid及MAVLink消息序号|
|`frame` / `velocity_frame`|原始frame_id/child_frame_id；当前接受条件是两者均LOCAL_NED，不自动猜测转换|
|`quality`|原始质量字段，不是本程序的通过标志；语义按固件与协议核对|
|`reset_counter`|飞控全局里程计重置计数，不等价于五轴独立重置计数|
|`q`|Hamilton [w,x,y,z]四元数，按消息坐标系解释；只有通过相应检查后才能使用|
|`velocity`|[vx,vy,vz] m/s，坐标见velocity_frame|
|`position`|[x,y,z] m，坐标见frame；当前时间匹配不据此证明位置保持所需的有效性|

非有限的浮点记录为JSON null。正式换算为 `sample_ns = sample_us_px4 × 1000 − offset_ns`；偏移随时间动态预测，不能用会话末尾一个offset回算整个历史。

|ODOMETRY reason|解释|
|---|---|
|`sample_semantics_unverified`|没有显式确认采样语义|
|`unsupported_frame`|姿态/速度坐标标签不符合当前接受条件|
|`invalid_quaternion`|四元数非有限或平方模偏差超过0.001|
|`invalid_velocity`|速度非有限|
|`sync_invalid`|没有可用的时间映射|
|`future_sample`|映射采样时间晚于接收时刻|
|`nonadvancing_sample`|生产采样重复或正式映射时间不递增|
|`sample_expired`|映射采样距接收超过100ms|
|`ready`|通过本条时间/几何映射检查；不代表完整制导输入就绪|

这里的reason与终端匹配器reason属于不同层，不能把 `ready` 等同 `matched=true`，也不能将 `waiting_right_sample` 当作ODOMETRY校验失败。

## 5. 退出码、常见误判与验收

串口模式退出码：0表示见过PX4且未发现相应系统/恢复错误；1系统、日志、恢复错误或意外解锁等；2参数错误；3未见PX4。离线模式按自己的解析结果返回，不能把串口退出码表套到所有模式。

```bash
# 必须紧跟待检查的命令
 echo $?
```

`$?`是紧前一条命令的退出码；中间执行ls或其他命令就会覆盖。127通常是命令未找到，不应从它推断先前日志中的程序失败。`STOP result=0`在关闭文件之前记录，不是最终Shell退出码；查询超时在当前实现中也可能最终返回0。未知参数有些路径直接返回2而没有详细提示。

验收分开记录：

1. 数学/协议：单元测试及回放是否通过。
2. 消息：是否正确识别PX4，ACK和间隔响应是否齐全。
3. 实际接收：每类消息的接收Hz、间隔P95/最大值、结束年龄。
4. 采样质量：生产时间戳是否重复/倒退、是否跨重置。
5. 同步：初始化后有效率、RTT及映射年龄；同步不等于修改两台设备系统时间。
6. 实机闭环：控制软件已实现但真实闭环未验收，以上通过不能代替飞行验收。

显示约1Hz、消息接收100Hz和传感器独立采样100Hz是三件不同的事。频率统计注明全会话还是稳态窗口，使用板端单调时间；文件日期可能为1970年，不用它推断真实测试日期。

### 5.1 离线 control 报告（发送审计 / 历史禁发）

`control.resolved.json` 的 `board_runtime.log_version` 标记日志口径：缺失或 1 是旧版，2 起包含发送审计字段。旧版缺新字段时报告显示「未记录」，不影响原有结论。

|证据|判读|
|---|---|
|`control.resolved.json` 的 `board_runtime.enable_control_tx`|本次会话的发送许可，布尔值。`--scope inhibited` 要求 false，`--scope enabled` 要求 true；历史禁发归档仍用 inhibited 复查。|
|`control_cycle.cycle_id` / `tx_id` / `tx_block_reason`|每个实际执行的调度周期一条记录。`tx_block_reason` 为 `null` 表示该周期有许可且产生了可交给发送队列的候选；否则是唯一阻断原因，按实际执行顺序：`log_write_failed`、`tx_disabled`、`heartbeat_stale`、`sync_invalid`、`odometry_stale`、`fault_latched`、`core_fault`、`no_observation`、`estimator_waiting`、`target_lost`、`holding`、`no_output`。`has_latest=true` 与 `tx_disabled` 可以并存。|
|`control_cycle` 其余字段|`skipped_cycles` 是本次调度跳过的槽数；`late_cycles` 是累计值；`heartbeat_age_ns`、`sync_valid`、`sync_offset_ns`、`odometry_age_ns`、`odometry_reason`、`observation_age_ns`、`estimator_status_name`、`target_lost`、`has_latest`、`output_interface`、`output_stamp_ns`、`priming`、`cycle_period_ns`、`last_take_block` 分别描述该周期的链路、估计器和发送队列状态。|
|`control_candidate`|候选在最终组帧前结束时的终态：`expired`、`encoding_error`、`framing_error`、`overwritten`、`cleared_no_output`、`fault_cleared`、`reset`。与 `control_write` 一起保证每个 `tx_id` 恰有一个终态。|
|`control_write`|候选进入串口写路径后的终态：`result` 为 `complete`/`partial`/`error`/`cancelled`；`reason` 说明 `partial_then_*`、`disconnect_before_write`、`first_write_error`、`deadline`、`validity_recheck`、`runtime_stopping` 或 `missing_transport_result`；`bytes_accepted` 是 OS 接受的字节数，未收到串口结果时为 `null`。纯挂断没有 errno，`POLLERR` 和 `POLLNVAL` 分别记录为 `EIO` 和 `EBADF`。`complete` 时记录 `msgid`、`frame_bytes`、最终载荷（84：`position`+`yaw`+`coordinate_frame`；82：`attitude`+`thrust`，无 `coordinate_frame`）、`payload_hex`、`post_write`（`accepted`/`rejected_expired`/`rejected_latched`/`generation_mismatch`/`rejected_stopping`）和 `latency_take_ns`/`latency_stamp_ns`。|
|`control_ready`|会话首次建立就绪的时间戳。报告只在就绪建立、启动期未锁存且原因属于预期等待时，把启动阶段的心跳/同步/里程计故障从复核项排除。|
|`control_transport` 与 `control_stop` 计数|`control_tx_frames` 是 82/84 整帧数，`serial_tx_frames` 是该串口全部 MAVLink 帧（含心跳、TIMESYNC、510/511）。关系为 `sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。`control_transport` 还记录写错误、部分写、EAGAIN、deadline 和 poll 次数。|
|`control_cycle.tx_enabled` 和 `send_requested`|分别是周期里的板端发送许可和核心发送请求。无许可时开关为 false；`control_write` 为空符合门控预期。|
|`control_cycle.reason` / `display_reason`|`reason` 是共享核心原文；`display_reason` 是板端显示原因（`tx disabled`、`priming`、`send requested` 等）。旧日志没有 `display_reason` 时回退到 `reason`。|
|`control_cycle.estimator_status`、`estimate_forwarded`、`observation_stamp`、`los_valid`/`rate_valid`/`velocity_valid`|估计器状态、是否送入制导、观测采样时间和有效位。用于区分等待、失视和有效估计；未送入时状态为 null。|
|`control_encoded` 和 `control_sent`|逐条编码和通过写后检查的完整写出记录，均带 `tx_id`。`control_sent` 只引用同一帧，不重复保存载荷。日志漏写或归档存在坏行时，逐条计数为下界。启用审计以 `priming_only` 区分预热和执行写出，字段缺失或无效时将该条归为未知。写出间隔基于记录中的单调时间 `sent_ns`（ns）；缺失、无效或倒序时列出行号，判“证据不足”并省略间隔统计。|
|`control_stop.encoded_total`/`serial_total`/`sent_total`/`priming_total`|退出摘要的计数独立于异步日志队列。`serial_total` 统计控制设定值帧完整写入串口 fd 的次数，随后因过期、状态连续性或锁存被拒绝的帧仍计入；`sent_total` 只覆盖通过写后检查的帧，`priming_total` 是其中的预热帧。正常关系为 `serial_total >= sent_total` 且 `serial_total <= encoded_total`；差值表示写完但被拒绝，关系不成立时判“未通过”且拒绝数显示“不可计算”。它只证明本地 `write()` 完成，不证明 PX4 接收或采用。v2 要求退出摘要包含这四项计数，缺失或无效时判“证据不足”。旧日志没有 `serial_total` 时显示未知。归档可完整读取且无漏写时，`serial_total` 应等于 `control_write.result=complete` 的记录数，含正常停机期间整帧写出后被拒绝的记录。可能漏记时，已保存的整帧数是 `serial_total` 的下限。|
|`control_stop.result`、`log_dropped` 和同名 `.exit`|分别为结束摘要结果、诊断漏写数和进程退出码。旧版摘要缺少独立总数时显示为未知。v2 会话若漏写导致 `tx_id` 无法关联，判“证据不足”。|
|`observation_match.phase`/`target_valid` 和 `vision_frame.target_valid`|`phase=udp_receive` 表示收包阶段括号检查，`target_valid` 是厂家目标位。稳态窗口从归档 START 后第 20 秒至 STOP 所在毫秒结束。超出会话的匹配记录会注明行号；`vision_frame.protocol_valid=false` 的报文单独计数，不参与目标位判读；协议有效帧缺少布尔 `target_valid`、或 `protocol_valid` 缺失/无效时按行号判“证据不足”。|

v2 会话的逐项判定：`control_write` 的 `error`/`partial` 和写后拒绝通常判为失败。停机期间收尾写完的帧标记 `rejected_stopping`，有完整清理证据且退出码为 0 时只终结该帧，仍不计入写后接受数。缺少最终帧信息时判为证据不足；`cancelled` 按 `reason` 处理——`runtime_stopping` 只终结该帧，`deadline` 保留超时证据，`validity_recheck` 保留运行时取消；同一 `tx_id` 的编码与最终写出载荷不一致判**未通过**；缺终态记录或漏写导致无法关联判**证据不足**。有许可且产生候选的连续周期超过 2 个没有成功写出时判“发送模块异常”，但调度缺口（`skipped_cycles > 0` 或 `late_cycles` 增量）、正常停机区间会先切断统计。无许可会话出现编码、串口整帧写出或写后接受、明确非零退出或有效匹配数据复算不一致时，结论为**未通过**。缺退出记录、坏行、缺少 START/STOP、缺少必要字段或在日志漏写时缺少独立总数，结论为**证据不足**。就绪后仍有未匹配观测、故障记录、锁存故障或全部无目标帧进入**需复核**。`--scope enabled` 只审计本地编码/写出和发送间隔，不证明 PX4 接收或采用。

B02 对同一稳态窗口分别统计实际接收频率、同步有效率、通过里程计检查的比例和通过检查样本的接收年龄。同步失效段从第一条失效记录计到第一条恢复记录。尾段未见恢复时，计到会话结束。段长依据已保存记录，最长接收间隔单独列出。[历史复算及原始归档](offline_report_verification_2026-11-19.md)

## 6. 电脑端分析与自动测试

### 6.1 拉回并分析日志（电脑执行）

在仓库根目录执行，下例会保留板端原文件。目标父目录需先创建，已有同名目录时换新路径以免混合不同会话：

```bash
mkdir -p rk3588_onboard/artifacts/logs/manual-review
scp -r root@192.168.1.164:/root/rk3588_onboard/logs/run-test-01 \
  rk3588_onboard/artifacts/logs/manual-review/
```

若板卡不支持SFTP子系统，可将scp改为 `scp -O`。分析脚本只需Python标准库，在电脑运行，不要求板卡安装Python：

```bash
python3 rk3588_onboard/tools/analyze_time.py \
  rk3588_onboard/artifacts/logs/manual-review/run-test-01
python3 rk3588_onboard/tools/analyze_mavlink.py \
  rk3588_onboard/artifacts/logs/manual-review/run-test-01
```

若要独立重放CRC核对rx.bin与CSV，还需把本次二进制对应构建的 `artifacts/build/crc-extra.json` 复制到本地会话目录；不要用另一版本的CRC表冒充该次依赖。详细结果以脚本输出和源码为准：同步记录条数不一定等于接受响应数；无主动同步的readback模式不能用来验收映射有效率。

### 6.2 构建附带电脑测试

```bash
sh rk3588_onboard/tools/build_runtime.sh
```

先本机编译及CTest，再ARM64静态交叉编译。测试全部在电脑运行，PTY模拟串口不连接真实飞控，约需数分钟。

|测试名|检查内容|
|---|---|
|mavlink_codec|MAVLink解析、控制编码及输入适配约束|
|onboard_end_to_end|统一回放与共享核心参考一致|
|onboard_time_contract|同步映射、时间匹配、重置与语义门槛|
|onboard_time_cli|离线时间输入、合成匹配、文件增长与截断处理|
|serial_probe|心跳、CRC、分段接收、超时和串口恢复|
|serial_telemetry|遥测请求、身份、日志及信号退出|
|serial_faults|断线、日志故障及异常退出|
|serial_guidance_profile|高频流清单、受保护消息、部分写入和恢复|
|serial_time_pipeline|模拟TIMESYNC、ODOMETRY及恢复读回|
|serial_live_pipeline|实时内部链路与离线结果一致|
|profile_analysis|重复采样、频率不足和间断的分析识别|
|python_reference|C++算法与Python参考对照|
|state_machine|核心数学与制导状态机|
|runtime_contract|共享回放运行接口和输入输出约束|

## 7. 当前代码入口与其他说明

- [主入口](../../src/runtime.cpp)：模式分派、实时回调、离线诊断。
- [通信入口](../../src/communication.c)、[遥测状态机](../../src/telemetry_internal.h)：终端、CSV及events.log的实际生成位置。
- [同步计算](../../include/rk3588_onboard/timesync.h)、[里程计处理](../../include/rk3588_onboard/odometry.h)、[时间匹配](../../include/rk3588_onboard/time_match.hpp)：质量门槛和时间字段定义。
- [部署操作](../development_and_deployment.md)、[时间链路原理](../time_sync.md)、[历史验收](../unified_runtime_verification.md)。

本手册中的预期输出是格式示例，计数和时间以实际会话为准；后续源码改变字段或行为时，应同步更新本文。

### 当前31/32元数据日志的分析兼容

当前固件接收器不解码31/32载荷。电脑分析脚本仍统计消息频率和序号，但旧31/32采样频率验收显示`guidance_profile.applicable=false`、`cadence_pass=null`；未解码的姿态/位置有效性检查为null，不表示通过或失败。ODOMETRY采样与同步请使用analyze_time.py。若旧脚本报`KeyError: 'norm'`，更新电脑端脚本即可，不需更新板端程序或重新采集。
