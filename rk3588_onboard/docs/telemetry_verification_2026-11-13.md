# 2026-11-13 UART 遥测台架验证

> 历史报告：本次使用早期带宽配置，频率未达标。后续 4000 B/s 方案的阶段结果见[运行验收](runtime_verification_2026-11-13.md)；本文保留原始结论。

本轮已实现、交叉编译并部署显式 telemetry 模式，完成同一进程连续300秒未解锁采集和另一进程的人工UART断开/重连验证。**心跳链路通过；姿态、局部位置、运行状态均收到，但姿态/位置采集频率没有达到本阶段最低标准。** 不据此验收制导或飞行闭环。

## 运行与判断

[构建、运行、字段语义和退出恢复说明](../tools/mavlink_probe/README.md)。板卡执行文件为 `/root/rk3588_onboard/tools/mavlink_probe/mavlink_probe_aarch64`。例如先创建父目录，再执行：

```sh
mkdir -p /root/rk3588_onboard/logs/telemetry-NEW_RUN_ID
/root/rk3588_onboard/tools/mavlink_probe/mavlink_probe_aarch64 \
  telemetry /dev/ttyS9 300 57600 \
  /root/rk3588_onboard/logs/telemetry-NEW_RUN_ID/continuous-5min
```

运行前核对hezi、check_hezi.sh和串口占用，保存QGC状态；目录每次使用新的运行ID。控制台应看到 PX4 fresh、armed=0、各消息年龄；缺位置会提示未收到，超时会显示TIMEOUT/STALE。退出后检查events.log中的恢复结果，不以退出0代表频率达标。

## 工况与唯一配置来源

|项目|本轮值与来源|生效/边界|
|---|---|---|
|线路|飞控UART1/TELEM1/ttyS0 ↔ RK3588 J11/ttyS9|既有接线；57600 bit/s、8N1、无流控|
|PX4|MICOAIR_H743_V2，micoair-1.15.4；99c40407ffd7ac184e2d7b4b293f36f10fe561ef|本轮用户QGC `ver all` 实读|
|通信配置|MAV_0_CONFIG=101、MODE=0、RATE=1200 B/s、FLOW_CTRL=2、FORWARD=1；SER_TEL1_BAUD=57600|本轮参数读取与mavlink status；运行flow control OFF，不修改持久化参数|
|身份|PX4 1/1；板端1/191；转发GCS 255/190|PX4参数、心跳和两侧运行日志相互核对|
|姿态|请求10 Hz，原间隔100000 us|观测，Hamilton wxyz，FRD机体→NED；角速度rad/s|
|局部位置|请求5 Hz，原间隔1000000 us|观测，NED m、m/s，原点由估计器定义，仅诊断|
|落地/健康|各请求1 Hz，原间隔各1000000 us|原始枚举/传感器位图，不推断位置有效|
|显示|每秒摘要，逐条CSV与原始rx.bin|显示频率、接收频率、PX4采样频率互不替代|

参数原始快照：[开始](../artifacts/logs/telemetry-20261113/preflight/px4-user-before.txt)、[运行中](../artifacts/logs/telemetry-20261113/preflight/px4-user-during.txt)、[结束后](../artifacts/logs/telemetry-20261113/preflight/px4-user-after.txt)。最后一份在进程退出约3秒后取得，**没有取得严格的“结束前”快照**；不能标为已完成这个取证时点。运行中Total98/lost0，结束后Total309/lost0，同一连续进程身份，未用第二轮重启后的PX4累计值评价第一轮。

开始看到 `nsh: sysinit: fopen failed`；保留原文。现有证据未定位缺失文件，不为此修改启动配置。板卡墙钟为1970年，文件归档日期采用开发电脑日期，全部间隔使用板端CLOCK_MONOTONIC；不是仿真时间，也不跨设备对齐曝光或采样时间。

## 连续5分钟结果

进程完整运行300秒，含恢复共300.149秒。以下频率是从第20秒起至300秒的接收间隔统计，用于排除10秒被动阶段和请求过渡；完整区间的统计也保存在analysis.json，未删除启动慢速数据。

|消息|实际Hz|间隔中位数ms|P95 ms|最大ms|阶段结论|
|---|---:|---:|---:|---:|---|
|HEARTBEAT|1.001|997|1007|1070|无超过3秒空档，通过|
|ATTITUDE_QUATERNION|3.127|321|323|330|低于最低5 Hz，不通过频率目标|
|LOCAL_POSITION_NED|1.564|641|671|676|消息可用但低于最低2 Hz，不通过频率目标|
|EXTENDED_SYS_STATE|0.313|3193.5|3224|3227|低于请求1 Hz|
|SYS_STATUS|0.313|3196.5|3218|3222|低于请求1 Hz|

全程姿态937条、位置457条、落地93条、健康93条，PX4心跳300条。完整位置最大间隔3076ms，出现在启动/请求过渡阶段，不能用稳态676ms掩盖它。结束时姿态年龄217ms、位置97ms、落地2637ms、健康2609ms。

所有记录的PX4姿态和角速度有限，四元数模长范围0.99999994–1.00000013。用户确认缓慢转动后放稳且未解锁；相对首个四元数最大观测旋转约72.97°，有明显姿态响应。这只是台架响应证据，不是方向、精度或标定的地面真值验收。PX4解锁心跳计数0；落地值为on_ground。base_mode=29、custom_mode=50593792、system_status=0原样保存，未猜测未核实的命名模式或就绪状态。

局部位置值和速度有限，但发生明显漂移；没有重置计数和完整有效性标志，不把这些值当作可靠定位，也不转换为核心库输入。传感器present/enabled/health位图保留，不能用健康位图替代位置有效性。

观测频率与运行中 `tx rate mult=0.312` 一致：10×0.312≈3.12、5×0.312≈1.56。带宽缩放是当前证据支持的主要限制；不能将频率不足归咎于物理UART丢包。没有提高1200 B/s预算、改模式或改变持久化参数；后续调参应另保留本基线、控制变量并重新验收。

## 链路、日志和断开恢复

第一轮rx.bin独立CRC重放得到5410帧，与CSV的消息ID、来源、版本、序号和顺序逐条一致，没有未归属字节或尾部半帧。按发送源分开统计：

|来源|帧数|向前序号缺口单位|重复|反向/大跳变|生产端时间回退|
|---|---:|---:|---:|---:|---:|
|PX4 1/1|5093|0|0|0|0|
|GCS 255/190|317|301|0|0|无可用生产时间戳|

GCS为转发来的部分消息，其序号属于原发送源的完整序列。GCS缺口不叫“物理丢包率”；PX4本轮无序号缺口也不代表未来任意工况无丢包。PX4结束后所示msgid76短时34.2Hz为4条恢复命令的突发统计，不是连续控制输出；原始事件日志可逐条核对只发送510/511命令。

第二轮使用另一独立会话，运行128.064秒，由SIGINT正常停止。用户确认仅断开UART信号、接回且飞控始终未解锁。同一进程中，PX4相邻心跳最大间隔13983ms（相对启动84.965s至98.948s），超过3秒后TIMEOUT；旧姿态/位置显示STALE，发送计数停在96；恢复后重新fresh且发送计数继续增加。操作所说“约6秒”不作为实际中断时长。

第二轮原始重放2063帧与CSV逐条一致，无坏CRC/残余字节；PX41947帧，反向或大序号跳变1次，与人为断开期间跨越大量消息一致；生产时间没有回退，不认定飞控重启。GCS116帧、向前缺口139单位。断开测试有意制造缺口，单独归档，不混入第一轮连续稳定性统计。

两轮所有已设置间隔均发出原值恢复，恢复ACK全部ACCEPTED，没有RESTORE_REQUIRED。第二轮的查询再次读到100000/1000000/1000000/1000000 us，证实第一轮恢复值；第二轮最终恢复只有ACK证据，未再独立查询或以频率证明。结束只读检查未发现探针、hezi、check_hezi.sh或ttyS9持有者，不自动恢复厂家进程。

## 本机实现验证与可追溯性

主机PTY测试通过：MAVLink1/2、分段接收、坏CRC、转发armed GCS隔离、异来源ACK过滤、单位/符号解码、非有限数值标记、无PX4心跳不发业务请求、前10秒被动、ACK拒绝/超时不强行请求、SET的ACK丢失仍恢复、正常/SIGINT/SIGTERM恢复和释放串口、超时后同进程恢复、设备断开时恢复欠项、日志写满时停止。独立离线重放还验证了CSV和原始字节的一致性。完整代码入口为[主程序](../tools/mavlink_probe/mavlink_probe.c)、[telemetry循环](../tools/mavlink_probe/telemetry.h)、[分析器](../tools/mavlink_probe/analyze.py)。

编译器：主机GCC15.2.0；python-zig0.17.1，aarch64-linux-musl静态ELF。头文件内容清单哈希 `108bdb2e1fdaedcf1dd0e72c86dbd1dc3b290a35276bf5d6f9f39150c2d0f48f`。完整头文件逐文件内容哈希和源码/产物哈希均归档。

|产物|SHA256|用途|
|---|---|---|
|旧心跳版|44fad53ed6a96e65532770ac12c4b2387cb8a9f79047d2c112a5cb9b467ea103|板端保留 `.pre-telemetry-20261113T0739Z`，回退用|
|连续5分钟版|0ba9ad8eba120f428e36cd7d06aea6c529700d191fee5c3d8c0e35e3c679c843|第一轮，板端保留 `.continuous-5min-0ba9ad8e`|
|当前部署版|8bfe7d909e9a33787c67c8a66be1d4b5f82adf58f2f9bab0e54992f51d8cd943|第二轮及最终本机测试，补强日志失败时显示和停止新业务请求|

第一轮启动后发现异常退出显示路径可补强，因此修正版本只用于第二轮；没有重启第一轮来替代连续300秒证据。第一轮精确C源码和可执行文件另存档并与其构建清单哈希匹配，最终源码对应当前部署版。当前部署版没有另做完整300秒物理台架复测，不能将第一轮哈希误记成当前版本。

源码语义核对使用本机PX4仓库的99c40407通用实现：`msg/VehicleAttitude.msg` 明确FRD→NED，`src/modules/mavlink/streams/ATTITUDE_QUATERNION.hpp`原样映射q与角速度，`src/modules/mavlink/mavlink_receiver.cpp`实现间隔查询/设置。time_boot_ms取att.timestamp/1000而非timestamp_sample，不能冒充传感器采样时间。该提交缺少厂商micoair板级目录，不能据哈希证明完整厂商构建。

## 证据保留与后续

[本轮证据根目录](../artifacts/logs/telemetry-20261113/)在本地忽略版本控制，需单独备份，不能只保留源码仓库：

- [第一轮分析](../artifacts/logs/telemetry-20261113/continuous-5min/analysis.json)、[事件](../artifacts/logs/telemetry-20261113/continuous-5min/events.log)、[控制台](../artifacts/logs/telemetry-20261113/continuous-5min.console.log)。
- [第二轮分析](../artifacts/logs/telemetry-20261113/disconnect-reconnect/analysis.json)、[事件](../artifacts/logs/telemetry-20261113/disconnect-reconnect/events.log)、[控制台](../artifacts/logs/telemetry-20261113/disconnect-reconnect.console.log)。
- [参数/版本及构建快照](../artifacts/logs/telemetry-20261113/preflight/)，包含本机测试输出、板端日志哈希、精确第一轮C源码与可执行文件、最终部署哈希。

应保留以上CSV、rx.bin、事件、控制台、参数快照及构建清单；`continuous.tar`、`disconnect.tar`是拉回时的重复打包件，只供传输复现，未自动清理。`artifacts/build`可重建，PTY日志供软件故障复现，不替代实机证据。没有git commit或push，没有清理用户原数据。

后续先补齐频率目标和严格的结束前取证；若提高带宽，另立工况并保留本轮基线，不把调参结果归入本轮。再确认厂家能否让hezi释放J11、同时保留视觉UDP；视觉误差单位、坐标、曝光时间和失视语义未补齐，本轮不接入飞控控制。
