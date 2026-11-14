# 2026-11-13 制导遥测与核心依赖拆分验收

状态：实现与本地验证完成；实机最终日志、全部流独立读回、UART 断开/重连尚未验收。会话恢复时主机直连网卡 DOWN、SSH 不可达，未把设备离线当作 UART 故障试验通过。未声明新持久化配置通过最终验收。

## 配置与基线

源码修改前备份：`rk3588_onboard/artifacts/logs/2026-11-13-guidance-profile/baseline/source-before.tar.gz`。同目录保留原主机/ARM64探针、构建清单，以及板端 57600 独立读回和原始日志。原 ARM64 探针 SHA256：`e1dbbddbaafe4e56ed91ad051f60baf900779743d389a6aab8d749db294b55dc`，另上传为板端 `mavlink_probe_aarch64.baseline-57600-20261113`。

用户 QGC 快照确认：`MAV_0_CONFIG=101`，TELEM1 为 `/dev/ttyS0`，原 `SER_TEL1_BAUD=57600`、`MAV_0_RATE=4000`，Normal、Forwarding On、无流控。板端 `/dev/ttyS9` 无其他持有者，hezi/看护未运行。旧探针只读查询确认 31 原间隔 100000 us、32 原间隔 1000000 us、245/1 原间隔 1000000 us；查询正常退出。

用户保存并重启后确认 `SER_TEL1_BAUD=460800`、`MAV_0_RATE=12000`，端口 `/dev/ttyS0 @460800`，运行上限 12000 B/s，映射、Normal、转发和流控未改。另两路分别 `/dev/ttyS7 @115200` 和 USB `/dev/ttyACM0`，未对其发送流设置。通信后协议版本由飞控自动协商为 2，未修改 MAVLink 模式参数。

uORB 源快照：vehicle_attitude 约 198 Hz、vehicle_local_position 约 99 Hz；没有调整估计器参数。

## 实现与本地验证

接口及运行说明见[制导 profile 与状态接口](../../design/guidance_telemetry_profile.md)。跟踪与位置保持独立缓存；兼容 LocalState、ROS、板端与回放入口更新。保留 100 ms 时效、3 s 失视宽限、保持锁存、重置/时间倒退/实际 Offboard 故障处理。没有改 PN 数学、观测时刻速度、三轴速度、航向来源和相机安装。

- 核心 CTest 3/3 通过；冻结 Python 数学/估计器、有效输入 LOS/真值制导参考结果一致。
- 工作区构建 4 包完成。工作区 colcon test-result：1071 项、0 errors、0 failures、52 skipped（原 opt-in 等跳过；不等同飞行验收）。
- 板端主机 CTest 5/5，通过控制编码、视觉协议和核心运行契约；ARM64 静态程序构建完成。
- 原心跳、telemetry、readback、信号退出、心跳超时恢复、PTY断开与日志写入失败测试通过。
- 新 profile PTY：动态清单合并、服务/事件与转发来源保护、未知/不可精确表达原间隔跳过、ACK拒绝、SET ACK丢失后恢复、每次仅写3字节、正常及信号退出、恢复ACK拒绝报告、完整清单独立查询通过。
- 分析器拒绝重复生产时间戳冒充新样本、高收包率下的长间隔、低频及不足300秒窗口；同步未知时不生成有效年龄。

测试/构建日志集中于 `rk3588_onboard/artifacts/logs/2026-11-13-guidance-profile/`；PTY 原始日志见该目录日志末行记录的 `pty-*` 目录。未启动实机核心控制程序，未发送控制设定值、解锁或模式切换。

## 实机连续会话与已观测结果

板端会话：`/root/rk3588_onboard/logs/guidance-profile-20261113/continuous`，控制台位于同父目录 `continuous.console.log`。命令使用新探针 `guidance-telemetry /dev/ttyS9 450 460800 ... telem1-ids.txt`，计划在同一进程应用profile并保留首个完整300秒稳态窗口。

实际运行探针 SHA256：`c9ac3aa4582b7f6eae3384d5ee460378b208bb1f171a5fd177d5410d17573ee1`。START 单调时间 458343 ms；PROFILE_READY 470914 ms，管理 46 项。唯一无法取得可恢复原间隔的是 TIMESYNC(111)：ACK接受但间隔未知0；跳过SET，保留原流状态，板端仍发起1 Hz同步请求。其余项逐项查询并获SET ACK。最终结果仍须以归档原始日志为准。

用户运行中快照：TELEM1 仅配置 HEARTBEAT 1 Hz、STATUSTEXT 20 Hz（事件限速）、COMMAND_LONG/ADSB_VEHICLE/CAMERA_IMAGE_CAPTURED/COLLISION 按需流、ATTITUDE_QUATERNION 100 Hz、LOCAL_POSITION_NED 50 Hz、EXTENDED_SYS_STATE/SYS_STATUS 各1 Hz。发送约6545.6 B/s、预算12000 B/s、txerr=0；其他两路流清单保持原配置。STATUSTEXT和按需服务/事件未按周期采样流关闭。

最后一次在线检查：elapsed=345.4 s，姿态累计33682、位置累计16805，心跳新鲜、armed=0。累计数包括10秒被动和请求阶段，**不能用这些数替代300秒验收窗口统计**。已观察到 TIMESYNC 原质量判断间歇失效：RTT约1–3 ms，偏移持续变化并触发原5 ms跳变门限后的样本计数重置。没有放宽同步阈值，也没有把标准消息补成有效核心状态。

## 未完成项与继续步骤

1. 恢复原以太网连接并检查板端进程，先读取现有 events/console，不能重复启动或重启飞控覆盖恢复证据。
2. 拉回 continuous 全部日志，复制同构建 crc-extra.json，运行 analyze.py，核对原始CRC重放与CSV逐条一致。报告完整300秒实收、新样本频率、P95/最大间隔、生产时间推进、年龄覆盖和同步质量。目标31≥90 Hz、32≥45 Hz、P95≤20/40 ms、最大≤100 ms；不降低时效要求。
3. 从全部 MANAGED 行导出ID文件，独立 guidance-readback（建议120秒）覆盖全部修改项，比较其原间隔。不能仅凭恢复 ACK 声称恢复成功。
4. 另开未解锁诊断会话，用户仅断开原UART信号连接再恢复；确认同进程超时/恢复和最终流恢复，并独立读回。不要把网线/SSH离线误作UART断线结果，不更改原接线关系。
5. 未通过验收时按计划恢复57600/4000：QGC设置、保存、用户重启，核对运行设备/参数与板端57600；不要自动尝试其他波特率。同步间歇失效意味着尚不能交付“核心输入持续可用”的结论。

## 交付与保留

ARM64探针和运行程序、构建版本、源文件哈希、CRC表和SHA256SUMS位于 `rk3588_onboard/artifacts/packages/guidance-profile-20261113/`，已上传板端独立同名tools目录；运行程序只交付，未执行。日志、原二进制与备份需保留以回退；PTY和构建目录仅供复现，但本次未清理任何验证产物。源码与报告应保留；artifacts依项目规则忽略，不会自动进入Git。没有创建worktree、提交或推送，没有恢复hezi/看护。

## 最终收尾更新（以前文待办的本节结果为准）

用户要求收尾后停止追加测试。原网络配置重新激活后SSH恢复；板卡uptime约1分钟，原连续会话缺STOP并有空字节尾部，确认异常中断，不能称正常结束。原始文件保留；分析器只读取完整幸存前缀，不伪造CLEANUP或STOP。

|300秒窗口|生产时间推进频率|P95间隔|最大间隔|重复/倒退生产时间|
|---|---:|---:|---:|---:|
|姿态31|100.15 Hz|13 ms|15 ms|0 / 0|
|位置/速度32|50.077 Hz|21 ms|23 ms|0 / 0|

窗口从PROFILE_READY=470914 ms开始，结束770914 ms。幸存全日志56659帧与原始CRC扫描逐条一致，PX4序号缺口/重复/大跳变均0；原字节存在2825个未成帧字节（包含异常尾部），CSV尾部1458字节和events尾部654字节未进入前缀分析，未改写原文件。全部幸存心跳armed=0。生产时间为标准MAVLink的生产端时间推进，**不是timestamp_sample的独立实测**；不将其补成核心采样时间。

同步357条记录、356次接受、151次质量有效；300秒窗口内有效同步覆盖姿态12771/30045、位置6383/15023。有效覆盖时年龄P95约2.76/7.21 ms，最大约5.21/9.97 ms；其余时段不报告为有效核心年龄。旧57600基线报告同样存在同步间歇失效，本轮未调整门限或修复该既有问题。

异常后独立读回、UART断开/重连正常退出后的独立读回、最终SIGHUP后的独立读回，均覆盖全部45个实际改动项，原间隔全部一致（0差异）。TIMESYNC原间隔未知0，从未SET，作为第46项被查询/报告。恢复证据见 `all-readback-comparisons.json`，不能把异常会话无STOP解释为它成功执行了恢复。

UART短会话正常退出0，心跳最大间隔12982 ms，超过3秒后TIMEOUT/STALE，接回后同进程恢复；全部恢复ACK接受、无RESTORE_REQUIRED，后续45项读回一致，16136帧原始CRC/CSV完全一致，armed=0。

补充SIGHUP处理，最终探针SHA256为 `ac6127a7985ab9756017fac9187ab022e4e2d3617ee4fb488fb63af523238a36`。主机新增SIGHUP PTY测试通过；实机注入SIGHUP也退出0、45项恢复后独立读回一致。该短会话完整原始CRC扫描2270帧、CSV2268帧，差异精确定位为启动时首次CSV前的两帧（raw偏移28与72，消息31、230）；其余2268帧顺序完全一致。在线状态解析器与离线扫描器对启动半帧重同步不同，**此会话不宣称全文件逐帧一致通过**，详见 `hangup-initial-resync.json`。最终只读会话CRC/CSV完全一致。最终版本仅比连续采集版本增加SIGHUP退出处理，未重跑其完整300秒；两版二进制及精确源码分别保留。

最后只读检查未发现hezi/看护/探针/控制运行程序或ttyS9持有者；所有程序退出，未发送实机控制设定值。板端全部原始日志已拉回 `rk3588_onboard/artifacts/logs/2026-11-13-guidance-profile/final-board-archive/`；板端原始文件哈希记录于 `final-board-state-and-hashes.log`。最终ARM64运行程序SHA256：`ab0276b534e3d9e0ef1d5bfa88b32c8d82758aa61af45204fc9e06d5616c7262`，只交付未执行。

**当前持久化配置仍为460800/12000（用户最后QGC读回确认），未回退57600/4000；频率目标达到，但由于异常中断、同步持续性与上述日志差异，不宣称整体验收完成或飞行就绪。** 用户要求收尾，本轮不继续追加复测或要求重启。若按原计划执行失败回退，应在下一次操作时由QGC设回57600/4000、保存、用户重启，再读回运行配置；恢复指令已列于接口说明，旧二进制和基线均保留。未提交、未推送、未清理用户数据。

交付包现含最终源码归档、源码哈希、最终ARM64二进制、连续采集c9版二进制/源码归档和构建清单。源码说明见[接口文档](../../design/guidance_telemetry_profile.md)；详细频率、年龄、日志边界、恢复差异及原始证据以最终归档各会话analysis.json为准。
