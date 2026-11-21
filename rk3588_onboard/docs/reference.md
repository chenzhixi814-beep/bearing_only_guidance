# 板载参考

本文件覆盖硬件/串口、协议、风险、配置夹具、ROS2 对照、历史与证据。操作步骤见 [operations](operations.md)，当前状态见 [README](README.md)。

<a id="board-access"></a>
## 1. 板卡访问与环境

- RK3588：aarch64，Buildroot 2021.11，Linux 5.10.226；墙钟可能仍为 1970 年，采样/延迟统计用 `CLOCK_MONOTONIC`。
- 默认 IPv4：`ssh root@192.168.1.164`；认证失败时可加 `-i ~/.ssh/id_ed25519_jetson_codex`。IPv6 链路本地地址仅作备用。
- 电脑有线 `192.168.1.10/24`，板卡 eth0 实测 `192.168.1.164/24`；静态固定尚未确认。
- TTL 日志厂家要求 1500000、8N1、无流控；Linux picocom 实测返回 1000000，原因未解决。TTL 电平待确认。
- 直连 USB 未成功枚举；带模块 USB 识别为 CP2102；网线经 ASIX USB 网卡。
- 飞控：MICOAIR743v2，PX4，SKU `MA_743v2_PX4_ESC`，ESC `BLUEJAY_60A`。

<a id="carrier-j11"></a>
## 2. 载板接口与 J11

J11 来自载板第 4 页，连接器 A1002WR-S-4P，丝印 UART2&TTL，电气网络实际为 **UART9_M2**；丝印“UART2”不是 SoC UART2。

|J11 针|网络|方向|连接|
|---|---|---|---|
|1|VCC_3V3，图示 Max 500 mA|电源|**悬空，不接飞控电源**|
|2|GND|共地|飞控 GND|
|3|UART9_RXD（经 R72 100Ω）|输入|飞控 TX|
|4|UART9_TXD（经 R73 100Ω）|输出|飞控 RX|
|5、6|GND|附加接地|不是第 5/6 路串口|

核心板第 11 页：UART9_RX_M2 为 GPIO3_D4/球 AV31，TX 为 GPIO3_D5/球 AW30，属 VCCIO5；VCCIO5_1/2 接 VCC_3V3_S0，另有专用 1.8 V，不要误读为外部 UART 电平。结合无电平转换、串联电阻和 ESD，可按图纸判断 J11 为 3.3 V 域，实际板卡版本和 TX 空闲电压仍需核验。Linux 节点**候选** `/dev/ttyS9`；原理图不能证明设备树命名/复用/使能。

**线束警告：** 用户报告线束插入 J11 后按判断为黑/红/黄/绿。若断电通断确认飞控端黑=GND、红=5V、黄=TX、绿=RX，且 J11 针号正确，则现线束会把 GND 接到 3.3 V、5 V 接到 GND，**不能通电直插**。目标重排：J11-1 空、J11-2 飞控 GND、J11-3 飞控 TX、J11-4 飞控 RX；红线退出两端并绝缘。未用万用表逐端确认前，不凭颜色或肉眼左右顺序上电。

相机：J4 为 30 针 MIPI CSI0；J6 为 MIPI CSI1；J5 为 BT1120 输出。飞控 TELEM 供电脚不得给视觉设备整机供电。其余 J1/J2/J3 等接口只作原理图索引，不替代实物核对。

<a id="px4-uart"></a>
## 3. PX4 MICOAIR743v2 UART

官方映射（以 MicoAir743v2 手册为准，不混用 AIO/Lite）：

|物理接口|PX4 名称|飞控设备|
|---|---|---|
|USB|USB|ttyACM0|
|UART1|TELEM1|ttyS0|
|UART2|GPS2|ttyS1|
|UART3|GPS1|ttyS2|
|UART4|TELEM2|ttyS3|
|UART5|TELEM3|ttyS4|
|UART6|RC|ttyS5|
|UART7|URT6|ttyS6|
|UART8|TELEM4|ttyS7|

当前实测组合：TELEM1=57600、TELEM3=921600、TELEM4=115200；实际连接口需以现场确认为准。UART1↔J11/ttyS9 已完成双向心跳；早期 57600/4000 B/s 与后续 460800/921600 是不同阶段，不能混用结论。

参数语义：`MAV_0_RATE` 是运行上限，不保证每类消息实际速率；临时 `SET_MESSAGE_INTERVAL` 必须保存原间隔并在退出时 GET 读回，读回不符报 `RESTORE_REQUIRED`。`UXRCE_DDS_SYNCT=0` 是 SITL 的同步假设，不适用于板端串口。采样时间是否等于 `timestamp_sample` 必须按固件核实，再决定 `--sample-verified`。

串口使用前检查 `/proc/*/fd`，确认没有其他进程持有 `/dev/ttyS9`；hezi 保持运行，不停止用户会话。程序使用 flock/TIOCEXCL，但不能驱逐已打开设备的进程。

<a id="vision-protocol"></a>
## 4. 视觉协议与厂家程序

<a id="vision-protocol-v1"></a>
### 4.1 扩展 v1

厂家原文：[视觉数据帧协议_v1.md](../vendor/hezi/视觉数据帧协议_v1.md)。32 字节、小端、`EE 16` 帧头、8 位累加校验；字段语义见 operations §6。有效只表示长度/帧头/校验正确，**不是锁定或有效目标**。旧协议 0 的 `x_raw/y_raw`、单位与正方向未确认，不作为 v1 依据。

<a id="vendor-application"></a>
### 4.2 厂家程序与端口

`/root/hezi` 是应用二进制，不是源码目录；依赖相机、OpenCV/RKNN 和厂家库。`check_hezi.sh` 每 3 s 检查并自动拉起，忽略 TERM/HUP，相对路径依赖工作目录，重启覆盖 `hezi.log`；不要只停止子进程。v002 保持运行时释放 ttyS9；UDP 12345 由 `vision` 或接入视觉的 `control` 独占，不与旧 udp_receiver 共享。参考配置和模型在 `vendor/`，不是生效配置；模型路径/标签/偏置需厂家说明。

<a id="risk-register"></a>
## 5. 风险登记与上飞门槛

<a id="risk-conclusions"></a>
### 5.1 结论边界

1. `control` 不只是收包—计算—发送：还承担 TIMESYNC、ODOMETRY 间隔查询/恢复和有界异步日志。
2. 现有证据只支持通信、时间映射、禁发诊断、串口/编码台架；**不支持实机有效目标跟踪或飞行闭环**。
3. 板端配置是仿真/台架夹具，不是实机标定；`tilt_max_deg`/`speed_max` 在 C++ 核心中不执行限幅。
4. 板端只消费 ODOMETRY 数值，不消费 PX4 `xy_valid`/`v_xy_valid`/`heading_good_for_control`。
5. 视觉适配只信厂家目标有效位，没有独立视场/角度合理性门控；仿真侧有有限视场投影检查。

<a id="risk-matrix"></a>
### 5.2 风险矩阵

|ID|风险|严重度|触发|后果|阻断上飞|
|---|---|---|---|---|---|
|R1|禁发/失视时提示“可切 Offboard”|高（人因）|目标无效帧 >1 s|误切模式、无设定值流|是|
|R2|报告误判|高（验收）|禁发写出、空向量、退出 1、坏行|台架假通过/崩溃|是|
|R3|`observation_match` 语义窄|中（证据）|收包括号存在但无有效估计|把收包匹配误读为有效估计|是|
|F1|同步复位/失效即锁存|高（飞行）|RTT/残差超门槛、3 s 无响应、样本不足|停发、模式丢失、任务中止|是|
|F2|单帧异常 ODOMETRY 即锁存|高/中|`future_sample`、`sample_expired`、坏四元数|同上|是|
|F3|PX4 有效性位未消费|高（位置保持）|`xy_valid=false` 但数值有限|使用不可信位置|是|
|F4|视觉无视场/角度门控|中高|误检、视场外目标、映射错误|跟踪虚假视线|是|
|F5|视觉模式/帧号重启永久拒收|中|模式变化、设备重启、帧号回绕|视觉中断、故障|是|
|F6|配置未标定/限幅未执行|高（配置）|直接使用 dry/bench JSON|推力/姿态不匹配、无倾角保护|是|
|F7|默认 20 Hz ODOMETRY 偏紧|中|丢 1 帧|观测超时/速度无效|是|
|F8|日志漏写|中（证据）|高负载、锁竞争|计数只是下界|否，但影响验收|
|F9|`ready_for_manual_offboard` 语义|中（人因）|预热写出 >1 s|误读为可执行跟踪|是|
|F10|共享核心 `ready` 语义|中（人因）|无目标/失视 >1 s|两端都可能误报可切模式|是|
|F11|心跳 1 Hz / 1.2 s|中高|丢 1 帧心跳（2 s 间隔）|模式过期、锁存停发|是|

<a id="preflight-gates"></a>
### 5.3 上飞前门槛

1. 明确 sync 失效、`future_sample`、单帧过期、心跳丢失时是“停发保持”“跳过继续”还是“锁存中止”；用 900 s 以上日志统计触发频率。
2. 实测相机安装角、质量/推力/重量比、悬停推力、PX4 `MPC_THR_HOVER`，生成专用 `resolved.json`；不要用 `control_dry_run.json`/`control_hold_bench.json`。
3. 位置保持前确认 `xy_valid`/`v_xy_valid`/heading 可用；无该证据时禁止位置保持。
4. 增加/确认角度与视场合理性检查；用真实有效目标验证 bit0、角度符号、安装角、60 ms 时间；确认模式/帧号重启恢复。
5. 飞行检查单强制 `--odometry-hz=100`，报告实际接收频率和样本年龄。
6. 先用负向反例验证 `report_control.py` 判定，再用于验收。
7. 接受日志漏写；用 `control_stop`、周期计数和外部 `.exit` 交叉核对，不宣称逐帧完整。

<a id="config-fixture-caveat"></a>
### 5.4 配置夹具与限幅边界

`control_dry_run.json`/`control_hold_bench.json` 是仿真/台架夹具，不是实机标定；历史日志不能按 2026-11-19 对齐后的配置直接配对。当前名义值：`camera_tilt_rad=0.17453292519943295`（10°）、PN gain=6.0、`closing_speed=100.0`、`target_loss_hold_timeout_s=1.0`、`hover_thrust=0.16666666666666666`、`thrust_min/max=0.03/1.0`、`speed_max/tilt_max_deg=60.0/82.0`、`accel_max=60.0`、`truth=false`。`control_hold_bench` 仅多 `allow_unobserved_hold=true`。`tilt_max_deg`/`speed_max` 当前只是兼容字段，核心不执行限幅。

<a id="ros2-board-comparison"></a>
## 6. ROS2 与板端对照

两端链接同一份 `bearing_only_guidance_core`，共享 LOS、PN、姿态/推力与状态机；板端没有算法副本。等价性测试 `test_control.cpp` 将同一组带时间输入同时送入 BoardControl 和直接构造的核心，逐周期比较发送、姿态四元数、推力、位置、航向和掩码，容差 1e-6；这只覆盖所测输入序列，不是 ROS executor、DDS、PX4 接收或动力学对照飞行。

|环节|ROS2|RK3588 control|影响|
|---|---|---|---|
|里程计|DDS VehicleOdometry|MAVLink ODOMETRY|字段相同；频率/延迟/丢包不同|
|时间|仿真时钟|TIMESYNC→CLOCK_MONOTONIC|不能跨端传原始时间戳；板端额外检查同步|
|调度|估计/跟踪各自 50 Hz 定时器|单串口所有者 50 Hz，估计先于跟踪|相位和估计传递延迟不同|
|消息频率|DDS 上限 100 Hz|默认请求 20 Hz，可显式 100 Hz|核心 50 Hz ≠ 状态 100 Hz|
|观测|模拟测角设备消息|可选 UDP v1→observe|已实现视觉链路，未验收实机追踪|
|真值|支持真值/LOS|拒绝 truth=true|真实运行只用 LOS|
|模式|VehicleControlMode|心跳 base_mode/custom_mode|板端更新可能更慢，旧心跳不按周期刷新|
|恢复|核心按实际退出/意图解锁|还需 SIGUSR1 + 新鲜非 Offboard 心跳|板端更严格|
|发送许可|核心 heartbeat/send|还需 `--enable-control-tx` + `--sample-verified`|默认关闭，逐周期记录|
|姿态输出|VehicleAttitudeSetpoint|SET_ATTITUDE_TARGET，mask=7|协议表达不同，厂家接收未实测|
|位置输出|TrajectorySetpoint|SET_POSITION_TARGET_LOCAL_NED，mask=2552|忽略字段表达不同|

<a id="code-review"></a>
## 7. 代码审查结论

2026-11-14 发现的两项 P2 已修复，复现细节在 Git `96518e8:rk3588_onboard/docs/code_review_2026-11-14.md`：

1. **延迟 SET ACK 可能被当成恢复成功**：恢复不能只用 ACK 清除欠项，必须逐项 GET 读回原间隔；读回不符报 `RESTORE_REQUIRED`。退出后独立读回仍是必要流程。
2. **TIMESYNC 偏移平滑有符号溢出**：`(old*3+new)/4` 的 int64 乘加需范围检查或更宽中间类型；异常输入应使同步失效，不能返回可用状态。

审查同时确认：CTest、ARM64 静态编译和 PTY 高频 profile 覆盖通过；不等于实机运行或飞行验收。

<a id="history-timeline"></a>
## 8. 历史时间线

|日期|里程碑|当前解释|
|---|---|---|
|2026-11-13|早期 57600/1200 B/s 遥测与运行|已被后续 460800/921600 取代|
|2026-11-14|时间链路实现/台架：ODOMETRY=`timestamp_sample`、动态 TIMESYNC、100 Hz、RTT 最大 6.344 ms|阈值保留；原始日志不可恢复|
|2026-11-16|hezi v002 释放 ttyS9、待机视觉、60 s 同步、三轮检查|汇总保留；B02 97.04% 未通过已被 11-20 取代|
|2026-11-17|统一状态插值、state-match、发送审计与日志批次|历史细节在 Git；原始证据目录已移除|
|2026-11-18|部署身份/SHA256、配置来源复核|身份方法保留；原始读数不可恢复|
|2026-11-19|配置对齐仿真名义值|配置快照，不是实机标定|
|2026-11-20|RK3588 实机：921600、300 s control 14,297 帧、900 s B02 通过|当前权威结果；有效目标/PX4 采用/飞行仍未验收|
|2026-11-21|重建 ARM64：23/23 CTest，provenance 58 源码/1477 依赖匹配|新二进制 SHA 见 §9|

时间指标解释：RTT 是中位 4.959 ms、P95 5.414 ms、最大 6.344 ms（11-16）；同步覆盖稳态 100%、全程 77.31% 含初始化；映射年龄中位 7.226 ms、P95 9.928 ms、最大 19.451 ms。这些不等于绝对时间精度或闭环延迟。2026-11-16 B02 的 97.04% 覆盖率、19 条未来样本未通过长期稳定性；2026-11-20 B02 已通过（99.74 Hz/50.00 Hz/0 漏写）。

<a id="evidence-identity"></a>
## 9. 证据与部署身份

|声明|当前依据|原始证据状态|
|---|---|---|
|2026-11-20 实机台架|README §2；Git `e8a072a` 的历史文档|`artifacts/verification/*20261120d*` 本地（Git 忽略）|
|时间同步阈值/锁存|operations §5/§4|2026-11-16 汇总保留；`artifacts/logs/time-sync-*` 未保留|
|部署身份|本节；2026-11-18 历史文档在 Git|`read-only-20261118-*` 未保留|
|代码审查|§7|`artifacts/logs/review-20261114` 未保留|
|配置对齐|§5.4|配置 JSON 仍在仓库|
|风险登记|§5|完整 770 行原文在 Git `96518e8`|
|当前二进制|`artifacts/build/runtime-provenance.json`|2026-11-21 重建 ARM64 SHA256 `76b4399ae311b03057a97082716184f13eab65be6d9ff1c3030e112bdfb5fc35`；58 源码/1477 依赖匹配|
|11-20 历史程序|2026-11-20 报告|SHA256 `6ed34f86629a3be4deb9aae7614e1ce43b8537ac8fabfccd297ef2c82553edd2`|

可恢复的已删文档（文本）：

```bash
git show 96518e8:rk3588_onboard/docs/<path>
```

包括 `runtime_logic_and_risk_review_2026-11-19.md`、`runtime_verification_2026-11-13.md`、`telemetry_verification_2026-11-13.md`、`hezi_v002_uart_verification_2026-11-16.md`、`time_sync_hezi_v002_verification_2026-11-16.md`、`vision_interface_verification_2026-11-16.md`、`vision_standby_check_2026-11-16.md`、`control_runtime_verification_2026-11-16.md`、`unified_runtime_verification.md`、`board_test_commands_2026-11-19.md`、`offline_evidence_loop_verification_2026-11-19.md`、`offline_report_verification_2026-11-19.md`。

不可恢复的原始路径：`artifacts/logs/time-sync-20261114/`、`artifacts/logs/review-20261114/`、`artifacts/verification/read-only-20261118-*`、`artifacts/verification/state-match-20261117/`、`artifacts/verification/control-diagnostic-20261117/`、`artifacts/verification/baud-921600-20261117/`、`artifacts/packages/time-sync-verified-20261114/`。恢复 Markdown 不等于恢复原始日志。
