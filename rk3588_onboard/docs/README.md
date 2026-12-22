# RK3588 板载文档

本目录固定为三份文档：

- **README.md**（本页）：当前状态、能力边界、安全规则、文档地图、快速开始、历史摘要。
- **[operations.md](operations.md)**：构建/部署、运行入口、control、时间同步、视觉、日志、测试、升级、备份。
- **[reference.md](reference.md)**：硬件/串口、视觉协议、风险登记、配置夹具、ROS2 对照、历史与证据。

详细历史会话和复现记录在 Git 历史；当前源码/测试才是最终依据。

<a id="purpose"></a>
## 1. 目的与范围

本目录对应 `rk3588_onboard` 独立 C/C++ 板载程序：`mavlink`、`vision`、`control` 等入口，以及 MAVLink 串口、TIMESYNC、ODOMETRY、视觉 UDP 和共享跟踪控制核心。它不是 ROS 包，电脑负责构建/部署，RK3588 负责运行。

<a id="status-2026-11-20"></a>
## 2. 当前状态（2026-11-20 实机台架）

当前结论：hezi v002 与统一板载程序已在 RK3588 实机台架运行；以下通过：

- 串口 `/dev/ttyS9` 921600，PX4 识别、心跳和身份正确；
- 300 s `run`：ODOMETRY 连续接收 99.70 Hz、同步 100%、消息间隔恢复；
- 视觉待机：约 50 Hz、协议/帧号/时间检查正常。当时按配置决定是否接纳近似时间，现行规则见[视觉 v1](operations.md#vision-v1)。
- 300 s `control`：14,297 帧 `complete + accepted`，0 写错误、0 漏写，84 位置设定值本地整帧写出；
- 900 s B02：飞控 99.74 Hz、视觉 50.00 Hz、同步保持、漏写 0，报告“通过”。

边界：全程未解锁、未进入 Offboard；没有有效目标输入，没有验证跟踪执行、PX4 接收/采用或飞行闭环。整帧写出只证明本地 OS 接受字节；`priming_only` 不是跟踪执行。

<a id="capabilities"></a>
## 3. 能力与证据

|部分|实现/部署|验证边界|
|---|---|---|
|视觉 v1|UDP 解析、observe 适配、`vision` 入口|待机约 50 Hz；有效目标未实测|
|串口共存|hezi 运行时不持有 ttyS9|30 s 独占读回约 99.42 Hz，完整帧序号无缺口|
|时间链路|TIMESYNC 动态映射、历史缓存、epoch 隔离|11-16 60 s 覆盖 100%、映射年龄最大 19.451 ms；11-20 B02 同步保持通过|
|共享核心|ROS2/板端同一 LOS、PN、状态机|本机对照、回归通过；不等于实机飞行|
|控制运行|50 Hz，显式许可后发 MAVLink 设定值|11-20 实机本地写出 14,297 帧；PX4 采用未验收|
|部署|固定入口 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，旧版备份|远端哈希、`--help`；不是飞行验收|

<a id="confirmed-unconfirmed"></a>
## 4. 已确认与仍未确认

已确认：

- X 水平向右正、Y 垂直向上正，单位度；`alpha=Y×π/180`、`beta=−X×π/180`。
- 时间轴为系统 `CLOCK_MONOTONIC`；全局 reset 会切 epoch，跨段匹配拒绝是预期。
- hezi 固定 60 ms 的 result−capture 是暂行约定，不是实测曝光精度。
- 板端固定入口、配置/会话目录和备份规则见 operations。

仍未确认：

- 真实有效目标/失视字段、实际相机安装、绝对曝光精度；
- PX4 是否接收/采用设定值，飞行闭环、故障处理和飞行指标；
- 实机专用配置（悬停推力、倾角/速度限幅）尚未标定。

<a id="safety-rules"></a>
## 5. 安全规则速查

- **发送门控**：串口打开、`--enable-control-tx`、周期 `tx_block_reason` 是三个独立状态；默认不发送。程序可请求切换模式，解锁由飞手控制。
- **本地写出 ≠ PX4 采用**；`published`/`complete` 只代表本地 OS 写入；`priming_only` 只代表预热。
- **时间**：RTT ≤20 ms、≥5 样本、3 s 时效、残差 >5 ms 重建、alpha-beta 1/2 与 1/4；ODOMETRY 年龄 100 ms；心跳 1.2 s。
- **故障**：健康待命时发送固定位置和航向，连续匹配视觉后切为姿态推力。持续无可用指令时请求 Position，串口断开由 PX4 的 Offboard 丢失保护处理。飞手负责切入 Offboard。
- **视觉**：bit0 目标有效、bit2 近似时间、bit3 result 有效；capture/result ns；帧号 mod 2³²；同帧冲突拒绝；100 ms 年龄。
- **配置用途**：控制 JSON 用于仿真和台架。参数边界、旧字段和运行时核对见[板端配置说明](../config/README.md)。
- **hezi 保持运行**：测试前只查 `/proc/*/fd` 和端口占用，不停止用户会话、不 `pkill -9`。
- **接线**：J11 针 1 悬空，不接飞控 5 V/电源；线束颜色未用万用表确认前不得上电。详见 reference。

<a id="doc-map"></a>
## 6. 文档地图

|入口|内容|
|---|---|
|[operations.md](operations.md)|构建/部署、6 个入口、control 门控/恢复、时间同步、视觉、日志字段、手动用例、升级/备份|
|[reference.md](reference.md)|SSH/环境、J11/相机、PX4 UART、视觉协议、风险 F1–F11/上飞门槛、配置夹具、ROS2 对照、历史/证据|
|[TEST_COMMANDS.md](../TEST_COMMANDS.md)|长期维护的测试命令总表|
|[../README.md](../README.md)|包级目录、构建和阅读顺序|
|[厂家 v1 协议](../vendor/hezi/视觉数据帧协议_v1.md)|协议原文，字段不改写|

<a id="quickstart"></a>
## 7. 快速开始

```sh
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
sh rk3588_onboard/tools/build_runtime.sh
scp -O rk3588_onboard/artifacts/build/onboard_runtime_aarch64 \
  root@192.168.1.164:/tmp/onboard_runtime_aarch64.new
ssh root@192.168.1.164
pgrep -af '[o]nboard_runtime'
sha256sum /tmp/onboard_runtime_aarch64.new
```

确认无测试进程后备份并替换固定入口，`--help` 自检。最小检查顺序：`mavlink` 完整通信检查 → `vision` 待机 → `control` 台架；每步看 operations 对应章节，不要把退出 0 当作验收。

<a id="history"></a>
## 8. 历史摘要与证据

|日期|结果|当前状态|
|---|---|---|
|11-13|早期 57600/1200 B/s|被后续取代|
|11-14|时间链路：ODOMETRY sample time、动态 TIMESYNC、100 Hz|阈值保留；原始日志不可恢复|
|11-16|hezi v002 释放 ttyS9、待机视觉、60 s 同步|B02 97.04% 未通过，已被 11-20 取代|
|11-17|统一状态插值、state-match、发送审计|历史细节在 Git|
|11-18|部署身份/SHA256|方法保留；原始读数不可恢复|
|11-19|配置对齐仿真名义值|配置快照，不是标定|
|11-20|实机台架 + 300 s control + 900 s B02 通过|当前权威结果|
|11-21|重建 ARM64：23/23 CTest，provenance 匹配|历史 ARM64 SHA256 `76b4399a…`|
|12-02|新版 `control`，31/31 CTest 通过，RK3588 两次 30 s 未解锁台架通过|ARM64 SHA256 `5f04e6df…`，默认配置、实时摘要及零设定值写出|

2026-12-02 验证使用 `/dev/ttyS9`、921600 bit/s 和 100 Hz ODOMETRY 请求。终端独立运行 1501 个周期，留档运行 1500 个周期，两次均返回 `PASS`，各有 54 个 MAVLink 整帧写出，控制设定值均为 0，两次均读回原间隔 10000 µs。留档核对了两份配置快照和终端计数，收到 1494 个协议有效的视觉待机包，映射后里程计平均接收 99.72 Hz，审计日志漏写为 0。验证层级覆盖本机 PTY/UDP 消息回归与未解锁台架，飞行闭环未验收。[台架核验记录](../artifacts/verification/control-cli-20261202-160044/bench-check.txt)

当前二进制 provenance：`rk3588_onboard/artifacts/build/runtime-provenance.json`。2026-11-20 报告中的程序 SHA `6ed34f86…` 是历史程序；11-21 重建程序为 `76b4399a…`。证据是否仍在本地、哪些原始日志不可恢复，见 [reference §9](reference.md#evidence-identity)。
