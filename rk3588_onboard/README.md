# RK3588 板载程序

这里是独立的 C/C++ 板载开发目录，不是 ROS 包。电脑负责构建和部署，RK3588 负责运行。

**目前已完成飞控通信、制导核心回放和板端预览；真实视觉尚未接入，尚未实现实机控制闭环。**

## 当前能力

|部分|已实现|验证边界|
|---|---|---|
|飞控通信|串口心跳、遥测请求、日志、断线恢复、退出恢复消息间隔|57600 方案已做未解锁台架验证|
|高频遥测|新增 guidance-telemetry / guidance-readback|460800 方案已有代码和测试，需另行实机验收|
|制导运行|复用现有 LOS 估计与制导核心，支持回放、诊断、预览|主机与 ARM64 回放一致；预览不发送控制|
|视觉输入|保留厂家 UDP 工具，预留观测适配接口|单位、轴向、曝光时间、帧号、失视语义待确认|
|控制输出|姿态与位置目标 MAVLink 编码|只生成测试字节，没有真实控制发送器|

```text
PX4串口 → MAVLink探针 → 原始日志 → preview预览（不控制）

厂家视觉UDP → 观测适配〔待接入〕→ LOS估计/制导核心 → 控制发送〔待实现〕
```

## 阅读顺序

1. [当前状态与下一步](docs/integration_status.md)：验证到了哪里、还缺什么。
2. [构建、运行与部署](docs/development_and_deployment.md)：电脑与板卡各执行什么。
3. [运行接口与数据语义](docs/mavlink_runtime.md)：模式、坐标系、时间与有效性。
4. [串口探针操作](tools/mavlink_probe/README.md)：采集、恢复与分析。

按需查阅：

- 硬件：[连接与访问](docs/hardware_and_access.md)、[载板引脚](docs/carrier_pinout.md)、[飞控串口调查](docs/px4_micoair743v2_uart.md)。
- 视觉：[UDP 协议](docs/udp_protocol.md)、[厂家程序与串口占用](docs/vendor_application.md)。
- 高频方案：[配置与验收方法](../docs/design/guidance_telemetry_profile.md)。
- 历史证据：[早期遥测报告](docs/telemetry_verification_2026-11-13.md)、[后续运行验收](docs/runtime_verification_2026-11-13.md)。两份报告对应不同阶段。
- 维护：[备份与恢复](docs/backup_inventory.md)、[代码审查](docs/code_review_2026-11-14.md)。

## 目录用途

|位置|用途|
|---|---|
|src/runtime.cpp|回放、诊断与预览入口|
|include/rk3588_onboard/|MAVLink、串口、时间同步与核心适配|
|tools/mavlink_probe/|独占飞控串口的诊断探针与测试|
|tools/udp_terminal_v2/|保留的厂家 UDP 工具包|
|tools/build_runtime.sh、test/|构建入口与运行程序测试|
|docs/|操作、接口和验收说明|
|reference/|硬件资料与厂家历史快照；不是生效配置|
|artifacts/|本地构建、部署包和日志；被 Git 忽略，重要证据需单独备份|

启动前核对串口和 UDP 端口占用，不同时运行多个串口读者。不要覆盖或自动恢复厂家 hezi 及看护进程。电脑源码路径与板卡部署路径不同。
