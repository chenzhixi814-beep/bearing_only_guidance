# RK3588 项目记忆

最后更新：2026-11-16。本页记录后续工作需要沿用的事实与用户选择，详细数字以[本轮测试汇总](test_summary_2026-11-16.md)及对应原始证据为准。不是对当前在线进程状态的永久保证。

## 用户已确认的工作方式

- 默认IPv4：ssh root@192.168.1.164；本轮默认认证失败后使用 ~/.ssh/id_ed25519_jetson_codex 成功，不因此改网络或认证配置。
- 板载程序更新固定入口 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，不另设并行运行文件名；hezi固定在 `/root/hezi`。配置、会话分别用configs/和logs/；保留回退文件，不自动启动程序或改启动项。
- 室内不能正常锁定，本轮只要求视觉数据流正确；不要以无法锁定阻止数据流验收。
- hezi的result−capture固定60ms暂按用户约定使用，不继续作为本轮问题排查；不把约定写成实测曝光精度，不自动改时效阈值或有效位。
- X为水平向右正、Y为垂直向上正，单位度；共享核心alpha=Y×π/180，beta=−X×π/180。相机安装角仍来自核心配置。
- ROS2和板端共用估计器、PN、姿态/推力与状态机；外围通信、时钟、调度和保护不同。用户已报告ROS2手动仿真初步正常，不扩大为实机飞行验收。

## 当前版本与运行入口

- hezi归档在vendor/hezi/versions/，v002-with-timestamp/bin/hezi已部署/root/hezi。v002是程序归档号，线协议版本为1，不混用编号。
- 协议为32字节、小端、EE16、8位累加校验；图像帧号、capture/result纳秒和目标/时间有效位独立解释。保留只读厂家协议原文。
- 视觉配置：`/root/rk3588_onboard/configs/vision_hezi_v1.json`；UDP独占127.0.0.1:12345，本轮hezi源端口5002（不是永久固定配置）。不和旧udp_receiver或另一个control共享端口。
- `vision`：独立视觉诊断，不开飞控串口；`run`：飞控时间诊断，不发送控制；`control`：50Hz共享核心及可选视觉UDP，默认禁止设定值发送，显式--enable-control-tx才允许。
- MAVLink姿态预热可发送核心有效预览，标记priming_only，不把它反馈为已执行追踪。人工解锁/切Offboard；故障后需SIGUSR1和新鲜非Offboard心跳重新准备。
- 板端无观测保持由共享allow_unobserved_hold显式开关控制，默认false；不能用待机全零报文假造观测。

## 已有实机证据

- hezi v002运行时释放ttyS9已验证；30秒独占读回约99.42Hz ODOMETRY，完整帧序号无缺口、采样无重复/倒退。每次仍要查/proc/fd，不自动停止hezi或用户会话。
- 视觉待机约50Hz、6000报文结构/校验通过；flags/frame_id/X/Y为0，不入核心属正常待机边界；日志丢弃1条不能说成网络丢包。
- hezi并行运行下60秒TIMESYNC：50/50响应接受，RTT最大6.344ms；20秒后覆盖100%，映射样本年龄最大19.451ms。全程覆盖含初始化不能直接用来否定稳态。
- run的live_diagnostic按now查询可能waiting_right_sample，不等于同步故障；应看sync_valid、ready与实际/约定采样时刻匹配。
- 原始视觉时间数值可与历史状态衔接；全局重置会切epoch，少量跨重置匹配拒绝属预期隔离。没有核实真实有效目标、绝对曝光时间精度或飞行闭环。
- ODOMETRY原间隔本轮读回10000µs，链路460800 bit/s；退出恢复GET确认、dirty=0。MAV_0_RATE沿用既有30000B/s，不能把请求频率、接收频率和刷新频率混为一谈。
- 本轮同步使用已核实固件的--sample-verified和异常目标地址兼容--legacy-timesync；换固件不能盲用。
- 板卡墙钟仍为1970年；计算用CLOCK_MONOTONIC，文件日期不能作版本证据。PID829是本轮快照，不是后续操作常量。

## 保留边界

不自动提交或推送；本次文档整理不运行新试验、不启动控制。重要原始日志在artifacts/verification/，被Git忽略，需要单独保留。当前部署哈希、回退路径和复测步骤见测试汇总及版本README。
