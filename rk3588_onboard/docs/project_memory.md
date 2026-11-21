# RK3588 项目记忆

## 2026-11-17 新飞控联合测试补充

- 新飞控15分钟run+vision：稳定阶段ODOMETRY约99.77Hz、同步有效100%，视觉约49.79Hz；22条诊断日志漏写，逐帧视觉记录与接收数量一致。用户手动核实两路退出码0，下载文件缺.exit，不补造。主要功能通过、日志完整性需复核。
- 新飞控300秒control禁发：原始日志与报告已按保留策略移除，见[证据索引](evidence_index.md)；稳定阶段同步100%、ODOMETRY99.77Hz、周期日志49.95Hz、视觉49.79Hz、全程未解锁非Offboard、控制禁发、退出0并恢复成功。17条日志漏写；有效视觉/跟踪控制/控制执行尚未验收。
- 当前本地修订修正无视觉时preview残留sync invalid原因文字，增加日志漏写的锁竞争/队列满分类；控制策略及非阻塞日志机制不改。未部署板卡，用户手动操作设备；不得自动上传或启动。

最后更新：2026-11-16。本页记录后续工作需要沿用的事实与用户选择，详细数字以[2026-11-16 测试汇总](test_summary_2026-11-16.md)为准；原始证据是否仍在见[证据索引](evidence_index.md)。不是对当前在线进程状态的永久保证。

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
- `vision`：独立视觉诊断，不开飞控串口；`run`：飞控时间诊断，不发送控制；`control`：50Hz共享核心及可选视觉UDP；发送需显式--enable-control-tx且--sample-verified，实际写出由control.jsonl回答。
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

不自动提交或推送；本次文档整理不运行新试验、不启动控制。重要原始日志在artifacts/verification/，被Git忽略，需要单独保留。当前部署哈希、回退路径和复测步骤见[2026-11-16 测试汇总](test_summary_2026-11-16.md)、[证据索引](evidence_index.md)及版本README。

## 正式测试资料入口

后续维护`docs/testing/`作为唯一正式操作手册目录，入口README、手动用例manual_cases和日志字段log_reference分工。hezi上电自动启动；手动并行诊断是在两个SSH窗口分别启动同一可执行文件的run与vision，不重复启动hezi，不等于联合跟踪控制闭环。默认B02为900秒稳定性，不主动中断通信。执行本轮前已按用户要求提交并推送基线0d88a7d；后续测试文档不自动提交。

900秒B02最新结果覆盖短测结论：ODOMETRY99.416Hz、视觉50.001Hz、正常退出恢复，但稳态同步覆盖97.0396%（未达目标）、future_sample19、reset变化17次、视觉日志丢弃115。不得再以60秒100%宣称长期稳定。原始报告已移除，见[证据索引](evidence_index.md)；后续先查同步重建及未来样本，保持阈值不变。

用户manual-01复测900秒：同步稳态覆盖98.18%，无未来样本，但reset23次、视觉诊断丢弃75。电脑analyze_mavlink旧代码访问31.norm报错，已兼容31/32仅元数据日志（旧采样验收不适用），无需板端更新。该报告已移除，见[证据索引](evidence_index.md)。

B02新增电脑端tools/report_stability.py，直接读取飞控/视觉日志与同级目录名.exit，打印逐项结论并生成父目录B02-report.md；不要求先执行两份JSON分析。已有输出拒绝覆盖。生成成功退出0不等于测试通过；报告不验证板端资源释放和两端哈希。

用户要求自动报告使用通俗语言，避免“稳态接收空洞”等术语；优先描述“最长多久没收到数据”“每秒收到多少条”“时间能否换算”，解释数字与实际影响，不直接输出内部字典。字段级术语留在详细日志手册。

2026-11-17新飞控同型号MICOAIR_H743_V2，但PX4为1.17.0（d6f12ad1c4f70ad3230afd7d86e971421e02fef4）。当前TELEM1=57600、TELEM3=921600、TELEM4=115200，实际连接口未知；57600/115200收到字节但未解出有效帧，不能断言链路通。板端原程序拒绝921600，现源码补齐，用户要求手动上传，不自动部署；步骤见testing/upgrade_921600.md。新固件不盲用旧版sample-verified及legacy-timesync。

2026-11-17用户要求TIMESYNC收件地址核对默认关闭。新版源码默认兼容，--legacy-timesync保留为别名；--strict-timesync-address显式启用严格检查，两者冲突拒绝。仅关闭此目标地址筛选，飞控来源/请求标记/RTT/时效等保留；run及control共用。没有自动部署，旧板端仍需legacy选项。详见timesync_address_policy.md。

## 2026-11-17 统一状态插值及新版hezi验收

- 姿态SLERP、位置/速度线性插值共享同一ODOMETRY括号；ROS2与板端共享核心。近似时间显式配置允许，正式有效位及帧号规则不放宽。
- 用户授权本轮直接设备测试；原程序已备份至/root/rk3588_onboard/backups/before-state-match-20261117-01/。首次部署a879c7519eb68c52e10ef6a77433259229cd4c13c3fbdbc324b01c78c55f88a9，保持禁发。
- 新版hezi60秒2989包，flags=0x0E、帧号逐次加1通过。300秒匹配独立重算14183次无不一致；稳定阶段13939/13942成功，1次future_sample后3次无括号，837条日志锁竞争漏写。不能称整体验收通过。原始证据目录已移除，见[证据索引](evidence_index.md)。
- 用户QGC确认xy_valid=false、v_xy_valid=false、heading_good_for_control=false；未解锁。位置保持发送与PX4采用未测，不绕过条件。COM_OF_LOSS_T=1、COM_OBL_RC_ACT=0。
- 手册docs/testing/state_match_and_offboard.md；report_control.py仅报告板端日志，不证明PX4采用。
- 日志写线程改为批量取队列后写盘，8项相关回归通过；最新板端固定入口SHA256=958c92f5c92a3203f57df99a323908f486bcf77f70240fd5c819bcc6eb6ab344。原a879版本备份至backups/before-log-batch-20261117-01/。
- 最新60秒禁发：启动20秒后1991/1991匹配，2286次独立重算全部一致，稳态无future_sample；108条锁竞争漏写、队列满0，未彻底解决。退出0、恢复原间隔读回成功。原始证据目录已移除，见[证据索引](evidence_index.md)。
