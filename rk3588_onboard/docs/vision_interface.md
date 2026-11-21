# hezi 扩展v1视觉接口与板端测试

接口已实现，使用厂家32字节协议及旧udp_terminal_v2的本地UDP入口。共享跟踪控制算法不变。新增：v1字段解码、时间/帧号检查、独立诊断入口、control中的UDP接入，以及MAVLink姿态预热。后续已完成待机数据流、串口共存和同步检查；有效目标、真实曝光精度与飞行闭环尚待验证。

## 参数语义

|参数／字段|类别、单位与参考|来源和生效|
|---|---|---|
|监听地址／端口|通信，IPv4 UDP|固定127.0.0.1；默认12345，沿用旧工程；可在vision配置指定port，启动时独占绑定|
|X、Y|观测，int16/100，度；X水平向右正、Y垂直向上正|用户2026-11-16明确确认；不从状态1的非待机位推导目标有效|
|alpha／beta|核心观测，rad，相机C系|alpha=Y×π/180，beta=−X×π/180；配置vision_hezi_v1.json显式保存|
|相机安装角|控制几何，rad|现有resolved.json的camera_tilt_rad，不在UDP适配器另设默认安装角；实际相机安装仍须与配置一致|
|capture_time_ns|观测，CLOCK_MONOTONIC ns|帧14～21；只用有效采集时间匹配历史里程计，不用接收时间或完成时间代替|
|result_time_ns|诊断，CLOCK_MONOTONIC ns|帧22～29；bit3有效时检查capture≤result≤receive|
|目标有效|观测bool|帧30 bit0；false传给核心明确失视状态|
|近似时间|时间精度属性|bit2；allow_approximate_time默认false，仍记录诊断，只有显式true才允许送核心|
|观测年龄|控制，100 ms|共享核心bog::age；UDP先检查接收年龄，核心计算时仍再检查|
|video_mode|观测来源筛选|可显式配置0/32/160/128；未指定时固定本会话首个可接入模式，切换模式不混入旧相机历史|
|帧号连续性|观测，uint32|支持正常模2^32回绕；相同帧号相同内容去重，同号不同内容拒绝；无法区分的乱序／重启拒绝并记录|

alpha/beta符号已通过共享los_ned几何测试：前视安装时，X正得到机体右侧视线，Y正得到机体上方视线。这里验证的是约定到核心的数学映射，不代表相机实际安装已经标定。

## 先测视觉，不开飞控串口

新程序可单独监听hezi，不必先跑control。按用户要求，新版已直接替换固定入口 `bin/onboard_runtime_aarch64`，旧版保存在backups；配置放 `configs/vision_hezi_v1.json`。

```sh
cd /root/rk3588_onboard
mkdir -p logs
./bin/onboard_runtime_aarch64 vision 120 logs/vision-v1-01 \
  --vision-config configs/vision_hezi_v1.json
```

会话目录必须是新目录。需要提前保证旧udp_receiver或另一个control未占用12345；程序不设置SO_REUSEADDR/SO_REUSEPORT，端口冲突会报错，不会抢包或自动结束其他程序。

在另一个终端按厂家的既有启动方式运行新版 `/root/hezi`。本轮替换hezi后保持停止，没有替用户选择工作目录、参数或启动项。普通用户手动启动时仍应遵循厂家配套资源路径要求。

终端约1秒一条vision_summary，重点看：

- datagrams／receive_hz：接收报文次数及平均频率。
- new_frames／new_frame_hz：通过结构、时间顺序检查的新结果次数／频率，不是传感器独立采样率；重复帧不计入。
- eligible_observations：通过时间、映射和模式检查的观测数，包含明确失视；诊断入口不会转发核心。
- receive_age_ms／capture_age_ms：最近报文接收年龄／最近新帧采集年龄。

`logs/vision-v1-01/vision.jsonl`逐帧记录raw_hex、来源、版本、frame_id、X/Y、有效位、两个原始时间、接收时间和拒绝原因。`vision.resolved.json`保存实际配置。可在另一终端查看：

```sh
tail -f /root/rk3588_onboard/logs/vision-v1-01/vision.jsonl
```

移动目标到图像右侧／上侧，核对X／Y分别为正；遮挡目标，核对bit0清零；检查重复发送时帧号和两个时间均不变；观察capture_age_ns、capture_to_result_ns和result_to_receive_ns。板端墙钟可能为1970年，不影响CLOCK_MONOTONIC差值，但不能用文件日期判断程序版本。

## 与飞控共同诊断

独立vision退出、释放端口后，可在control启动参数中增加同一个配置文件：

```sh
./bin/onboard_runtime_aarch64 control configs/resolved.json /dev/ttyS9 120 460800 \
  logs/control-vision-v1-01 --sample-verified --legacy-timesync --odometry-hz=100 \
  --vision-config configs/vision_hezi_v1.json
```

`configs/resolved.json`是需要另外准备并核对的机体/跟踪控制配置，不是本接口包中的视觉配置；不要把仿真夹具当作实机标定。`--legacy-timesync`仅用于此前核实存在异常目标地址字段的厂家固件。

不加 `--enable-control-tx`（或缺少 `--sample-verified`）时不发控制设定值，但仍有身份心跳、时间同步、消息间隔交互。control.jsonl中的vision_frame带 `forwarded=true` 表示已经调用核心观测入口；不是飞控已执行。alpha_rad/beta_rad只在实际转发时记录。

UDP与串口在同一poll中等待。每轮UDP最多16报文，并在约2ms工作预算后让出；核心依然50Hz。历史状态匹配复用LosEstimator，不增加另一套TimeMatcher或重复视觉校时。

旧版协议0、未知版本、错误长度/帧头/校验、保留位异常、无效采集时间、未来/过期时间、重复/冲突/乱序等都会记录原因，不送入核心。hezi重启导致帧号回退时不会猜测为新运行：诊断会话应重新启动；控制故障后按原流程人工退出Offboard并SIGUSR1重新准备，重置视觉连续性。模式变化同样需要重新确认来源。

## 实际控制的区别

只有同时具备 `--enable-control-tx` 与 `--sample-verified` 才允许设定值写串口；实际写出由 `control_write` 记录。与ROS2分开发OffboardControlMode不同，MAVLink必须在人工进入Offboard前先提供持续设定值流。因此核心产生有效姿态预览且请求保活时，板端可以发送这个预览作为预热；日志标为 `priming_only=true`，不调用核心published来冒充追踪执行。进入实际armed+Offboard后，按核心send决策发送并反馈完整写出。

已有无视觉保持仍受共享 `guidance.allow_unobserved_hold` 开关控制；视觉失视使用bit0通知核心，按既有宽限→位置保持处理；完全停发、时间无效等可能触发超时故障，不能等同于明确失视。

启用发送前仍需完成实机时间戳参考点/精度、图像来源、安装角、推力参数、PX4接收和故障策略验证。本轮先做诊断，不自动启动飞控控制。

## 配置与文件

`config/vision_hezi_v1.json`记录本轮用户确认的度制、轴交换与符号；默认监听端口只在程序VisionConfig中定义。可添加 `port` 改端口、`video_mode`固定来源；修改后重启生效。不要复制控制日志中的近似时间当成精确采集时间。

厂家原文保留不变：[原始协议](../vendor/hezi/视觉数据帧协议_v1.md)。旧udp_terminal_v2仍作为参考工具保留，未改写成新协议接收器。不要让旧工具与新程序同时占用相同UDP端口。

本轮实机时间诊断的步骤、结果和边界见[2026-11-20 测试报告](testing/board_test_run_2026-11-20.md)与[证据索引](evidence_index.md)。

三轮实机结果及RTT／覆盖率／样本年龄的解释见[2026-11-16 测试汇总](test_summary_2026-11-16.md)。
