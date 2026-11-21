新增厂家视觉v1接口及独立 `vision` 诊断入口见[视觉接入说明](vision_interface.md)。下文“未接真实视觉”是接口加入前的阶段边界；现在control可通过`--vision-config`接UDP，但实机协议和飞行行为仍待验证。

# 统一核心与板端 control 运行入口

`control` 使用 ROS2 节点同一份 `LosEstimator`、`Guidance`、配置解析器和 ODOMETRY 状态接口。板端仅适配串口、时间域、50 Hz 调度与 MAVLink 发送。ROS2 使用仿真时间；板端使用 CLOCK_MONOTONIC，飞控采样时间经既有 TIMESYNC 转换。不能把主机仿真时间戳直接送进板端观测接口。

2026-11-20 已在 RK3588 实机台架运行 `control`，完成串口、视觉待机、时间链路和本地写出验证；有效目标、PX4 采用和飞行闭环仍未验收。本机 PTY 仍是串口模拟器，不能替代实机串口；详见[板载测试执行报告](testing/board_test_run_2026-11-20.md)。

## 参数与配置来源

|项|类别、单位、坐标与参考点|唯一来源与生效|
|---|---|---|
|ODOMETRY 状态|观测；位置 m，相对 PX4 局部原点；速度 m/s；四元数 wxyz 为 FRD→NED|同条消息；要求 frame_id、child_frame_id 均 LOCAL_NED|
|采样时间|观测，µs→ns，飞控时钟→板端单调域|经核实的 time_usec 与动态 TIMESYNC；`--sample-verified` 必须显式指定|
|连续性|观测，epoch 无量纲|同步失效、采样倒退或全局 reset_counter 变化时切段；不伪造分轴计数|
|核心周期|控制，50 Hz / 20 ms|BoardControl::period；绝对截止时间推进，错过周期跳过，不补发|
|状态与控制时效|控制，100 ms|共享核心 bog::age；传输完成也检查时效|
|模式新鲜度|控制，1.2 s|匹配 PX4 心跳的真实接收时间；不以 tick 时间刷新旧心跳|
|allow_unobserved_hold|控制策略，bool|共享跟踪控制配置；缺省 false，ROS2 YAML 显式 false；重建／重启生效|
|enable-control-tx|传输许可，bool|control 命令行，默认关闭；不是解锁／切模式命令|
|机体与跟踪控制参数|控制；单位沿用共享配置|一个 resolved.json；不自动复制仿真推力标定到实机|
|串口、采集时长、波特率|通信；设备、s、bit/s|命令行；支持57600/115200/460800/921600；两端须一致|
|ODOMETRY 请求频率|通信，20 Hz 或显式 100 Hz|沿用 time-telemetry 选项；仅临时请求，可恢复原间隔时才设置|

`allow_unobserved_hold=true` 在无目标观测时允许锁存新鲜位置和航向，发送位置设定值流以便人工进入 Offboard。ROS2 和板端均解析同一个开关；本轮未改变现有 ROS2 的 false 默认值。位置无效禁止保持；速度无效禁止追踪，二者独立。quality 不用作估计有效门槛。

## 发送许可与三个独立状态

打开串口、授予发送许可、该周期具备发送条件，是三个独立状态：

1. `control` 启动即打开串口；`mavlink`／`run` 也打开但不发送控制设定值。
2. 发送许可由 `--enable-control-tx` 显式授予，默认关闭。有许可但没有 `--sample-verified` 时，程序在创建会话前拒绝。
3. 某个周期是否真的写出，由 `control.jsonl` 回答：`control_cycle.tx_block_reason` 为 `null` 表示该周期有许可且产生了可交给发送队列的候选；否则给出唯一阻断原因。

台架和自动测试统一使用 `--enable-control-tx --sample-verified`，不再单独安排"禁发测试"；历史禁发归档仍可用 `--scope inhibited` 复查。发送许可不是解锁或切模式命令。

## 数据与调度

一个串口所有者完成：有限批次读取 → 逐字节成帧 → 来源筛选 → 时间映射 → 同条里程计输入核心。每到截止时间调用估计器 tick 和跟踪控制 tick，更新一个最新待发输出。没有真实视觉时不生成姿态目标。

`BoardControl::observe(bog::Observation)` 是进程内接入点：调用方必须提供板端单调域的采样／接收时间、有效或失视状态、角度 rad、run_id 和 epoch。现可通过可选的本地UDP v1适配器调用此入口；不提供CLI假目标生成器，不改变核心算法。

周期性 MAVLink 心跳只是设备身份维护；MAVLink Offboard 的持续设定值流由消息82或84本身提供，不发送 ROS OffboardControlMode。程序不会发送解锁、上锁、模式切换命令。

共享发送槽把遥测服务、心跳、同步和控制完整帧顺序写出，统一发送序号。控制输出不建历史队列；未开始发送的过期／失效帧直接取消。已部分写出的帧不得插入其他帧，100 ms 到期仍未发完则结束故障链路，不尝试继续发送新控制。执行类帧完整写出后才反馈 `Guidance::published`，预热帧只写出、不反馈；此反馈只代表本地写出，不代表 PX4 执行确认。

## 操作方法（未来台架使用，本轮未执行）

先根据实际机体准备经确认的 resolved.json，LOS 模式 `truth=false`。该文件解析自与 ROS2 相同的配置格式；若需要无视觉保持，应显式设置 `guidance.allow_unobserved_hold=true`。不要把仓库测试夹具当成实机标定。

默认只计算（仍会发身份心跳、同步与消息间隔交互；台架与测试统一加许可）：

```sh
./onboard_runtime_aarch64 control resolved.json /dev/ttyS9 300 460800 \
  /root/rk3588_onboard/logs/control-send-01 \
  --sample-verified --enable-control-tx --odometry-hz=100
```

会话目录必须不存在，父目录应提前创建。`--legacy-timesync` 仅用于已核实存在异常扩展目标字段的厂家固件，其他固件不要照搬。

`--enable-control-tx` 只授予本地设定值写出许可，不会解锁或切模式。查看 `control.jsonl`：`control_cycle` 记录每个调度周期的决策，`control_write` 记录最终组帧后的写结果，`control_sent` 记录通过写后检查的帧。`ready_for_manual_offboard=true` 表示本地连续发送超过一秒，不代表 PX4 已接受。

旧日志（`log_version` 缺失或 1）的周期 `reason` 来自共享核心；v2 日志另带 `cycle_id`/`tx_id`/`tx_block_reason`、估计器状态/观测时间/有效位和链路状态。判读发送会话时，先看 `control_cycle.tx_block_reason` 与 `has_latest`，再用 `tx_id` 关联 `control_encoded`、`control_write` 和 `control_sent`。计数关系为 `sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`；`control_stop` 的计数独立于异步日志队列。字段和证据优先级见[离线判读表](testing/log_reference.md#51-离线-control-报告发送审计--历史禁发)。

通信／同步／状态超时、重置或发送故障会停发并锁存。PX4 按其配置的 Offboard 丢失策略处理，本程序不擅自切换模式。恢复时必须：

1. 人工确认 PX4 已退出 Offboard，并恢复状态和同步。
2. 对该 control 进程发送 `kill -USR1 <PID>`，表示显式重新准备。
3. 等待后续新鲜非 Offboard 心跳被观察到，重新锁存位置并预热，然后才人工切回 Offboard。

仅心跳自动回到非 Offboard 不会恢复控制，因为心跳无法区分人工切换和飞控故障回退。重新准备会重建共享核心执行状态，清除旧保持点和滤波历史。SIGINT／SIGTERM 停止控制并沿用原有消息间隔恢复流程；不发送自动上锁。

## 日志与验证边界

control.resolved.json 保存完整解析配置（含 `log_version`）、实际命令行和构建 revision。control.jsonl 保存模式、里程计采样与接收时间、周期决策、候选终态、控制帧写出、故障、恢复交互以及退出摘要。写盘由一个有界后台队列承担：提交只等待队列簿记锁，磁盘写在锁外完成；队列满时丢日志并累计 `log_dropped_queue_full`。写盘错误会使控制停止。

control 模式不写传统 rx.bin、messages.csv 和 timing.jsonl；需要原始链路抓取时使用独立诊断会话，不能同时占用串口。日志是诊断证据，不是可靠审计队列，发生 dropped 后不能宣称逐帧记录完整。

本机测试包括发送许可/采样前置拒绝、共享无观测开关、保持点不跟随飞机、过期停发、显式重新准备、全局重置、有效观测产生姿态指令、模拟串口约50 Hz发送、人工状态接管、退出恢复消息间隔，以及每个候选的终态（过期、编码失败、组帧失败、写前取消、首写/部分写失败）和报告分级。ARM64 编译成功只证明可构建，不证明真实串口或飞行效果。

## 2026-11-17：禁发实机诊断与提示修正

新飞控300秒control禁发联合接收实测见[2026-11-20 测试报告](testing/board_test_run_2026-11-20.md)，步骤见[联合台架](testing/control_dry_run.md)。验证了同进程接收、稳定阶段同步、约50Hz周期记录和禁发；未验证有效视觉或Offboard执行。

本地修订将未建立执行、尚无视觉估计、心跳新鲜时的preview原因改为`waiting for visual observation`，避免残留初始化`sync invalid`。仅修改输出原因，不清除故障锁存、不改变发送判定。

control_stop与vision_stop增加`log_dropped_contention`（未立即取得队列锁）及`log_dropped_queue_full`（队列已满），两者之和为`log_dropped`。保持有界队列和非阻塞提交，不增加控制线程等待。旧日志只有总数，不能倒推出历史漏写原因；新分类也不直接表示传感器丢包。改动未部署板卡。

验证：完整20项CTest通过；最终收紧为仅未engaged时替换提示后，重新构建并补跑5项控制、视觉和共享核心回归，全部通过。ARM64静态程序已构建，SHA256为`ce03fc039c67463c2b9f0a758ee0f0b8da13d446f5c9a861d49e2e7c4476222c`。当时日志目录已移除，见[证据索引](evidence_index.md)。提示修改位于共享核心，因此ROS2也会采用该文字；未重新运行ROS2实机或仿真会话，未验收飞行效果。

## 2026-11-17：同步地址默认策略更新

新版默认忽略TIMESYNC异常收件地址，保留来源、请求匹配及时间质量检查；旧命令的--legacy-timesync可保留但不再必需。显式--strict-timesync-address启用严格检查，二者不能同时使用。此策略run与正式control一致；控制发送仍默认关闭。详见[地址策略](timesync_address_policy.md)。本文旧示例中legacy选项不再是新版的必需条件，历史测试结论不因此改变。

## 2026-11-20：发送审计与测试口径

`control` 的默认值不变：打开串口不等于发送，`--enable-control-tx` 仍是显式许可，`--sample-verified` 仍是硬前置。测试计划不再单独安排"禁发测试"，台架与自动测试统一带许可，是否真的写出由日志回答。

新增 `log_version=2` 与以下记录：

- `control_cycle`：每个实际执行的调度周期一条，带 `cycle_id`、`tx_block_reason`、`tx_id`（有候选时）以及链路/估计器/发送队列状态。
- `control_candidate`：候选在最终组帧前结束的终态。
- `control_write`：最终组帧后的写结果（`complete`/`partial`/`error`/`cancelled`）、OS 接受字节数、errno、最终载荷和时延。
- `control_ready`：首次建立就绪的时间戳，报告据此区分启动等待与就绪后故障。
- `control_transport`：每秒串口侧计数；`control_stop` 增加 `control_tx_frames`/`serial_tx_frames` 等累计值。
- `control --help` 现在可用，单独说明三个独立状态与发送前置条件。

`ControlLog` 提交改为等待队列簿记锁（磁盘写仍在锁外），队列上限 1024；正常会话不再因锁竞争丢日志。视觉稳定会话可完整跑通 `report_control.py --scope enabled` 的"启用发送本地证据检查通过"路径；具体证据见[发送审计记录](testing/control_tx_audit_2026-11-20.md)。
