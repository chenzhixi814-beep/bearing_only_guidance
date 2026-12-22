# 板载操作手册

本文件覆盖构建、部署、运行、控制发送、时间同步、视觉、日志、测试和恢复。状态与证据见 [README](README.md)，硬件/风险/历史见 [reference](reference.md)。命令默认在板卡 SSH 终端执行；标为“电脑执行”的除外。

<a id="build-deploy"></a>
## 1. 构建、部署与回退

电脑维护源码、交叉编译和上传；RK3588 只运行 ARM64 程序。本目录独立使用 CMake，**不使用 colcon**。

```sh
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
sh rk3588_onboard/tools/build_runtime.sh
```

脚本先构建本机程序并运行全部 CTest，再交叉编译 ARM64 静态程序，最后写构建来源记录。需要 CMake、C/C++ 编译器、Eigen3、nlohmann_json、`python-zig`；MAVLink 头文件默认 `/home/lazzzy/Projects/mavlink/out`，可用 `MAVLINK_HEADERS=` 覆盖。

|产物|位置|
|---|---|
|本机测试程序|`rk3588_onboard/artifacts/build/runtime/onboard_runtime`|
|ARM64 部署程序|`rk3588_onboard/artifacts/build/onboard_runtime_aarch64`|
|构建来源/哈希|`rk3588_onboard/artifacts/build/runtime-provenance.json`|

固定板端入口为 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`；配置在 `/root/rk3588_onboard/configs/`，会话日志在 `/root/rk3588_onboard/logs/`。替换前备份旧程序并核对 SHA256，不另设并行入口。

```sh
sha256sum rk3588_onboard/artifacts/build/onboard_runtime_aarch64
scp -O rk3588_onboard/artifacts/build/onboard_runtime_aarch64 \
  root@192.168.1.164:/tmp/onboard_runtime_aarch64.new
ssh root@192.168.1.164
pgrep -af '[o]nboard_runtime'
```

确认没有测试进程后，备份并同目录替换；`--help` 成功只证明入口可执行，不代表串口、PX4 或飞行验收。回退时成对恢复旧二进制及其配套的完整 JSON，并重新核对哈希。旧程序要求两个现已可选的字段，详见[板端配置说明](../config/README.md)。构建目录可重建；`artifacts/verification` 中的原始证据需单独保留。

<a id="entrypoints"></a>
## 2. 六个运行入口

同一个程序提供 6 个入口，另有 `--help`。入口名跟在程序名后。

|入口|用途|输入|控制发送|
|---|---|---|---|
|`mavlink`|完整飞控通信检查、实时摘要、消息间隔管理|串口|否|
|`vision`|独立视觉 UDP 诊断|本机 UDP|否，不打开飞控串口|
|`control`|共享估计/跟踪控制核心并发送设定值|串口，可选视觉 UDP|显式许可后才可能写出|
|`replay`|按事件重新运行算法|JSON 配置 + stdin 事件|否|
|`inspect`|统计 CRC 有效帧及首个 PX4 心跳的 system ID|`rx.bin` 路径或 `-`|否|
|`time-inspect`|复算时间匹配，支持按行重放和历史单点查询|`timing.jsonl` 路径或 `-`，可选时间参数与 `--assert`|否|

```text
程序 mavlink 串口 时长秒 波特率 [新日志目录] [时间选项]
程序 vision 时长秒 [新日志目录] [--vision-config 配置]
程序 control 串口 时长秒 波特率 [新日志目录] [选项]
程序 inspect <rx.bin|->
程序 time-inspect <timing.jsonl|-> [--sample-ns N --now-ns N] [--assert]
```

完整 `mavlink` 检测省略新日志目录时只输出终端摘要和最终结果。

`mavlink` 自动检测心跳、TIMESYNC 和 ODOMETRY，并在退出时恢复并读回本次可能改动的 ODOMETRY 间隔。同一时间只能有一个串口读取者。

`inspect` 和 `time-inspect` 的输入参数写 `-` 时从 stdin 读取。`replay` 执行共享算法，`inspect` 检查 MAVLink 原始帧，`time-inspect` 使用日志中的接收时刻和映射样本复算时间匹配。输出字段和退出码见 [TEST_COMMANDS §2.1](../TEST_COMMANDS.md#offline-entrypoints)。

<a id="runtime-interfaces"></a>
## 3. 运行接口与数据语义

- `replay`：完整配置 JSON + stdin 事件 JSONL，stdout 为核心 JSONL。
- `inspect` 读取原始 MAVLink 字节，输出有效帧数、PX4 身份和固定契约诊断字段。
- `time-inspect` 默认按日志行序处理，遇到内嵌观测即查询。单点模式用同次板端启动的单调时钟纳秒值，按接收时刻重放截至历史计算时刻的同步与里程计，再查询一次。
- `mavlink`：单串口所有者，接收心跳、TIMESYNC、ODOMETRY，写诊断日志；不发送控制设定值。
- `control`：同一 50 Hz 循环先估计、后跟踪控制；可选视觉 UDP；发送默认关闭。

板载 SITL 默认读取仓库的 `rk3588_onboard/config/flight-control.json` 和 `flight-vision.json`。会话的 `onboard/control-01/control.resolved.json` 记录程序实际解析值。ODOMETRY 要求 `frame_id`/`child_frame_id` 为 `LOCAL_NED`，位置 m、速度 m/s、四元数 wxyz 为 FRD→NED。采样时间 `time_usec` 按 PX4 生产端契约表示 `timestamp_sample`；转换见 §5。位置与速度有效性分别检查，quality 不作为门槛。

82/84 编码：82 为 `SET_ATTITUDE_TARGET`（q + thrust，mask=7）；84 为 `SET_POSITION_TARGET_LOCAL_NED`（位置 + yaw，mask=2552）。完整写出只代表本地 OS 接受字节，不代表 PX4 接收或采用。

<a id="control-runtime"></a>
## 4. control 运行与发送门控

板端默认配置是 `/root/rk3588_onboard/configs/{flight-control.json,flight-vision.json}`。用 `--enable-control-tx` 显式授权发送，省略会话目录即可只看终端的 `OFFBOARD` 帧摘要。需要配置快照和逐帧审计日志时指定新目录。SITL 继续指定自己的两份配置。实飞显式指定经验证的专用配置和新目录。 [台架命令与摘要判读](../TEST_COMMANDS.md#41-终端测试与摘要解读) [真实飞行测试命令](../TEST_COMMANDS.md#control-flight-test)

<a id="tx-gating"></a>
### 4.1 三个独立状态

1. 串口是否打开；
2. 是否授予 `--enable-control-tx`；
3. 该调度周期是否具备发送条件（`control_cycle.tx_block_reason`）。

许可不解锁、不切模式；程序不发送解锁或模式命令。默认不发送；实际写出看 `control.jsonl` 的 `control_cycle`、`control_write`、`control_sent`。

<a id="control-scheduling"></a>
### 4.2 调度与时效

|项|值/含义|
|---|---|
|核心周期|50 Hz / 20 ms，绝对截止时间推进，错过周期跳过，不补发|
|状态/控制时效|100 ms（共享 `bog::age`），传输完成也检查|
|模式新鲜度|1.2 s；按 PX4 心跳真实接收时间，不以 tick 刷新旧心跳|
|串口/时长/波特率|命令行；支持 57600/115200/460800/921600，两端一致|
|ODOMETRY 请求|默认 20 Hz，可显式 100 Hz；仅临时请求，能恢复原间隔才设置|

板端开机后校验 PX4 心跳、TIMESYNC 和里程计。链路健康后记录 `control_link_ready`。短暂失视只重新确认视觉。链路故障恢复时重新校验有效输入，可恢复故障连续 5 个健康周期后解除锁存。

<a id="fault-recovery"></a>
### 4.3 Offboard 退出与恢复

手动切入 Offboard 前，无目标时用有效 NED 位置和航向预热；连续匹配并生成有效制导指令后改发姿态推力预热。PX4 切入 Offboard 后可采用已经在发送的姿态指令，板端用后续心跳确认模式。进入 Offboard 后锁存最近有效位置和航向，直到连续匹配 `offboard_matched_frames` 个独立视觉帧并生成姿态推力指令。默认 3 帧，切换设定值类型时 PX4 保持 Offboard。

定位、姿态和通信健康时，视觉中断后可续发上一条完整写出的新姿态推力指令。其有效时段自首次写出起最多 `offboard_command_timeout_ms` 毫秒，默认 150，重复写出不延长该期限。超时后回到位置等待并锁存最近有效点。等待期间新里程计继续刷新缓存，正在发送的保持点固定。仅同一参考系内允许在里程计暂时失效时继续保持旧点。检测到定位重置或飞控时间倒退时，立即撤销旧点，等待新参考系有效样本。

已解锁 Offboard 下，无可用设定值能完整写出达到同一时限时，板端请求 Position，以 PX4 心跳确认实际模式。串口断开时由 PX4 自身的失联保护处理。实机验收前读回 `COM_OF_LOSS_T` 和 `COM_OBL_RC_ACT`。退出后恢复位置预热，飞手重新切入 Offboard。

终端和自启动摘要的 `VISION` 行显示当前帧 X/Y 和 α/β（均为度）及匹配状态。姿态帧显示板端期望和 ODOMETRY 当前姿态的横滚、俯仰、偏航（度）。`desired_thrust` 是板端发送值，`px4_thrust_sp` 是被动接收的 PX4 `ATTITUDE_TARGET.thrust`（消息 83），两者均归一化。没有有效回传时显示 `N/A`，板端不会为此修改飞控发流配置。

<a id="log-v2"></a>
### 4.4 log_version=2 与发送审计

`control.resolved.json` 的 `board_runtime.log_version=2` 起包含：

- `control_cycle`：每周期一条，含 `cycle_id`、`tx_id`、`tx_block_reason`、链路/估计器/队列状态；
- `control_candidate`：候选终态（`expired`、`encoding_error`、`framing_error`、`overwritten`、`cleared_no_output`、`fault_cleared`、`reset`）；
- `control_write`：`complete`/`partial`/`error`/`cancelled`，`bytes_accepted`、`errno`、最终载荷、`post_write`、时延；
- `control_ready`：首次就绪时间；
- `control_transport`、`control_stop`：帧数、写错误、部分写、EAGAIN、deadline、poll 次数。

计数关系：`sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。`serial_total` 是串口整帧写出数，`sent_total` 是写后接受数。旧会话可仍用 `--scope inhibited` 复查，新字段缺失时显示“未记录”。

<a id="time-sync"></a>
## 5. 时间同步

<a id="sync-thresholds"></a>
### 5.1 质量门槛

|项|门槛/含义|
|---|---|
|RTT|≤20 ms；超过则拒绝并重建|
|接受样本|至少 5 个才 `valid`|
|时效|最后接受响应距今 <3 s|
|残差/回退|偏移预测残差 >5 ms 或远端时间倒退时重建|
|估计|alpha-beta，α=1/2、β=1/4；只估计偏移/漂移，不改系统时间|
|请求|约 1 Hz，由单串口所有者发送|

不把 RTT/2 当作误差上界；`valid` 不等于绝对时间精度已用外部真值验证。

<a id="odometry-mapping"></a>
### 5.2 ODOMETRY 映射与匹配

```text
sample_ns = time_usec_µs × 1000 − offset_ns
```

`offset_ns = PX4 − RK3588`。只有采样语义核实、同步有效且数据可匹配时才提供 `sample_ns`。观测年龄 >100 ms、未来样本、倒退/重置跨 epoch、缺左右括号均拒绝；不外推。同步失效、远端回退或里程计重置会切 epoch，缓存不得跨段匹配。

`timing.jsonl` 匹配 reason：`sync_invalid`、`future_observation`、`observation_expired`、`missing_left_sample`、`waiting_right_sample`、`sample_gap`、`time_matched_only`。`time_matched_only` 只表示时间/几何匹配，不表示跟踪控制就绪。

<a id="address-policy"></a>
### 5.3 TIMESYNC 收件地址策略

|选项|行为|
|---|---|
|默认|忽略回复目标地址异常；仍核对 PX4 sysid/compid、请求 ts1、RTT、样本数、3 s 时效|
|`--strict-timesync-address`|要求目标地址为本板或允许的广播形式|
|`--legacy-timesync`|兼容旧命令的别名，与默认一致；不能与 strict 同用|

`CLOCK_POLICY.legacy_timesync=1` 表示兼容，0 表示严格。`control.resolved.json` 的 `board_runtime.strict_timesync_address` 记录实际选择。旧版默认严格，旧板端命令仍需 legacy；不要盲用于未知固件。

<a id="vision-v1"></a>
## 6. 视觉 v1

|字段|语义|
|---|---|
|X/Y|int16/100 度；X 水平向右正、Y 垂直向上正|
|alpha/beta|`alpha=Y×π/180`，`beta=−X×π/180`；相机 C 系 rad|
|`capture_time_ns`|帧 14–21，`CLOCK_MONOTONIC` 纳秒。bit1 置位且通过校验时，用于匹配历史里程计。|
|`result_time_ns`|帧 22–29；bit3 有效时检查 `capture ≤ result ≤ receive`|
|目标有效|帧 30 bit0；false 明确失视|
|采集时间精度|bit2 标注本帧唯一的采集时间是否近似。两种采集时间均可用，日志字段为 `capture_approximate`。|
|年龄|100 ms；UDP 先检查接收年龄，核心再检查|
|video_mode|可配 0/32/160/128；未指定时固定本会话首个可接入模式|
|帧号|uint32，mod 2³² 回绕；同帧同内容去重，同号不同内容拒绝|

监听固定 `127.0.0.1:12345`（可在 vision 配置指定 port），启动时独占绑定。独立 `vision` 默认加载 `/root/rk3588_onboard/configs/flight-vision.json`，`--vision-config` 可显式指定其他文件。`vision` 独立运行不打开串口；`control` 默认接入同一视觉配置，可用 `--vision-config` 覆盖，或用 `--no-vision` 跳过。有效目标、真实曝光精度和飞行闭环仍未验收。

<a id="log-fields"></a>
## 7. 日志与字段速查

会话目录：

```text
rx.bin          原始接收字节（含错误/不完整帧）
messages.csv    每条 CRC 有效消息的元数据与部分解码
events.log      身份、请求、ACK、同步、恢复事件
timing.jsonl    每行同步或 ODOMETRY 时间记录
```

`control` 另有 `control.jsonl`、`control.resolved.json` 和外部 `.exit`。stdout/stderr 不会自动保存；需要时在命令末尾重定向到会话目录外的 `console.log`。

### 7.1 终端与 events.log

- 完整检测的 `MAVLINK` 每秒分行显示链路、同步、里程计实收与有效样本频率、间隔事务和完整串口写入统计。结束时输出 `MAVLINK_RESULT`，包括原因与恢复状态。
- `events.log`：`START`、`CLOCK_POLICY`、`PX4_ID`、`SEND`（510 查询/511 设置）、`RESULT`（ACK、`interval_received`、`original`）、`PROFILE_READY`、`TIMESYNC_ADDRESS`、`TIMESYNC`、`CLOCK_DRIFT`、`CLEANUP`、`MANAGED`、`STOP`、`ARMED_ABORT`、`SERIAL_DISCONNECTED`、`RESTORE_REQUIRED`。
- `ack=0` 是接受；`ack=-1` 是未取得匹配 ACK，不是飞控拒绝。`MANAGED.dirty=0` 也可能只是从未设置；`RESTORE_REQUIRED` 表示仍需独立 GET 读回。

### 7.2 timing.jsonl 与 control v2

`timing.jsonl` 保存同步/ODOMETRY 记录与匹配结果；字段包括 `received_ns`、`sample_us_px4`、`offset_ns`、`sample_ns`、`epoch`。历史记录有效不代表当前查询有效；匹配器仍检查距最后接受同步 <3 s。

`control_cycle.tx_block_reason` 取值为 `null`（可发送候选）或 `log_write_failed`、`tx_disabled`、`heartbeat_stale`、`sync_invalid`、`odometry_stale`、`fault_latched`、`core_fault`、`no_observation`、`estimator_waiting`、`target_lost`、`holding`、`no_output`。`control_write.post_write` 取值为 `accepted`、`rejected_expired`、`rejected_latched`、`generation_mismatch`、`rejected_stopping`；`control_write.reason` 包括 `partial_then_*`、`disconnect_before_write`、`first_write_error`、`deadline`、`validity_recheck`、`runtime_stopping`、`missing_transport_result`。

`control_stop` 的 `encoded_total`、`serial_total`、`sent_total`、`priming_total` 独立于异步日志队列；日志漏写时逐条计数只是下界。`log_dropped` 是按类型统计的漏写数，不是网络丢包。

### 7.3 退出码与报告

完整 `mavlink` 检测退出码为 0 通过、1 失败或未完成、2 参数错误、3 超时未识别 PX4。

`control` 报告：`--scope inhibited` 复查禁发会话，`--scope enabled` 审计本地编码/写出和发送间隔。报告结论优先级：未通过 > 证据不足 > 需复核 > 通过；缺 `.exit`、坏行、缺关键字段、计数关系不成立或本地写出无对应证据时判证据不足。

<a id="manual-cases"></a>
## 8. 手动用例

<a id="cases-t01-t08"></a>
### 8.1 T01–T08 速查

- T01 程序启动/帮助：不打开串口，确认 `--help` 和前置说明。
- T02 飞控心跳：独占串口，确认 PX4 身份、未解锁、心跳新鲜。
- T03 实时遥测/时间同步：`mavlink` 采集，核对 ODOMETRY、TIMESYNC 和日志。
- T04 独立读回消息间隔：查询后必须有 ACK 和可核对原值；退出 0 不够。
- T05 Ctrl+C 正常退出与恢复：确认消息间隔恢复或 `RESTORE_REQUIRED`。
- T06 用 `time-inspect` 批量检查时间日志。
- T07 用 `time-inspect` 的时间选项复现单点匹配和同步过期。
- T08 用 `replay` 回放算法，用 `inspect` 检查原始帧。

命令与判读见 [TEST_COMMANDS §7](../TEST_COMMANDS.md#offline-diagnostics)。

<a id="cases-b01-b05"></a>
### 8.2 B01–B05

- B01 基础通信：程序、串口、心跳、间隔读回、视觉协议；原始日志保留。
- B02 900 s 并行稳定性：默认基础回归，见下。
- B03 异常与恢复：断流/断连，需人工配合；当前不执行人工断流。
- B04 有效观测与算法：有效目标、方向、匹配、回放；不等于飞行。
- B05 控制接口：独立 `control` 台架；发送与 PX4 采用分别验收。

B02 在电脑开两个 SSH 终端登录同一板卡，分别启动 `mavlink` 和 `vision`，使用新会话目录，不覆盖旧日志。视觉建议 900 s；飞控 `mavlink` 使用 `--odometry-hz=100`。两路退出后保存各自 `.exit`，执行：

```sh
python3 rk3588_onboard/tools/report_stability.py 飞控目录 视觉目录
```

生成 `B02-report.md`；已有报告不覆盖，可用 `--output` 指定新文件。报告通过不等于板端资源释放、两端哈希或飞行闭环通过。

<a id="control-bench"></a>
### 8.3 control 联合台架

仓库中的 `flight-control.json` 用于台架，发送授权决定是否写出预热帧。相机安装角和悬停推力等参数来自仿真。按 [测试指令](../TEST_COMMANDS.md) 将台架配置上传到 `bench-configs/` 后运行。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
 /root/rk3588_onboard/bench-configs/flight-control.json /dev/ttyS9 300 921600 \
 /root/rk3588_onboard/logs/control-hold-01 \
 --enable-control-tx --odometry-hz=100 \
 --vision-config /root/rk3588_onboard/bench-configs/flight-vision.json \
 > /root/rk3588_onboard/logs/control-hold-01.console.log 2>&1
```

新目录必须不存在；保留 hezi 运行；不要同时跑独立 `mavlink`/`vision`/另一个 `control`。判定看 `control_cycle.tx_block_reason`、`control_write` 终态、`control_stop` 计数和 `.exit`；本地写出不等于 PX4 采用。

<a id="state-match-offboard"></a>
### 8.4 状态匹配与未解锁 Offboard 台架

两次都用 `flight-control.json`。先做 300 s 无发送许可的匹配，再明确授予发送许可。QGC 先记录：

```sh
param show COM_OF_LOSS_T
param show COM_OBL_RC_ACT
listener vehicle_local_position 1
listener vehicle_status 1
```

本地位置必须有效；不修改估计器条件或失效参数强行切换。发流超过 1 s 后检查 `listener offboard_control_mode 5`，position 应为 true 且时间持续更新。人工申请 Offboard 后检查 `listener vehicle_status 1` 和 `listener trajectory_setpoint 5`：模式、`accepts_offboard_setpoints`、位置/航向应与板端一致。进入接受模式前主题不更新不能直接判失败；未解锁切换被拒绝时保存原因。程序报告不能自行证明 PX4 采用。

<a id="upgrade-921600"></a>
## 9. 921600 升级与回退

```sh
sha256sum rk3588_onboard/artifacts/build/onboard_runtime_aarch64
scp -O rk3588_onboard/artifacts/build/onboard_runtime_aarch64 \
  root@192.168.1.164:/tmp/onboard_runtime_aarch64.new
ssh root@192.168.1.164
pgrep -af '[o]nboard_runtime'
sha256sum /tmp/onboard_runtime_aarch64.new
```

正常结束测试、备份固定入口、同目录 `mv` 替换、`--help` 自检；串口两端均设 921600。回退时恢复备份并重新核对 SHA256。验证只证明程序接受该波特率，不证明真实 UART/飞控链路已通过。

<a id="backup-recovery"></a>
## 10. 备份与恢复

本地备份在 `../../rk3588-backup-2026-11-10/`，含 persistent/runtime 归档、SHA256SUMS、元数据、成员清单；含凭据，受限保存，不提交。它是运行中文件级读取，不是原子快照或可启动镜像。

```sh
mkdir -m 700 /tmp/rk3588-review
zstd -dc rk3588-backup-2026-11-10/persistent.tar.zst | tar -xf - -C /tmp/rk3588-review
```

命令从仓库根执行。只有与归档逐文件核对一致的解包树才删除；存在差异则整树保留。原始归档不删除。`artifacts/verification` 中的会话证据需单独保留；构建目录可重建，原始日志不能从 Git 恢复。
