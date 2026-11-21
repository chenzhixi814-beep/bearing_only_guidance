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

确认没有测试进程后，备份并同目录替换；`--help` 成功只证明入口可执行，不代表串口、PX4 或飞行验收。回退时恢复备份文件并重新核对哈希。构建目录可重建；`artifacts/verification` 中的原始证据需单独保留。

<a id="entrypoints"></a>
## 2. 九个运行入口

同一个程序提供 9 个入口，另有 `--help`。入口名跟在程序名后，不需要安装 9 个程序。

|入口|用途|输入|控制发送|
|---|---|---|---|
|`mavlink`|飞控通信检查、消息间隔管理|串口|否|
|`run`|里程计、时间同步和诊断日志|串口|否|
|`vision`|独立视觉 UDP 诊断|本机 UDP|否，不打开飞控串口|
|`control`|共享估计/跟踪控制核心并发送设定值|串口，可选视觉 UDP|显式许可后才可能写出|
|`replay`|按事件重新运行算法|JSON 配置 + stdin 事件|否|
|`inspect`|离线统计原始 MAVLink 帧/身份；不运行核心|JSON 配置 + stdin 原始字节|否|
|`preview`|旁路跟随 `rx.bin` 输出读取/身份诊断；不喂核心|JSON 配置 + 文件|否|
|`time-inspect`|离线重建 `TimeMatcher` 并复算匹配；可插合成观测|stdin `timing.jsonl`|否|
|`time-preview`|跟随 `timing.jsonl`，约 1 Hz 输出匹配诊断|时间记录文件|否|

```text
程序 mavlink 串口 时长秒 波特率
程序 run 串口 时长秒 波特率 新日志目录 [时间选项]
程序 vision 时长秒 新日志目录 [--vision-config 配置]
程序 control 核心配置 串口 时长秒 波特率 新日志目录 [选项]
```

`mavlink` 子命令包括 `telemetry`、`telemetry-readback`、`guidance-telemetry`、`guidance-readback`、`time-telemetry`、`time-readback`。readback 只查询，其他对应命令可临时请求频率并在结束时恢复。同一时间只能有一个串口读取者；`vision` 与接入视觉的 `control` 不能同时占 UDP 12345。离线入口不访问飞控，程序不会自动解锁或切模式。

四个离线入口的区别：`inspect` 只统计原始帧/身份且不运行核心；`preview` 只旁路读取 `rx.bin`，核心 tick 但不喂观测；`time-inspect` 从 stdin 复算已记录的同步/匹配；`time-preview` 跟随时间记录并做 `now/now` 查询。完整功能、通过条件和输出示例见 [TEST_COMMANDS §2.1](../TEST_COMMANDS.md#offline-entrypoints)。

<a id="runtime-interfaces"></a>
## 3. 运行接口与数据语义

- `replay`：完整配置 JSON + stdin 事件 JSONL，stdout 为核心 JSONL。
- `inspect`：完整配置 + 原始 MAVLink 字节，输出帧数、身份和契约诊断。
- `preview`：跟随 `rx.bin` 查看诊断，核心 20 ms tick；不把缺契约的实机观测喂入核心。
- `run`：单串口所有者，接收心跳、TIMESYNC、ODOMETRY，写诊断日志；不发送控制设定值。
- `control`：同一 50 Hz 循环先估计、后跟踪控制；可选视觉 UDP；发送默认关闭。

配置由共享导出器从 `guidance`、`camera`、`los_estimator`、`vehicle` 生成 `core.resolved.json`；板端只读该快照。ODOMETRY 要求 `frame_id`/`child_frame_id` 为 `LOCAL_NED`，位置 m、速度 m/s、四元数 wxyz 为 FRD→NED。采样时间 `time_usec` 仅在核实固件语义后用 `--sample-verified` 接入；转换见 §5。位置与速度有效性分别检查，quality 不作为门槛。

82/84 编码：82 为 `SET_ATTITUDE_TARGET`（q + thrust，mask=7）；84 为 `SET_POSITION_TARGET_LOCAL_NED`（位置 + yaw，mask=2552）。完整写出只代表本地 OS 接受字节，不代表 PX4 接收或采用。

<a id="control-runtime"></a>
## 4. control 运行与发送门控

<a id="tx-gating"></a>
### 4.1 三个独立状态

1. 串口是否打开；
2. 是否授予 `--enable-control-tx`；
3. 该调度周期是否具备发送条件（`control_cycle.tx_block_reason`）。

`--sample-verified` 是硬前置，必须同时提供。许可不解锁、不切模式；程序不发送解锁或模式命令。默认不发送；实际写出看 `control.jsonl` 的 `control_cycle`、`control_write`、`control_sent`。

<a id="control-scheduling"></a>
### 4.2 调度与时效

|项|值/含义|
|---|---|
|核心周期|50 Hz / 20 ms，绝对截止时间推进，错过周期跳过，不补发|
|状态/控制时效|100 ms（共享 `bog::age`），传输完成也检查|
|模式新鲜度|1.2 s；按 PX4 心跳真实接收时间，不以 tick 刷新旧心跳|
|`allow_unobserved_hold`|共享配置，缺省 false；true 才允许无观测位置保持|
|串口/时长/波特率|命令行；支持 57600/115200/460800/921600，两端一致|
|ODOMETRY 请求|默认 20 Hz，可显式 100 Hz；仅临时请求，能恢复原间隔才设置|

位置无效禁止保持，速度无效禁止追踪，二者独立。`allow_unobserved_hold=true` 只允许锁存新鲜位置/航向并发送位置流，不是飞行标定。

<a id="fault-recovery"></a>
### 4.3 故障锁存与人工恢复

同步失效、串口断连、状态超时、单帧异常 ODOMETRY、坏四元数等会进入故障；已发送状态下锁存并停发。恢复必须由人工完成：

1. 人工退出 Offboard；
2. 对 `control` 进程发送 `SIGUSR1`；
3. 等待新鲜的非 Offboard 心跳；
4. 重新预热并确认 `control_ready`、视觉/时间有效。

不会因心跳自动回到非 Offboard 而自动恢复。`priming_only=true` 是预热写出，不是跟踪执行。故障后不要用补假数据、降低门槛或改有效位绕过。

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
|`capture_time_ns`|帧 14–21，`CLOCK_MONOTONIC`；只用有效采集时间匹配历史里程计|
|`result_time_ns`|帧 22–29；bit3 有效时检查 `capture ≤ result ≤ receive`|
|目标有效|帧 30 bit0；false 明确失视|
|近似时间|bit2；`allow_approximate_time` 默认 false，显式 true 才送核心|
|年龄|100 ms；UDP 先检查接收年龄，核心再检查|
|video_mode|可配 0/32/160/128；未指定时固定本会话首个可接入模式|
|帧号|uint32，mod 2³² 回绕；同帧同内容去重，同号不同内容拒绝|

监听固定 `127.0.0.1:12345`（可在 vision 配置指定 port），启动时独占绑定。`vision` 独立运行不打开串口；`control` 用 `--vision-config` 同时接入。有效目标、真实曝光精度和飞行闭环仍未验收。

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

- `RX HEARTBEAT`：`sys/comp`、`autopilot/type`、`armed`、`px4_fresh`；地面站心跳的 `armed=1` 不代表飞机解锁。
- `STATS/STOP`：`bytes` 是原始字节，`frames` 是 CRC 有效帧，`heartbeat` 含所有来源，`tx_heartbeat` 是本程序发送数；计数不是 Hz。
- `SUMMARY`：`px4` 为 `fresh/TIMEOUT/STOPPING`，`hb_age_ms` 是心跳接收年龄；`id331_count/age_ms` 等是接收统计。显示 `fresh` 的 331/32 年龄阈值 1000 ms、245/1 为 3000 ms，仅是显示阈值。
- `HEARTBEAT/局部位置/状态`：`base_mode` 是位图；`custom_mode` 不猜名称；`landed_state` 0 未定义/1 地面/2 空中/3 起飞/4 降落；`SYS_STATUS` 的 present/enabled/health 是位图，不能替代位置有效位。
- `events.log`：`START`、`CLOCK_POLICY`、`PX4_ID`、`SEND`（510 查询/511 设置）、`RESULT`（ACK、`interval_received`、`original`）、`PROFILE_READY`、`TIMESYNC_ADDRESS`、`TIMESYNC`、`CLOCK_DRIFT`、`CLEANUP`、`MANAGED`、`STOP`、`ARMED_ABORT`、`SERIAL_DISCONNECTED`、`RESTORE_REQUIRED`。
- `ack=0` 是接受；`ack=-1` 是未取得匹配 ACK，不是飞控拒绝。`MANAGED.dirty=0` 也可能只是从未设置；`RESTORE_REQUIRED` 表示仍需独立 GET 读回。

### 7.2 timing.jsonl 与 control v2

`timing.jsonl` 保存同步/ODOMETRY 记录与匹配结果；字段包括 `received_ns`、`sample_us_px4`、`offset_ns`、`sample_ns`、`epoch`。历史记录有效不代表当前查询有效；匹配器仍检查距最后接受同步 <3 s。

`control_cycle.tx_block_reason` 取值为 `null`（可发送候选）或 `log_write_failed`、`tx_disabled`、`heartbeat_stale`、`sync_invalid`、`odometry_stale`、`fault_latched`、`core_fault`、`no_observation`、`estimator_waiting`、`target_lost`、`holding`、`no_output`。`control_write.post_write` 取值为 `accepted`、`rejected_expired`、`rejected_latched`、`generation_mismatch`、`rejected_stopping`；`control_write.reason` 包括 `partial_then_*`、`disconnect_before_write`、`first_write_error`、`deadline`、`validity_recheck`、`runtime_stopping`、`missing_transport_result`。

`control_stop` 的 `encoded_total`、`serial_total`、`sent_total`、`priming_total` 独立于异步日志队列；日志漏写时逐条计数只是下界。`log_dropped` 是按类型统计的漏写数，不是网络丢包。

### 7.3 退出码与报告

串口模式：0 见过 PX4 且未见错误；1 系统/日志/恢复错误或意外解锁；2 参数错误；3 未见 PX4。离线入口按自身解析结果返回，不能套用串口表。

`control` 报告：`--scope inhibited` 复查禁发会话，`--scope enabled` 审计本地编码/写出和发送间隔。报告结论优先级：未通过 > 证据不足 > 需复核 > 通过；缺 `.exit`、坏行、缺关键字段、计数关系不成立或本地写出无对应证据时判证据不足。

<a id="manual-cases"></a>
## 8. 手动用例

<a id="cases-t01-t08"></a>
### 8.1 T01–T08 速查

- T01 程序启动/帮助：不打开串口，确认 `--help` 和前置说明。
- T02 飞控心跳：独占串口，确认 PX4 身份、未解锁、心跳新鲜。
- T03 实时遥测/时间同步：`run` 采集，核对 ODOMETRY、TIMESYNC 和日志。
- T04 独立读回消息间隔：查询后必须有 ACK 和可核对原值；退出 0 不够。
- T05 Ctrl+C 正常退出与恢复：确认消息间隔恢复或 `RESTORE_REQUIRED`。
- T06 离线时间日志检查：`time-inspect`。
- T07 历史日志跟随与过期检查：`time-preview`。
- T08 回放/检查/预览：`replay`、`inspect`、`preview`。

<a id="cases-b01-b05"></a>
### 8.2 B01–B05

- B01 基础通信：程序、串口、心跳、间隔读回、视觉协议；原始日志保留。
- B02 900 s 并行稳定性：默认基础回归，见下。
- B03 异常与恢复：断流/断连，需人工配合；当前不执行人工断流。
- B04 有效观测与算法：有效目标、方向、匹配、回放；不等于飞行。
- B05 控制接口：独立 `control` 台架；发送与 PX4 采用分别验收。

B02 在电脑开两个 SSH 终端登录同一板卡，分别启动 `run` 和 `vision`，使用新会话目录，不覆盖旧日志。视觉建议 900 s；飞控 `run` 使用 `--sample-verified --odometry-hz=100`。两路退出后保存各自 `.exit`，执行：

```sh
python3 rk3588_onboard/tools/report_stability.py 飞控目录 视觉目录
```

生成 `B02-report.md`；已有报告不覆盖，可用 `--output` 指定新文件。报告通过不等于板端资源释放、两端哈希或飞行闭环通过。

<a id="control-bench"></a>
### 8.3 control 联合台架

`control_hold_bench.json`：`allow_unobserved_hold=true`，无目标时也产生位置保持写出。`control_dry_run.json`：只差 `allow_unobserved_hold=false`，用于核对无目标不写保持帧。两者都是仿真/台架夹具，不是实机标定；truth=false、10° 相机安装角、悬停推力等来自仿真。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
 /root/rk3588_onboard/configs/control_hold_bench.json /dev/ttyS9 300 921600 \
 /root/rk3588_onboard/logs/control-hold-01 \
 --enable-control-tx --sample-verified --odometry-hz=100 \
 --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
 > /root/rk3588_onboard/logs/control-hold-01.console.log 2>&1
```

新目录必须不存在；保留 hezi 运行；不要同时跑独立 `run`/`vision`/另一个 `control`。判定看 `control_cycle.tx_block_reason`、`control_write` 终态、`control_stop` 计数和 `.exit`；本地写出不等于 PX4 采用。

<a id="state-match-offboard"></a>
### 8.4 状态匹配与未解锁 Offboard 台架

先用 `control_dry_run.json` 做 300 s 不发送匹配；再用 `control_hold_bench.json` 打开许可。QGC 先记录：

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
