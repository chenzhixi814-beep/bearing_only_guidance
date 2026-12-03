# 板载程序入口与测试指令总表

> **长期维护版**：`rk3588_onboard/TEST_COMMANDS.md`。2026-11-19 的日期快照已按保留策略移除；旧版可从 `git show 96518e8:rk3588_onboard/docs/testing/board_test_commands_2026-11-19.md` 读取。

本文记录 `onboard_runtime_aarch64` 的诊断入口、台架用例和本地报告命令。`/dev/ttyS9` 在最近一次心跳探测中以 **921600 bit/s** 成功识别 PX4。TIMESYNC 目标地址默认采用兼容检查。

## 0. 先选入口

| 用例 | 场景 | 入口 | 证据或报告 |
|---|---|---|---|
| §2、§4.3 | 入口自检与发送门控回归 | `control --help`、本机 CTest | 帮助输出、入口退出码、PTY 终态 |
| [§3.2](#mavlink-check) | 飞控通信完整检测 | `mavlink` | 实时 `MAVLINK`、最终 `MAVLINK_RESULT`，留档后可用 `analyze_time.py` |
| [§3.3](#vision-check) | hezi 视觉 UDP | `vision` | 实时 `VISION`、最终 `VISION_RESULT`，留档可复核 `vision.jsonl` |
| §4.1 | 飞控和视觉联合台架 | `control` | `CONTROL_RESULT`、周期和整帧写出计数 |
| §4.2 | 同一配置，比较位置预热写出与禁发 | `control` | 帧型、周期决策和退出汇总 |
| [§4.4](#control-flight-test) | 真实飞行测试 | `control` | 实飞配置快照、板端审计和同次 PX4 ULog |
| §5 | 双路短时测试或 900 秒 B02 | `mavlink` + `vision` | 短时测试看两路日志，B02 用 `report_stability.py` |
| §7 | 批量与单点时间复算、算法回放、原始帧与实时旁路检查 | `time-inspect`、`replay`、`inspect`、只读日志 | JSONL、摘要和采集日志 |

建议按 §1、§2、§3、§4、§5、§8、§7、§9 的顺序运行。§4.3 的故障注入在本机回归中执行。§5 先跑 60 秒短时测试，再跑 900 秒 B02。

常用区别

- 双路诊断时 `mavlink` 采集飞控日志，`vision` 独立采集视觉日志。
- 联合算法运行使用 `control`，由同一个进程同时收串口和视觉 UDP。
- 打开串口、授予发送许可、该周期具备发送条件，是**三个独立状态**。`control` 打开串口不等于发送；是否真的写出看 `control.jsonl` 的 `control_cycle` / `control_write`。
- 发送需要显式 `--enable-control-tx`。ODOMETRY 按 PX4 采样时间映射并检查时效。当前命令可省略旧参数 `--sample-verified`。
- 任何入口都不会自动解锁或切换 Offboard；这些必须人工操作。串口仍会发送用于消息间隔管理的 COMMAND_LONG 510/511 和 TIMESYNC。

## 1. 固定路径与前提

- 电脑仓库根目录：`/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance`
- 板卡：`root@192.168.1.164`
- 固定程序：`/root/rk3588_onboard/bin/onboard_runtime_aarch64`
- 配置目录：`/root/rk3588_onboard/configs/`
- 日志目录：`/root/rk3588_onboard/logs/`
- 视觉配置：`flight-vision.json`，两个入口均接纳通过校验的采集时间，包括近似值。

先登录板卡，在登录后的 shell 中执行以下检查。

```sh
ssh root@192.168.1.164

pgrep -af '[o]nboard_runtime' || true
if command -v fuser >/dev/null 2>&1; then
  fuser /dev/ttyS9 2>/dev/null || true
fi
if command -v ss >/dev/null 2>&1; then
  ss -lunp | grep ':12345' || true
fi
mkdir -p /root/rk3588_onboard/logs /root/rk3588_onboard/configs
sha256sum /root/rk3588_onboard/bin/onboard_runtime_aarch64
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control --help
```

要求：

- hezi 保持运行。发送授权台架拆桨，飞控保持未解锁、未切入 Offboard。
- 串口和视觉端口有占用时，先确认占用者并等待对应会话结束。
- `control` 接入视觉时会占用 UDP 12345，不能再同时启动独立 `vision`。
- 重测前换新编号。会话目录、同名 `.console.log` 和 `.exit` 三处都应不存在。Shell 会在程序启动前打开并截断已有的重定向文件。
- 运行命令后立即用 `rc=$?` 保存进程退出码，再写入同级的 `.exit`。

在电脑仓库根目录核对**实际要部署的文件**与板端固定入口的 SHA-256。完整构建脚本生成 `artifacts/build/onboard_runtime_aarch64`，单独交叉编译的输出在 `artifacts/build/arm64/onboard_runtime`。两个路径可能是不同版本，以本轮验证过的二进制为准。替换前保存旧程序及配套 JSON，使用固定入口并在部署后再次核对哈希。 [构建与回退](docs/operations.md#build-deploy)

在电脑记录本次选用文件的哈希。以下是交叉编译路径的例子；若运行了完整构建脚本，改用脚本产出的部署文件。

```sh
sha256sum rk3588_onboard/artifacts/build/arm64/onboard_runtime
```

确认使用本轮二进制后，把仓库的台架配置上传到 `bench-configs/` 并对照两端哈希。板端 `configs/` 供开机服务和程序默认入口读取，保留其中经设备验证的配置。

```sh
ssh root@192.168.1.164 'mkdir -p /root/rk3588_onboard/bench-configs'
scp -O \
  rk3588_onboard/config/flight-control.json \
  rk3588_onboard/config/flight-vision.json \
  root@192.168.1.164:/root/rk3588_onboard/bench-configs/
sha256sum rk3588_onboard/config/flight-control.json rk3588_onboard/config/flight-vision.json
ssh root@192.168.1.164 'cd /root/rk3588_onboard/bench-configs && sha256sum flight-control.json flight-vision.json'
```

记录实际 PX4 固件版本。已核实版本时，可在板端 shell 设置 `PX4_FIRMWARE_REVISION`，供 `control.resolved.json` 记录。

## 2. 程序入口总表

同一个程序提供 6 个入口，入口名写在程序名后面。

```text
/root/rk3588_onboard/bin/onboard_runtime_aarch64 <入口> ...
```

|入口|实际功能|关键输入|是否打开串口|控制设定值发送许可|
|---|---|---|---|---|
|`mavlink`|默认完整检查心跳、TIMESYNC、ODOMETRY、串口写入及消息间隔恢复|串口、秒数、波特率、可选新目录、时间选项|是|否|
|`vision`|只监听 hezi UDP，解码 v1、输出接收状态和设备视线角、按需写视觉日志|秒数、可选新目录、可选视觉配置|否|否|
|`control`|同一进程接入 ODOMETRY、可选视觉、共享估计器与跟踪控制核心；按 50 Hz 调度，发送受三重门控|串口、秒数、波特率、可选配置与新目录、发送许可|是|默认否；需显式 `--enable-control-tx`，实际写出看 `OFFBOARD` 摘要|
|`replay`|离线按事件流重放共享核心；stdout 为核心 JSONL，stderr 为测试编码的 hex 包；不访问硬件|`resolved.json`、stdin `events.jsonl`|否|否|
|`inspect`|统计所有来源的 CRC 有效 MAVLink 帧，并识别首个 PX4 心跳的 system ID|`rx.bin` 路径或 `-`（stdin）|否|否|
|`time-inspect`|复算 `TimeMatcher` 时间匹配，支持按行重放和历史单点查询|`timing.jsonl` 路径或 `-`（stdin），可选时间参数与 `--assert`|否|否|

另有 `--help`：只打印入口/选项说明并退出 0，不是运行入口，不打开串口。

<a id="offline-entrypoints"></a>
### 2.1 三个离线入口

- `replay` 使用配置快照和事件流重跑共享算法。stdout 输出核心 JSONL，stderr 输出测试编码。
- `inspect <rx.bin|->` 输出 `frames`、`px4_system`、`core_input_ready`、`physical_control_tx` 和 `reason`。识别身份使用 PX4 autopilot、component ID 1 的心跳。只要有 CRC 有效帧就退出 0，包括 `px4_system=0` 的情况。零有效帧仍输出统计，退出 1。
- `time-inspect <timing.jsonl|->` 默认按行序重放 `sync`、`odometry`，遇到内嵌 `observation` 就用其 `sample_ns` 和 `now_ns` 查询。每个 `match` 有 `matched`、`reason`、`core_input_ready` 和 `physical_control_tx`，成功时还包含 `epoch`、`q`、`velocity` 和 `velocity_sample_ns`。
- 单点模式同时传入 `--sample-ns` 和 `--now-ns`。前者是观测时刻，后者是计算时刻，均取自同一会话、同一次板端启动的单调时钟，单位 ns。程序扫描完整输入，忽略内嵌观测，跳过 `received_ns` 缺失或为 `null` 的同步和里程计行。仅重放 `received_ns ≤ now_ns` 的记录，按接收时刻排序，同刻保留行序。读完后执行一次查询。
- `summary` 包含重放记录数 `records`、`physical_control_tx`、`queries`、`matched`、`unmatched` 和 `skipped_missing_received_ns`。默认未匹配或零查询仍退出 0。使用 `--assert` 时，任一查询未匹配或零查询即退出 1，诊断照常输出。

两个诊断入口的参数错误返回 2，时间选项范围为 0 至 9223372036854775807。文件打开或读取失败，以及时间日志中的 JSON、记录格式、行末截断错误，均返回 1 并在 stderr 输出原因。

入口自检无需连接飞控。以下命令应退出 0，并列出串口开启、发送许可和周期发送条件三个独立状态，并显示发送授权为 `--enable-control-tx`。若帮助仍称必须同时提供 `--sample-verified`，先按 §1 复核版本。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control --help
echo "$?"
```

## 3. 通信与时序诊断入口

### 3.1 飞控通信测试前检查

确认 PX4 未解锁、板端串口空闲，并核对两端波特率。用 `/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink --help` 核对参数。完整检测自动检查心跳、时间同步和里程计，检测期间只管理 ODOMETRY 的消息间隔。

<a id="mavlink-check"></a>
### 3.2 `mavlink` 完整通信检测

<a id="mavlink-terminal"></a>
#### 3.2.1 终端测试与摘要解读

只看终端时省略会话目录，时间选项直接跟在波特率后。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 60 921600 --odometry-hz=100
```

##### 每秒摘要字段

下面是 RK3588 实机 60 秒测试的终端节选。串口为 `/dev/ttyS9`，波特率为 921600 bit/s，目标频率为 100 Hz。注释标出阶段，`...` 表示省略输出。此次实测早于周期指标的加入，`<未采集>` 标记该会话缺少的数值。

```text
# 启动，前 10 秒观察链路
MAVLINK status=WARMUP device=/dev/ttyS9 baud=921600 target_hz=100 passive_s=10 session=none
...

# 同步收敛，已有里程计收包，有效样本率仍为 0
MAVLINK status=DEGRADED reason=timesync_invalid elapsed_s=13.0
  TIMESYNC  sync=INVALID sync_samples=4 rtt_ms=2.75
  ODOMETRY  odom_rx_hz=99.5 odom_valid_hz=0.0 odom=sync_invalid
            odom_rx_jitter_p95_ms=<未采集> odom_rx_gap_max_ms=<未采集>

# 第 5 个同步响应通过检查，本窗口末尾开始出现有效样本
MAVLINK status=OK reason=none elapsed_s=14.0
  TIMESYNC  sync=VALID sync_samples=5 rtt_ms=1.02
  ODOMETRY  odom_rx_hz=99.9 odom_valid_hz=2.0 odom=ready
            odom_rx_jitter_p95_ms=<未采集> odom_rx_gap_max_ms=<未采集>
...

# 稳定输出，每秒一组
MAVLINK status=OK reason=none elapsed_s=59.1
  LINK      px4_sys=1 hb_age_ms=398 rx_bytes=1562076 rx_frames=8908
  TIMESYNC  sync=VALID sync_samples=50 rtt_ms=2.68
  ODOMETRY  odom_rx_hz=99.8 odom_valid_hz=99.8 odom=ready
            odom_rx_jitter_p95_ms=<未采集> odom_rx_gap_max_ms=<未采集>
  INTERVAL  interval=ALREADY_TARGET original_interval_us=10000
  SERIAL    tx_written=110 tx_errors=0

# 收尾，原间隔已经是 100 Hz，无需恢复
MAVLINK status=RESTORING interval=ALREADY_TARGET restore=NOT_NEEDED
MAVLINK_RESULT status=PASS reason=none exit=0
  INTERVAL  restore=NOT_NEEDED interval=ALREADY_TARGET original_interval_us=10000
  SERIAL    tx_written=111 tx_errors=0 runtime_error=none
```

默认请求 20 Hz，`session=none` 表示只输出到终端。从 15.0 秒起，实收与有效样本频率均约 100 Hz。按 `Ctrl+C` 后等到 `MAVLINK_RESULT` 再关闭终端。

每个测量窗口从上一组摘要打印时刻起算，首个窗口从会话开始起算。窗口至少为 1 秒，两项里程计频率都按实际窗口时长计算。接收和发送累计计数从会话开始计数。 两个周期指标使用已识别 PX4 主组件的 ODOMETRY 收包时间，包含尚未同步或样本检查未通过的帧。间隔计入后一个包到达的窗口，上一帧时刻跨窗口保留。

| 分组 | 字段 | 含义与单位 | 取值与现场判读 |
|---|---|---|---|
| `MAVLINK` | `status` | 当前检测阶段或健康状态。 | `WARMUP` 表示启动观察期，`OK` 表示当前健康判据满足，`DEGRADED` 表示当前有阻塞项，`RESTORING` 表示正在收尾。完整结果见最后的 `MAVLINK_RESULT`。 |
| `MAVLINK` | `reason` | 当前运行错误或按程序检查顺序发现的首个阻塞项。 | `none` 表示当前没有阻塞项。若显示 `timesync_invalid`，先看 `TIMESYNC` 行。多个异常同时存在时，结合其余字段继续排查。 |
| `MAVLINK` | `elapsed_s` | 从串口打开且检测循环计时开始后的板端单调时间，单位 s，显示到 0.1 s。 | 示例 `59.1` 表示会话已运行约 59.1 秒，包含启动观察期。用它判断异常出现在预热、同步收敛还是正常采集期间。 |
| `LINK` | `px4_sys` | 首次从 PX4 主组件心跳识别并锁定的 MAVLink 系统 ID。 | 示例 `1` 表示已识别系统 1，`0` 表示尚未识别。已识别后即使心跳中断仍会保留 ID，当前是否在线看 `hb_age_ms`。 |
| `LINK` | `hb_age_ms` | 板端距离最近一次收到该 PX4 主组件心跳的时间，单位 ms。 | `-1` 表示尚未识别 PX4。示例 `398` 表示最近一次心跳在 398 ms 前收到。达到 3000 ms 时判为 `heartbeat_stale`。 |
| `LINK` | `rx_bytes` | 累计从串口读到的原始字节数，包含所有来源和未解析的字节。 | 示例 `1562076` 表示本次已读到 1,562,076 字节。若持续增加而 `rx_frames` 一直为 0，检查波特率和链路上的数据格式。 |
| `LINK` | `rx_frames` | 累计通过 CRC 校验并成功解析的 MAVLink 帧数，包含所有来源和消息类型。 | 示例 `8908` 是累计帧数。帧数持续增加而 `px4_sys=0` 时，检查收到的心跳是否来自 PX4 主组件。 |
| `TIMESYNC` | `sync` | 当前 PX4 时间到板端单调时间的映射是否可用。 | `VALID` 要求当前同步轮至少接纳 5 个响应，且最近一次接纳距今不足 3 秒。`INVALID` 时结合 `sync_samples` 判断正在积累样本还是运行中失步。 |
| `TIMESYNC` | `sync_samples` | 当前同步轮已接纳的 TIMESYNC 响应数。 | 示例 `50` 表示本轮接纳了 50 个响应。同步重置后重新计数，观察期结束后若反复归零，留档检查 `events.log`。 |
| `TIMESYNC` | `rtt_ms` | 最近一次接纳的 TIMESYNC 请求到响应的往返耗时，单位 ms。 | 示例 `2.68` 表示最近一次有效往返耗时 2.68 ms。当前同步轮无样本时为 `-1.00`。程序收到匹配响应且 RTT 超过 20 ms 时会重置同步，该次耗时不会作为接纳样本显示。 |
| `ODOMETRY` | `odom_rx_hz` | 最近一个实际统计窗口内，已识别 PX4 主组件发来的 ODOMETRY 帧数除以窗口秒数，单位 Hz。 | 示例 `99.8` 表示本窗口每秒约收到 99.8 帧，其中也可能包含时间或数据检查失败的样本。与启动行的 `target_hz` 对照可初步查看请求频率的实收情况。 |
| `ODOMETRY` | `odom_valid_hz` | 同一窗口内通过样本检查的 ODOMETRY 条数除以窗口秒数，单位 Hz。检查涵盖时间映射、时效、采样时间推进、坐标系、姿态和速度。 | 示例 `99.8` 与实收频率显示一致。若持续低于 `odom_rx_hz`，看 `odom` 或逐条检查 `timing.jsonl`。两项频率各自四舍五入到一位小数。 |
| `ODOMETRY` | `odom` | 最近一条收到的 ODOMETRY 样本的检查结果。 | `not_received` 表示尚未收到，`ready` 表示最近一条通过，其他值是该样本的拒绝原因。若后续断流，字段仍可能显示旧的 `ready`，此时看 `reason=odometry_stale` 和实收频率。 |
| `ODOMETRY` | `odom_rx_jitter_p95_ms` | 相邻 ODOMETRY 帧在板端的接收间隔与目标周期之差的绝对值，取当前摘要窗口的 P95，单位 ms。目标周期沿用启动行的 `target_hz`，100 Hz 对应 10 ms，20 Hz 对应 50 ms。 | 100 Hz 时，若显示 `0.80`，表示至少约 95% 的间隔落在 9.20～10.80 ms。窗口内没有完成的相邻帧间隔时显示 `-1.00`。 |
| `ODOMETRY` | `odom_rx_gap_max_ms` | 当前摘要窗口内完成的最长相邻 ODOMETRY 接收间隔，单位 ms。 | 例如显示 `18.00`，表示有一对相邻帧相隔 18 ms 才到达。没有完成的间隔时显示 `-1.00`。当前还在等待下一帧时，结合 `odom_rx_hz` 和 `reason=odometry_stale` 判断断流。 |
| `INTERVAL` | `interval` | ODOMETRY 消息间隔的查询和临时设置进度。 | `QUERY_PENDING`、`SET_PENDING` 表示事务未完成，`QUERY_FAILED`、`SET_FAILED` 表示未确认成功。`ALREADY_TARGET` 表示沿用原间隔，`SET_ACKED` 表示设置命令收到成功 ACK。实际频率看 `odom_rx_hz`，恢复结果看最终的 `restore`。 |
| `INTERVAL` | `original_interval_us` | 临时设置前从 PX4 查询并确认的 ODOMETRY 原间隔，单位 µs。 | `0` 表示原值未确认，`-1` 表示原来禁用该流。本次 `10000` 等于 10 ms，对应 100 Hz，原间隔已达目标。若临时改动过，退出时按此字段记录的原值恢复。 |
| `SERIAL` | `tx_written` | 操作系统串口接口累计接受的完整发送帧数。包含心跳、TIMESYNC 和消息间隔命令。 | 示例 `110` 表示截至该摘要已完成 110 帧的本地写入，收尾后总计 111 帧。PX4 对具体事务的响应看同步和间隔结果，端到端发送验收通过板载后端 SITL 或实机实验完成。 |
| `SERIAL` | `tx_errors` | 串口 `write()` 返回的累计不可重试错误次数。暂时不可写或调用被信号中断不计入。 | `0` 表示未记录此类写入错误。若为非零，查看最终 `runtime_error`。轮询、读入或断开等故障单独报告，因此也应检查最终状态。 |

量化频率和稳态验收见 [§3.2.2](#mavlink-offline) 和 §5。

##### 最终结果

`MAVLINK_RESULT` 汇总 `status`、`reason`、`restore`、结束时的 `interval`、发送计数、`runtime_error` 和 `exit`。先看结果，再看原因和恢复状态。

| 结果 | 判定 |
|---|---|
| `PASS exit=0` | 进入收尾时 PX4 心跳新鲜、同步有效、里程计未断流且最近样本通过检查、最后一个完整窗口内有合格样本、间隔事务成功且本地有整帧写入，收尾也成功。 |
| `INCOMPLETE exit=1` | 检测阶段被中断，收尾未报告运行或恢复错误。重跑完整时长可取得通过或失败结果。 |
| `FAIL exit=1` | 健康判据、启动、串口、日志或恢复失败。先看 `reason`，再看 `runtime_error` 是否同时指出串口断开、读写或日志错误。 |
| `FAIL exit=2`、`FAIL exit=3` | 分别是参数错误、正常计时到期仍未识别 PX4。 |

`restore=CONFIRMED` 表示已独立读回并确认原间隔。`NOT_NEEDED` 表示没有可能生效的改动，须结合 `status` 判断整体结果。`FAILED` 表示原间隔恢复未获确认。启动早期或参数错误时，结果行只包含能够给出的字段。

<a id="mavlink-offline"></a>
#### 3.2.2 日志保存与离线分析

需要离线分析时指定新目录。以下命令在板端 Bash 中同时显示和保存终端输出，用 `PIPESTATUS[0]` 记录检测进程的退出码。

```bash
session=/root/rk3588_onboard/logs/mavlink-01
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 60 921600 "$session" --odometry-hz=100 \
  2>&1 | tee "$session.console.log"
rc=${PIPESTATUS[0]}
printf '%s\n' "$rc" > "$session.exit"
```

无论是否保存会话，检测流程和终端判据相同。留档时按下表选择证据。

| 文件 | 怎么读 |
|---|---|
| `<会话名>.console.log`、`<会话名>.exit` | 分别保存终端摘要和检测进程退出码。先核对最终 `MAVLINK_RESULT`，再定位出现异常的时段。 |
| `events.log` | 看 `PX4_ID`、`TIMESYNC` 和消息间隔的 `SEND`、`RESULT`。退出时结合 `MANAGED`、恢复读回或 `INTERVAL_UNCHANGED` 核对原间隔。 |
| `timing.jsonl` | 逐条看同步是否有效、里程计采样时间是否完成映射，以及拒绝原因。 |
| `messages.csv` | 按来源、消息 ID 和板端接收时刻检查收包情况。 |
| `rx.bin` | 保存串口原始字节，用于复核帧解析和 CRC。 |

按 [§8.1](#single-session-download) 把会话下载到电脑，将示例会话名换成 `mavlink-01`。随后从电脑仓库根目录运行：

```sh
flight=rk3588_onboard/artifacts/verification/mavlink-01/mavlink-01
report_dir=$(mktemp -d rk3588_onboard/artifacts/verification/reports-XXXXXX)
python3 rk3588_onboard/tools/analyze_time.py "$flight" > "$report_dir/mavlink-01-time.json"
PYTHONPATH=rk3588_onboard/tools python3 - "$flight" > "$report_dir/mavlink-01-mavlink.json" <<'PY_MAVLINK'
import json
import sys
from pathlib import Path
from analyze_mavlink import analyze

print(json.dumps(analyze(Path(sys.argv[1])), indent=2, ensure_ascii=False))
PY_MAVLINK
```

如需独立复核 `rx.bin` CRC，先确认 `crc-extra.json` 与采集时的 MAVLink 头文件来自同一次构建，再将对应清单放到 `$flight`。缺清单时报告会明确标注 CRC 未独立验证。

时间报告先看 `steady_after_20s` 的 `received_hz`、`new_samples_hz`、`sync_valid_fraction` 和 `max_interval_including_boundaries_ms`，分别对应稳态实收频率、采样时间推进的样本频率、同步有效率和最长收包间隔。再看 `odometry_passed` 和 `sample_age_ms`，核对通过检查的条数及其收包时年龄。MAVLink 报告看 `px4_messages` 的消息统计和 `raw_csv_integrity` 的原始帧复核结果。B02 的稳态判据见 §5.2，离线事件和原始帧复算见 §7。

<a id="mavlink-troubleshooting"></a>
#### 3.2.3 故障定位

| 现象或 `reason` | 看哪里 |
|---|---|
| `no_px4_heartbeat` 或 `heartbeat_stale` | 检查接线、两端波特率及 PX4 的 MAVLink 链路配置。若累计字节增加但帧数为 0，先查波特率和链路数据；若帧数增加但系统 ID 仍为 0，留档后查看 `messages.csv` 中心跳的 `sysid`、`compid` 和 `autopilot`。 |
| `timesync_invalid` | 查看 `sync_samples` 是否在观察期后逐步达到 5，再看运行中是否回落。留档后用 `events.log` 查请求、响应接纳、地址检查和 RTT。 |
| `odometry_missing`、`odometry_stale`、`no_valid_odometry_in_window` | 分别表示从未收到 ODOMETRY、已至少 1000 ms 未收到新报文、最近完整窗口内没有通过检查的样本。对照两列 Hz 和 `odom`。 |
| `odom_rx_hz` 持续大于 `odom_valid_hz` | 看 `odom` 或留档后逐条查看 `timing.jsonl`。`sync_invalid` 是映射不可用；`unsupported_frame` 是坐标系不符合接口要求；`invalid_quaternion`、`invalid_velocity` 是数据检查失败；`future_sample`、`nonadvancing_sample`、`sample_expired` 分别指映射时刻超前、采样时间重复或未推进、样本在收到时已超过 100 ms。 |
| `QUERY_PENDING`、`SET_PENDING` | 分别表示等待查询原值、等待设置结果。观察期内 `QUERY_PENDING` 属于正常状态。 |
| `QUERY_FAILED`、`SET_FAILED` | 原值查询未确认，或设置命令未获成功应答。留档后查看 `events.log` 的 `SEND`、`RESULT`。查询失败时程序不设置新间隔；设置失败后仍可能需要恢复。 |
| `ALREADY_TARGET`、`SET_ACKED` | 分别表示原间隔已等于目标、临时设置收到成功 ACK。前者直接沿用原值，后者仍需在退出时完成恢复。 |
| `no_complete_serial_write` 或 `tx_errors` 增加 | 确认串口设备仍在线，结合最终 `runtime_error` 排查本地写入或断开。 |
| `restore=FAILED` | 用 PX4 控制台的 `mavlink status streams` 检查对应链路，并与 `INTERVAL` 行保留的原间隔或 `events.log` 对照。 |

<a id="vision-check"></a>
### 3.3 `vision` 视觉 UDP 检测

确认 hezi 正在发送，且没有其他进程占用 UDP 12345。默认监听板端回环地址 `127.0.0.1:12345`。两种测试都使用同一个 `vision` 入口。

<a id="vision-terminal"></a>
#### 3.3.1 终端摘要测试

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision 30
```

省略会话目录时只显示终端输出。程序默认加载 `/root/rk3588_onboard/configs/flight-vision.json`，也可用 `--vision-config 文件` 指定其他配置。默认文件缺失或配置无效时，程序报出错误并退出。

##### 每秒摘要字段

以下示例使用板端默认配置，`...` 表示省略中间输出。

```text
VISION status=WAITING listen=127.0.0.1:12345 duration_s=30 session=none
  CONFIG  file=/root/rk3588_onboard/configs/flight-vision.json units=deg mapping_verified=1 alpha_from=+y beta_from=-x
...

VISION status=OK elapsed_s=12.00 reason=none
  UDP    rx_hz=50.00 gap_max_ms=23.40 age_ms=8.20
  CHECK  datagrams=600 protocol_valid=600 protocol_invalid=0
  FRAME  id=582 version=1 mode=0x00 capture_time=approximate
         target_valid=1 los_x=1.23 los_y=-4.56 units=deg
  POLARITY alpha_rad=-0.0796 beta_rad=-0.0215
...

VISION_RESULT status=PASS reason=none exit=0
  TOTAL  datagrams=1500 protocol_invalid=0 rx_avg_hz=50.00 gap_max_ms=24.00
```

| 字段 | 含义与判读 |
|---|---|
| `status`、`reason` | `WAITING` 表示等待收包，`OK` 表示最近有效报文仍新鲜且本窗口无协议错误，`DEGRADED` 时按原因排查。 |
| `rx_hz` | 本窗口收包数除以实际窗口秒数，单位 Hz，包含协议错误的报文。约 50 Hz 为台架参考。 |
| `gap_max_ms` | 按板端接收时刻计算的最长相邻 UDP 到达间隔，单位 ms。间隔计入后一包所在的窗口，窗口没有完整间隔时显示 `-1.00`。 |
| `age_ms` | 距最近收到的 UDP 报文的时间，单位 ms，尚未收包时显示 `-1.00`。 |
| `datagrams`、`protocol_valid`、`protocol_invalid` | 会话累计收包数、通过协议检查的包数、未通过的包数。 |
| `id`、`version`、`mode` | 最近协议有效帧的帧号、协议版本和视频模式。有效帧接收年龄达到 1 秒后显示 `status=stale`。 |
| `capture_time` | 帧中声明的采集时间状态。bit1 未置位显示 `invalid`。bit1 有效时，bit2 置位显示 `approximate`，bit2 清零显示 `exact`。报文每帧只有一个 `capture_time_ns`，联调时两类有效采集时间均使用这个字段。 |
| `target_valid`、`los_x`、`los_y`、`units` | 设备报告的目标有效位、设备 X/Y 按协议解码后的视线角和配置单位。设备无目标或没有新鲜的协议有效帧时显示 `N/A`。默认 hezi 配置为 `deg`。 |
| `alpha_rad`、`beta_rad` | 通过现有视觉检查后该帧产生的角度，单位 rad。默认映射为 `alpha=+Y`、`beta=-X`，两者均从度换算为弧度。 |

##### 台架核对极性

有有效目标后，分别观察画面中向右和向上的偏移。向右时核对 X 增大、`beta_rad` 减小，向上时核对 Y 增大、`alpha_rad` 增大。待机时只能核对收包和协议，极性以有有效角度的台架记录为准。

##### 最终结果

| 结果 | 判定 |
|---|---|
| `PASS exit=0` | 按时结束，收到过协议有效报文，全程无协议错误，且最近有效报文距结束不足 1 秒。待机无目标可通过。 |
| `INCOMPLETE exit=1` | 会话被中断。 |
| `FAIL exit=1` | 协议异常、结束时无新鲜有效报文、端口无法打开、收包或留档错误。 |
| `FAIL exit=2` | 参数、配置或会话目录错误。 |
| `FAIL exit=3` | 计时结束仍未收到任何 UDP 报文。 |

收尾的 `TOTAL` 覆盖整个采集过程，包括最后一组每秒摘要之后收到的报文。

| 字段 | 全程统计口径 |
|---|---|
| `datagrams` | 采集期间收到的全部 UDP 报文数。 |
| `protocol_invalid` | 全部报文中未通过协议检查的数量。 |
| `rx_avg_hz` | 总收包数除以本次实际采集时长，包含启动等待。 |
| `gap_max_ms` | 全程相邻报文的最长到达间隔。少于两包时显示 `-1.00`。 |

只有待机报文时，可据此验收 UDP 收包和协议。

<a id="vision-offline"></a>
#### 3.3.2 日志保存与离线分析

沿用原有的带目录写法。每次使用尚不存在的会话目录。以下命令在板端 Bash 中显示并保存终端摘要，同时用 `PIPESTATUS[0]` 记录检测进程的退出码。

```bash
session=/root/rk3588_onboard/logs/vision-01
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision 30 "$session" \
  --vision-config /root/rk3588_onboard/configs/flight-vision.json \
  2>&1 | tee "$session.console.log"
rc=${PIPESTATUS[0]}
printf '%s\n' "$rc" > "$session.exit"
```

| 文件 | 怎么读 |
|---|---|
| `<会话名>.console.log`、`<会话名>.exit` | 分别保存终端输出和检测退出码。先看最终 `VISION_RESULT`，再定位出现异常的时间段。 |
| `vision.resolved.json` | 本次生效的监听地址、端口和视觉配置。复查视线角单位时看 `units`。 |
| `vision.jsonl` 的 `vision_frame` | 逐包记录。看 `received_ns`、`protocol_valid`、`reason` 和 `frame_id`，分别复核收包间隔、协议结果、处理原因和帧号。 |
| `vision.jsonl` 的 `vision_summary` | 会话统计。用末条摘要对照 `datagrams`、`protocol_valid`、`new_frames` 和 `duplicates`。这里的 `receive_hz` 是会话累计速率，终端 `rx_hz` 按最近窗口计算。 |
| `vision.jsonl` 的 `vision_stop` | 正常收尾的最终记录。核对 `result` 和 `log_dropped`。留档通过时应为 `result=0`、`log_dropped=0`，逐包记录条数应等于最终 `datagrams`。 |

按 [§8.1](#single-session-download) 下载会话，将示例会话名换成 `vision-01`。在电脑仓库根目录查看末条摘要和结束记录：

```sh
tail -n 2 rk3588_onboard/artifacts/verification/vision-01/vision-01/vision.jsonl
```

单路留档可按上表复核。飞控与视觉的双路 B02 按 §9.3 生成报告，并按 §5.2 核对视觉收包频率、最长到达间隔和日志覆盖。

## 4. `control` 台架与实飞

### 4.1 终端测试与摘要解读

确认 PX4 未解锁、`ttyS9` 和视觉接收端口空闲，保留 hezi 运行。在板端执行 30 秒联合检测，显式允许写出设定值，只查看终端。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /dev/ttyS9 30 921600 --odometry-hz=100 --enable-control-tx \
  --config /root/rk3588_onboard/bench-configs/flight-control.json \
  --vision-config /root/rk3588_onboard/bench-configs/flight-vision.json
```

程序默认加载 `/root/rk3588_onboard/configs/flight-control.json` 和 `/root/rk3588_onboard/configs/flight-vision.json`。用 `--config 文件` 或 `--vision-config 文件` 覆盖对应路径。只检查飞控时，在命令末尾加 `--no-vision`。两份配置先校验，再打开串口、绑定 UDP 或创建新会话目录。原有的 `control 核心配置 串口 秒数 波特率 新目录 ...` 写法仍可用。

#### 每秒摘要字段

新版本的 `OFFBOARD` 分组显示本次摘要周期内最近一帧完整写入本机串口的设定值。数值按字段另起一行，与首行字段对齐。

```text
  OFFBOARD  frame=position msgid=84 tx_id=42 age_ms=8.20
            xyz_ned_m=[1.25,-2.5,-3.75]
            yaw_rad=0
  OFFBOARD  frame=attitude msgid=82 tx_id=43 age_ms=9.10
            q_wxyz=[1,0,0,0]
            thrust=0.5
  OFFBOARD  frame=none
```

下面是早先一次 RK3588 未解锁、禁发台架运行的原始终端节选。会话持续 30 秒，串口为 `/dev/ttyS9`、921600 bit/s，ODOMETRY 请求频率为 100 Hz。注释标出阶段，`...` 表示省略输出。

```text
# 启动，加载两份板端默认配置，关闭设定值发送
CONTROL status=START
  CONFIG    config="/root/rk3588_onboard/bench-configs/flight-control.json"
            vision_config="/root/rk3588_onboard/bench-configs/flight-vision.json"
  SERIAL    device="/dev/ttyS9" baud=921600 odometry_request_hz=100
  SESSION   duration_s=30 tx_enabled=0
            session="none"

# 约 13 秒，心跳和视觉收包正常，时间映射仍在等待
CONTROL cycle=651 state="sync invalid" health=timesync_invalid
  LINK      px4_sys=1 mode=standby heartbeat=fresh hb_age_ms=336.24
  TIMESYNC  sync=waiting
  ODOMETRY  odometry=waiting odom_age_ms=-1.00 odom_reason="sync_invalid"
  VISION    rx=fresh datagrams=651 protocol_valid=651 rx_avg_hz=50.06
            target_valid=0 observation=waiting estimator=waiting
...

# 约 14 秒，首次显示同步有效，控制周期进入预览
CONTROL cycle=702 state="preview" health=ok
  TIMESYNC  sync=valid
  ODOMETRY  odometry=fresh odom_age_ms=12.01 odom_reason="ready"
  VISION    rx=fresh datagrams=701 protocol_valid=701 rx_avg_hz=50.05
            target_valid=0 observation=waiting estimator=reset
  DECISION  tx_block_reason=tx_disabled reason="waiting for visual observation"
            skipped_cycles=0 late_cycles=0
...

# 约 29 秒，飞控链路稳定，视觉继续发送无目标待机帧
CONTROL cycle=1452 state="preview" health=ok
  LINK      px4_sys=1 mode=standby heartbeat=fresh hb_age_ms=357.69
  TIMESYNC  sync=valid
  ODOMETRY  odometry=fresh odom_age_ms=12.27 odom_reason="ready"
  VISION    rx=fresh datagrams=1452 protocol_valid=1452 rx_avg_hz=50.03
            target_valid=0 observation=waiting estimator=target_lost
  DECISION  tx_block_reason=tx_disabled reason="vendor_target_lost"
            skipped_cycles=0 late_cycles=0
  SERIAL    control_tx_frames=0 serial_tx_frames=51
            write_errors=0 partial_writes=0 eagain=0 deadline_misses=0

# 收尾，读回原间隔并输出最终累计值
CONTROL_RESULT status=PASS reason=none exit=0 restore=CONFIRMED
  TOTAL     cycles=1501
  SERIAL    control_tx_frames=0 serial_tx_frames=54
            write_errors=0 partial_writes=0 eagain=0 deadline_misses=0
  INTERVAL  interval=SET_ACKED original_interval_us=10000
```

启动后先观察链路约 10 秒，再发起主动同步。这次约第 14 秒首次显示 `sync=valid` 和 `odometry=fresh`。若运行中从有效回到等待，或直到收尾仍在等待，按 §4.3 排查。

终端约每秒显示一组。控制周期按 50 Hz 调度，`odometry_request_hz=100` 是 PX4 的 ODOMETRY 请求频率，`rx_avg_hz` 是视觉 UDP 的累计平均实收频率。需要量化 ODOMETRY 实收频率时看 [§3.2.1](#mavlink-terminal)。终端输出受阻时摘要可能跳过，串口循环继续运行。

| 分组 | 字段 | 含义与单位 | 取值与现场判读 |
|---|---|---|---|
| 启动 | `config`、`vision_config` | 本次解析的控制和视觉配置路径。 | 核对是否为预期文件。`--no-vision` 时显示 `vision_config="disabled"`。 |
| 启动 | `device`、`baud`、`odometry_request_hz` | 串口、波特率（bit/s）、ODOMETRY 请求频率（Hz）。 | 示例为 `/dev/ttyS9`、921600、100。请求频率默认 20 Hz。 |
| 启动 | `duration_s`、`tx_enabled`、`session` | 检测时长（s）、设定值发送许可、会话目录。 | 本节命令预期为 30 秒、`tx_enabled=1`、`session="none"`。日志目录见 §4.2。 |
| `CONTROL` | `cycle`、`state`、`health` | 累计执行周期数、当前状态、当前周期检查结果。 | 示例从 `timesync_invalid` 进入 `state="preview" health=ok`。是否获准发送看 `tx_block_reason`。 |
| `LINK` | `px4_sys`、`mode` | PX4 MAVLink 系统 ID 与心跳报告的飞行模式。 | `px4_sys=0` 表示尚未识别。示例 `px4_sys=1 mode=standby` 表示系统 1 未解锁。 |
| `LINK` | `heartbeat`、`hb_age_ms` | 心跳状态及距离最近一次心跳的时间（ms）。 | `fresh` 的年龄上限为 1200 ms，未收到心跳时为 `waiting`，年龄为 `-1.00`。 |
| `TIMESYNC` | `sync` | PX4 到板端单调时间的映射是否可用。 | 启动收敛前为 `waiting`，映射可用后为 `valid`。 |
| `ODOMETRY` | `odometry`、`odom_age_ms`、`odom_reason` | 当前映射状态的时效、样本年龄（ms）及最近收到的样本判定。 | `odometry=fresh` 要求样本年龄在 0～100 ms。无可用状态时年龄显示 `-1.00`。即使最近一帧曾为 `ready`，也要看当前时效。 |
| `VISION` | `rx`、`datagrams`、`protocol_valid`、`rx_avg_hz` | 有效报文新鲜度、累计 UDP 包数、累计协议有效数、从首包起计算的平均收包速率（Hz）。 | `rx=fresh` 表示最近 1 秒内收到过协议有效包。稳态示例为 1452 包全部协议有效，实收约 50 Hz。 |
| `VISION` | `target_valid`、`observation`、`estimator` | 新鲜帧的目标有效位、观测状态和估计器状态。 | `target_valid=0 observation=waiting estimator=target_lost` 可与 `rx=fresh` 同时出现，表示视觉链路仍在正常发送待机帧。 |
| `DECISION` | `tx_block_reason`、`reason` | 当前周期发送阻断原因、控制状态原因。 | 省略发送许可时为 `tx_disabled`。`vendor_target_lost` 表示视觉端报告无有效目标。 |
| `DECISION` | `skipped_cycles`、`late_cycles` | 本次调度跳过的周期数、相邻实际周期超过 30 ms 的累计次数。 | 示例两项均为 0。连续出现跳过或累计迟到增长时，检查板端负载。 |
| `OFFBOARD` | `frame`、`msgid`、`tx_id`、`age_ms` | 指令形式、MAVLink 消息 ID、发送编号、距完整写出的时间（ms）。 | 当前摘要周期没有完整写出时显示 `frame=none`。退出摘要显示整场最后一帧；全程无写出时显示 `frame=none`。 |
| `OFFBOARD` | `q_wxyz`、`thrust`，或 `xyz_ned_m`、`yaw_rad` | 82 使用线上 wxyz 四元数和 [0,1] 归一化推力；84 使用相对 PX4 局部 NED 原点的位置（m）和航向（rad）。 | 这些值来自本机完整写出的载荷。 |
| `SERIAL` | `control_tx_frames`、`serial_tx_frames` | 板端串口累计完整写入的控制设定值帧数、全部 MAVLink 帧数。 | 本次收尾共写入 54 帧，其中控制设定值为 0。通信帧包含心跳、TIMESYNC 和间隔管理。 |
| `SERIAL` | `write_errors`、`partial_writes`、`eagain`、`deadline_misses` | 累计串口写错误、控制帧部分写入终态、串口暂时不可写、发送截止时刻未满足的次数。 | 本例四项均为 0。`eagain` 记录可重试情况，结合最终写出、截止时刻和结果判断。 |

#### 最终结果

先看 `CONTROL_RESULT` 的 `status`、`reason`、`exit` 和 `restore`，再核对 `OFFBOARD`、串口计数和间隔恢复。按 `Ctrl+C` 后等到结果行再关闭终端。无目录会话可从摘要确认本地整帧写出，要做逐帧审计时使用 §4.2 的留档命令。

| 结果 | 判定 |
|---|---|
| `PASS exit=0` | 普通检测按时结束。收尾前心跳新鲜、同步有效、映射里程计和控制周期通过检查，启用视觉时有近期协议有效报文，全程控制设定值写出为 0，收尾成功。 |
| `INCOMPLETE exit=1` | 普通检测被中断，收尾未报告运行或恢复错误。 |
| `FAIL` | 按 `reason` 定位参数、配置、链路、健康检查、日志或间隔恢复问题。见 §4.3。 |
| `COMPLETE exit=0` | 授权发送会话正常收尾。发送验收按 §4.2 的审计条件判定。 |

本次运行执行了间隔设置事务，`interval=SET_ACKED` 表示设置请求收到成功 ACK。原间隔 `10000 µs` 对应 100 Hz，与此次请求相同。`restore=CONFIRMED` 表示收尾已独立读回原间隔，`NOT_NEEDED` 表示无需恢复，`FAILED` 表示恢复未经确认。最终共执行 1501 个控制周期，零设定值写出，写错误、部分写入、暂不可写和截止超时计数均为 0。此次检测验证到未解锁台架上的通信、同步、控制预览和视觉待机收包。

### 4.2 日志保存与离线分析

在波特率后加一个尚不存在的会话目录即可留档。以下为明确授权发送的联合台架命令，进行禁发留档检测时省略发送许可。

```sh
session=/root/rk3588_onboard/logs/control-send-01
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /dev/ttyS9 300 921600 "$session" --odometry-hz=100 --enable-control-tx \
  --config /root/rk3588_onboard/bench-configs/flight-control.json \
  --vision-config /root/rk3588_onboard/bench-configs/flight-vision.json \
  > "$session.console.log" 2>&1
printf '%s\n' "$?" > "$session.exit"
```

`control.resolved.json` 保存配置快照、来源路径和实参。逐周期、逐包和候选写出证据在 `control.jsonl`。按 §8.1 下载目录及对应的 `.console.log`、`.exit`，按 §9.1 和 §9.2 生成报告。

- `control_cycle.tx_block_reason` 为 `null` 时，本周期产生了可交给发送队列的候选。
- 候选由 `control_candidate` 或 `control_write` 记录唯一终态。按 `tx_id` 关联最终载荷、写结果和 `control_sent`。
- 用 `control_transport` 和 `control_stop` 对照终端的整帧写出、错误、漏写和间隔恢复计数。发送会话的 `COMPLETE` 表示运行以退出码 0 收尾，验收按下面的审计条件判定。
- 板端写出计数表示本地操作系统完整接收。验证层级为未解锁台架，PX4 采用和飞行闭环需另行验证。

**本地发送通过条件**

- 退出码 0，`control_stop.log_dropped=0`。每个候选 `tx_id` 恰有一条终态，每条 `control_sent` 都对应同一 ID 的 `complete + accepted`。
- 有与场景预期相符的整帧写出，且 `sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。未接管时，无可用视觉应产生位置预热 84，有可用姿态候选时可产生姿态预热 82。两类都应有 `control_sent.priming_only=true`。验证前确认心跳、TIMESYNC 和里程计可用。
- 最终 `write_errors`、`partial_writes`、`deadline_misses` 为 0。正常停机可能没有待写帧，也可能出现 `cancelled + runtime_stopping` 或 `complete + rejected_stopping`。后者计入整帧数，有完整 `CLEANUP`、`STOP`、退出汇总和零退出码时可通过。
- 需要同时验收视觉匹配时，按 §9.2 生成报告并查看正文结论。稳态窗口内应有成功且可复算的匹配记录。待机无目标时可能只证明本地写出，报告仍可能给出「证据不足」。

#### 无视觉位置预热与禁发对照

在同一未解锁台架用 `flight-control.json` 各跑 30 秒。两次都使用 `--no-vision`，只改变发送授权。确认心跳、同步和里程计有效后再判读。

```sh
(
  runtime=/root/rk3588_onboard/bin/onboard_runtime_aarch64
  logs=/root/rk3588_onboard/logs

  run_hold_case() {
    session="$logs/$1"
    shift
    if [ -e "$session" ] || [ -e "$session.console.log" ] || [ -e "$session.exit" ]; then
      printf '会话已存在，请使用新编号：%s\n' "$session" >&2
      return 2
    fi
    "$runtime" control /dev/ttyS9 30 921600 "$session" \
      --config /root/rk3588_onboard/bench-configs/flight-control.json \
      --odometry-hz=100 --no-vision "$@" \
      > "$session.console.log" 2>&1
    rc=$?
    printf '%s\n' "$rc" > "$session.exit"
    return "$rc"
  }

  run_hold_case control-prewarm-01 --enable-control-tx &&
    run_hold_case control-inhibited-01
)
```

|发送授权|通过条件（两次均要求退出 0、有效状态与完整日志）|
|---|---|
|开启发送授权|稳态期间有 84 整帧写出，且 `control_sent.priming_only=true`。|
|省略发送授权|有效周期有 `priming=true`、`output_interface=position`、`tx_block_reason=tx_disabled`。`control_tx_frames=0`，没有 82/84 写出。|

两次都按本节预期和退出汇总判定。预热使用候选位姿，`send_requested=false` 是正常结果。未接视觉的报告可能提示缺少匹配证据，按预热与禁发分项判读。下载后可在电脑核对周期和写出记录。

```sh
base=rk3588_onboard/artifacts/verification
for session in control-prewarm-01 control-inhibited-01; do
  printf '%s\n' "$session"
  jq -s '
  {position_prewarm_cycles: map(select(.type == "control_cycle" and .priming == true and .output_interface == "position")) | length,
   blocked_prewarm_cycles: map(select(.type == "control_cycle" and .priming == true and .tx_block_reason == "tx_disabled")) | length,
   sent_by_interface: map(select(.type == "control_sent")) | group_by([.interface, .priming_only]) | map({interface: .[0].interface, priming_only: .[0].priming_only, count: length}),
   stop: map(select(.type == "control_stop")) | last}
' "$base/$session/$session/control.jsonl"
done
```

### 4.3 故障定位

|结果或现象|核对方法|
|---|---|
|`invalid_control_config`、`invalid_vision_config`|按报错路径核对文件和字段。配置无效时程序在占用端口和创建会话目录前退出。|
|`serial_open_error`、`vision_open_error`|检查串口路径、权限与占用，或视觉 UDP 回环地址和端口占用。独立 `mavlink`、`vision` 或其他 `control` 会话可能持有资源。|
|`timesync_invalid`、`odometry_stale`|检查心跳、新会话是否运行到同步收敛、里程计样本时间及映射结果。需要严格地址匹配时才加 `--strict-timesync-address`。|
|`no_valid_vision_frame`、`vision_stale`|核对 hezi 是否在发、端口、协议和近期有效帧。回看 `vision_frame.reason`。观测匹配问题还应对照采集时间、近似时间标记和 `observation_match`。|
|`interval_restore_unconfirmed`|查看 `TOTAL` 的原间隔与留档的 `RESTORE_REQUIRED`，按 §3.2 核对恢复。|

本机 PTY 和 UDP 回环回归不占用板端资源。

```sh
ctest --test-dir rk3588_onboard/artifacts/build/runtime --output-on-failure \
  -R 'control|vision'
```

`serial_control_diagnostic` 覆盖配置错误、占用冲突、无目录禁发、视觉待机、视觉和里程计断流、中断、终端写阻塞和日志计数。原有控制、视觉联合和报告回归继续覆盖发送许可、候选终态和视觉匹配。

有 Bubblewrap 的开发机可进一步测试默认绝对路径。隔离环境把测试配置映射到临时的 `/root`，会验证两份默认文件分别缺失的情况，并用 PTY 和回环 UDP 跑通默认配置。

```sh
python3 rk3588_onboard/test/test_control_diagnostic.py \
  rk3588_onboard/artifacts/build/runtime/onboard_runtime --defaults-with-bwrap
```

<a id="control-flight-test"></a>
### 4.4 真实飞行测试命令

当前仓库的 `flight-control.json` 用于台架，实飞控制配置尚未标定。完成上飞门槛并取得针对该机体验证过的控制和视觉配置后，再使用以下命令。需要核对的项目包括悬停推力、输出限幅、PX4 局部定位有效性、实机相机安装与观测时间。 [上飞前门槛](docs/reference.md#preflight-gates) [配置与限幅说明](config/README.md#旧字段与报告阈值)

在 RK3588 的同一终端设置 `FLIGHT_CONTROL` 和 `FLIGHT_VISION` 为实飞 JSON 的绝对路径，`FLIGHT_SECONDS` 为本次试验总时长（含启动同步和退出 Offboard 的时间），`FLIGHT_SESSION` 为 `/root/rk3588_onboard/logs/` 下一个未使用的会话目录。以下模板要求显式设置这四项。

```sh
(
  : "${FLIGHT_CONTROL:?请指定实飞控制配置}" "${FLIGHT_VISION:?请指定实飞视觉配置}"
  : "${FLIGHT_SECONDS:?请指定试验总时长（秒）}" "${FLIGHT_SESSION:?请指定新会话目录}"
  if [ ! -r "$FLIGHT_CONTROL" ] || [ ! -r "$FLIGHT_VISION" ]; then
    printf '%s\n' '无法读取实飞控制或视觉配置' >&2
    exit 2
  fi
  if [ -e "$FLIGHT_SESSION" ] || [ -e "$FLIGHT_SESSION.console.log" ] ||
     [ -e "$FLIGHT_SESSION.exit" ]; then
    printf '%s\n' '请使用新的实飞会话名' >&2
    exit 2
  fi
  /root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
    /dev/ttyS9 "$FLIGHT_SECONDS" 921600 "$FLIGHT_SESSION" \
    --config "$FLIGHT_CONTROL" --vision-config "$FLIGHT_VISION" \
    --odometry-hz=100 --enable-control-tx \
    > "$FLIGHT_SESSION.console.log" 2>&1
  rc=$?
  printf '%s\n' "$rc" > "$FLIGHT_SESSION.exit"
  exit "$rc"
)
```

- **启动与接管**。在 PX4 未解锁时启动，核对控制和视觉配置路径、`tx_enabled=1`、心跳、同步和里程计。可从另一终端用 `tail -f "$FLIGHT_SESSION.console.log"` 查看实时摘要（该终端需设置同一个会话路径）。解锁、切换 Offboard 和接管由飞手负责。切换前以 PX4 端看到的持续设定值流为准，并核对该固件的 Offboard 丢失处置。 [PX4 Offboard 手册](https://docs.px4.io/main/en/flight_modes_mc/offboard.html)
- **退出与验收**。在预定时限到达或停止板载程序前，由飞手先退出 Offboard 并确认接管。保存会话目录、终端日志、退出码和同次 PX4 ULog。板端 `COMPLETE` 表示正常收尾，PX4 的模式、设定值采用及飞行响应以 ULog 为依据。

## 5. 双路短时测试与 B02

两种测试都要并行运行 `mavlink` 和 `vision`，分别占用串口和 UDP。先准备两个板端终端，用相同的 `pair` 和 `seconds`。启动 A 后立即启动 B，无需等飞控同步收敛。两个进程各自按配置时长结束，分别保存退出码。两路均结束、退出文件齐全后再归档。

### 终端 A：飞控

```sh
pair=b02-01
seconds=900
session="/root/rk3588_onboard/logs/$pair-flight"
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 "$seconds" 921600 "$session" \
  --odometry-hz=100 \
  > "$session.console.log" 2>&1

rc=$?
printf '%s\n' "$rc" > "$session.exit"
```

### 终端 B：视觉

```sh
pair=b02-01
seconds=900
session="/root/rk3588_onboard/logs/$pair-vision"
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision \
  "$seconds" "$session" \
  --vision-config /root/rk3588_onboard/configs/flight-vision.json \
  > "$session.console.log" 2>&1

rc=$?
printf '%s\n' "$rc" > "$session.exit"
```

- 921600 是本机最近验证通过的串口速率。历史 B02 使用 460800 未识别 PX4，原因尚未由该次归档独立确认。

### 实时查看串口和 UDP

待终端 A、B 启动后，另开 SSH 终端运行下面的查看命令。将 `pair` 改为两路采集使用的同一编号。需要同时看两路时，各开一个查看终端。

**串口**看控制台的 `MAVLINK` 摘要和最终 `MAVLINK_RESULT`。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-flight.console.log"
```

需要逐条核对里程计时，查看 `sync_valid` 和 `reason`。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-flight/timing.jsonl"
```

**UDP**看 `VISION` 摘要和 `VISION_RESULT`。逐帧和汇总证据保存在本次会话的 `vision.jsonl`。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-vision.console.log"
```

在查看终端按 `Ctrl+C` 只退出查看，采集会在终端 A、B 继续运行。

### 5.1 60 秒短时测试

在 A、B 两段命令中同时改为 `pair=smoke-01` 和 `seconds=60`。通过条件为两路退出 0，飞控识别到 PX4，启动第 20 秒后有里程计样本且同步持续有效，视觉满足 [§3.3.1](#vision-terminal) 的 UDP 收包判据，结束后确认消息间隔恢复。飞控统计用 §9.4，视觉日志按 [§3.3.2](#vision-offline) 复核。B02 报告要求至少 899 秒的飞控运行及视觉接收跨度，短时测试使用本节判据。

### 5.2 900 秒 B02 验收

按 §9.3 生成报告，以报告正文为准。重点核对以下条件：

- 两路退出 0。飞控运行时长、视觉逐帧首尾接收跨度均至少 899 秒。
- 飞控以启动后第 20 秒至结束为稳态窗口。ODOMETRY 平均接收频率 95～105 Hz，同步有效率 100%（分母为稳态收到的里程计记录），最长接收间隔（含窗口边界）不超过 100 ms。
- 视觉平均接收频率按整个接收阶段计算，应为 47.5～52.5 Hz。最长相邻接收间隔不超过 100 ms，并核对协议有效率、逐帧日志与漏写统计。待机可没有有效目标。
- 飞控恢复证据包括 331 的 `MANAGED known=1 dirty=0`、没有 `RESTORE_REQUIRED`，以及 `RESULT stage=restore` 中的 `ack=0` 和 `interval_received=1`。原间隔已等于目标时，`INTERVAL_UNCHANGED id=331` 记录说明该会话沿用了原设置。

## 6. 实机运行的验收状态

当前测试夹具用于台架发送审计。实机配置、PX4 采用与飞行闭环需要各自的验收证据。本文记录的测试结果只覆盖相应诊断项。

<a id="offline-diagnostics"></a>
## 7. 离线与旁路诊断

在电脑仓库根目录执行。时间日志和原始帧示例使用 [§3.2.2](#mavlink-offline) 采集、§8.1 下载的 `mavlink-01`。算法回放使用仓库夹具。板端 `control` 的审计日志见 §9.2。

```sh
runtime=rk3588_onboard/artifacts/build/runtime/onboard_runtime
fixtures=bearing_only_guidance_core/test/fixtures
flight=rk3588_onboard/artifacts/verification/mavlink-01/mavlink-01

# T06 批量重放。采集日志只含同步和里程计时，queries=0 属于正常结果。
"$runtime" time-inspect "$flight/timing.jsonl"
"$runtime" time-inspect - < "$flight/timing.jsonl"

# T07 取首个同步有效且已映射的样本，并用最后一次接收时间构造过期测试。
times=$(python3 - "$flight/timing.jsonl" <<'PY_TIME'
import json
import sys

with open(sys.argv[1]) as stream:
    sample = None
    last_received = 0
    for line in stream:
        row = json.loads(line)
        received = row.get('received_ns')
        if type(received) is int:
            last_received = max(last_received, received)
        if (sample is None and row.get('type') == 'odometry'
                and row.get('reason') == 'ready'
                and row.get('sync_valid') is True
                and type(row.get('sample_ns')) is int
                and type(received) is int):
            sample = row['sample_ns'], received
if sample is None:
    sys.exit('Timing log has no mapped odometry sample')
print(*sample, last_received + 3_000_000_000)
PY_TIME
)
if [ -n "$times" ]; then
  read -r sample_ns now_ns expired_now_ns <<EOF
$times
EOF
  "$runtime" time-inspect "$flight/timing.jsonl" \
    --sample-ns "$sample_ns" --now-ns "$now_ns" --assert
  # 同步过期用例应输出 sync_invalid 并返回 1。
  rc=0
  "$runtime" time-inspect "$flight/timing.jsonl" \
    --sample-ns "$sample_ns" --now-ns "$expired_now_ns" --assert || rc=$?
  printf 'expired query exit=%s (expected 1)\n' "$rc"
fi

# T08 回放对应的 Python 参考夹具。离线回放专用的 null 超时需要参考模式。
"$runtime" replay "$fixtures/reference.json" --test-reference < "$fixtures/guidance.events.jsonl"
"$runtime" inspect "$flight/rx.bin"
```

| 用例 | 判读 |
|---|---|
| T06 | 检查 `summary.records` 和退出码。含内嵌观测时，每条查询的 `match` 在汇总之前输出。 |
| T07 | 检查 `matched`、`reason` 和 `velocity_sample_ns`。右样本在计算时刻之后才收到时，该次查询可返回 `waiting_right_sample`。 |
| T08 | 回放结果可与夹具的 `guidance.expected.jsonl` 对照。原始帧看 `frames` 及 `px4_system`，其中 0 表示未识别到 PX4 心跳。 |

飞控实时摘要见 [§3.2.1](#mavlink-terminal)，排障见 [§3.2.3](#mavlink-troubleshooting)。实际视觉观测的匹配结果看 `control.jsonl` 的 `observation_match`。

第二终端可以只读跟随日志。将 `flight` 指向正在采集的会话目录，然后按需执行其中一条。

```sh
tail -n 0 -F "$flight/events.log" | grep --line-buffered '^TIMESYNC '
tail -n 0 -F "$flight/messages.csv"
```

只有 `rx.bin` 时，两次执行 `stat "$flight/rx.bin"` 查看文件是否增长，按需运行一次 `inspect` 查看当时已完整解出的有效帧及 PX4 身份。

## 8. 拉回日志

以下示例在电脑的仓库根目录执行。每次下载使用新归档目录，保留已有原始文件和报告。`scp -O` 用于兼容不支持 SFTP 子系统的板端。

<a id="single-session-download"></a>
### 8.1 单路会话

下面用 §4.2 的 `control-send-01` 演示。拉取 §3.2.2、§3.3.2 或 §4.2 的日志时，改用对应会话名。后续报告使用同一编号。

```sh
session=control-send-01
archive="rk3588_onboard/artifacts/verification/$session"
source="root@192.168.1.164:/root/rk3588_onboard/logs/$session"
mkdir -p rk3588_onboard/artifacts/verification &&
mkdir "$archive" &&
scp -O -r "$source" "$source.console.log" "$source.exit" "$archive/"
```

目录已存在时，换用新归档目录再下载。

### 8.2 B02 会话

```sh
pair=b02-01
archive="rk3588_onboard/artifacts/verification/$pair"
source="root@192.168.1.164:/root/rk3588_onboard/logs/$pair"
mkdir -p rk3588_onboard/artifacts/verification &&
mkdir "$archive" &&
scp -O -r \
  "$source-flight" "$source-flight.console.log" "$source-flight.exit" \
  "$source-vision" "$source-vision.console.log" "$source-vision.exit" \
  "$archive/"
```

如果 SSH 认证失败，给 `scp` 增加：

```text
-i ~/.ssh/id_ed25519_jetson_codex
```

## 9. 本地生成报告

在电脑仓库根目录执行。报告另存到新目录。先在同一个 shell 中设置输出路径。

```sh
mkdir -p rk3588_onboard/artifacts/verification &&
report_dir=$(mktemp -d rk3588_onboard/artifacts/verification/reports-XXXXXX)
```

### 9.1 禁发会话报告

按 §8.1 下载 §4.2 的禁发会话，确认会话目录同级有对应的 `.exit`。历史禁发会话也可用同一命令，替换为实际归档路径。

```sh
session=control-inhibited-01
control_dir="rk3588_onboard/artifacts/verification/$session/$session"
python3 rk3588_onboard/tools/report_control.py \
  "$control_dir" \
  --scope inhibited \
  --output "$report_dir/control-dry-report.md"
```

### 9.2 control 启用

```sh
session=control-send-01
control_dir="rk3588_onboard/artifacts/verification/$session/$session"
python3 rk3588_onboard/tools/report_control.py \
  "$control_dir" \
  --scope enabled \
  --output "$report_dir/$session-report.md"
```

`--output` 必须是新文件；已有报告不覆盖。

### 9.3 B02

沿用 §8.2 下载的 `pair` 编号。

```sh
pair=b02-01
pair_dir="rk3588_onboard/artifacts/verification/$pair"
python3 rk3588_onboard/tools/report_stability.py \
  "$pair_dir/$pair-flight" "$pair_dir/$pair-vision" \
  --output "$report_dir/$pair-report.md"
```

省略 `--output` 时，B02 默认写入飞控会话目录的上一级，文件名为 `B02-report.md`。已有同名报告时，指定新文件名。

### 9.4 单路飞控分析

单路飞控的保存、分析命令和报告判读见 [§3.2.2](#mavlink-offline)。分析 B02 或短时测试的飞控部分时，将 `flight` 换成 §8.2 下载的飞控目录。

## 10. 报告输入速查

|报告|生成报告所用证据|验收范围|
|---|---|---|
|`report_control.py`|`<session>/control.jsonl`、`<session>/control.resolved.json`、同级 `<session>.exit`|本地发送审计证据（含历史禁发归档）|
|`report_stability.py`|飞控目录的 `events.log`、`timing.jsonl`，视觉目录的 `vision.jsonl`，以及两个会话各自同级的 `.exit`|飞控和视觉接收、时间映射及恢复证据|
|`analyze_time.py`|单个飞控会话目录的 `events.log`、`timing.jsonl`|接收频率、时间映射、间隔及恢复统计|

报告工具在电脑上读取归档。命令退出码 0 表示报告已生成，验收结果看报告抬头。缺少 `.exit` 或关键日志会记为“证据不足”。若同一会话已有明确失败证据，总结论优先判“未通过”。`messages.csv` 和 `rx.bin` 用于另做 MAVLink 分析。独立校验原始字节的 CRC 需要对应构建的 `crc-extra.json`。

## 11. 常见异常

|现象|先检查|
|---|---|
|`control_cycle` 的 `tx_block_reason` 非空 | 该周期没有可发送候选或没有许可。按原因查对应字段：`heartbeat_age_ns`、`sync_valid`、`odometry_age_ns`/`odometry_reason`、`has_latest`。 |
|`control_write` 为 `cancelled + runtime_stopping` 或 `complete + rejected_stopping` | 核对正常清理与退出证据，见 §4.2 |
|`control_write` 为 `partial`/`error` 或写后校验拒绝 | 核对 `reason`、`err`、`bytes_accepted` 和 `control_transport`。缺最终帧信息时记录证据不足。 |
|接口切换附近出现 `complete + generation_mismatch` | 核对同一 `tx_id`、前后周期的接口及锁存原因。开始写出的上一接口帧可完整写出，但不会计为已接受。当前报告将此终态列为失败，保留证据并单独复核。 |
|报告结论为「证据不足」且 `log_version=2` | 检查 `log_dropped` 是否为 0、每个 `tx_id` 是否有终态记录、是否有 `control_ready` |
|`vision_frame.capture_approximate=true`|采集时间被标记为近似。查看同条记录的 `reason` 确认是否通过校验。|
|没有 `observation_match`、视觉全部无目标|先看 `forwarded`/`reason`；待机无目标本身不会产生有效目标证据|
|B02 `px4=TIMEOUT`、退出码 3|该会话未识别到 PX4。核对 `START` 的波特率、是否有 `PX4_ID` 和 `timing.jsonl` 是否有里程计记录。串口收到原始字节只证明有输入。|
|B02 里程计为 0 条，但“无重复”或“无重置”显示通过|这两项没有样本可评估。若 `MANAGED` 的 `known=0`，该会话也没有读到可用的原消息间隔。|
|`control-prewarm-01` 有大量 `control_sent`/`serial_total`|按 `priming_only=true` 判为未接管时的本地预热写出|
|control 报告“证据不足”但 `exit=0`|检查是否有 `observation_match`、是否全部目标无效、是否有日志漏写；control 门控本身可能正常|
|报告没有生成|先看命令的报错。已有输出文件时换新名称，核对输出父目录是否存在且可写。|

## 12. 边界

- `control` 报告只证明本地日志、编码和串口写出，不证明 PX4 接收、采用或飞行闭环。
- 运行时不会发送解锁或切模式命令；串口仍发送用于消息间隔管理的 COMMAND_LONG 510/511 与 TIMESYNC。
- B02 分项判读连续接收、时间映射和恢复确认，各项以对应日志证据为准。
- 按[板端配置说明](config/README.md)核对本次输入和旧字段。
- `flight-control.json` 只用于台架；不要把测试夹具当作实机标定。无目标且未接管时，84 帧是位置预热。跟踪、失视保持和自动恢复已有本机测试覆盖，RK3588 拆桨台架结果按本文逐项记录。
- 配置对齐是手动复制；修改仿真 YAML 后需要重新生成和比较，不会自动同步到板端 JSON。

相关文档：

- [日志字段手册](docs/operations.md#log-fields)
- [control 运行说明](docs/operations.md#control-runtime)
- [运行入口说明](docs/operations.md#entrypoints)
- [状态匹配与位置保持台架](docs/operations.md#state-match-offboard)
- [夹具参数与会话快照核对](config/README.md)
- [构建与部署](docs/operations.md#build-deploy)
