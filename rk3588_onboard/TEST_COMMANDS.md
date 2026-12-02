# 板载程序入口与测试指令总表

> **长期维护版**：`rk3588_onboard/TEST_COMMANDS.md`。2026-11-19 的日期快照已按保留策略移除；旧版可从 `git show 96518e8:rk3588_onboard/docs/testing/board_test_commands_2026-11-19.md` 读取。

本文记录 `onboard_runtime_aarch64` 的诊断入口、台架用例和本地报告命令。`/dev/ttyS9` 在最近一次心跳探测中以 **921600 bit/s** 成功识别 PX4。TIMESYNC 目标地址默认采用兼容检查。

## 0. 先选入口

| 用例 | 场景 | 入口 | 证据或报告 |
|---|---|---|---|
| §2、§4.5 | 入口自检与发送门控回归 | `control --help`、本机 CTest | 帮助输出、入口退出码、PTY 终态 |
| §3.1 | 串口、心跳、消息间隔 | `mavlink` | 探测输出与退出码 |
| §3.2 | ODOMETRY、TIMESYNC、时间映射 | `run` | `analyze_time.py` |
| §3.3 | hezi 视觉 UDP | `vision` | `vision.jsonl` 和退出码 |
| §4.1 | 飞控和视觉联合台架 | `control` | 写出记录及 `report_control.py --scope enabled` |
| §4.2 | 同一配置，比较位置预热写出与禁发 | `control` | 帧型、周期决策和退出汇总 |
| §5 | 双路短时测试或 900 秒 B02 | `run` + `vision` | 短时测试看两路日志，B02 用 `report_stability.py` |
| §7 | 批量与单点时间复算、算法回放、原始帧与实时旁路检查 | `time-inspect`、`replay`、`inspect`、只读日志 | JSONL、摘要和采集日志 |

建议按 §1、§2、§3、§4、§5、§8、§7、§9 的顺序运行。§3.1 的子入口和 §4.5 的故障注入在对应诊断或本机回归中执行。§5 先跑 60 秒短时测试，再跑 900 秒 B02。

常用区别

- `run` 只是飞控诊断，**不会**把另一个 `vision` 进程的数据接进算法。
- 联合算法运行使用 `control --vision-config ...`，由同一个进程同时收串口和视觉 UDP。
- 打开串口、授予发送许可、该周期具备发送条件，是**三个独立状态**。`control` 打开串口不等于发送；是否真的写出看 `control.jsonl` 的 `control_cycle` / `control_write`。
- 发送需要显式 `--enable-control-tx`。ODOMETRY 按 PX4 采样时间映射并检查时效。当前命令可省略旧参数 `--sample-verified`。
- 任何入口都不会自动解锁或切换 Offboard；这些必须人工操作。串口仍会发送用于消息间隔管理的 COMMAND_LONG 510/511 和 TIMESYNC。

## 1. 固定路径与前提

- 电脑仓库根目录：`/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance`
- 板卡：`root@192.168.1.164`
- 固定程序：`/root/rk3588_onboard/bin/onboard_runtime_aarch64`
- 配置目录：`/root/rk3588_onboard/configs/`
- 日志目录：`/root/rk3588_onboard/logs/`
- 视觉配置：`vision_hezi_v1.json`，两个入口均接纳通过校验的采集时间，包括近似值。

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

确认使用本轮二进制后，从电脑上传配置并对照两端哈希。

```sh
scp -O \
  rk3588_onboard/config/control.json \
  rk3588_onboard/config/vision_hezi_v1.json \
  root@192.168.1.164:/root/rk3588_onboard/configs/
sha256sum rk3588_onboard/config/control.json rk3588_onboard/config/vision_hezi_v1.json
ssh root@192.168.1.164 'sha256sum /root/rk3588_onboard/configs/control.json /root/rk3588_onboard/configs/vision_hezi_v1.json'
```

记录实际 PX4 固件版本。已核实版本时，可在板端 shell 设置 `PX4_FIRMWARE_REVISION`，供 `control.resolved.json` 记录。

## 2. 程序入口总表

同一个程序提供 7 个入口，入口名写在程序名后面。

```text
/root/rk3588_onboard/bin/onboard_runtime_aarch64 <入口> ...
```

|入口|实际功能|关键输入|是否打开串口|控制设定值发送许可|
|---|---|---|---|---|
|`mavlink`|串口心跳/身份识别、遥测接收、消息间隔查询与恢复；子命令 `telemetry`、`telemetry-readback`、`guidance-telemetry`、`guidance-readback`、`time-telemetry`、`time-readback`|串口、秒数、波特率；子命令可带新目录和时间选项|是|否|
|`run`|`mavlink time-telemetry` 的封装：TIMESYNC + ODOMETRY 时间链路、动态映射、诊断日志；不把视觉或控制接进来|串口、秒数、波特率、新目录、时间选项|是|否|
|`vision`|只监听 hezi UDP，解码 v1、检查帧号/时间/协议、写视觉日志；不打开飞控串口、不跑核心|秒数、新目录、可选视觉配置|否|否|
|`control`|同一进程接入 ODOMETRY、可选视觉、共享估计器与跟踪控制核心；按 50 Hz 调度，发送受三重门控|核心配置、串口、秒数、波特率、新目录、可选视觉配置、发送许可|是|默认否；需显式 `--enable-control-tx`，实际写出看日志|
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

### 3.1 `mavlink`：飞控串口基础检查

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 10 921600
```

先确认串口无其他读取进程。**通过条件**为看到 `RX HEARTBEAT`、`px4_fresh=1` 且退出码为 0。探针结束后立即执行 `printf '%s\n' "$?"` 记录退出码。识别后探针会回发身份心跳。退出码 3 表示测试期间未识别到 PX4。

#### 实时查看并保存输出

需要留档时，在板端 Bash 使用以下命令执行同一项 10 秒检查。每次重测换一个新编号。终端在收到心跳时打印 `RX HEARTBEAT`，约每秒打印一次 `STATS`，结束时打印 `STOP` 和探针退出码。

```bash
session=/root/rk3588_onboard/logs/mavlink-basic-01
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 10 921600 2>&1 | tee "$session.console.log"
rc=${PIPESTATUS[0]}
printf '%s\n' "$rc" > "$session.exit"
printf 'exit=%s\n' "$rc"
```

`.console.log` 保存运行输出，`.exit` 保存探针退出码。测试期间也可在另一个 SSH 终端运行 `tail -f /root/rk3588_onboard/logs/mavlink-basic-01.console.log` 查看同一份日志，路径中的编号要与本次测试一致。

以下子入口按诊断需要选择。`readback` 只查询消息间隔。

|子入口|用途|
|---|---|
|`telemetry`|遥测消息请求与接收|
|`telemetry-readback`|查询遥测消息间隔|
|`guidance-telemetry`|跟踪控制相关高频消息接收|
|`guidance-readback`|查询跟踪控制相关消息间隔|
|`time-telemetry`|TIMESYNC + ODOMETRY 时间链路采集|
|`time-readback`|查询 ODOMETRY 消息间隔|

带时间和目录的典型形式：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  time-telemetry /dev/ttyS9 60 921600 \
  /root/rk3588_onboard/logs/time-telemetry-01 \
  --odometry-hz=100

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/time-telemetry-01.exit
```

### 3.2 `run`：飞控 ODOMETRY/TIMESYNC 诊断

`run` 收集飞控遥测和时间日志，期间会进行心跳、TIMESYNC 和临时消息间隔交互。它使用独立的飞控诊断入口。`ODOMETRY.time_usec` 应由飞控提供采样时间，程序检查映射后的时效和连续性。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/run-01 \
  --odometry-hz=100 \
  > /root/rk3588_onboard/logs/run-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/run-01.exit
```

查看输出：

```sh
tail -f /root/rk3588_onboard/logs/run-01.console.log
```

**通过条件**为退出码 0，`events.log` 有 `PX4_ID`、`START` 和 `STOP`，且 ODOMETRY（331）的原消息间隔已查回恢复（见 §5 的恢复判据）。单独 `run` 用 §9.4 的 `analyze_time.py`，核对 `steady_after_20s` 非空。请求 100 Hz 时沿用 §5 的飞控稳态判据。记录窗口内收到的样本数和通过检查的样本数，并结合有效窗口时长解读。完整双路 B02 见 §5。

### 3.3 `vision`：只检查 hezi 视觉 UDP

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision \
  60 /root/rk3588_onboard/logs/vision-01 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/vision-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/vision-01.exit
```

#### 实时查看 UDP 收包

采集启动后，在板端另一个 SSH 终端运行以下命令。重测时把 `vision-01` 改为本次使用的编号。

```sh
tail -f /root/rk3588_onboard/logs/vision-01.console.log
```

终端约每秒显示一条 `vision_summary`。观察 `datagrams` 是否持续增加、`protocol_valid` 是否与 `datagrams` 一致，并查看 `receive_hz`。在查看终端按 `Ctrl+C` 可退出跟看，采集继续运行。测试结束后在会话目录的 `vision.jsonl` 中查看最终的 `vision_summary` 和 `vision_stop`。

**UDP 收包通过条件**为退出码 0，`vision_stop.log_dropped=0`，最终 `vision_summary.datagrams > 0` 且等于 `protocol_valid`，保存的 `vision_frame` 条数与 `datagrams` 一致。帧号和采集时间按同一连续源的唯一新帧检查，另外统计 `reason=duplicate` 和其他拒收原因。待机报文用于验证协议和接收，可能没有新图像帧或有效目标。

按实际输入覆盖检查采集时间。对有有效目标且通过校验的帧，核对 `reason=accepted` 并按 `capture_approximate` 分类。若设备本次只产生一类时间标志，另一类记为未覆盖。两类报文均由本机 UDP 回归覆盖。只有待机报文时，按接收和协议判据验收，目标接纳另记。独立 `vision` 的 `forwarded` 固定为 `false`。

## 4. `control`：联合算法运行

`control` 是唯一把飞控 ODOMETRY、可选视觉 UDP、共享估计器和共享跟踪控制核心放在同一个进程里的入口。

### 4.1 联合台架：打开串口并发送（已授予许可）

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/control-send-01 \
  --odometry-hz=100 \
  --enable-control-tx \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/control-send-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/control-send-01.exit
```

#### 实时查看台架输出

`control` 将台架状态写入会话目录的 `control.jsonl`。采集启动并生成该文件后，在板端另一个 SSH 终端运行以下命令。重测时把 `control-send-01` 改为本次使用的编号。

```sh
tail -f /root/rk3588_onboard/logs/control-send-01/control.jsonl |
while IFS= read -r line; do
  case "$line" in
    *'"type":"transport_event"'*|*'"type":"control_transport"'*|*'"type":"control_stop"'*)
      printf '%s\n' "$line"
      ;;
  esac
done
```

`transport_event` 包含 `PX4_ID`、`CLEANUP`、`STOP` 等事件。`control_transport` 约每秒生成一条，可查看 `control_tx_frames`、`write_errors` 和 `partial_writes`。日志经后台线程写入，显示可能稍有延迟。结束时会显示 `control_stop`。在查看终端按 `Ctrl+C` 可退出跟看，采集继续运行。

`.console.log` 主要用于查看启动和运行报错，正常运行时可能为空。若采集已退出但 `control.jsonl` 未生成，查看同编号的 `.console.log` 和 `.exit`。

特点：

- 打开串口、授予发送许可；是否在某个周期写出由日志回答，不由命令推断。
- 仍不自动解锁、不切换 Offboard；串口同时发送身份心跳、TIMESYNC 和消息间隔管理 510/511。
- 每条 `control_cycle` 带 `tx_block_reason`：为 `null` 表示该周期有许可且产生了可交给发送队列的候选；否则给出唯一阻断原因（`tx_disabled`、`heartbeat_stale`、`sync_invalid`、`odometry_stale`、`fault_latched`、`no_observation`、`estimator_waiting`、`target_lost`、`holding`、`no_output` 等）。
- 每个候选有唯一终态：组帧前由 `control_candidate` 收尾，组帧后由 `control_write` 收尾（`complete` / `partial` / `error` / `cancelled`）。
- `control_write` 保存最终帧的 `msgid`、载荷、`bytes_accepted`、写结果和时延；`control_sent` 按 `tx_id` 引用同一帧。
- `control_transport` 每秒记录串口侧计数（`control_tx_frames`、`serial_tx_frames`、写错误、部分写、EAGAIN、deadline）。

**本地发送通过条件**

- 退出码 0，`control_stop.log_dropped=0`。每个候选 `tx_id` 恰有一条终态，每条 `control_sent` 都对应同一 ID 的 `complete + accepted`。
- 有与场景预期相符的整帧写出，且 `sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。未接管时，无可用视觉应产生位置预热 84，有可用姿态候选时可产生姿态预热 82。两类都应有 `control_sent.priming_only=true`。验证前确认心跳、TIMESYNC 和里程计可用。
- 最终 `write_errors`、`partial_writes`、`deadline_misses` 为 0。正常停机可能没有待写帧，也可能出现 `cancelled + runtime_stopping` 或 `complete + rejected_stopping`。后者计入整帧数，有完整 `CLEANUP`、`STOP`、退出汇总和零退出码时可通过。
- 需要同时验收视觉匹配时，按 §9.2 生成报告并查看正文结论。稳态窗口内应有成功且可复算的匹配记录。待机无目标时可能只证明本地写出，报告仍可能给出「证据不足」。

### 4.2 无视觉位置预热与禁发对照

在同一未解锁台架用 `control.json` 各跑 30 秒。两次都省略 `--vision-config`，只改变发送授权。确认心跳、同步和里程计有效后再判读。

```sh
(
  runtime=/root/rk3588_onboard/bin/onboard_runtime_aarch64
  logs=/root/rk3588_onboard/logs
  configs=/root/rk3588_onboard/configs

  run_hold_case() {
    session="$logs/$1"
    shift
    if [ -e "$session" ] || [ -e "$session.console.log" ] || [ -e "$session.exit" ]; then
      printf '会话已存在，请使用新编号：%s\n' "$session" >&2
      return 2
    fi
    "$runtime" control "$configs/control.json" /dev/ttyS9 30 921600 "$session" \
      --odometry-hz=100 "$@" \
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

### 4.3 台架结论的适用范围

`control.json` 使用台架标定值。两次测试使用同一份配置，只改变发送授权。台架与已有归档分别提供各自的证据，实机运行不在本文测试用例范围内。整帧写出只证明操作系统接受了字节，不证明 PX4 接收、采用或飞行闭环。

### 4.4 视觉采集时间判读

两个入口均使用 `vision_hezi_v1.json`。协议 v1 每帧只有一个采集时间，bit1 表示有效，bit2 表示近似。查看 `vision_frame` 的 `capture_approximate` 和 `reason` 核对精度和接纳结果。在联合会话中按 `capture_time_ns` 对应 `observation_match` 的样本时间，检查历史里程计匹配。报告的 `0/0` 表示没有样本可评估。

TIMESYNC 地址方面：当前程序默认兼容，不传 `--legacy-timesync`；只有明确需要严格核对目标地址时才加 `--strict-timesync-address`，并且不能和 `--legacy-timesync` 同时使用。

### 4.5 自动回归覆盖

在电脑仓库根目录使用本机构建目录。视觉断流、里程计中断和串口故障注入由本机回归覆盖。下面命令只操作本机模拟端口。

```sh
ctest --test-dir rk3588_onboard/artifacts/build/runtime --output-on-failure \
  -R '^(state_machine|python_reference|onboard_time_contract|onboard_time_cli|onboard_inspect_cli|onboard_control_contract|serial_control_pipeline|serial_control_transport_fault|onboard_vision_protocol|onboard_vision_udp|onboard_vision_control_pipeline|onboard_vision_control_report|onboard_control_report)$'
```

|回归|验收点|
|---|---|
|核心和时间回归|预热候选跟随当前位置，飞控确认接管后锁点。检查 1.0 s 失视边界、100 ms 恢复确认、定位暂不可用停发和坏时间拒绝。|
|`serial_control_pipeline`|有许可且省略旧采样开关时正常写出；无许可时 82/84 零写出且周期有 `tx_disabled`。覆盖里程计中断、锁存与 SIGUSR1 后恢复。|
|`onboard_control_contract`、`serial_control_transport_fault`|检查候选过期、编码失败、断连和停机写出终态。|
|视觉 PTY 与报告用例|覆盖两类视觉时间、82/84 载荷、失视和断流回退、帧号重启后恢复、稳态匹配及报告判定。|

## 5. 双路短时测试与 B02

两种测试都要并行运行 `run` 和 `vision`，分别占用串口和 UDP。先准备两个板端终端，用相同的 `pair` 和 `seconds`。启动 A 后立即启动 B，无需等飞控同步收敛。两个进程各自按配置时长结束，分别保存退出码。两路均结束、退出文件齐全后再归档。

### 终端 A：飞控

```sh
pair=b02-01
seconds=900
session="/root/rk3588_onboard/logs/$pair-flight"
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run \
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
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > "$session.console.log" 2>&1

rc=$?
printf '%s\n' "$rc" > "$session.exit"
```

- 921600 是本机最近验证通过的串口速率。历史 B02 使用 460800 未识别 PX4，原因尚未由该次归档独立确认。

### 实时查看串口和 UDP

待终端 A、B 启动后，另开 SSH 终端运行下面的查看命令。将 `pair` 改为两路采集使用的同一编号。需要同时看两路时，各开一个查看终端。

**串口**看控制台的 `PX4_ID` 和周期性的 `SUMMARY`。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-flight.console.log"
```

需要逐条核对里程计时，查看 `sync_valid` 和 `reason`。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-flight/timing.jsonl"
```

**UDP**只显示视觉汇总和结束记录。核对 `datagrams` 持续增加、`protocol_valid` 与接收数一致，且 `receive_hz` 约为 50 Hz。

```sh
pair=smoke-01
tail -f "/root/rk3588_onboard/logs/$pair-vision/vision.jsonl" |
while IFS= read -r line; do
  case "$line" in
    *'"type":"vision_summary"'*|*'"type":"vision_stop"'*) printf '%s\n' "$line" ;;
  esac
done
```

在查看终端按 `Ctrl+C` 只退出查看，采集会在终端 A、B 继续运行。

### 5.1 60 秒短时测试

在 A、B 两段命令中同时改为 `pair=smoke-01` 和 `seconds=60`。通过条件为两路退出 0，飞控识别到 PX4，启动第 20 秒后有里程计样本且同步持续有效，视觉满足 §3.3 的 UDP 收包判据，结束后确认消息间隔恢复。飞控统计用 §9.4，视觉查看 `vision.jsonl`。B02 报告要求至少 899 秒的飞控运行及视觉接收跨度，短时测试使用本节判据。

### 5.2 900 秒 B02 验收

按 §9.3 生成报告，以报告正文为准。重点核对以下条件：

- 两路退出 0。飞控运行时长、视觉逐帧首尾接收跨度均至少 899 秒。
- 飞控以启动后第 20 秒至结束为稳态窗口。ODOMETRY 平均接收频率 95～105 Hz，同步有效率 100%（分母为稳态收到的里程计记录），最长接收间隔（含窗口边界）不超过 100 ms。
- 视觉平均接收频率按整个接收阶段计算，应为 47.5～52.5 Hz。最长相邻接收间隔不超过 100 ms，并核对协议有效率、逐帧日志与漏写统计。待机可没有有效目标。
- 飞控恢复证据包括 331 的 `MANAGED known=1 dirty=0`、没有 `RESTORE_REQUIRED`，以及 `RESULT stage=restore` 中的 `ack=0` 和 `interval_received=1`。

## 6. 实机运行的验收状态

当前测试夹具用于台架发送审计。实机配置、PX4 采用与飞行闭环需要各自的验收证据。本文记录的测试结果只覆盖相应诊断项。

<a id="offline-diagnostics"></a>
## 7. 离线与旁路诊断

在电脑仓库根目录执行。时间日志和原始帧示例使用 §3.2 采集、§8.1 下载的 `run-01`。算法回放使用仓库夹具。板端 `control` 的审计日志见 §9.2。

```sh
runtime=rk3588_onboard/artifacts/build/runtime/onboard_runtime
fixtures=bearing_only_guidance_core/test/fixtures
flight=rk3588_onboard/artifacts/verification/run-01/run-01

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

实时排障先看采集终端的 `SUMMARY` 和 `hb_age_ms`。`run` 还会输出 `live_diagnostic`，其中 `now/now` 查询的 `waiting_right_sample` 表示当次计算还缺右样本。实际视觉观测的匹配结果看 `control.jsonl` 的 `observation_match`。

第二终端可以只读跟随日志。将 `flight` 指向正在采集的会话目录，然后按需执行其中一条。

```sh
tail -n 0 -F "$flight/events.log" | grep --line-buffered '^TIMESYNC '
tail -n 0 -F "$flight/messages.csv"
```

只有 `rx.bin` 时，两次执行 `stat "$flight/rx.bin"` 查看文件是否增长，按需运行一次 `inspect` 查看当时已完整解出的有效帧及 PX4 身份。

## 8. 拉回日志

以下示例在电脑的仓库根目录执行。每次下载使用新归档目录，保留已有原始文件和报告。`scp -O` 用于兼容不支持 SFTP 子系统的板端。

### 8.1 单路会话

下面用 §4.1 的 `control-send-01` 演示。拉取 §3.2、§3.3 或 §4.2 的日志时，改用对应会话名。后续报告使用同一编号。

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

示例读取 §3.2 通过 §8.1 下载的归档。分析 B02 或短时测试的飞控部分时，换成 §8.2 中实际下载的飞控目录。

```sh
flight=rk3588_onboard/artifacts/verification/run-01/run-01
python3 rk3588_onboard/tools/analyze_time.py "$flight" > "$report_dir/run-01-time.json"
PYTHONPATH=rk3588_onboard/tools python3 - "$flight" > "$report_dir/run-01-mavlink.json" <<'PY_MAVLINK'
import json
import sys
from pathlib import Path
from analyze_mavlink import analyze

print(json.dumps(analyze(Path(sys.argv[1])), indent=2, ensure_ascii=False))
PY_MAVLINK
```

如需独立复核 `rx.bin` CRC，先确认 `crc-extra.json` 与采集时的 MAVLink 头文件来自同一次构建，再将对应清单放到 `$flight`。缺清单时报告会明确标注 CRC 未独立验证。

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
|`control_write` 为 `cancelled + runtime_stopping` 或 `complete + rejected_stopping` | 核对正常清理与退出证据，见 §4.1 |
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
- `control.json` 只用于台架；不要把测试夹具当作实机标定。无目标且未接管时，84 帧是位置预热。跟踪、失视保持和自动恢复已有本机测试覆盖，RK3588 拆桨台架结果按本文逐项记录。
- 配置对齐是手动复制；修改仿真 YAML 后需要重新生成和比较，不会自动同步到板端 JSON。

相关文档：

- [日志字段手册](docs/operations.md#log-fields)
- [control 运行说明](docs/operations.md#control-runtime)
- [运行入口说明](docs/operations.md#entrypoints)
- [状态匹配与位置保持台架](docs/operations.md#state-match-offboard)
- [夹具参数与会话快照核对](config/README.md)
- [构建与部署](docs/operations.md#build-deploy)
