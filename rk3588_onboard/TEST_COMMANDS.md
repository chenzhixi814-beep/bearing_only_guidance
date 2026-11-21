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
| §4.2 | 无目标保持与无保持对照 | `control` | 帧型、周期决策和退出汇总 |
| §5 | 双路短烟测或 900 秒 B02 | `run` + `vision` | 短烟测看两路日志，B02 用 `report_stability.py` |
| §7 | 原始帧统计、旁路读取、时间匹配复算/跟随 | `inspect`、`preview`、`time-inspect`、`time-preview` | 标准输出/摘要 |

常用区别：

- `run` 只是飞控诊断，**不会**把另一个 `vision` 进程的数据接进算法。
- 联合算法运行使用 `control --vision-config ...`，由同一个进程同时收串口和视觉 UDP。
- 打开串口、授予发送许可、该周期具备发送条件，是**三个独立状态**。`control` 打开串口不等于发送；是否真的写出看 `control.jsonl` 的 `control_cycle` / `control_write`。
- 发送仍然需要显式 `--enable-control-tx`，并且 `--sample-verified` 是硬前置：有许可但未声明采样语义核实，程序在创建会话前拒绝。
- 任何入口都不会自动解锁或切换 Offboard；这些必须人工操作。串口仍会发送用于消息间隔管理的 COMMAND_LONG 510/511 和 TIMESYNC。

## 1. 固定路径与前提

- 电脑仓库根目录：`/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance`
- 板卡：`root@192.168.1.164`
- 固定程序：`/root/rk3588_onboard/bin/onboard_runtime_aarch64`
- 配置目录：`/root/rk3588_onboard/configs/`
- 日志目录：`/root/rk3588_onboard/logs/`
- 视觉配置：
  - `vision_hezi_v1.json`：拒绝协议标记为近似采集时间的帧，`allow_approximate_time=false`
  - `vision_hezi_v1_approximate.json`：允许协议声明的近似采集时间

板端准备：

```sh
ssh root@192.168.1.164

pgrep -af '[o]nboard_runtime' || true
/root/rk3588_onboard/bin/onboard_runtime_aarch64 --help
mkdir -p /root/rk3588_onboard/logs
```

要求：

- hezi 保持运行，飞控未解锁。
- 同一时刻只能有一个程序持有 `/dev/ttyS9`。
- `control` 接入视觉时会占用 UDP 12345，不能再同时启动独立 `vision`。
- 重测前换新编号。会话目录、同名 `.console.log` 和 `.exit` 三处都应不存在。Shell 会在程序启动前打开并截断已有的重定向文件。
- 运行命令后立即用 `rc=$?` 保存进程退出码，再写入同级的 `.exit`。

如果尚未部署当前二进制，参见[构建与部署说明](docs/operations.md#build-deploy)。配置可从本地复制：

```sh
scp -O \
  rk3588_onboard/config/control_dry_run.json \
  rk3588_onboard/config/control_hold_bench.json \
  rk3588_onboard/config/vision_hezi_v1.json \
  rk3588_onboard/config/vision_hezi_v1_approximate.json \
  root@192.168.1.164:/root/rk3588_onboard/configs/
```

## 2. 程序入口总表

同一个程序包含以下入口，入口名写在程序名后面：

```text
/root/rk3588_onboard/bin/onboard_runtime_aarch64 <入口> ...
```

|入口|实际功能|关键输入|是否打开串口|控制设定值发送许可|
|---|---|---|---|---|
|`mavlink`|串口心跳/身份识别、遥测接收、消息间隔查询与恢复；子命令 `telemetry`、`telemetry-readback`、`guidance-telemetry`、`guidance-readback`、`time-telemetry`、`time-readback`|串口、秒数、波特率；子命令可带新目录和时间选项|是|否|
|`run`|`mavlink time-telemetry` 的封装：TIMESYNC + ODOMETRY 时间链路、动态映射、诊断日志；不把视觉或控制接进来|串口、秒数、波特率、新目录、时间选项|是|否|
|`vision`|只监听 hezi UDP，解码 v1、检查帧号/时间/协议、写视觉日志；不打开飞控串口、不跑核心|秒数、新目录、可选视觉配置|否|否|
|`control`|同一进程接入 ODOMETRY、可选视觉、共享估计器与跟踪控制核心；按 50 Hz 调度，发送受三重门控|核心配置、串口、秒数、波特率、新目录、可选视觉配置、发送许可|是|默认否；需显式 `--enable-control-tx` + `--sample-verified`，实际写出看日志|
|`replay`|离线按事件流重放共享核心；stdout 为核心 JSONL，stderr 为测试编码的 hex 包；不访问硬件|`resolved.json`、stdin `events.jsonl`|否|否|
|`inspect`|离线统计原始 MAVLink 文件：解析并计数 CRC 有效帧、识别 PX4 sysid、验证配置；不解码 31/32 载荷、不运行核心 tick|`resolved.json`、stdin `rx.bin`|否|否|
|`preview`|跟随探针正在写的 `rx.bin`：持续解析帧/身份/读取新鲜度，约 1 Hz 输出诊断；只 tick 核心，不把数据喂入核心|`resolved.json`、`rx.bin` 路径|否|否|
|`time-inspect`|离线重放 `timing.jsonl` 的同步/ODOMETRY 记录到 `TimeMatcher`；可插入合成 `type=observation` 行测试匹配；结束输出 summary；不重算 TIMESYNC|stdin `timing.jsonl`（参数写 `-`）|否|否|
|`time-preview`|跟随 `timing.jsonl` 新增完整行，约 1 Hz 用当前时刻查询匹配并输出 `type=time_preview`；不打开串口、不控制|`timing.jsonl` 路径|否|否|

另有 `--help`：只打印入口/选项说明并退出 0，不是运行入口，不打开串口。

<a id="offline-entrypoints"></a>
### 2.1 四个离线入口到底测什么

这四项都不连接飞控、不发送设定值，但用途不同：

- **`inspect`（原始字节体检）**：把一次 `run`/`mavlink` 会话的 `rx.bin` 从 stdin 喂入，统计 CRC 有效的 MAVLink 帧总数和发现的 PX4 sysid，确认文件不是空的、帧结构能解析。它**不**解码 31/32 载荷，**不**使用接收时间，**不**调用估计器或跟踪控制。输出示例：
  ```json
  {"frames":1234,"px4_system":1,"core_input_ready":false,"reason":"missing sample time validity reset and visual contracts","physical_control_tx":0}
  ```
  适用：验证抓包文件、排查“为什么回放没数据”、确认 PX4 身份。配置只用于构造核心对象并校验合法性，不会运行核心。
- **`preview`（实时旁路观察）**：串口仍由探针/其他进程独占，`preview` 只跟随它写出的 `rx.bin`。它解析帧、维护身份和读取活动计数，每 20 ms 读新增字节，约 1 Hz 输出诊断；核心只 `tick`，**不喂入任何观测**，所以 `core_input_ready=false`、`physical_control_tx=0`。`timestamp_semantics` 明确为“raw reader time”，不是原始接收/采样时间。适用：在不抢占串口的情况下确认探针还在收包、心跳是否新鲜；不是算法预览，也不是控制预览。
- **`time-inspect`（离线时间匹配复算）**：从 stdin 读取 `timing.jsonl`，用其中的 sync/ODOMETRY 记录重建 `TimeMatcher`，按记录里的 `received_ns` 和映射结果检查匹配。若在输入末尾追加 `{"type":"observation","sample_ns":...,"now_ns":...}`，可对指定观测时刻做一次匹配并输出结果；文件结束打印 `{"type":"summary","records":N,"physical_control_tx":0}`。它不重新发 TIMESYNC、不打开串口。适用：复现某次会话的匹配原因、验证 reset/epoch 隔离、测试“某观测时刻能否找到左右样本”。
- **`time-preview`（实时时间匹配观察）**：跟随正在增长的 `timing.jsonl`，只消费完整 JSON 行，约 1 Hz 以当前时刻 `match(now,now)` 输出 `type=time_preview`。因为实时查询常缺“不早于 now 的右样本”，`waiting_right_sample` 是常见结果，不代表同步故障；应结合 `sync_valid`、`records` 和实际采样时刻判断。适用：运行 `run` 期间在第二个终端观察同步/匹配状态，不干扰串口。

入口自检无需连接飞控。以下命令应退出 0，并列出串口开启、发送许可和周期发送条件三个独立状态，以及发送所需的两个选项。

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

先确认串口无其他读取进程。**通过条件**为看到 `RX HEARTBEAT`、`px4_fresh=1` 且退出码为 0。识别后探针会回发身份心跳。退出码 3 表示测试期间未识别到 PX4。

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
  --sample-verified --odometry-hz=100

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/time-telemetry-01.exit
```

### 3.2 `run`：飞控 ODOMETRY/TIMESYNC 诊断

`run` 收集飞控遥测和时间日志，期间会进行心跳、TIMESYNC 和临时消息间隔交互。它使用独立的飞控诊断入口。`--sample-verified` 表示操作者已核实当前固件的采样时间语义，程序不会通过这个开关自行核实。

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/run-01 \
  --sample-verified --odometry-hz=100 \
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

**UDP 收包通过条件**为退出码 0，`vision_stop.log_dropped=0`，最终 `vision_summary.datagrams > 0` 且等于 `protocol_valid`，保存的 `vision_frame` 条数与 `datagrams` 一致。帧号和采集时间按同一连续源的唯一新帧检查，另外统计 `reason=duplicate` 和其他拒收原因。待机报文用于验证协议和接收，可能没有新图像帧或有效目标。

检查近似采集时间开关时，对同一类带近似时间标记的有效目标报文各运行一次 60 秒。换用新会话名，并将第二次配置换成 `vision_hezi_v1_approximate.json`。严格配置应有 `reason=approximate_time_not_enabled`。近似配置下满足其余校验的帧应有 `reason=accepted`，且 `eligible_observations` 增加。只有待机输入时，将接纳对照记为证据不足。独立 `vision` 的 `forwarded` 固定为 `false`。

## 4. `control`：联合算法运行

`control` 是唯一把飞控 ODOMETRY、可选视觉 UDP、共享估计器和共享跟踪控制核心放在同一个进程里的入口。

### 4.1 联合台架：打开串口并发送（已授予许可）

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_hold_bench.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/control-send-01 \
  --sample-verified --odometry-hz=100 \
  --enable-control-tx \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
  > /root/rk3588_onboard/logs/control-send-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/control-send-01.exit
```

特点：

- 打开串口、授予发送许可；是否在某个周期写出由日志回答，不由命令推断。
- 仍不自动解锁、不切换 Offboard；串口同时发送身份心跳、TIMESYNC 和消息间隔管理 510/511。
- 每条 `control_cycle` 带 `tx_block_reason`：为 `null` 表示该周期有许可且产生了可交给发送队列的候选；否则给出唯一阻断原因（`tx_disabled`、`heartbeat_stale`、`sync_invalid`、`odometry_stale`、`fault_latched`、`no_observation`、`estimator_waiting`、`target_lost`、`holding`、`no_output` 等）。
- 每个候选有唯一终态：组帧前由 `control_candidate` 收尾，组帧后由 `control_write` 收尾（`complete` / `partial` / `error` / `cancelled`）。
- `control_write` 保存最终帧的 `msgid`、载荷、`bytes_accepted`、写结果和时延；`control_sent` 按 `tx_id` 引用同一帧。
- `control_transport` 每秒记录串口侧计数（`control_tx_frames`、`serial_tx_frames`、写错误、部分写、EAGAIN、deadline）。

**本地发送通过条件**

- 退出码 0，`control_stop.log_dropped=0`。每个候选 `tx_id` 恰有一条终态，每条 `control_sent` 都对应同一 ID 的 `complete + accepted`。
- 有与场景预期相符的整帧写出，且 `sent_total ≤ serial_total = control_tx_frames ≤ serial_tx_frames`。无目标保持场景应有 84 整帧写出。验证前确认心跳、TIMESYNC 和里程计可用。
- 最终 `write_errors`、`partial_writes`、`deadline_misses` 为 0。正常停机可能没有待写帧，也可能出现 `cancelled + runtime_stopping` 或 `complete + rejected_stopping`。后者计入整帧数，有完整 `CLEANUP`、`STOP`、退出汇总和零退出码时可通过。
- 需要同时验收视觉匹配时，按 §9.2 生成报告并查看正文结论。稳态窗口内应有成功且可复算的匹配记录。待机无目标时可能只证明本地写出，报告仍可能给出「证据不足」。

### 4.2 无目标位置保持

在同一未解锁台架上用两个配置各跑 30 秒。两次都省略 `--vision-config`，确认心跳、同步和里程计有效后再判读。

```sh
(
  runtime=/root/rk3588_onboard/bin/onboard_runtime_aarch64
  logs=/root/rk3588_onboard/logs
  configs=/root/rk3588_onboard/configs

  run_hold_case() {
    config=$1
    session="$logs/$2"
    if [ -e "$session" ] || [ -e "$session.console.log" ] || [ -e "$session.exit" ]; then
      printf '会话已存在，请使用新编号：%s\n' "$session" >&2
      return 2
    fi
    "$runtime" control "$configs/$config" /dev/ttyS9 30 921600 "$session" \
      --sample-verified --odometry-hz=100 --enable-control-tx \
      > "$session.console.log" 2>&1
    rc=$?
    printf '%s\n' "$rc" > "$session.exit"
    return "$rc"
  }

  run_hold_case control_hold_bench.json control-hold-01 &&
    run_hold_case control_dry_run.json control-no-hold-01
)
```

|配置|通过条件（两次均要求退出 0、有效状态与完整日志）|
|---|---|
|`control_hold_bench.json`，`allow_unobserved_hold=true`|稳态期间持续有 84 整帧写出及对应的 `control_sent`。|
|`control_dry_run.json`，`allow_unobserved_hold=false`|周期记录显示 `tx_enabled=true`，在无视觉输入时 `control_tx_frames=0`，无 84 整帧写出。|

两次都按本节预期和退出汇总判定。因未接视觉，完整联合报告缺少匹配证据属于预期。

### 4.3 台架结论的适用范围

`control_hold_bench.json` 与 `control_dry_run.json` 只差 `allow_unobserved_hold`，二者都是台架夹具，不是实机标定。台架与已有归档分别提供各自的证据，实机运行不在本文测试用例范围内。整帧写出只证明操作系统接受了字节，不证明 PX4 接收、采用或飞行闭环。

### 4.4 视觉配置选择

|配置|含义|适用|
|---|---|---|
|`vision_hezi_v1.json`|拒绝协议标记为近似采集时间的帧|协议收包与近似时间拒绝规则的诊断|
|`vision_hezi_v1_approximate.json`|允许协议标记的近似采集时间参与后续检查|复核采用近似采集时间的历史诊断会话|

如果日志出现：

```text
reason=approximate_time_not_enabled
forwarded=false
```

这表示报文已收到，采集时间被标为近似，当前会话按配置将它排除在观测输入之外。据此确认规则生效。若没有任何帧进入匹配，报告的 `0/0` 表示没有样本可评估。

TIMESYNC 地址方面：当前程序默认兼容，不传 `--legacy-timesync`；只有明确需要严格核对目标地址时才加 `--strict-timesync-address`，并且不能和 `--legacy-timesync` 同时使用。

### 4.5 自动回归覆盖

在电脑仓库根目录使用本机构建目录。人工台架用例使用显式许可，以下负向与故障用例由自动回归覆盖。

```sh
ctest --test-dir rk3588_onboard/artifacts/build/runtime --output-on-failure \
  -R '^(onboard_control_contract|serial_control_pipeline|serial_control_transport_fault|onboard_vision_control_pipeline|onboard_vision_control_report|onboard_control_report)$'
```

|回归|验收点|
|---|---|
|`serial_control_pipeline`|无发送许可时 PTY 上 82/84 零写出且周期有 `tx_disabled`。有许可但无采样核实时退出 2、报错且不创建会话。也覆盖里程计中断、锁存与 SIGUSR1 后恢复。|
|`onboard_control_contract`、`serial_control_transport_fault`|检查候选过期、编码失败、断连和停机写出终态。|
|视觉 PTY 与报告用例|覆盖视觉失视、82 载荷、稳态匹配及报告判定。|

## 5. 双路短烟测与 B02

两种测试都要并行运行 `run` 和 `vision`，分别占用串口和 UDP。先准备两个板端终端，用相同的 `pair` 和 `seconds`。启动 A 后立即启动 B，无需等飞控同步收敛。两个进程各自按配置时长结束，分别保存退出码。两路均结束、退出文件齐全后再归档。

### 终端 A：飞控

```sh
pair=b02-01
seconds=900
session="/root/rk3588_onboard/logs/$pair-flight"
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run \
  /dev/ttyS9 "$seconds" 921600 "$session" \
  --sample-verified --odometry-hz=100 \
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
- 运行中可直接检查 `events.log` 的 `PX4_ID`、`timing.jsonl` 的里程计记录和 `vision.jsonl` 的接收计数。

### 5.1 60 秒短烟测

在 A、B 两段命令中同时改为 `pair=smoke-01` 和 `seconds=60`。通过条件为两路退出 0，飞控识别到 PX4，启动第 20 秒后有里程计样本且同步持续有效，视觉满足 §3.3 的 UDP 收包判据，结束后确认消息间隔恢复。飞控统计用 §9.4，视觉查看 `vision.jsonl`。B02 报告要求至少 899 秒的飞控运行及视觉接收跨度，短烟测使用本节判据。

### 5.2 900 秒 B02 验收

按 §9.3 生成报告，以报告正文为准。重点核对以下条件：

- 两路退出 0。飞控运行时长、视觉逐帧首尾接收跨度均至少 899 秒。
- 飞控以启动后第 20 秒至结束为稳态窗口。ODOMETRY 平均接收频率 95～105 Hz，同步有效率 100%（分母为稳态收到的里程计记录），最长接收间隔（含窗口边界）不超过 100 ms。
- 视觉平均接收频率按整个接收阶段计算，应为 47.5～52.5 Hz。最长相邻接收间隔不超过 100 ms，并核对协议有效率、逐帧日志与漏写统计。待机可没有有效目标。
- 飞控恢复证据包括 331 的 `MANAGED known=1 dirty=0`、没有 `RESTORE_REQUIRED`，以及 `RESULT stage=restore` 中的 `ack=0` 和 `interval_received=1`。

## 6. 实机运行的验收状态

当前测试夹具用于台架发送审计。实机配置、PX4 采用与飞行闭环需要各自的验收证据。本文记录的测试结果只覆盖相应诊断项。

## 7. 离线入口

以下示例在电脑仓库根目录执行。事件回放使用仓库夹具。其他入口使用 §3.2 采集、§8.1 下载的 `run-01` 中的 `rx.bin` 和 `timing.jsonl`。板端 `control` 归档使用自己的审计日志，§9.2 说明读取方式。

```sh
runtime=rk3588_onboard/artifacts/build/runtime/onboard_runtime
fixtures=bearing_only_guidance_core/test/fixtures
flight=rk3588_onboard/artifacts/verification/run-01/run-01

"$runtime" replay "$fixtures/resolved.json" < "$fixtures/guidance.events.jsonl"
"$runtime" inspect "$fixtures/resolved.json" < "$flight/rx.bin"
"$runtime" time-inspect - < "$flight/timing.jsonl"

# 以下两条分别运行。看到预期输出后按 Ctrl+C 结束当前命令。
"$runtime" preview "$fixtures/resolved.json" "$flight/rx.bin"
"$runtime" time-preview "$flight/timing.jsonl"
```

|入口|通过条件与判读|
|---|---|
|`replay`|退出码 0，标准输出有核心回放 JSONL；仓库夹具可用同目录 `guidance.expected.jsonl` 核对。它只验证核心事件/编码，不访问硬件。|
|`inspect`|退出码 0；JSON 有 `frames > 0`，且 `px4_system=1` 表示识别到 PX4（0 表示文件里没有已识别心跳，不能据此判 PX4）。`core_input_ready=false`、`physical_control_tx=0` 是预期；它不运行核心。|
|`time-inspect`|退出码 0，文件末尾有 `{"type":"summary","records":N,"physical_control_tx":0}` 且 `N>0`。若输入含 `type=observation` 行，每行前会输出该观测的匹配结果；没有 observation 行时没有匹配输出是正常的。|
|`preview`|持续输出约 1 Hz JSON；应含 `core_input_ready=false`、`physical_control_tx=0`、`timestamp_semantics="raw reader time, not original receive or sample time"`。`reader_activity_fresh` 只表示近期读到心跳，不表示原始采样新鲜；`armed` 来自心跳。按 Ctrl+C 结束。|
|`time-preview`|持续输出 `type=time_preview` 且 `records>0`；新增完整记录应使计数增长。实时 `now/now` 查询出现 `waiting_right_sample` 很常见，不代表同步失败。按 Ctrl+C 结束。|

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

### 9.1 历史禁发归档复查

用于复查已有的禁发会话。将下面的 `legacy_session` 设为实际归档路径，确认同级有对应的 `.exit`。

```sh
legacy_session=/path/to/archived/control-dry-session
python3 rk3588_onboard/tools/report_control.py \
  "$legacy_session" \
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

示例读取 §3.2 通过 §8.1 下载的归档。分析 B02 或短烟测的飞控部分时，换成 §8.2 中实际下载的飞控目录。

```sh
flight=rk3588_onboard/artifacts/verification/run-01/run-01
python3 rk3588_onboard/tools/analyze_time.py "$flight"
python3 rk3588_onboard/tools/analyze_mavlink.py "$flight"
```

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
|报告结论为「证据不足」且 `log_version=2` | 检查 `log_dropped` 是否为 0、每个 `tx_id` 是否有终态记录、是否有 `control_ready` |
|`vision_frame.reason=approximate_time_not_enabled`、`forwarded=false`|报文已收到，当前配置拒绝近似采集时间。核对这次用例是检查收包、拒绝规则，还是评估时间匹配。|
|没有 `observation_match`、视觉全部无目标|先看 `forwarded`/`reason`；待机无目标本身不会产生有效目标证据|
|B02 `px4=TIMEOUT`、退出码 3|该会话未识别到 PX4。核对 `START` 的波特率、是否有 `PX4_ID` 和 `timing.jsonl` 是否有里程计记录。串口收到原始字节只证明有输入。|
|B02 里程计为 0 条，但“无重复”或“无重置”显示通过|这两项没有样本可评估。若 `MANAGED` 的 `known=0`，该会话也没有读到可用的原消息间隔。|
|`hold-send` 有大量 `control_sent`/`serial_total`|这是无目标位置保持的本地写出，不是目标跟踪或 PX4 采用证据|
|control 报告“证据不足”但 `exit=0`|检查是否有 `observation_match`、是否全部目标无效、是否有日志漏写；control 门控本身可能正常|
|报告没有生成|先看命令的报错。已有输出文件时换新名称，核对输出父目录是否存在且可写。|

## 12. 边界

- `control` 报告只证明本地日志、编码和串口写出，不证明 PX4 接收、采用或飞行闭环。
- 运行时不会发送解锁或切模式命令；串口仍发送用于消息间隔管理的 COMMAND_LONG 510/511 与 TIMESYNC。
- B02 分项判读连续接收、时间映射和恢复确认，各项以对应日志证据为准。
- 当前 `tilt_max_deg`/`speed_max` 在核心中只是兼容字段，不执行速度/倾角限幅。
- `control_hold_bench.json` 只用于台架；不要把测试夹具当作实机标定。台架无目标时写出的是位置保持帧，姿态帧由视觉 PTY 用例覆盖。
- 配置对齐是手动复制；修改仿真 YAML 后需要重新生成和比较，不会自动同步到板端 JSON。

相关文档：

- [日志字段手册](docs/operations.md#log-fields)
- [control 运行说明](docs/operations.md#control-runtime)
- [运行入口说明](docs/operations.md#entrypoints)
- [状态匹配与位置保持台架](docs/operations.md#state-match-offboard)
- [配置对齐记录](docs/reference.md#config-fixture-caveat)
- [构建与部署](docs/operations.md#build-deploy)
