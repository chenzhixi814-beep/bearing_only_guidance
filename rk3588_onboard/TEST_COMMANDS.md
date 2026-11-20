# 板载程序入口与测试指令总表

> **长期维护版**：`rk3588_onboard/TEST_COMMANDS.md`。
>
> 2026-11-19 的日期快照见 [docs/testing/board_test_commands_2026-11-19.md](docs/testing/board_test_commands_2026-11-19.md)。

本文记录 `onboard_runtime_aarch64` 的诊断入口、台架用例和本地报告命令。`/dev/ttyS9` 在最近一次心跳探测中以 **921600 bit/s** 成功识别 PX4。TIMESYNC 目标地址默认采用兼容检查。

## 0. 先选入口

| 你要做什么 | 用哪个入口 | 是否发控制设定值 | 报告工具 |
|---|---|---|---|
| 只检查飞控串口、心跳、消息间隔 | `mavlink` | 否 | 无 |
| 检查飞控 ODOMETRY、TIMESYNC、时间映射 | `run` | 否 | `report_stability.py`（配合 `vision` 才是 B02） |
| 只检查 hezi 视觉 UDP | `vision` | 否，不打开飞控串口 | 无 |
| 飞控 + 视觉联合运行算法，但禁止发送 | `control`，不加 `--enable-control-tx` | 否 | `report_control.py --scope inhibited` |
| 飞控 + 视觉联合运行，允许本地写出 | `control`，加 `--enable-control-tx` | 是 | `report_control.py --scope enabled` |
| 900 秒飞控 + 视觉并行稳定性 | `run` + `vision` 两个进程 | 否 | `report_stability.py` |
| 离线复算已有事件 | `replay` / `inspect` / `preview` / `time-inspect` / `time-preview` | 否 | 视输入而定 |

常用区别：

- `run` 只是飞控诊断，**不会**把另一个 `vision` 进程的数据接进算法。
- 联合算法运行使用 `control --vision-config ...`，由同一个进程同时收串口和视觉 UDP。
- `control` 默认禁发；只有 `--enable-control-tx` 才允许写 82/84 控制设定值。
- 任何入口都不会自动解锁或切换 Offboard；这些必须人工操作。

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

如果尚未部署当前二进制，参见[构建与部署说明](docs/development_and_deployment.md)。配置可从本地复制：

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

|入口|用途|关键输入|是否打开串口|是否发控制|
|---|---|---|---|---|
|`mavlink`|飞控通信、心跳、消息间隔查询/恢复|串口、秒数、波特率|是|否|
|`run`|飞控 ODOMETRY/TIMESYNC/时间映射诊断|串口、秒数、波特率、新目录|是|否|
|`vision`|hezi UDP 协议、帧号、时间检查|秒数、新目录、可选视觉配置|否|否|
|`control`|共享估计器 + 制导核心，可选发送|核心配置、串口、秒数、波特率、新目录|是|默认否；加 `--enable-control-tx` 才允许|
|`replay`|离线按事件流运行核心|resolved.json、标准输入 events.jsonl|否|否|
|`inspect`|统计原始 MAVLink 数据|resolved.json、标准输入 rx.bin|否|否|
|`preview`|跟随增长的原始 MAVLink 文件查看诊断|resolved.json、rx.bin|否|否|
|`time-inspect`|离线检查时间同步/匹配记录|标准输入或 timing.jsonl|否|否|
|`time-preview`|跟随时间记录文件显示匹配诊断|timing.jsonl|否|否|

## 3. 通信与时序诊断入口

### 3.1 `mavlink`：飞控串口基础检查

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 mavlink \
  /dev/ttyS9 10 921600
```

先确认串口无其他读取进程。看到 `RX HEARTBEAT`、`px4_fresh=1` 且进程退出码为 0，可确认探测期间识别到 PX4。识别后探针会回发身份心跳。退出码 3 表示测试期间未识别到 PX4。

`mavlink` 还支持以下子入口；`readback` 只查询，不主动修改：

|子入口|用途|
|---|---|
|`telemetry`|遥测消息请求与接收|
|`telemetry-readback`|查询遥测消息间隔|
|`guidance-telemetry`|制导相关高频消息接收|
|`guidance-readback`|查询制导相关消息间隔|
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

如果只需要 B02 的飞控部分，把时长改为 `900`；完整的 B02 见第 5 节。

### 3.3 `vision`：只检查 hezi 视觉 UDP

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision \
  60 /root/rk3588_onboard/logs/vision-01 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/vision-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/vision-01.exit
```

用于检查：

- UDP 端口是否被占用；
- 协议是否有效；
- 帧号、时间戳是否递增；
- 是否有重复帧或无效帧。

`vision` 不打开飞控串口，也不发送控制设定值。

## 4. `control`：联合算法运行

`control` 是唯一把飞控 ODOMETRY、可选视觉 UDP、共享估计器和共享制导核心放在同一个进程里的入口。

### 4.1 禁发测试

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_dry_run.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/control-dry-01 \
  --sample-verified --odometry-hz=100 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
  > /root/rk3588_onboard/logs/control-dry-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/control-dry-01.exit
```

特点：

- `enable_control_tx=false`；
- 不发送 82/84 控制设定值；
- 仍发送身份心跳、TIMESYNC、消息间隔交互；
- 仍接收 ODOMETRY、视觉和正常写 `control.jsonl`；
- 用于检查串口、时间同步、视觉接入、估计器和禁发门控。

### 4.2 启用发送 / 无目标位置保持

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_hold_bench.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/hold-send-01 \
  --sample-verified --odometry-hz=100 \
  --enable-control-tx \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
  > /root/rk3588_onboard/logs/hold-send-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/hold-send-01.exit
```

`control_hold_bench.json` 打开了 `allow_unobserved_hold=true`，所以没有视觉目标时也可能产生位置保持写出。这里的 `control_sent`/`serial_total` 只证明本地写出，不是目标跟踪，也不证明 PX4 接收或采用。

### 4.3 台架结论的适用范围

`control_dry_run.json` 是禁发测试夹具。禁发台架和已有本地写出归档分别提供各自的证据，实机运行不在本文测试用例范围内。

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

这表示报文已收到，采集时间被标为近似，当前会话按配置将它排除在观测输入之外。禁发收包测试可以据此确认规则生效。若没有任何帧进入匹配，报告的 `0/0` 表示没有样本可评估。

TIMESYNC 地址方面：当前程序默认兼容，不传 `--legacy-timesync`；只有明确需要严格核对目标地址时才加 `--strict-timesync-address`，并且不能和 `--legacy-timesync` 同时使用。

## 5. B02：900 秒飞控 + 视觉稳定性

B02 需要两个板端进程，分别占用串口和 UDP；它不是 `control`。

### 终端 A：飞控

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run \
  /dev/ttyS9 900 921600 \
  /root/rk3588_onboard/logs/manual-01-flight \
  --sample-verified --odometry-hz=100 \
  > /root/rk3588_onboard/logs/manual-01-flight.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/manual-01-flight.exit
```

### 终端 B：视觉

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision \
  900 /root/rk3588_onboard/logs/manual-01-vision \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/manual-01-vision.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/manual-01-vision.exit
```

- 921600 是本机最近验证通过的串口速率。历史 B02 使用 460800 未识别 PX4，原因尚未由该次归档独立确认。
- B02 只检查连续接收、时间映射和恢复，不检查有效目标。
- 需要提前检查采集是否开始时，在 `events.log` 查 `PX4_ID`，在 `timing.jsonl` 查 `"type":"odometry"`。前者是身份识别记录，后者才是里程计样本。

## 6. 实机运行的验收状态

当前测试夹具用于禁发诊断和台架用例。实机配置、PX4 采用与飞行闭环需要各自的验收证据。本文记录的测试结果只覆盖相应诊断项。

## 7. 离线入口

以下示例使用板端的 ARM64 可执行文件。电脑上运行时换用本机编译的 `rk3588_onboard/artifacts/build/runtime/onboard_runtime`，配置和输入路径按当地文件填写。示例中的 `resolved.json` 代表实际传入的配置路径。日志文件是离线输入。

```sh
# 按事件流重新运行核心
/root/rk3588_onboard/bin/onboard_runtime_aarch64 replay \
  /root/rk3588_onboard/configs/resolved.json < events.jsonl

# 统计原始 MAVLink 数据
/root/rk3588_onboard/bin/onboard_runtime_aarch64 inspect \
  /root/rk3588_onboard/configs/resolved.json < rx.bin

# 跟随增长的 rx.bin
/root/rk3588_onboard/bin/onboard_runtime_aarch64 preview \
  /root/rk3588_onboard/configs/resolved.json /path/to/rx.bin

# 离线检查 timing.jsonl；也可以从标准输入传入
/root/rk3588_onboard/bin/onboard_runtime_aarch64 time-inspect - < timing.jsonl

# 跟随 timing.jsonl
/root/rk3588_onboard/bin/onboard_runtime_aarch64 time-preview /path/to/timing.jsonl
```

## 8. 拉回日志

以下示例在电脑的仓库根目录执行。每次下载使用新归档目录，保留已有原始文件和报告。`scp -O` 用于兼容不支持 SFTP 子系统的板端。

### 8.1 control 会话

```sh
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
mkdir -p rk3588_onboard/artifacts/verification &&
mkdir rk3588_onboard/artifacts/verification/control-dry-01 &&
scp -O -r \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01 \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01.exit \
  rk3588_onboard/artifacts/verification/control-dry-01/
```

下载其它已有会话时，将路径中的 `control-dry-01` 换成实际会话名。目录已存在时，换用新归档目录再下载。

### 8.2 B02 会话

```sh
mkdir -p rk3588_onboard/artifacts/verification &&
mkdir rk3588_onboard/artifacts/verification/manual-01 &&
scp -O -r \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight.exit \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision.exit \
  rk3588_onboard/artifacts/verification/manual-01/
```

如果 SSH 认证失败，给 `scp` 增加：

```text
-i ~/.ssh/id_ed25519_jetson_codex
```

## 9. 本地生成报告

在电脑仓库根目录执行。报告另存到新目录。先在同一个 shell 中设置输出路径。

```sh
report_dir=$(mktemp -d rk3588_onboard/artifacts/verification/reports-XXXXXX)
```

### 9.1 control 禁发

```sh
python3 rk3588_onboard/tools/report_control.py \
  rk3588_onboard/artifacts/verification/control-dry-01/control-dry-01 \
  --scope inhibited \
  --output "$report_dir/control-dry-report.md"
```

### 9.2 control 启用

```sh
python3 rk3588_onboard/tools/report_control.py \
  rk3588_onboard/artifacts/verification/hold-send-02/hold-send-02 \
  --scope enabled \
  --output "$report_dir/hold-send-report.md"
```

`--output` 必须是新文件；已有报告不覆盖。

### 9.3 B02

将下列两个目录换成实际下载的飞控和视觉会话目录。例子采用第 8.2 节的归档结构。

```sh
python3 rk3588_onboard/tools/report_stability.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-vision \
  --output "$report_dir/B02-report.md"
```

省略 `--output` 时，B02 默认写入飞控会话目录的上一级，文件名为 `B02-report.md`。已有同名报告时，指定新文件名。

需要详细原始统计时，可以另行运行：

```sh
python3 rk3588_onboard/tools/analyze_time.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight

python3 rk3588_onboard/tools/analyze_mavlink.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight
```

## 10. 报告输入速查

|报告|生成报告所用证据|验收范围|
|---|---|---|
|`report_control.py`|`<session>/control.jsonl`、`<session>/control.resolved.json`、同级 `<session>.exit`|归档的禁发证据或本地写出证据|
|`report_stability.py`|飞控目录的 `events.log`、`timing.jsonl`，视觉目录的 `vision.jsonl`，以及两个会话各自同级的 `.exit`|飞控和视觉接收、时间映射及恢复证据|

报告工具在电脑上读取归档。命令退出码 0 表示报告已生成，验收结果看报告抬头。缺少 `.exit` 或关键日志会记为“证据不足”。若同一会话已有明确失败证据，总结论优先判“未通过”。`messages.csv` 和 `rx.bin` 用于另做 MAVLink 分析。独立校验原始字节的 CRC 需要对应构建的 `crc-extra.json`。

## 11. 常见异常

|现象|先检查|
|---|---|
|`vision_frame.reason=approximate_time_not_enabled`、`forwarded=false`|报文已收到，当前配置拒绝近似采集时间。核对这次用例是检查收包、拒绝规则，还是评估时间匹配。|
|没有 `observation_match`、视觉全部无目标|先看 `forwarded`/`reason`；待机无目标本身不会产生有效目标证据|
|B02 `px4=TIMEOUT`、退出码 3|该会话未识别到 PX4。核对 `START` 的波特率、是否有 `PX4_ID` 和 `timing.jsonl` 是否有里程计记录。串口收到原始字节只证明有输入。|
|B02 里程计为 0 条，但“无重复”或“无重置”显示通过|这两项没有样本可评估。若 `MANAGED` 的 `known=0`，该会话也没有读到可用的原消息间隔。|
|`hold-send` 有大量 `control_sent`/`serial_total`|这是无目标位置保持的本地写出，不是目标跟踪或 PX4 采用证据|
|control 报告“证据不足”但 `exit=0`|检查是否有 `observation_match`、是否全部目标无效、是否有日志漏写；control 门控本身可能正常|
|报告没有生成|先看命令的报错。已有输出文件时换新名称，核对输出父目录是否存在且可写。|

## 12. 边界

- `control` 报告只证明本地日志、编码和串口写出，不证明 PX4 接收、采用或飞行闭环。
- B02 分项判读连续接收、时间映射和恢复确认，各项以对应日志证据为准。
- 当前 `tilt_max_deg`/`speed_max` 在核心中只是兼容字段，不执行速度/倾角限幅。
- `control_hold_bench.json` 只用于台架；不要把测试夹具当作实机标定。
- 配置对齐是手动复制；修改仿真 YAML 后需要重新生成和比较，不会自动同步到板端 JSON。

相关文档：

- [日志字段手册](docs/testing/log_reference.md)
- [control 运行说明](docs/control_runtime.md)
- [运行入口说明](docs/runtime_entrypoints.md)
- [状态匹配与位置保持台架](docs/testing/state_match_and_offboard.md)
- [配置对齐记录](docs/testing/config_alignment_2026-11-19.md)
- [构建与部署](docs/development_and_deployment.md)
