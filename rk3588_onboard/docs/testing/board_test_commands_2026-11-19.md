# 板载程序入口与测试指令总表（2026-11-19）

> 本文件是 2026-11-19 日期快照；长期维护版见 [../../TEST_COMMANDS.md](../../TEST_COMMANDS.md)。

本文把当前 `onboard_runtime_aarch64` 的所有入口、常见测试用例、正式运行命令和本地报告生成命令集中在一页。当前链路使用 **921600**；TIMESYNC 目标地址默认兼容，不需要 `--legacy-timesync`。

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
  - `vision_hezi_v1.json`：严格近似时间，`allow_approximate_time=false`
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
- 会话目录必须**事先不存在**；重测换新编号。
- `.exit` 文件必须由外层 shell 保存，报告依赖它。

如果尚未部署当前二进制，参见[构建与部署说明](../development_and_deployment.md)。配置可从本地复制：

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

用于短时检查：

- 是否能打开串口；
- 是否收到 PX4 心跳；
- 串口上是否有其他程序竞争；
- 基本消息是否正常。

`mavlink` 还支持以下子入口；`readback` 只查询，不主动修改：

|子入口|用途|
|---|---|
|`telemetry`|遥测消息请求与接收|
|`telemetry-readback`|查询遥测消息间隔|
|`guidance-telemetry`|制导相关高频消息接收|
|`guidance-readback`|查询制导相关消息间隔|
|`time-telemetry`|TIMESYNC + ODOMETRY 时间链路采集|
|`time-readback`|查询 ODOMETRY 等消息间隔并恢复|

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

`run` 不接视觉，也不发控制设定值；只做飞控接收、时间同步和日志采集。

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

### 4.3 有目标后的跟踪发送

如果已有有效视觉目标，可以使用 `control_dry_run.json` 加发送开关；此时没有有效目标不会做无观测位置保持：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/control_dry_run.json \
  /dev/ttyS9 300 921600 \
  /root/rk3588_onboard/logs/target-send-01 \
  --sample-verified --odometry-hz=100 \
  --enable-control-tx \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
  > /root/rk3588_onboard/logs/target-send-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/target-send-01.exit
```

要求：

- hezi 帧带有效目标；
- 视觉帧进入估计器并产生有效 LOS；
- 飞控由人工置于 armed + Offboard；
- `--enable-control-tx` 只是允许本地写串口，不代表 PX4 接受。

### 4.4 视觉配置选择

|配置|含义|适用|
|---|---|---|
|`vision_hezi_v1.json`|严格要求精确采集时间，`allow_approximate_time=false`|只做协议/接收检查，或明确验证“近似时间会被拒收”|
|`vision_hezi_v1_approximate.json`|允许协议声明的近似采集时间|当前 hezi 帧带近似时间；需要 `observation_match`/估计器接入时使用|

如果日志出现：

```text
reason=approximate_time_not_enabled
forwarded=false
```

说明配置选错了，应改用 `vision_hezi_v1_approximate.json`。不要同时传两个 `--vision-config`。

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

- 当前链路使用 921600；旧 B02 手册的 460800 是历史示例。
- B02 只检查连续接收、时间映射和恢复，不检查有效目标。
- 跑满 900 秒前，先确认 `events.log` 有 `PX4_ID` 和 ODOMETRY，不要等 15 分钟才发现串口没通。

## 6. 正式启动命令

“正式启动”不是另一个程序，也不是开机自启服务；它仍然使用 `control` 入口，只是：

- 使用实机标定后的 resolved 配置，不使用 `control_dry_run.json` / `control_hold_bench.json` 测试夹具；
- 使用新的会话目录；
- 默认禁发，确认授权后才加 `--enable-control-tx`；
- 解锁和 Offboard 切换由人工完成。

模板：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 control \
  /root/rk3588_onboard/configs/REAL_AIRCRAFT.json \
  /dev/ttyS9 600 921600 \
  /root/rk3588_onboard/logs/flight-01 \
  --sample-verified --odometry-hz=100 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1_approximate.json \
  > /root/rk3588_onboard/logs/flight-01.console.log 2>&1

rc=$?
echo "$rc" > /root/rk3588_onboard/logs/flight-01.exit
```

只有在明确允许发送设定值时，才在上面的命令中增加：

```text
--enable-control-tx
```

`REAL_AIRCRAFT.json` 必须是实机标定配置，不能直接把仿真测试夹具用于飞行。程序不会自动解锁、切模式或替代飞控保护。

目前仓库没有把 `onboard_runtime` 注册成开机自启服务；hezi 的上电自启是厂家程序，不由本项目启动。每次正式运行都需要人工启动上述命令并保存 `.exit`。

## 7. 离线入口

这些入口在电脑或板卡都可以运行，不连接飞控串口：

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

### 8.1 control 会话

```sh
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
mkdir -p rk3588_onboard/artifacts/verification/control-dry-01

scp -O -r \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01 \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/control-dry-01.exit \
  rk3588_onboard/artifacts/verification/control-dry-01/
```

启用会话把路径中的 `control-dry-01` 换成 `hold-send-01` 或 `target-send-01`。

### 8.2 B02 会话

```sh
mkdir -p rk3588_onboard/artifacts/verification/manual-01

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

### 9.1 control 禁发

```sh
python3 rk3588_onboard/tools/report_control.py \
  rk3588_onboard/artifacts/verification/control-dry-01/control-dry-01 \
  --scope inhibited \
  --output rk3588_onboard/artifacts/verification/control-dry-01/control-report.md
```

### 9.2 control 启用

```sh
python3 rk3588_onboard/tools/report_control.py \
  rk3588_onboard/artifacts/verification/hold-send-01/hold-send-01 \
  --scope enabled \
  --output rk3588_onboard/artifacts/verification/hold-send-01/control-report.md
```

`--output` 必须是新文件；已有报告不覆盖。

### 9.3 B02

```sh
python3 rk3588_onboard/tools/report_stability.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-vision
```

默认输出：

```text
rk3588_onboard/artifacts/verification/manual-01/B02-report.md
```

需要详细原始统计时，可以另行运行：

```sh
python3 rk3588_onboard/tools/analyze_time.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight

python3 rk3588_onboard/tools/analyze_mavlink.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight
```

## 10. 报告输入速查

|报告|输入|结论不代表|
|---|---|---|
|`report_control.py`|`<session>/control.jsonl`、`<session>/control.resolved.json`、同级 `<session>.exit`|PX4 接收、采用或飞行闭环|
|`report_stability.py`|飞控目录（`events.log`、`messages.csv`、`timing.jsonl`、`rx.bin` 等）+ 视觉目录（`vision.jsonl`）+ 两个同级 `.exit`|有效目标或控制闭环|

报告只读本地文件，不连接板卡，不需要板端 Python/ROS。`.exit` 缺失会判“证据不足”。

## 11. 常见异常

|现象|先检查|
|---|---|
|`vision_frame.reason=approximate_time_not_enabled`、`forwarded=false`|hezi 帧带近似时间，改用 `vision_hezi_v1_approximate.json`|
|没有 `observation_match`、视觉全部无目标|先看 `forwarded`/`reason`；待机无目标本身不会产生有效目标证据|
|B02 `START baud=460800`、`px4=TIMEOUT`、`frames=1`|波特率与当前链路不一致；用 921600 重跑，先确认 `PX4_ID` 和 ODOMETRY|
|`hold-send` 有大量 `control_sent`/`serial_total`|这是无目标位置保持的本地写出，不是目标跟踪或 PX4 采用证据|
|control 报告“证据不足”但 `exit=0`|检查是否有 `observation_match`、是否全部目标无效、是否有日志漏写；control 门控本身可能正常|
|报告没有生成|`--output` 已存在，或缺少 `.exit`/`control.jsonl`|

## 12. 边界

- `control` 报告只证明本地日志、编码和串口写出，不证明 PX4 接收、采用或飞行闭环。
- B02 只证明连续接收、时间映射和恢复，不证明有效目标或控制闭环。
- 当前 `tilt_max_deg`/`speed_max` 在核心中只是兼容字段，不执行速度/倾角限幅。
- `control_hold_bench.json` 只用于台架；不要把测试夹具当作实机标定。
- 配置对齐是手动复制；修改仿真 YAML 后需要重新生成和比较，不会自动同步到板端 JSON。

相关文档：

- [日志字段手册](log_reference.md)
- [control 运行说明](../control_runtime.md)
- [运行入口说明](../runtime_entrypoints.md)
- [状态匹配与位置保持台架](state_match_and_offboard.md)
- [配置对齐记录](config_alignment_2026-11-19.md)
- [构建与部署](../development_and_deployment.md)
