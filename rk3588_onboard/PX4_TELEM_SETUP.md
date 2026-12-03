# PX4 飞控 MAVLink 串口与 ODOMETRY 配置

适用于本项目的 MicoAir743v2。配置完成后，PX4 在指定 UART 上以 100 Hz 为目标发送 `ODOMETRY`，RK3588 通过同一条链路完成时间同步和台架验收。

## 1. 分配串口并设置波特率

用 USB 将 QGroundControl（QGC）连接到飞控，先在 Parameters 页面导出当前参数。根据实物接线选择 `TELEM`，再核对下表中的 **PX4 侧**设备名。RK3588 端的设备名按实际接线填写，项目台架曾使用 J11 的 `/dev/ttyS9`。 [板卡接线与端口记录](docs/reference.md#px4-uart)

| 飞控物理接口 | PX4 名称 | PX4 设备 | 波特率参数 | MAVLink 参数组 |
| --- | --- | --- | --- | --- |
| UART5 | TELEM3 | `/dev/ttyS4` | `SER_TEL3_BAUD` | 已确认 `MAV_1_CONFIG` 绑定 TELEM3 |
| UART1 | TELEM1 | `/dev/ttyS0` | `SER_TEL1_BAUD` | 在 QGC 查找绑定 TELEM1 的 `MAV_X_CONFIG` |

1. 若目标端口尚未分配，选一个空闲的 `MAV_X_CONFIG` 参数组，绑定实际 `TELEM` 口。新建专用链路时可选择 `MAV_X_MODE = Onboard`。如果波特率参数尚未显示，先保存端口分配并重启，再设置 `SER_TELx_BAUD`。
2. 设定该端口的波特率，并让对端设备使用相同波特率。历史台架使用 **921600 bit/s**。三线 UART 核对为 8N1、无流控，目标链路使用 MAVLink 2。
3. 保存参数并重启。打开 QGC 的 **Analyze Tools → MAVLink Console**，运行下列命令。用设备名对应实际链路，核对当前波特率、MAVLink 版本和流控。`MAV_1_CONFIG` 是参数组名，控制台显示的运行实例编号取决于启动顺序。 [PX4 串口配置说明](https://docs.px4.io/main/en/peripherals/mavlink_peripherals)

```sh
ver all
mavlink status
mavlink status streams
```

`MAV_X_RATE` 是该链路所有发送流共享的预算，单位 B/s。设置 `0` 时，PX4 按波特率除以 20 自动计算。921600 bit/s 对应 46,080 B/s。`mavlink status` 中的 `tx rate max` 是生效预算，`tx` 是实际发送量，`tx rate mult` 低于 `1.000` 表示部分流受到降频。标准未签名满载 `ODOMETRY` 以 100 Hz 发送约需 24.5 kB/s。TELEM1 若仍为 57600 bit/s，即使配置显示 100 Hz，串口带宽也不足。 [PX4 MAVLink 发送预算](https://docs.px4.io/main/en/peripherals/mavlink_peripherals) · [MAVLink ODOMETRY 定义](https://mavlink.io/en/messages/common.html#ODOMETRY)

## 2. 手动试发或关闭 ODOMETRY

先用 `mavlink status streams` 记下原频率。在 QGC 的 MAVLink Console 对要测试的链路执行对应的一行：

```sh
mavlink stream -d /dev/ttyS4 -s ODOMETRY -r 100
mavlink stream -d /dev/ttyS0 -s ODOMETRY -r 100
```

临时关闭其中一条链路时，对该链路执行对应的一行，然后用 `mavlink status streams` 确认流已关闭：

```sh
mavlink stream -d /dev/ttyS4 -s ODOMETRY -r 0
mavlink stream -d /dev/ttyS0 -s ODOMETRY -r 0
```

`mavlink stream` 修改当前运行实例。手动试发后可按记录恢复原频率，或在重启时由链路模式和下节的启动脚本重新设定。 [PX4 MAVLink 流配置](https://docs.px4.io/main/en/mavlink/mavlink_profiles)

## 3. 让两条链路上电自动启用

确认飞控 microSD 卡已挂载。首次配置时，在 QGC 的 MAVLink Console 创建启动脚本所在目录。目录已存在时，这条命令可以重复执行。

```sh
mkdir -p /fs/microsd/etc
```

PX4 在启动串口后执行 `/fs/microsd/etc/extras.txt`。先用 `cat` 检查文件。首次配置时，文件尚未创建，`cat` 会提示找不到文件。已有同一设备的 `ODOMETRY` 设置时，编辑原行。 [PX4 启动脚本说明](https://docs.px4.io/main/en/concept/system_startup#starting-additional-applications-extras-txt)

```sh
cat /fs/microsd/etc/extras.txt
```

当前文件已有 `/dev/ttyS4` 的 100 Hz 设置。在 QGC 的 MAVLink Console 追加 **TELEM1** 的设置，并读回检查：

```sh
echo "mavlink stream -d /dev/ttyS0 -s ODOMETRY -r 100" >> /fs/microsd/etc/extras.txt
cat /fs/microsd/etc/extras.txt
```

从空卡配置时，用同样的 `echo` 和 `>>` 分别写入两条指令。文件不存在时，`>>` 会创建文件。文件已存在时，`>>` 会保留已有内容并追加一行。两条 `ODOMETRY` 配置各写一次。配置完成后，这两行应出现在文件中：

```sh
mavlink stream -d /dev/ttyS4 -s ODOMETRY -r 100
mavlink stream -d /dev/ttyS0 -s ODOMETRY -r 100
```

保持飞控未解锁，重启后运行 `mavlink status streams`，分别检查 `/dev/ttyS4` 和 `/dev/ttyS0` 的 `ODOMETRY` 配置频率。要撤回某条上电设置，在电脑上编辑 microSD 卡里的 `etc/extras.txt`，删除对应设备的单行并保留其他内容，然后将卡放回飞控并重启。该链路此后按其 MAVLink 模式加载默认消息流。

## 4. 消息用途与台架验收

| 消息 | 用途 | 设置 |
| --- | --- | --- |
| `ODOMETRY`（331） | 同一份 PX4 状态样本中的姿态、位置和速度带有共同的采样时间，供 RK3588 与视觉采集时刻匹配 | 目标 100 Hz，周期 10,000 µs。核对固件把 `timestamp_sample` 写入 `time_usec` |
| `TIMESYNC`（111） | 将 PX4 的采样时刻映射到 RK3588 单调时钟 | 保留 PX4 现有设置。RK3588 约每秒主动请求一次，PX4 从收到请求的链路回复 |
| `HEARTBEAT`（0） | 识别飞控身份并检查链路时效 | 保留 PX4 默认 1 Hz |

PX4 状态流使用 `vehicle_odometry`，项目板端要求姿态参考帧和速度帧均为 `LOCAL_NED`。100 Hz 将名义采样间隔缩短至 10 ms，便于找到位于视觉采集时刻前后的样本。 [PX4 发送实现](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/mavlink/streams/ODOMETRY.hpp) · [项目时间匹配说明](docs/operations.md#odometry-mapping)

1. **先验证上电配置。** 在 RK3588 发出任何频率请求前，用 `mavlink status streams` 记录两个 UART 的设置，区分配置频率与降频后的估计值。若频率偏低，查看 `mavlink status` 的发送预算和 `tx rate mult`，再用 `uorb top` 查看 `vehicle_odometry` 的更新率。
2. **再验证实收与同步。** 按 [板载测试命令](TEST_COMMANDS.md) §3.2 做单链路 `mavlink` 完整检测（带 `--odometry-hz=100`） 台架采集，换到另一链路时核对接线和两端波特率。完整检测会临时请求 100 Hz 并在退出时恢复读到的原间隔。用 §9.4 的 `analyze_time.py` 查看 `steady_after_20s`，核对实收 95–105 Hz、最长收包间隔 ≤100 ms、同步有效率 100%，同时记录新样本频率和样本年龄。保存参数、`mavlink status`、`mavlink status streams`、`events.log` 和 `timing.jsonl`。验收覆盖未解锁台架通信与时间对齐。
