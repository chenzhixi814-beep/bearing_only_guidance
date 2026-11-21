> 统一程序迁移：以下 ./mavlink_probe_aarch64 命令改为 ./onboard_runtime_aarch64 mavlink；旧构建入口转发至统一构建，不再生成独立探针。操作以[部署说明](../../docs/operations.md#build-deploy)为准。

# UART MAVLink 诊断探针

独立 C 诊断工具：独占串口、记录遥测、退出尝试恢复消息间隔；不发送解锁、模式切换或控制设定值。当前能力与历史验收区别见[项目入口](../../README.md)。

|命令|用途|
|---|---|
|设备名（默认心跳模式）|仅双向心跳|
|telemetry|基础遥测请求及 TIMESYNC|
|telemetry-readback|只查询基础消息原间隔|
|guidance-telemetry|高频方案与动态流管理，需另行实机验收|
|time-telemetry / time-readback|ODOMETRY采样时间与持续同步，见[时间链路](../../docs/operations.md#time-sync)|
|guidance-readback|按清单独立读回高频方案管理的所有流|

共享模块与时间语义见[运行接口](../../docs/operations.md#runtime-interfaces)。退出恢复存在延迟 ACK 关联问题，必须独立读回核对。

UART1/TELEM1 ↔ RK3588 J11/ttyS9 已完成双向心跳验证；遥测证据见[2026-11-20 测试报告](../../docs/README.md#status-2026-11-20)。不接跟踪控制核心，不发送解锁、模式或控制设定值。hezi 及其看护保持运行；测试前只检查 `/proc/*/fd` 无串口持有者，不停止用户会话，结束不自动恢复。

## 构建与本机验证

从仓库根目录执行；独立 C 工具，不使用 colcon，不向系统 Python 安装依赖：

```sh
sh rk3588_onboard/tools/mavlink_probe/build.sh
python3 rk3588_onboard/test/test_probe.py
python3 rk3588_onboard/test/test_telemetry.py
python3 rk3588_onboard/test/test_faults.py
```

使用系统 C 编译器及独立 uv tool 管理的 `python-zig`（ziglang 0.17.1）。`MAVLINK_HEADERS` 默认 `/home/lazzzy/Projects/mavlink/out`。`artifacts/build` 保存主机程序、ARM64 静态 musl 程序、编译器版本、源码/产物 SHA256、全部头文件内容清单和清单哈希；不以依赖仓库 HEAD 代替头文件内容哈希。PTY 测试日志单独保存在 `artifacts/logs/pty-*`。

## 心跳模式（旧命令不变）

```sh
./mavlink_probe_aarch64 /dev/ttyS9 30 57600
```

位置参数为设备、秒数（默认30，1–3600）、波特率（默认115200，可选57600）。只在收到 PX4 autopilot=12 / comp1 心跳后用其 sysid、comp191 发送 1 Hz 心跳，3秒失联停止新心跳。这个模式不发送业务命令、不创建遥测日志。

## telemetry 模式

```sh
./mavlink_probe_aarch64 telemetry /dev/ttyS9 300 57600 \
  /root/rk3588_onboard/logs/telemetry-RUN_ID/continuous-5min
```

必须显式选择 telemetry，并传入全部参数。会话目录必须不存在；父目录应预先创建。运行 ID 从开发电脑生成，板卡时钟可能为1970年，不用其墙钟确定日期。stdout 建议重定向到会话目录外的 `continuous-5min.console.log`。

先检查 `/proc/*/fd` 无串口持有者；hezi 及其看护保持运行。程序使用 flock 和 TIOCEXCL；它们不能驱逐之前已打开设备的进程，所以不能省略启动前检查。通过现有 QGC 获取 `ver all`、`param show MAV*`、`param show SER*` 和 `mavlink status`，不争用 QGC 的 USB 口。

|配置/数据|类别|单位、坐标与参考点|唯一配置来源、生效|
|---|---|---|---|
|设备、57600、8N1、无流控|通信|bit/s；无坐标|命令行、进程 termios；退出恢复原串口设置|
|姿态31，10 Hz|观测请求|Hamilton wxyz，FRD机体→NED；角速度rad/s|telemetry 请求表；前10秒被动，再查询原间隔|
|位置32，5 Hz|观测请求|NED m、m/s；PX4估计器原点|同上；缺失明确提示，收到也仅供诊断|
|落地245，1 Hz|观测请求|原始 MAV_LANDED_STATE / VTOL 枚举|同上；保留原枚举和落地解释|
|健康1，1 Hz|观测请求|present/enabled/health 位图|同上；不能等同位置有效性|
|HEARTBEAT|观测|base_mode/custom_mode/system_status 原始值|被动接收，不改变其发送间隔；解锁位只认已识别PX4|
|控制台1 Hz|显示|单调接收时间和数据年龄|显示周期；不表示PX4采样或接收频率|

只有 PX4 的 sysid/comp1 消息作为飞控状态；转发 GCS 心跳单独计数、仍记录原始元数据。未确认的 custom_mode 不猜名称。原始 `system_status=0` 也保留，不用落地状态推断系统已就绪。

间隔使用 `MAV_CMD_GET_MESSAGE_INTERVAL(510)` / `MAV_CMD_SET_MESSAGE_INTERVAL(511)`，逐项等待 ACK（2秒超时）。必须同时获得成功ACK和匹配ID的非零原间隔，且该间隔可由命令的float参数精确表达，才设置目标频率。原间隔0表示不可用，保持被动；不回退 REQUEST_DATA_STREAM，不改波特率、带宽或持久化参数。实际频率受现场带宽预算和消息源限制；早期1200 B/s、后续4000 B/s的结果应分阶段查看。

正常到时、SIGINT、SIGTERM、日志失败均进入最长15秒恢复阶段。SET即使ACK超时也视为可能已生效，必须尝试恢复。日志中 `restore ack=0` 表示恢复命令被接受，不单凭ACK宣称实际频率已恢复；下一会话查询原间隔可复核。串口断开或恢复失败会打印 `RESTORE_REQUIRED id=... original_interval_us=...`，退出非零，不能声称已恢复。收到PX4解锁心跳会中止采集并尝试恢复，不发送解除解锁指令。无法捕获的SIGKILL/断电不保证恢复。

3秒心跳超时显示 TIMEOUT；单条消息也显示年龄/STALE，不因其他消息新鲜就把旧数据当新数据。物理三线断开通常不会让Linux UART设备消失，同进程会继续等待连接恢复；USB/PTY设备失效产生POLLHUP则退出并报告恢复欠项。

## 记录格式与分析

每次运行生成：

- `rx.bin`：实际收到的全部串口字节，包括CRC错误和未解析数据。
- `messages.csv`：每条CRC有效消息的 `rx_monotonic_ms,seq,sysid,compid,mavlink_version,msgid,px4,producer_time_ms,values`。values为分号分隔的具名原始字段；只有姿态/局部位置填生产端 `time_boot_ms`，其他消息留空。浮点非有限值保留并标记finite=0，不能用作有效观测。
- `events.log`：身份、请求、ACK、原间隔、恢复结果、起止单调时间。
- 控制台日志：每秒状态摘要、四元数/角速度、位置速度、模式原始值、落地、健康及年龄。

拉回完整目录后运行：

```sh
python3 rk3588_onboard/tools/analyze_mavlink.py \
  rk3588_onboard/artifacts/logs/telemetry-RUN_ID/continuous-5min
```

将构建时的 `crc-extra.json` 一并复制到会话目录，分析器会独立按CRC重放rx.bin，逐条核对CSV的顺序、消息ID、来源、序号和MAVLink版本；该校验不代表签名认证。

生成 `analysis.json`：全程及20秒后的实际接收频率、间隔中位数/P95/最大值、结束年龄、四元数有限性/模长、每来源序号缺口/重复/大跳变、生产时间回退候选和文件哈希。序号是每发送源所有消息共用，序号缺口不直接称为物理丢包率；回退也可能是重排或时间戳回绕，不能仅凭序号认定重启。

验收须同时看完整300秒、PX4两侧心跳、无超过3秒心跳空档、人工转动响应；姿态最低5 Hz、位置可用时最低2 Hz。接收频率不足应如实报告，不自动调参。没有重置计数和完整有效性契约，禁止转为跟踪控制核心输入。

退出码：0=见过PX4且无已发现系统/恢复错误；1=系统/日志/恢复错误或意外解锁；2=参数错误；3=未见PX4。退出0不代表链路、采集频率或飞行闭环通过。

## 跟踪控制 profile（460800）

新增 `guidance-telemetry` / `guidance-readback`，原命令保持兼容；支持 460800 和串口设置独立读回。临时 profile、动态流清单、完整恢复/独立读回及验收方法见[配置与核心接口](../../../docs/design/guidance_telemetry_profile.md)。新增 PTY 验证：`python3 rk3588_onboard/test/test_guidance_profile.py`。
