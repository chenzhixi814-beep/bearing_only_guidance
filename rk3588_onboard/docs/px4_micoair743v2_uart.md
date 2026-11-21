# MICOAIR743v2 与 RK3588 UART 对接

本文保留 2026-11-13 接线前调查及分阶段操作记录。已完成 UART1/TELEM1 ↔ J11/ttyS9 双向心跳；后续曾将 MAV_0_RATE 调整为 4000 B/s，不能将下文早期“未修改参数”视为最新状态。当前结论见[集成状态](integration_status.md)，后续证据见[2026-11-20 测试报告](testing/board_test_run_2026-11-20.md)。

## 设备与来源

用户提供：Model MICOAIR743v2，Brand MICOAIR，SKU MA_743v2_PX4_ESC，固件PX4，ESC BLUEJAY_60A。实机固件信息见下节。

官方来源：[MicoAir743v2 User Manual](https://micoair.com/en/docs/flight-controller/micoair743/micoair743v2-flight-controller-manual)，查询日期2026-11-13。使用本型号说明，不混用AIO或Lite版本。

## 官方 PX4 串口映射

|物理接口|PX4名称|飞控端设备|
|---|---|---|
|USB|USB|ttyACM0|
|UART1|TELEM1|ttyS0|
|UART2|GPS2|ttyS1|
|UART3|GPS1|ttyS2|
|UART4|TELEM2|ttyS3|
|UART5|TELEM3|ttyS4|
|UART6|RC|ttyS5|
|UART7|URT6|ttyS6|
|UART8|TELEM4 / SERIAL4|ttyS7|

UART8供板载蓝牙使用，官方标注默认115200。设备名称属于飞控系统，不是RK3588或开发电脑节点；最终需与已安装PX4固件核对。

候选方案：如果未被其他设备占用，优先考虑UART4/TELEM2；UART1/TELEM1也可作为候选。尚未选定物理连接器或针脚编号。
官方MCU引脚表：UART4 TX为PA0、RX为PA1；UART1 TX为PA9、RX为PA10。这些是MCU信号名称，不是连接器针序，不应直接按序接线。

## 2026-11-13 实机读取基线

来源：用户提供的 QGC 参数截图（11:30:55、11:31:31）以及 `ver all`、`mavlink status` 输出。本次仅记录现状，没有修改飞控参数，未验证 RK3588 接线或双向通信。截图橙色值不作为是否已重启的证据。

### 固件身份

|项目|实机值|
|---|---|
|HW arch|`MICOAIR_H743_V2`|
|PX4 version / branch|Release 1.15.4 (`17761535`) / `micoair-1.15.4`|
|PX4 git hash|`99c40407ffd7ac184e2d7b4b293f36f10fe561ef`|
|OS|NuttX 11.0.0 (`184549631`)|
|OS git hash|`5d74bc138955e6f010a38e0f87f34e9a9019aecc`|
|Build datetime|Apr 16 2025 17:04:09（未注明时区）|
|Build variant / URI|`default` / `localhost`|
|Toolchain|GNU GCC 10.2.1 20201103 (release)|
|MCU|STM32H7[4\|5]xxx, rev. V|
|PX4GUID|`00060000000037353638343351070035003c`|

### QGC 参数快照

以下均属通信配置，无空间坐标系或参考点；配置来源为飞控参数存储，运行生效结果用 `mavlink status` 核对。后续修改串口配置时，按固件提示重启，再重新读取参数和运行状态。

|参数组|读取值|
|---|---|
|`MAV_0_*`|`CONFIG=TELEM 1`；`FLOW_CTRL=Auto-detected`；`FORWARD=Enabled`；`MODE=Normal`；`RADIO_CTL=Enabled`；`RATE=1200 B/s`|
|`MAV_1_CONFIG`|`Disabled`|
|`MAV_2_*`|`CONFIG=TELEM/SERIAL 4`；`FLOW_CTRL=Auto-detected`；`FORWARD=Disabled`；`MODE=Normal`；`RADIO_CTL=Enabled`；`RATE=0 B/s`|
|波特率|`SER_TEL1_BAUD=57600 8N1`；`SER_TEL4_BAUD=115200 8N1`（波特率单位 bit/s）|
|飞控身份|`MAV_SYS_ID=1`；`MAV_COMP_ID=1`（整数标识）|
|协议与 USB|`MAV_PROTO_VER` 显示截断的 `Default to 1, s…`，完整枚举值未取得；`USB_MAV_MODE=onboard`|
|转发|`MAV_FWDEXTSP=Enabled`；`MAV_HB_FORW_EN=Enabled`|
|其他|`MAV_HASH_CHK_EN=Enabled`；`MAV_RADIO_TOUT=5 s`；`MAV_SIK_RADIO_ID=0`；`MAV_TYPE=Quadrotor`；`MAV_USEHILGPS=Disabled`|

搜索 `SER_TEL` 的截图只显示 TEL1 和 TEL4，不能据此认定硬件没有 TELEM2，也不能认定当前固件已支持 TELEM2。

### MAVLink 运行快照

|运行实例|设备与波特率|模式 / 转发 / 协议|TX / RX / TX 上限（B/s）|
|---|---|---|---|
|`instance #0`|`/dev/ttyS0 @57600`|Normal / On / v1|397.8 / 0.0 / 1200|
|`instance #1`|`/dev/ttyS7 @115200`|Normal / Off / v1|1417.6 / 0.0 / 5760|
|`instance #2`|`/dev/ttyACM0 @2000000`|Onboard / On / v2|21183.5 / 47.0 / 100000|

三个实例均为 flow control OFF、txerr 0.0 B/s、rx loss 0.0%、FTP enabled、TX enabled。TX rate mult 分别为 0.326、1.000、1.000。串口 RX 为 0 只说明快照没有接收流量，不能证明接口空闲或双向通信正常。上述速率为 MAVLink 字节吞吐量，不是消息频率或界面刷新频率。`MAV_2_RATE=0` 时运行上限实测为 5760 B/s，并非停止发送。

USB 显示 GCS heartbeat valid，收到 `sysid=255, compid=190`，累计 955 条、lost 0；该身份属于连接端，不是飞控的 `1/1`。USB ping：last 1.45 ms、mean 1.05 ms、max 1004.72 ms、min 0.25 ms，dropped packets 0。单次快照不作持续链路质量结论。

**参数实例编号不等于运行实例编号。** 按端口、模式和转发状态核对，本次 `MAV_0_*` 对应运行 `instance #0`，`MAV_2_*` 对应运行 `instance #1`；运行 `instance #2` 为 USB，不表示 `MAV_2_CONFIG` 选中了 USB。

### 当前判断与下一步

补充：用户随后提供了不带 `-a` 的 NSH 查询，显示 976/1878 parameters used。`param show` 默认仅显示 used 参数；因此缺少某项不能证明未编译该参数。**本版上游实现遇到 `param show -a` 就直接执行 `do_show_all()`，忽略后面的过滤名**，之前建议的 `param show -a SER_TEL2_BAUD` 等命令会打印全部参数，已纠正。需要短输出时用 `param show -q SER_TEL2_BAUD`（精确名，仅打印值）；端口枚举查看 QGC 的 `MAV_1_CONFIG` 下拉列表，不保存修改。源码依据：本地 PX4 提交 `99c40407` 的 `src/systemcmds/param/param.cpp`。

最新全参数输出已确认：`SER_GPS1_BAUD=0`、`SER_GPS2_BAUD=0`、`SER_RC_BAUD=0`、`SER_TEL1_BAUD=57600`、`SER_TEL2_BAUD=921600`、`SER_TEL3_BAUD=57600`、`SER_TEL4_BAUD=115200`、`SER_URT6_BAUD=57600`。其中 TEL2/TEL3/GPS2/RC/URT6 当时没有 used 标志，不能把 used 标志解释成硬件占用检测。TELEM2 波特率参数存在已获实机证据，但其物理针脚和当前驱动占用仍需确认。另确认 `USB_MAV_MODE=2`、`UXRCE_DDS_CFG=0`（DDS 客户端配置禁用）。

NSH 已确认的原始数值：`MAV_0_CONFIG=101`、`MAV_0_FLOW_CTRL=2`、`MAV_0_FORWARD=1`、`MAV_0_MODE=0`、`MAV_0_RADIO_CTL=1`、`MAV_0_RATE=1200`；`MAV_1_CONFIG=0`；`MAV_2_CONFIG=104`、`MAV_2_FLOW_CTRL=2`、`MAV_2_FORWARD=0`、`MAV_2_MODE=0`、`MAV_2_RADIO_CTL=1`、`MAV_2_RATE=0`；`MAV_PROTO_VER=0`、`MAV_SYS_ID=1`、`MAV_COMP_ID=1`、`MAV_TYPE=2`。SER 查询显示 `SER_GPS1_BAUD=0`、`SER_TEL1_BAUD=57600`、`SER_TEL4_BAUD=115200`。其余 MAV 数值与上方截图记录一致。

源码核对限制：本地 `/home/lazzzy/Projects/PX4-Autopilot` 中存在实机报告的 `99c40407ffd7ac184e2d7b4b293f36f10fe561ef` 提交，但该提交没有 `boards/micoair/` 板级文件。当前工作目录虽有 h743-v2 板级文件，不能将其当作实机固件的精确来源。该哈希只能用于核对上游通用机制，厂商板级映射仍待实机/厂商构建材料确认。

- TELEM1 `/dev/ttyS0` 和 TELEM/SERIAL4 `/dev/ttyS7` 已运行 MAVLink；后者与前述官方 UART8/板载蓝牙映射一致，暂不改作 RK3588 接口。
- UART4/TELEM2 仍只是候选：当前未显示 `/dev/ttyS3` 的 MAVLink 实例，也未证明它没有被其他驱动占用。
- 下一次读取 `param show MAV*`、`param show SER*`，补全该固件实际暴露的参数；查看 `MAV_1_CONFIG` 下拉候选项但不保存，确认是否有 TELEM2。若没有，先核对该定制固件板级串口配置，不猜测参数数值。
- 确认固件支持、接线与占用后，再决定是否用禁用的 `MAV_1_CONFIG` 配置 RK3588 链路，届时明确模式、波特率和流控，保留此基线。

## RK3588载板接口确认

2026-11-13用户与厂家确认：RK3588载板使用 **J11** 接口连接PX4飞控。来源为用户转述厂家确认，不是本机实测。J11的TX/RX/GND针序、TTL电平以及对应Linux设备节点尚待确认；不能从J11编号推定为ttyS11或ttyS9。飞控侧仍需选定空闲UART接口。

## 接线前置核对

- 获取RK3588载板型号、对应UART引脚图及TTL电平；本次资料尚未确证两端外接UART电平兼容。
- 根据实际板卡丝印和官方接线图确认TX/RX/GND及连接器方向，不按线色猜测。
- 确认RK3588设备节点、复用配置与占用。历史hezi曾打开ttyS9，调试日志口也不能直接复用。
- 确认飞控端口未被数传、GPS、接收机或其他模块使用。

电平兼容且接口确认后，逻辑接线为：飞控TX→RK3588 RX，飞控RX←RK3588 TX，GND共地。两端各自按设备要求供电，先不接接口电源脚。初期仅三线，不使用RTS/CTS，两端软件需关闭硬件流控。电平不匹配时需要适配，不能直接相连。

## 参数语义与后续验收

|项目|类别|单位/坐标|配置来源与生效|
|---|---|---|---|
|UART端口|通信|接口标识，无坐标系|实际硬件映射与已安装PX4参数；确认后配置并按固件要求重启|
|波特率|通信|bit/s|联调时确定，两端一致；不是TTL启动日志1500000的自动延用|
|MAVLink实例/模式|通信|无物理坐标|读取当前PX4配置后选择，避免重复占口|
|sysid/compid|通信身份|整数标识|先读取PX4身份，再分配板载组件身份并记录|

当前没有更改上述参数，也没有指定未经核对的默认值。

下一步补全当前固件串口参数和可选端口，补齐载板图纸与占用情况；再编译部署最小ARM64通信程序。未解锁台架分别确认RK3588收到飞控HEARTBEAT，以及PX4收到RK3588 HEARTBEAT，记录身份、收发统计和超时。打开串口成功不等于MAVLink双向通过。本阶段不发送控制指令，不代表飞行闭环验收。

## 端口分层、实例与数据约定

2026-11-13 11:44:33 QGC 截图确认 `MAV_1_CONFIG` 可选：Disabled、UART 6、TELEM 1、TELEM 2、TELEM 3、TELEM/SERIAL 4、GPS 1、GPS 2、Radio Controller。因此 TELEM2 已有参数和可选端口的双重证据；截图仍为 Disabled，不代表已保存分配。

### 为什么有多个 MAVLink 实例

MAVLink 是消息协议，不是一个只能运行一次的全局串口服务。PX4 可以为不同链路分别运行实例，各自有设备、波特率、发送消息集合和带宽限制。当前两条 UART 链路分别由 `MAV_0_CONFIG=101`（TELEM1）与 `MAV_2_CONFIG=104`（TELEM/SERIAL4）启用；另有独立 USB 链路，共三个运行实例。`MAV_1_CONFIG=0` 只禁用参数组 1，不会关闭参数组 0、2 或 USB。

TELEM/SERIAL4 按官方硬件资料用于板载蓝牙；运行日志确认了该软件链路存在，但没有证明蓝牙对端已连接。TELEM1 和 TELEM/SERIAL4 的 RX=0，不能说明两个实例互相冲突，也不能证明外设在线。现有证据不能确定是谁、何时启用了这些配置，不能直接断言是出厂默认值。

### 软件如何找到硬件

以候选 TELEM2 链路为例：

```text
板上 UART4 TX/RX 焊盘或连接器
  ↕ PCB 走线（固定，需核对连接器针序）
STM32 UART4 外设及复用引脚
  ↕ NuttX 板级驱动配置（固件编译时确定）
/dev/ttyS3（官方映射，尚待该实机设备/启动信息最终核对）
  ↕ PX4 板级逻辑端口映射（固件编译时确定）
TELEM2
  ↕ MAV_1_CONFIG 选择 TELEM2（102，通用端口枚举）
MAVLink 参数组 1 启动的链路
  ↕ UART 字节流
RK3588 的某个 /dev/tty*（由其载板和 Linux 配置另行确定）
```

三种编号彼此独立：UART4 是 MCU 外设编号；TELEM2 是 PX4 逻辑名称；MAV_1 是可分配的 MAVLink 参数组编号。参数不能任意改变 PCB 走线，也不能把 TELEM2 重新命名成任意 ttyS。不要把 QGC 选项 UART 6 直接理解为物理 UART6：本板官方表将 URT6 逻辑标签映射到物理 UART7，而物理 UART6 对应 RC；接线以板卡映射为准。

### 参数各管什么

|参数|作用、单位与生效方式|
|---|---|
|`MAV_n_CONFIG`|选择第 n 个 MAVLink 参数组使用的逻辑端口；0 为禁用；端口枚举不是波特率或消息 ID；重启后核对设备|
|`SER_TEL2_BAUD`|TELEM2 的线路波特率，bit/s；两端一致，重启后核对；不由 MAVLink 消息自动约定|
|`MAV_n_MODE`|选择默认发送消息集合与频率；Normal=0，Onboard=2；模式不是飞行模式，也不自动取得控制权|
|`MAV_n_RATE`|该链路最大发送预算，B/s；0 为自动预算，上游此版按 baud/20 计算，不是零发送；重启生效|
|`MAV_n_FLOW_CTRL`|0 强制关闭、1 强制开启、2 自动；三线 TX/RX/GND 联调应明确关闭；重启核对|
|`MAV_n_FORWARD`|允许将该实例收到的符合条件的 MAVLink 消息转发到其他 MAVLink 链路；不是自动复制所有内部传感器数据；重启核对|
|`MAV_SYS_ID` / `MAV_COMP_ID`|消息来源身份，当前飞控为 1/1；不是端口编号或 UART 地址|

这些参数均属通信配置，无空间坐标系或物理参考点；坐标系与单位由各条消息字段定义，发送控制或观测消息时还要逐条核对。

### 什么数据走什么端口

端口先由配置分配给一个协议驱动。例如 MAVLink 实例打开指定 tty 设备，GPS 驱动则在分配的串口解析 GPS 协议；GPS 逻辑名称本身不意味着只能传 GPS，能否改分配取决于固件选项和其他驱动占用。一个 UART 不应同时交给两个独立协议驱动。

MAVLink 实例把飞控内部 uORB 数据转换成 MAVLink 消息，在自己的链路上按流配置发送；接收方向按消息 ID、目标身份和接收模块规则处理。UART 字节流中可以混合 HEARTBEAT、姿态、位置、参数、命令等消息，通过 MAVLink 帧与消息 ID 区分，并非每一种消息占一条 UART。

默认发送哪些消息、频率多高由 `MAV_n_MODE` 及固件实现决定，也可由对端通过支持的消息间隔请求调整；实际频率受数据是否可用和带宽预算影响。Onboard 不意味着自动发出全部 uORB/ROS 2 数据。若采用 uXRCE-DDS，则是另一套串口协议和 Agent，目前实机 `UXRCE_DDS_CFG=0`，不能把普通 MAVLink 链路当成 DDS 链路。

RK3588 程序应约定串口设备、波特率、流控、MAVLink 方言/版本、自身身份、目标飞控身份，以及具体消息名、单位、坐标系、请求频率与超时。命令能被解析不等于允许执行，仍受飞控状态、模式和相应检查限制。

### 配置与验收顺序

当前只查询，不改飞控。先确认 UART4 的物理连接器、电平、接线和所有协议驱动占用；然后读取 MAV_1 模式、流控、发送预算等基线，确定 RK3588 使用 MAVLink 还是 DDS。若采用 MAVLink 且确认 TELEM2 空闲，可用 MAV_1 参数组分配 TELEM2，明确 Onboard 模式、三线关闭流控和双方一致的波特率；这是待实施方案，不是已经生效的配置。

保存并按提示重启后，重新读取参数和 `mavlink status`：应看到预期设备、波特率、模式和流控。运行实例编号可能变化，要按设备匹配。最后在未解锁台架验证两端 HEARTBEAT、身份、收发计数、指定消息频率与超时，再进入后续控制验收。

机制源码参考（上游基线，非厂商板级构建证明）：
- https://github.com/PX4/PX4-Autopilot/blob/99c40407ffd7ac184e2d7b4b293f36f10fe561ef/Tools/serial/generate_config.py
- https://github.com/PX4/PX4-Autopilot/blob/99c40407ffd7ac184e2d7b4b293f36f10fe561ef/src/modules/mavlink/module.yaml
- https://github.com/PX4/PX4-Autopilot/blob/99c40407ffd7ac184e2d7b4b293f36f10fe561ef/Tools/serial/rc.serial.jinja

### QGC 下拉选项对照速查

2026-11-13 12:01:21 截图确认 MAV_0_CONFIG 同样展示这些选项；MAV_n_CONFIG 选择的是端口，不改变下面的固定映射。

|QGC 选项|板上硬件 UART（官方资料）|飞控设备|对应波特率参数|
|---|---|---|---|
|Disabled|不分配|无|无|
|UART 6（URT6 逻辑标签）|UART7|`/dev/ttyS6`|`SER_URT6_BAUD`|
|TELEM 1|UART1|`/dev/ttyS0`|`SER_TEL1_BAUD`|
|TELEM 2|UART4|`/dev/ttyS3`|`SER_TEL2_BAUD`|
|TELEM 3|UART5|`/dev/ttyS4`|`SER_TEL3_BAUD`|
|TELEM/SERIAL 4|UART8，板载蓝牙|`/dev/ttyS7`|`SER_TEL4_BAUD`|
|GPS 1|UART3|`/dev/ttyS2`|`SER_GPS1_BAUD`|
|GPS 2|UART2|`/dev/ttyS1`|`SER_GPS2_BAUD`|
|Radio Controller|UART6|`/dev/ttyS5`|`SER_RC_BAUD`|

以上为官方映射；实机运行已交叉确认 TELEM1、TELEM/SERIAL4，其他端口仍未逐一运行验证。表中 UART 编号不能代替连接器针序；找到板上 T4/R4 等标注后仍需对照官方接线图确认方向、电平和电源针脚。选择 GPS 或 RC 名称不会自动腾出被原设备/驱动占用的接口。

## RK3588 系统中定位与调用 UART

已有盘点表明目标为 ARM64 Buildroot 2021.11，历史存在 `/dev/ttyS4`、`/dev/ttyS5`、`/dev/ttyS9` 和调试口 `/dev/ttyFIQ0`；`hezi` 曾打开 ttyS9。历史结果不代替当前检查，不根据这些名字猜测载板针脚对应关系。

在测角设备的 SSH shell 执行（不是 QGC NSH，也不是开发电脑终端）：

```sh
ls -l /dev/ttyS* /dev/ttyFIQ* /dev/ttyUSB* /dev/ttyACM*
dmesg | grep -i -E 'serial|ttyS|ttyFIQ|uart'
cat /proc/cmdline
ls -l /proc/device-tree/aliases/serial*
```

不存在某些通配路径时 ls 报错不代表其他列出的节点失效。原生 UART 不像 USB 串口，接上飞控通常不会新增设备节点。需从载板针脚图取得 UART 控制器及引脚复用信息，再对照设备树 aliases、启用状态和 sysfs；设备存在也不证明外接针脚已正确复用。

例如仅查看候选 ttyS4 的控制器路径：

```sh
readlink -f /sys/class/tty/ttyS4/device
```

用控制器地址与设备树/载板资料交叉核对；确认硬件针脚之前不扫描式打开各 UART。查询占用可先运行 `command -v fuser lsof`；工具存在时用 `fuser /dev/ttyS4` 或 `lsof /dev/ttyS4`。精简系统可用以下不打开设备的 /proc 检查，路径要替换成已确认的节点：

```sh
for fd in /proc/[0-9]*/fd/*; do
    target=$(readlink "$fd" 2>/dev/null) || continue
    case "$target" in
        /dev/ttyS4) echo "$fd -> $target" ;;
    esac
done
```

还要核对内核 console、getty 与启动脚本；一次 fd 快照不能排除后台服务随后重新打开。发现 hezi 或控制台占用时，先决定由原进程集成 MAVLink 还是明确切换串口所有者，不启动第二个读者、不擅自停止原进程。

程序调用流程：`open(已确认节点, O_RDWR | O_NOCTTY | O_NONBLOCK)` → termios 设置 raw、8N1、波特率与飞控一致、关闭 RTS/CTS 和 XON/XOFF → poll/read 收取字节 → MAVLink 解析器提取完整帧 → write 发送编码后的帧（处理部分写入、EAGAIN 和超时）。若使用 921600，需确认工具链和驱动支持对应速率。调试应先用独立 ARM64 最小程序做 HEARTBEAT 验证，程序路径和串口节点通过配置传入；不要硬编码历史 ttyS9。

`cat`/`echo` 只能处理原始字节，不能替代 MAVLink 编解码。不要用 cat 与正式程序同时读同一端口；MAVLink 是二进制，终端出现乱码不等于故障。该段为接线前历史操作说明；探针现已部署，UART1↔J11/ttyS9双向心跳已验证，其他候选端口未逐一验证。

## 2026-11-13 测角设备接口图与当前 SSH 证据

用户提供接口板图：J7/J8 标为 RS422；J10 为 UART 调试口；J11 明确标为 TTL 串口；J14 位于其上方但没有明确的指向标注，不能仅凭位置断言为第二路 TTL。文字规格为 1 路 UDP、2 路 RS422、2 路 TTL。该图没有针序、电平或连接器到 SoC UART 的映射，不能据此直接确定 Linux 节点。

当前 SSH 列出 `/dev/ttyS4`、`/dev/ttyS5`、`/dev/ttyS9`、`/dev/ttyFIQ0`；未发现匹配的 ttyUSB、ttyACM 节点。前三者权限 root:dialout、0660。启动日志确认：

|设备|控制器地址|证据|
|---|---|---|
|ttyS4|0xfeb70000|16550A 驱动注册，IRQ 91|
|ttyS5|0xfeb80000|16550A 驱动注册，IRQ 92|
|ttyS9|0xfebc0000|16550A 驱动注册，IRQ 93|
|ttyFIQ0|早期控制台地址 0xfeb50000，FIQ 控制台关联仍可由设备树进一步核对|内核命令行 `console=ttyFIQ0`，日志确认 console enabled|

`base_baud=1500000` 是驱动报告的基准值，不是当前应用串口通信波特率，更不是联调应该选用的波特率。ttyS9 缺少 dma-names 后回退 interrupt mode；这条日志本身不代表串口不可用，也不能由时间推断具体打开进程。历史 hezi 打开 ttyS9 的记录仍需当前 fd 核对。

下一步只读查询启动参数和当前占用，不打开 tty、不改串口设置：

```sh
for fd in /proc/[0-9]*/fd/*; do
    target=$(readlink "$fd" 2>/dev/null) || continue
    case "$target" in
        /dev/ttyS4|/dev/ttyS5|/dev/ttyS9|/dev/ttyFIQ0)
            echo "$fd -> $target"
            ;;
    esac
done
```

输出中的 `/proc/数字/fd/数字` 第一组数字为 PID，可用 `cat /proc/PID/comm` 查询进程名。另请厂商提供 J11 与另一 TTL 接口的 TX/RX/GND 针序、信号电平、SoC UART/复用组、Linux 设备名；RS422 接口不能与 TTL TX/RX 直接相连。连接器图与系统节点之间缺少的映射不能通过“哪个节点空闲”推导出来；必要时在确认无占用且允许的条件下做指定接口回环验证，不能盲扫串口。

### 当前串口占用快照

用户随后执行 /proc fd 检查，唯一匹配结果为 `/proc/826/fd/17 -> /dev/ttyS9`：当前 PID 826 持有 ttyS9，fd 为 17。不能仅凭 PID 与 fd 断言该进程为 hezi，下一步用 `cat /proc/826/comm` 确认。ttyS4、ttyS5 在本次扫描未发现匹配的进程 fd；不代表接口板针脚映射已确认，也不排除内核用途或后台服务稍后打开。ttyFIQ0 未出现在进程 fd 列表不影响此前已确认的内核 console 用途。未停止进程、未打开或修改串口。

用户执行 `cat /proc/826/comm` 返回 `hezi`，确认上述当前占用者为 hezi：PID 826、fd 17、设备 `/dev/ttyS9`。这仅证明设备被打开，不证明该链路正在收发、使用 MAVLink 或连接某一具体外部连接器。下一步优先取得接口板 J11/其他 TTL 接口与 Linux 节点的厂商映射；若选用 ttyS9，应先明确复用 hezi 通信接口还是经授权切换唯一所有者，不并发启动第二个串口读取程序。

## 原理图核对补充（2026-11-13）

已从本地两份原理图核对J11：1=3.3V电源、2=GND、3=RX、4=TX，实际UART9_M2，丝印UART2&TTL；核心VCCIO5接3.3V。此结论更新前文“针序/电平待图纸确认”的状态；实物方向、版本、电平测量和Linux节点仍待验证。详见[读图记录](carrier_pinout.md)。历史ttyS9由hezi占用，勿直接并行打开。

## 官方实物接头图与线束（2026-11-13）

官方接口图片已保存：[接口图](../reference/micoair743v2/interface.webp)、[典型接线图](../reference/micoair743v2/wiring.webp)。来源为上述官方手册的Pin Definition与Typical Wiring图片，仅作资料参考，保留原图标识。

按官方正面图方向（机头箭头朝上，USB在左侧）：左侧UART4插座在UART5下方、LED插座上方。UART4标注从上至下为 **GND、5V、TX4、RX4**。UART5同方向为GND、5V、TX5、RX5；底边UART1按图从左至右为GND、5V、TX1、RX1。上述是官方板面视图，不是拔出线束后的插头正面视图，换观察面会镜像。

用户报告线束插入J11后，按其判断针1..4为黑、红、黄、绿；但用户同时说明板上无针号，故此针号对应未经实物定位证实。颜色和插头可插入性不能证明兼容。
若断电通断测量确认飞控端黑=GND、红=5V、黄=TX、绿=RX，且J11端所报针号正确，则现线束会把GND接到3.3V、5V接到GND，不能通电直插。目标重排应为J11-1空、J11-2接飞控GND、J11-3接飞控TX、J11-4接飞控RX。只有上述颜色身份实测成立时，才可表达为J11空/黑/黄/绿，红线退出两端连接并绝缘。

下一步以实物照片比对官方图定位飞控插座及J11针1；两端断电，用万用表导通确认每根线端点。未确认前不凭黑红习惯或肉眼左右顺序重排并上电。
