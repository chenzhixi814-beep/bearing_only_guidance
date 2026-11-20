# RK3588 板载程序

**当前未接入实机板载接口。2026-11-19 的验证在开发电脑上完成，使用既有日志和合成回归用例。** 本轮未进行板端部署、实机接口联调或飞行验证。

仓库中的统一程序包含 `mavlink` 通信诊断、`run` 时间诊断、`vision` 视觉 UDP 诊断和显式授予许可后发送设定值的 `control` 入口。厂家 v1 视觉 UDP 的待机数据流、串口共存和时间链路见历史测试记录。[构建与部署说明](docs/development_and_deployment.md) · [控制运行说明](docs/control_runtime.md)

ROS2 与板端的共用部分、时间及通信差异见[最终对照](docs/ros2_board_comparison.md)。

新版hezi先运行独立 `vision` 入口检查帧号和时间戳，不打开飞控串口；操作见[视觉接口与测试步骤](docs/vision_interface.md)。

手动测试及日志字段见[板载程序测试与日志字段手册](docs/testing_and_log_reference.md)。所有程序入口、测试用例、正式启动和报告命令见[板载程序入口与测试指令总表](TEST_COMMANDS.md)。

2026-11-17 的历史记录中，ODOMETRY 姿态、位置和速度按观测时刻插值；采用近似视觉时间需要显式允许。该次位置和航向有效性检查未通过，实机位置保持与 PX4 采用仍待验收。[时间匹配与未解锁 Offboard 台架手册](docs/testing/state_match_and_offboard.md)

这里是独立的 C/C++ 板载开发目录，不是 ROS 包。电脑负责构建和部署，RK3588 负责运行。

厂家 hezi 的后续交付版本统一放在 [vendor/hezi/](vendor/hezi/README.md)，每版分别保存程序、配置及版本记录；现已预留“设备入口已释放、尚无时间戳”的 v001 和“带时间戳”的 v002 目录。

2026-11-16 的室内历史测试覆盖待机数据流，固定 60 ms 为当时的暂行时间约定。[三轮测试汇总与指标解释](docs/test_summary_2026-11-16.md) · [项目记忆](docs/project_memory.md)

## 2026-11-19 离线验证

|会话|结论|归档复算|
|---|---|---|
|60 秒禁发|证据不足|稳态 UDP 收包匹配 1,991/1,991。保存的 2,884 个视觉帧全部无目标。|
|300 秒禁发|证据不足|稳态 UDP 收包匹配 13,939/13,942。|
|900 秒 B02|未通过|稳态里程计接收 99.42 Hz，同步有效率 98.18%。两段同步失效持续 4.993 秒和 10.992 秒。|

两份禁发归档各保存 0 条编码记录和 0 条整帧写出记录，分别漏写 108 条和 837 条诊断记录。旧版退出摘要缺少独立总数，逐条计数只能作为下界；新摘要的 `serial_total` 区分串口整帧写出与写后接受的帧。control 报告 28 项、stability 4 项离线回归测试通过。[复算记录、原始归档及输入哈希](docs/testing/offline_report_verification_2026-11-19.md) · [日志判读手册](docs/testing/log_reference.md#51-离线-control-报告发送审计--历史禁发) · [证据链实现验证](docs/testing/offline_evidence_loop_verification_2026-11-19.md)

## 编译指令（在开发电脑执行）

直接复制执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
sh rk3588_onboard/tools/build_runtime.sh
```

脚本依次执行：本机编译 → 全部 CTest 测试 → ARM64 静态交叉编译 → 输出 SHA256 和构建来源记录。任一步失败即停止；不需要运行 `colcon`，也不需要在板卡上编译。

编译成功后，复制到 RK3588 的程序是：

```text
/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/rk3588_onboard/artifacts/build/onboard_runtime_aarch64
```

`artifacts/build/runtime/onboard_runtime` 是电脑本机测试程序，不用于部署到板卡。统一板端程序已包含 MAVLink 通信、时间同步、时间匹配和现有算法回放能力，无需再单独编译串口探针。

构建依赖：CMake、本机 C/C++ 编译器、Eigen3、nlohmann_json、Python 解释器、独立工具 `python-zig`，以及生成好的 MAVLink C 头文件；脚本不自动安装依赖。当前电脑默认头文件目录为 `/home/lazzzy/Projects/mavlink/out`，其他路径可显式指定：

```bash
MAVLINK_HEADERS=/实际路径/mavlink/out sh rk3588_onboard/tools/build_runtime.sh
```

上面的命令仍从仓库根目录执行。部署和运行方法见[构建、运行与部署](docs/development_and_deployment.md)。

## 软件能力与历史验证

|部分|已实现|验证边界|
|---|---|---|
|飞控通信|串口心跳、消息间隔查询与恢复|历史未解锁测试中，hezi v002 并行运行时 460800 波特率读回通过|
|高频遥测与时间|ODOMETRY 与动态 TIMESYNC 映射|历史遥测接收接近 100 Hz；同步覆盖以各会话记录为准|
|制导运行|复用 ROS2 同一 LOS／制导核心，control 按 50 Hz 运行|共享核心对照与本机模拟串口通过；ARM64 静态编译通过，未实机验收|
|视觉输入|厂家v1 UDP解码、时间/帧号检查与observe适配|待机约50Hz数据流通过；有效目标与曝光精度未验收|
|控制输出|control 支持姿态与位置目标发送，需显式许可|历史本机模拟测试通过；当前实机板载接口未接入|

```text
PX4串口 → MAVLink探针 → 原始日志 → preview预览（不控制）

厂家视觉UDP → v1适配〔待机数据流通过〕→ 共享LOS/制导核心 → control发送〔待实机控制验收〕
```

动态采样时间链路与操作见 [时间同步说明](docs/time_sync.md)，实测结果见 [11月14日验收](docs/time_sync_verification_2026-11-14.md)。

## 阅读顺序

1. [当前状态与下一步](docs/integration_status.md)：验证到了哪里、还缺什么。
2. [构建、运行与部署](docs/development_and_deployment.md)：电脑与板卡各执行什么。
3. [运行接口与数据语义](docs/mavlink_runtime.md)：模式、坐标系、时间与有效性。
4. [串口探针操作](tools/mavlink_probe/README.md)：采集、恢复与分析。

按需查阅：

- 逻辑与风险：[板载运行逻辑树与风险评审（2026-11-19）](docs/runtime_logic_and_risk_review_2026-11-19.md)：仿真/板端逻辑树、review 风险核实、独立发现与部署门槛。
- 硬件：[连接与访问](docs/hardware_and_access.md)、[载板引脚](docs/carrier_pinout.md)、[飞控串口调查](docs/px4_micoair743v2_uart.md)。
- 视觉：[UDP 协议](docs/udp_protocol.md)、[厂家程序与串口占用（含v002更新）](docs/vendor_application.md)。
- 高频方案：[配置与验收方法](../docs/design/guidance_telemetry_profile.md)。
- 历史证据：[早期遥测报告](docs/telemetry_verification_2026-11-13.md)、[后续运行验收](docs/runtime_verification_2026-11-13.md)。两份报告对应不同阶段。
- 维护：[备份与恢复](docs/backup_inventory.md)、[代码审查](docs/code_review_2026-11-14.md)。

## 目录用途

|位置|用途|
|---|---|
|src/runtime.cpp|回放、诊断与预览入口|
|include/rk3588_onboard/|MAVLink、串口、时间同步与核心适配|
|src/communication.c、src/telemetry_internal.h|飞控串口通信、遥测和时间同步实现|
|tools/udp_terminal_v2/|保留的厂家 UDP 工具包|
|tools/、test/|构建与日志分析工具、集中测试|
|docs/|操作、接口和验收说明|
|reference/|硬件资料与厂家历史快照；不是生效配置|
|artifacts/|本地构建、部署包和日志；被 Git 忽略，重要证据需单独备份|

启动前核对串口和 UDP 端口占用，不同时运行多个串口读者。不要覆盖或自动恢复厂家 hezi 及看护进程。电脑源码路径与板卡部署路径不同。

## 当前目录分工

```text
rk3588_onboard/
├── CMakeLists.txt              # 唯一编译清单
├── src/                       # 主入口与正式通信实现
├── include/rk3588_onboard/     # 模块接口及共享实现
├── test/                      # 协议、算法、时间和模拟串口测试
├── tools/                     # 构建、日志分析与来源归档脚本
│   ├── build_runtime.sh
│   ├── analyze_mavlink.py
│   ├── analyze_time.py
│   ├── mavlink_provenance.py
│   └── runtime_provenance.py
├── docs/                      # 使用说明与验收记录
├── reference/                 # 厂家资料和历史快照
└── artifacts/                 # 本地产物、部署包和原始日志（不入Git）
```

tools/mavlink_probe/仅保留历史操作说明和兼容构建入口，不再存放正式源码或测试。
tools/udp_terminal_v2/是保留的厂家工具包，暂不接入正式运行程序。
目录整理不改变参数、协议、运行命令或板端部署目录。

## 板载模块与源码对应关系

下面按实际文件位置展开。标为“已编入”的模块属于当前板端程序；头文件中的实现通过 `#include` 引入，不单独生成程序。

```text
bearing_only_guidance/                       # 仓库根目录
├── rk3588_onboard/
│   ├── CMakeLists.txt                      # 声明板载目标、源码和链接依赖
│   │
│   ├── src/                               # 正式运行实现
│   │   ├── runtime.cpp                    # [已编入] 主入口：模式选择、回放、预览、实时数据适配
│   │   ├── communication.c                # [已编入] 飞控通信：心跳、串口轮询、退出处理
│   │   └── telemetry_internal.h           # [已编入] 遥测状态机：请求、ACK、同步收发、日志、恢复读回
│   │
│   ├── include/rk3588_onboard/             # 模块接口与头文件实现
│   │   ├── communication.h                # [已编入] C/C++通信接口、同步和里程计回调
│   │   ├── serial.h                       # [已编入] 串口独占、波特率设置、关闭与恢复
│   │   ├── parser.h                       # [已编入] MAVLink解析基础与生成头文件接入
│   │   ├── mavlink.hpp                    # [已编入] 接收状态、观测类型、控制消息编码（不负责发送）
│   │   ├── clock.h                        # [已编入] 板端单调时间，单位ns
│   │   ├── timesync.h                     # [已编入] 同步质量检查、偏移/漂移估计、时间域转换
│   │   ├── odometry.h                     # [已编入] ODOMETRY解码、采样时间映射、坐标/新鲜度/重置检查
│   │   ├── time_match.hpp                 # [已编入] 姿态速度缓存、观测时间匹配、姿态插值与分段隔离
│   │   └── core_adapter.hpp               # [仅测试覆盖] 通信观测转算法输入；主程序尚未引入
│   │
│   ├── test/                              # 电脑端测试，不进入板端程序
│   │   ├── test_mavlink.cpp               # 协议、编码、核心输入适配接口
│   │   ├── test_runtime.py                # 统一程序与共享核心回放结果比较
│   │   ├── test_time.cpp                  # 时间转换、匹配与重置契约
│   │   ├── test_time_cli.py               # 时间日志命令与预览
│   │   ├── test_probe.py                  # 模拟串口心跳、CRC、超时与设置恢复
│   │   ├── test_telemetry.py              # 遥测收发与退出恢复
│   │   ├── test_faults.py                 # 超时、断线、日志失败等故障处理
│   │   ├── test_guidance_profile.py       # 高频遥测流管理与恢复
│   │   ├── test_time_pipeline.py          # 模拟PX4时间链路、实时处理与离线结果比较
│   │   └── test_profile_analysis.py       # 分析工具对重复采样、间断和频率不足的识别
│   │
│   ├── tools/                             # 电脑端辅助脚本，不编入板端程序
│   │   ├── build_runtime.sh               # 统一入口：本机编译 → 测试 → ARM64交叉编译
│   │   ├── analyze_mavlink.py             # MAVLink采集日志分析
│   │   ├── analyze_time.py                # 时间同步、ODOMETRY频率与采样质量分析
│   │   ├── mavlink_provenance.py          # MAVLink头文件清单、CRC表和来源记录
│   │   ├── runtime_provenance.py          # 程序源码、依赖及产物哈希记录
│   │   ├── mavlink_probe/                 # 历史说明与兼容构建入口，无正式通信源码
│   │   └── udp_terminal_v2/               # 厂家导引头工具；独立保留，未接入统一程序
│   │
│   ├── docs/                              # 操作、原理与验收记录
│   ├── reference/                         # 厂家资料和历史快照，不参与编译
│   └── artifacts/                         # 生成文件，不是源码
│       └── build/
│           └── onboard_runtime_aarch64    # 最终部署到RK3588的统一可执行文件
│
└── bearing_only_guidance_core/             # 相邻共享算法库，不在板载目录复制维护
    ├── CMakeLists.txt                      # 声明算法库的3个源文件
    ├── src/
    │   ├── math.cpp                        # [已编入] 共用数学计算
    │   ├── estimator.cpp                   # [已编入] 视线估计
    │   ├── guidance.cpp                    # [已编入] 制导状态机与控制量计算
    │   └── replay.cpp                      # [不编入] 独立本机回放工具入口
    └── include/bearing_only_guidance_core/
        ├── math.hpp                        # [已编入] 数学接口及共用类型
        ├── estimator.hpp                   # [已编入] 视线估计接口
        ├── guidance.hpp                    # [已编入] 制导接口与状态类型
        └── runtime/
            ├── event_runner.hpp            # [已编入] 离线事件回放，调用估计器和制导核心
            └── json_runtime.hpp            # [已编入] JSON配置及输入输出转换
```

### MAVLink官方协议库（仓库外部依赖）

当前工程在编译时还会读取下面的外部头文件库。它位于开发电脑的另一个目录，不在上述源码树内：

```text
/home/lazzzy/Projects/mavlink/               # MAVLink官方工程，本项目不编译整个工程
└── out/                                   # 已生成的协议头文件；MAVLINK_HEADERS默认指向这里
    ├── common/
    │   ├── mavlink.h                       # 本项目#include <common/mavlink.h>的入口
    │   ├── common.h                        # common消息集合及消息头文件引用
    │   └── mavlink_msg_*.h                 # HEARTBEAT、TIMESYNC、ODOMETRY等消息的编解码实现
    ├── standard/、minimal/                 # common所包含的基础消息集合
    ├── protocol.h                         # 协议接口
    ├── mavlink_helpers.h                  # 数据帧打包、接收解析等辅助实现
    ├── mavlink_types.h                    # 协议共用类型
    ├── checksum.h                         # CRC校验
    └── 其他配套头文件                      # 按包含关系使用；不是将out下所有方言都编入
```

```text
build_runtime.sh中的MAVLINK_HEADERS
└── CMake设置协议头文件搜索目录
    ├── src/communication.c
    │   └── #include <common/mavlink.h>
    └── include/rk3588_onboard/parser.h
        └── #include <common/mavlink.h>
            └── 消息结构、编解码与校验实现随板载源码编译
                └── onboard_runtime_aarch64（运行时不再读取官方工程目录）
```

这里使用的是MAVLink官方生成的**仅头文件C库**：无需单独编译或链接一个MAVLink `.so` 库，也不需要把 `/home/lazzzy/Projects/mavlink/` 复制到板卡。当前电脑重新编译需要 `out/` 中的完整配套头文件；只复制 `common/mavlink.h` 一个文件不够。

默认路径可通过 `MAVLINK_HEADERS` 更换，写法见前面的“编译指令”。应固定并记录头文件版本和内容，而不是依赖某台电脑的绝对路径；构建时会生成头文件内容清单与哈希。库的使用方式见[MAVLink官方C库说明](https://mavlink.io/en/mavgen_c/)。

### 编译关系

```text
build_runtime.sh
└── 调用CMake（统一维护源码清单）
    └── 板端目标 onboard_runtime
        ├── 直接编译
        │   ├── rk3588_onboard/src/runtime.cpp
        │   └── rk3588_onboard/src/communication.c
        ├── 链接共享算法库
        │   ├── bearing_only_guidance_core/src/math.cpp
        │   ├── bearing_only_guidance_core/src/estimator.cpp
        │   └── bearing_only_guidance_core/src/guidance.cpp
        ├── 通过#include引入所需头文件实现
        │   ├── 板载通信、时间处理与回放头文件
        │   ├── MAVLink官方生成库：MAVLINK_HEADERS/common/mavlink.h及配套头文件
        │   └── 其他外部头文件依赖：Eigen、nlohmann_json
        └── 生成 onboard_runtime_aarch64
```

当前共5个 `.c`/`.cpp` 源文件参与上述板端目标的编译。不是把目录下所有源文件自动打包；是否参与由CMake目标及其依赖决定。

## 2026-11-15 软件与遥测历史快照

以下功能树记录 2026-11-15 当时的软件状态。当前接入状态见本页开头。历史数据见[统一程序验收记录](docs/unified_runtime_verification.md)及[时间链路验收](docs/time_sync_verification_2026-11-14.md)。

```text
板载程序 onboard_runtime_aarch64
├── 编译和上传                                          已完成
│   ├── 用CMake统一编译通信代码和制导算法
│   ├── 先在电脑上编译并运行14项测试，再编译板子使用的程序
│   ├── 所需库代码已包含在程序里，板子不用安装ROS或Python
│   └── 记录源码、依赖和程序的哈希；可通过SSH上传并校验文件是否完整
│
├── 与PX4通信                                           已完成，已在未解锁状态下实测
│   ├── 打开ttyS9、设置并检查串口参数，退出时恢复原设置
│   ├── 识别飞控、收发心跳，区分飞控和地面站，提示心跳超时
│   ├── 接收并解析飞控消息，显示数据内容和多久没收到新消息
│   ├── 查询或临时调整消息频率，退出时恢复原值并再次查询确认
│   ├── 可管理高频消息流；这部分有电脑模拟测试，并非所有配置都已实测
│   └── 按Ctrl+C或收到停止信号后，尝试恢复设置并记录未完成的项目
│       使用前要确认hezi没有占用串口，程序不能赶走已经打开串口的进程
│
├── 时间同步和飞控数据的时间处理                         已完成，已用真实飞控验证
│   ├── 约每秒与PX4对一次时间，检查回复来源、往返耗时和是否超时
│   ├── 估计两台设备时钟相差多少、变化多快，不修改系统时间
│   ├── 已核实当前厂家固件的采样时间含义，并提供相应兼容参数
│   ├── 将ODOMETRY采样时间换算到板端，检查坐标、数值、重复和过期
│   ├── 保存最近的姿态和速度，可插值得到指定时刻的姿态
│   └── 通信数据直接交给内部模块处理，也能读取日志重新检查
│       还没接入导引头的曝光时间；同步可用不代表已测出绝对时间误差
│
├── 视线估计和制导算法（核心）                           已编入，已做电脑及板端离线测试
│   │
│   ├── 把相机观测变成空间视线
│   │   ├── 输入相机视线角、图像采样时间和目标有效/失视状态
│   │   ├── 找到图像采样时刻的机体姿态，结合相机安装角
│   │   └── 得到NED坐标系下的单位视线方向、方位角和仰角
│   │
│   ├── 估计视线转动速度（alpha-beta滤波）
│   │   ├── 第一帧初始化视线角，第二帧用差分初始化角速率
│   │   ├── 后续按采样时间间隔预测角度，再用新观测修正角度和角速率
│   │   ├── 处理方位角跨越±π，避免角度绕回造成假的大跳变
│   │   ├── 输出视线方向及其导数，供制导使用
│   │   └── 近竖直视线时重新初始化角速率；失视由上游状态告知，不靠滤波猜测
│   │
│   ├── 计算追踪目标所需的加速度
│   │   ├── 比例导引（PN）：根据视线转动和接近速度计算横向加速度
│   │   ├── 速度补偿：接近速度不足时，增加沿视线方向的前向加速度
│   │   ├── 低速启动时，为前向加速保留一部分加速度余量
│   │   ├── 限制总净加速度，分配前向和横向各能使用多少
│   │   └── 纯视线模式不需要目标距离，用本机沿视线的速度近似接近速度
│   │       这不是测得了目标速度；运动目标下的近似误差需要另外评估
│   │
│   ├── 把加速度转换成姿态和推力
│   │   ├── 考虑重力，求出所需推力方向，再生成目标姿态四元数
│   │   ├── 用悬停推力标定值换算归一化推力，并限制在配置的上下限内
│   │   ├── 偏航可选择跟随视线方向，或保持进入Offboard时锁定的航向
│   │   └── 初次进入控制及计算退化时，需要新鲜的实际姿态作参考
│   │
│   ├── 三种姿态策略
│   │   ├── pn：使用比例导引算出的姿态和推力
│   │   ├── center：让相机光轴对准目标，推力使用配置上限
│   │   └── blend：在PN姿态和光轴对准姿态之间插值，推力保留PN结果
│   │       光轴对准会结合相机安装方向，不是简单让机头指向目标
│   │
│   ├── 判断什么时候可以计算、什么时候应该停
│   │   ├── 区分预览、预热、跟踪、保持旧指令、位置保持和故障等状态
│   │   ├── 检查观测、姿态、速度、飞控模式和发布是否及时，拒绝过期输入
│   │   ├── 目标暂不可用且满足宽限条件时，重复最后成功发布的姿态和推力
│   │   ├── 宽限结束且位置有效时，锁定一个位置目标；不会随飞机移动不断改目标
│   │   ├── 输入超时、数据重置等异常可直接进入故障，不是全部转位置保持
│   │   └── 故障锁存后不自动恢复；control还要求SIGUSR1及新鲜非Offboard心跳重新准备
│   │       保持旧姿态/推力不等于悬停；位置保持输出也不是切换PX4的Hold模式
│   │
│   └── 当前做到哪一步
│       ├── 支持视线估计输入，也支持用于仿真对照的真值输入
│       ├── 已用事件回放检查估计、制导、状态变化及输出，电脑与板端结果一致
│       └── 真实导引头输入尚未接通；control 已实现在线调度与发送，尚未实机验收
│           现在run模式只做通信和时间处理，不会因为算法已编入就开始控制飞机
│
├── 测试、查看和保存数据                                 已完成
│   ├── mavlink：测试心跳、采集遥测、查询和设置消息频率
│   ├── run：接收实时数据，进行时间同步、采样时间处理和匹配检查
│   ├── replay：用准备好的数据运行算法，检查输出及消息编码
│   ├── inspect / preview：检查原始消息文件，或跟随文件查看新数据
│   ├── time-inspect / time-preview：检查时间日志，识别已经过期的数据
│   └── 保存原始字节、消息、操作过程和时间记录，提供电脑端分析脚本
│
├── 接入导引头                                          做了部分准备，还不能直接使用
│   ├── 保留了厂家的UDP接收示例，已核对32字节数据格式
│   ├── 示例监听127.0.0.1:12345，偏差值的单位和方向还需确认
│   └── 已写好观测数据类型和转交算法的接口，并做了测试
│       示例和接口还没有接入主程序，当前收不到可供制导使用的导引头观测
│
└── 向飞控发送控制指令                                   还没实现发送
    ├── 已能把姿态和位置目标编码成MAVLink消息，并在回放中检查
    └── 目前只生成消息字节，不向飞控发送，也没有进行实机Offboard控制
```

现有460800链路的ODOMETRY 100Hz配置、实际接收接近100Hz、时间同步及退出恢复已有实机记录；不能将这个结论扩展为所有消息类型、全部高频profile、所有工况或飞行闭环都已通过。配置频率、接收频率、独立新采样频率和终端刷新频率必须分别评价。

### 当前验证范围

当前以开发电脑上的离线报告为准。历史待机 UDP 和 PX4 遥测记录可用于复算收包、同步和里程计检查。有效目标观测、PX4 实际采用及飞行闭环仍缺实机验收证据。

当前 `run` 的 `seeker_connected=false`、`control_connected=false`、`core_input_ready=false`、`physical_control_tx=0` 是明确的实现边界，不应改标志或补假数据来宣称接通。算法编入二进制不等于已经在线运行制导。配置JSON、回放事件和日志仍是运行时文件，不编进程序。

## control 入口与历史软件验证

`run` 仍只做通信与时间诊断；实际制导使用新增的 `control`：

```text
onboard_runtime_aarch64 control resolved.json device seconds baud NEW_SESSION [options]
```

默认不发送设定值；`--enable-control-tx` 显式开启，且必须同时带 `--sample-verified`。打开串口、授予许可、该周期具备发送条件相互独立，实际写出看 `control.jsonl` 的 `control_cycle`/`control_write`。人工负责解锁和切换 Offboard，程序不会发送这些命令。无视觉时，只有共享配置 `guidance.allow_unobserved_hold=true` 且状态可用，才允许位置预发送／保持；该开关在 ROS2 与板端使用同一核心实现，当前默认 false。

故障后不会因心跳自动回到非 Offboard 而恢复。需恢复状态、人工退出 Offboard，对进程发送 `SIGUSR1`，再等待新鲜非 Offboard 心跳和重新预热。完整参数、时间语义、日志及操作见[control 运行说明](docs/control_runtime.md)。

2026-11-16 的软件验证记录包含本机回归 16/16、共享核心对照和 ARM64 静态编译。ROS 2 包回归记录为 1,068 项、0 失败、52 项跳过。[软件验证记录](docs/control_runtime_verification_2026-11-16.md) · [ROS 2／板端对照](docs/ros2_board_comparison.md)

## TODO list

按以下顺序推进；每阶段保留参数快照、输入日志和可对照结果，不把所有工作合并成一次无法定位问题的联调。

### 1. 先明确接口与消除资源冲突

- [x] 实测hezi v002→本地12345 UDP→v1解析，32字节、约50Hz；这是待机报文频率，不冒充独立图像采样率。
- [x] hezi v002保持运行时ttyS9无占用，独占读回和并行视觉／时间诊断通过；不以停止hezi作为默认联调前提。
- [x] 用户确认X向右/Y向上、单位度，/100解码；alpha=Y、beta=−X转rad。v1有效位已接入。
- [ ] 有条件时核实实际相机参考中心、安装与来源切换，以及有效目标／失视行为。
- [x] 接入v1 capture/result时间和frame_id，完成待机同域数值及历史时间匹配检查；60ms按暂行约定。
- [ ] 有条件时验证有效标志、真实采集参考点和厂家进程重启语义；不冒充已验收曝光精度。

### 2. 接通观测和飞控状态契约

- [x] 实现UDP v1接收与适配及本机错误包／重复／乱序／停发／失视回归；历史待机会话保留原始报文。
- [x] 同系统CLOCK_MONOTONIC原始数值与PX4动态映射衔接通过；固定60ms按用户暂行约定，不另造视觉时钟映射。
- [ ] 将真实观测的采样时刻用于飞控姿态匹配；检查左右样本、过期、坐标系和连续性，失败原因可追溯。
- [x] 改造共享里程计接口：使用同条 ODOMETRY 的姿态、位置、速度与采样时间；航向由四元数计算，使用全局连续性段，不再强制要求独立有效位或分轴计数。数值检查不等同于 PX4 内部估计器有效性判断。
- [x] control 将映射后的里程计直接送入共享 LosEstimator／Guidance，复用估计器缓存；独立 TimeMatcher 继续用于诊断，不在控制路径重复匹配。真实视觉接入时仍需核实曝光时间契约。

### 3. 在线运行算法，先只观察输出

- [x] control 使用单串口所有者与 50 Hz 绝对截止调度，依次执行估计和制导；本机对照测试已覆盖观测进入后的姿态输出。
- [x] 接通UDP到observe并通过模拟联合测试；实机待机数据流通过，未开启有效观测或控制发送。
- [ ] 核实机体、相机安装/内参、推力与姿态输出相关参数，导出专用实机配置快照；不直接使用仿真测试夹具控制实机。
- [ ] 不发送控制地记录LOS、角速率、制导输出及状态变化，并与相同输入的离线回放比较。
- [ ] 验证正常帧间隔、明确失视、完全停发、姿态匹配失败、输入超时和重置的不同处理；不是所有异常都能转位置保持，位置保持也需要新鲜有效的位置。

### 4. 实现控制发送与Offboard链路

- [x] 实现 MAVLink 姿态／推力与位置／航向发送：显式许可，默认关闭；统一目标身份、掩码、100 ms 有效期、最新待发输出及整帧完成反馈，并逐周期记录发送决策与逐帧终态。
- [ ] 实机核对控制流与遥测的实际带宽、发送间隔及 PX4 接收行为。
- [ ] 验证PX4是否实际接收并采用目标、预热及模式切换条件；不把写串口成功或回放published字段当成飞控接受证据。
- [ ] 验证失视宽限内重复旧姿态/推力、超时位置保持、输入异常停止发送/故障锁存以及人工接管和PX4自身失联策略的衔接；重复姿态/推力不等于悬停。
- [ ] 先仿真/软件联调，再未解锁消息验证和具备条件的台架验证，最后单独进行受控飞行验收；记录首次接近最短距离、失视、推力/倾角饱和等指标。

### 5. 持续完善测试体验与部署维护

- [ ] 启动时主动检查ttyS9已有持有者并给出清楚提示；现有锁机制无法排除所有竞争。
- [ ] 完善参数数量/未知参数错误提示、帮助信息及业务查询超时的结果表达；当前查询失败仍可能返回0，需让用户能可靠辨识。
- [ ] 改善终端诊断可读性：区分接收年龄/采样年龄、累计计数/实际Hz、同步质量/匹配结果，明确占位查询不是导引头输入。
- [x] 增加控制契约、共享核心输出对照及模拟串口端到端测试；保留 ARM64 产物与来源散列。
- [x] v1解码、真实loopback UDP和模拟串口联合回归19/19；部署程序和配置散列已核对。
- [x] 按用户要求替换固定入口，采用bin/configs/logs并保留旧版备份；未增加启动自动化。
- [ ] 根据实际使用形成日志容量/归档与恢复办法，保留重要实机原始数据，避免构建缓存和重复测试产物长期堆积。

后续完成一项时，同时更新本清单、对应操作说明和验证证据，注明验证到了软件、消息、未解锁台架还是飞行闭环。

正式手动测试与判读统一入口：[测试目录](docs/testing/README.md)，包括900秒双路稳定性用例、日志说明及实测报告。

统一程序的[9种运行入口与功能](docs/runtime_entrypoints.md)。

2026-11-17新版[TIMESYNC收件地址策略](docs/timesync_address_policy.md)：默认兼容，严格检查需显式开启，其他同步质量检查保留。
