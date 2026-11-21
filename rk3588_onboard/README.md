# RK3588 板载程序

**2026-11-20 已在 RK3588 实机台架完成串口、视觉与本地写出验证；有效目标、PX4 采用和飞行闭环仍未验收。** 详见[板载测试执行报告](docs/README.md#status-2026-11-20)。

仓库中的统一程序包含 `mavlink` 通信诊断、`run` 时间诊断、`vision` 视觉 UDP 诊断和显式授予许可后发送设定值的 `control` 入口。厂家 v1 视觉 UDP 的待机数据流、串口共存和时间链路见 2026-11-20 测试报告。[构建与部署说明](docs/operations.md#build-deploy) · [控制运行说明](docs/operations.md#control-runtime)

ROS2 与板端的共用部分、时间及通信差异见[最终对照](docs/reference.md#ros2-board-comparison)。

新版hezi先运行独立 `vision` 入口检查帧号和时间戳，不打开飞控串口；操作见[视觉接口与测试步骤](docs/operations.md#vision-v1)。

手动测试及日志字段见[板载测试与日志判读](docs/operations.md#manual-cases)。所有程序入口、测试用例、正式启动和报告命令见[板载程序入口与测试指令总表](TEST_COMMANDS.md)。

ODOMETRY 姿态、位置和速度按观测时刻插值；采用近似视觉时间需要显式允许。实机位置保持与 PX4 采用仍待验收。[时间匹配与未解锁 Offboard 台架手册](docs/operations.md#state-match-offboard)

这里是独立的 C/C++ 板载开发目录，不是 ROS 包。电脑负责构建和部署，RK3588 负责运行。

厂家 hezi 的后续交付版本统一放在 [vendor/hezi/](vendor/hezi/README.md)，每版分别保存程序、配置及版本记录；现已预留“设备入口已释放、尚无时间戳”的 v001 和“带时间戳”的 v002 目录。

待机数据流和固定 60 ms 时间是当前暂行约定；持续项目记忆见 [项目记忆](docs/README.md#history)。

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

上面的命令仍从仓库根目录执行。部署和运行方法见[构建、运行与部署](docs/operations.md#build-deploy)。

## 软件能力

|部分|已实现|验证边界|
|---|---|---|
|飞控通信|串口心跳、消息间隔查询与恢复|历史未解锁测试中，hezi v002 并行运行时 460800 波特率读回通过|
|高频遥测与时间|ODOMETRY 与动态 TIMESYNC 映射|历史遥测接收接近 100 Hz；同步覆盖以各会话记录为准|
|跟踪控制运行|复用 ROS2 同一 LOS／跟踪控制核心，control 按 50 Hz 运行|共享核心对照与本机模拟串口通过；ARM64 静态编译通过，未实机验收|
|视觉输入|厂家v1 UDP解码、时间/帧号检查与observe适配|待机约50Hz数据流通过；有效目标与曝光精度未验收|
|控制输出|control 支持姿态与位置目标发送，需显式许可|2026-11-20 实机台架写出 14,297 帧；PX4 采用与飞行闭环未验收|

```text
PX4串口 → MAVLink探针 → 原始日志 → preview预览（不控制）

厂家视觉UDP → v1适配〔待机数据流通过〕→ 共享LOS/跟踪控制核心 → control发送〔待实机控制验收〕
```

动态采样时间链路与操作见 [时间同步说明](docs/operations.md#time-sync)，实测结果见 [2026-11-20 测试报告](docs/README.md#status-2026-11-20) §5.2。

## 阅读顺序

1. [当前状态与下一步](docs/README.md#status-2026-11-20)：验证到了哪里、还缺什么。
2. [构建、运行与部署](docs/operations.md#build-deploy)：电脑与板卡各执行什么。
3. [运行接口与数据语义](docs/operations.md#runtime-interfaces)：模式、坐标系、时间与有效性。
4. [串口探针操作](tools/mavlink_probe/README.md)：采集、恢复与分析。

按需查阅：

- 逻辑与风险：[风险登记](docs/reference.md#risk-register)：上飞门槛、F1–F11 风险与当前证据边界。
- 硬件：[连接与访问](docs/reference.md#board-access)、[载板引脚](docs/reference.md#carrier-j11)、[飞控串口调查](docs/reference.md#px4-uart)。
- 视觉：[UDP 协议](docs/reference.md#vision-protocol)、[厂家程序与串口占用（含v002更新）](docs/reference.md#vendor-application)。
- 高频方案：[配置与验收方法](../docs/design/guidance_telemetry_profile.md)。
- 证据索引：[当前证据与不可恢复的原始日志](docs/reference.md#evidence-identity)、[2026-11-16 测试汇总](docs/README.md#history)。
- 维护：[备份与恢复](docs/operations.md#backup-recovery)、[2026-11-14 代码审查](docs/reference.md#code-review)。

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
│   │   └── udp_terminal_v2/               # 厂家测角设备工具；独立保留，未接入统一程序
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
    │   ├── guidance.cpp                    # [已编入] 跟踪控制状态机与控制量计算
    │   └── replay.cpp                      # [不编入] 独立本机回放工具入口
    └── include/bearing_only_guidance_core/
        ├── math.hpp                        # [已编入] 数学接口及共用类型
        ├── estimator.hpp                   # [已编入] 视线估计接口
        ├── guidance.hpp                    # [已编入] 跟踪控制接口与状态类型
        └── runtime/
            ├── event_runner.hpp            # [已编入] 离线事件回放，调用估计器和跟踪控制核心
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

## 当前验证范围

2026-11-20 已在 RK3588 实机台架完成串口、视觉待机、时间链路、300 s control 本地写出和 900 s B02 检查；有效目标观测、PX4 实际采用及飞行闭环仍缺验收证据。结果见[板载测试执行报告](docs/README.md#status-2026-11-20)。

当前 `run` 的 `seeker_connected=false`、`control_connected=false`、`core_input_ready=false`、`physical_control_tx=0` 是明确的实现边界，不应改标志或补假数据来宣称接通。算法编入二进制不等于已经在线运行跟踪控制。配置JSON、回放事件和日志仍是运行时文件，不编进程序。

## control 入口

`run` 仍只做通信与时间诊断；实际跟踪控制使用新增的 `control`：

```text
onboard_runtime_aarch64 control resolved.json device seconds baud NEW_SESSION [options]
```

默认不发送设定值；`--enable-control-tx` 显式开启，且必须同时带 `--sample-verified`。打开串口、授予许可、该周期具备发送条件相互独立，实际写出看 `control.jsonl` 的 `control_cycle`/`control_write`。人工负责解锁和切换 Offboard，程序不会发送这些命令。无视觉时，只有共享配置 `guidance.allow_unobserved_hold=true` 且状态可用，才允许位置预发送／保持；该开关在 ROS2 与板端使用同一核心实现，当前默认 false。

故障后不会因心跳自动回到非 Offboard 而恢复。需恢复状态、人工退出 Offboard，对进程发送 `SIGUSR1`，再等待新鲜非 Offboard 心跳和重新预热。完整参数、时间语义、日志及操作见[control 运行说明](docs/operations.md#control-runtime)。

本机回归、共享核心对照和 ARM64 静态编译见 [ROS 2／板端对照](docs/reference.md#ros2-board-comparison)。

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

- [x] control 使用单串口所有者与 50 Hz 绝对截止调度，依次执行估计和跟踪控制；本机对照测试已覆盖观测进入后的姿态输出。
- [x] 接通UDP到observe并通过模拟联合测试；实机待机数据流通过，未开启有效观测或控制发送。
- [ ] 核实机体、相机安装/内参、推力与姿态输出相关参数，导出专用实机配置快照；不直接使用仿真测试夹具控制实机。
- [ ] 不发送控制地记录LOS、角速率、跟踪控制输出及状态变化，并与相同输入的离线回放比较。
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
- [ ] 改善终端诊断可读性：区分接收年龄/采样年龄、累计计数/实际Hz、同步质量/匹配结果，明确占位查询不是测角设备输入。
- [x] 增加控制契约、共享核心输出对照及模拟串口端到端测试；保留 ARM64 产物与来源散列。
- [x] v1解码、真实loopback UDP和模拟串口联合回归19/19；部署程序和配置散列已核对。
- [x] 按用户要求替换固定入口，采用bin/configs/logs并保留旧版备份；未增加启动自动化。
- [ ] 根据实际使用形成日志容量/归档与恢复办法，保留重要实机原始数据，避免构建缓存和重复测试产物长期堆积。

后续完成一项时，同时更新本清单、对应操作说明和验证证据，注明验证到了软件、消息、未解锁台架还是飞行闭环。

正式手动测试与判读统一入口：[测试目录](docs/operations.md#manual-cases)，包括900秒双路稳定性用例、日志说明及实测报告。

统一程序的[9种运行入口与功能](docs/operations.md#entrypoints)。

2026-11-17新版[TIMESYNC收件地址策略](docs/operations.md#address-policy)：默认兼容，严格检查需显式开启，其他同步质量检查保留。
