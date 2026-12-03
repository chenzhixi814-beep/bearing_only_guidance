# RK3588 板载程序代码阅读计划

以当前工作区源码为教材。建议分 8 课，每课 60–90 分钟。已有 C/C++ 或 Linux I/O 经验，可以用每课末的验收题快速检查掌握程度。练习均在开发电脑上用单元测试、离线夹具或伪终端（PTY）完成。

学完后，你应该能拿一条已有日志，从字段回到生成它的代码，解释这一周期采用了什么输入、为什么接受或拒绝了它，以及证据能支持什么结论。

## 课程路线

| 课次 | 阅读顺序 | 练习与通过标准 |
| --- | --- | --- |
| 1. 构建与入口 | [CMakeLists.txt](CMakeLists.txt) → [runtime.cpp](src/runtime.cpp) 的 `main()`、`inspect()` → [入口表](docs/operations.md#entrypoints) | 跑下面的第一课练习。闭卷画出六个入口，能为原始字节、时序日志、事件回放各选对入口。 |
| 2. 正式运行分支 `control` | [runtime.cpp](src/runtime.cpp) 的 `main()` → [control_runtime.hpp](include/rk3588_onboard/control_runtime.hpp) 的 `control_main()` → `BoardControl::sample()` 和 `BoardControl::cycle()` | 按[第二课](#第二课--正式运行分支-control)读一遍启动和单周期流程。能指出配置在哪里校验、数据从哪里进来、周期决策在哪里记录。 |
| 3. 时间域与里程计 | [clock.h](include/rk3588_onboard/clock.h) → [timesync.h](include/rk3588_onboard/timesync.h) 中 `onboard_sync_reply()`、`onboard_sync_map()` → [odometry.h](include/rk3588_onboard/odometry.h) 中 `onboard_odometry_update_checked()` → [time_match.hpp](include/rk3588_onboard/time_match.hpp) | 用 [test_time.cpp](test/test_time.cpp) 和 [test_time_cli.py](test/test_time_cli.py) 画一条样本时间线。能区分原始采样、映射采样、接收时刻，并分别解释采样时钟倒退与飞控估计器重置对连续段的影响。 |
| 4. 视觉输入与观测契约 | [vision_udp.hpp](include/rk3588_onboard/vision_udp.hpp) 的 `VisionUdp::drain()` → [vision.hpp](include/rk3588_onboard/vision.hpp) 的 `VisionFrame::decode()`、`VisionAdapter::ingest()` → [test_vision.cpp](test/test_vision.cpp) | 用合成帧逐项预测重复帧、未来时刻、近似时刻和明确失视的处理结果，再对测试。能区分“收到了 UDP 包”“得到了可用观测事件”和“观测携带有效角度”。 |
| 5. 共享估计与回放 | [math.hpp](../bearing_only_guidance_core/include/bearing_only_guidance_core/math.hpp) 的 `OdometryState`、`StateBuffer::at()` → [estimator.cpp](../bearing_only_guidance_core/src/estimator.cpp) 的 `observe()`、`tick()` → [event_runner.hpp](../bearing_only_guidance_core/include/bearing_only_guidance_core/runtime/event_runner.hpp) | 在 [数学估计夹具](../bearing_only_guidance_core/test/fixtures/math_estimator.events.jsonl) 选一条观测和后续 tick，指出估计器在哪一步使用观测时间匹配姿态。补读 [Guidance 的公开接口](../bearing_only_guidance_core/include/bearing_only_guidance_core/guidance.hpp)，用 [test_runtime.py](test/test_runtime.py) 解释两种回放输出如何比较以及报文如何独立校验。 |
| 6. C/C++ 接口、调度与状态机 | [communication.h](include/rk3588_onboard/communication.h) → [control_runtime.hpp](include/rk3588_onboard/control_runtime.hpp) 中 `control_main()`、`BoardControl::sample()`、`cycle()` → [Guidance::tick()](../bearing_only_guidance_core/src/guidance.cpp) | 从 `control_main()` 画出 C++ 注册回调、C 循环调用回调、退出后清除回调的过程。结合 [test_control.cpp](test/test_control.cpp)，说明一条样本在哪一步进入共享核心，以及心跳、同步、里程计时效和发送许可在哪一步检查。 |
| 7. 发送路径与故障审计 | [mavlink.hpp](include/rk3588_onboard/mavlink.hpp) 的 `ControlCodec` → [telemetry_internal.h](src/telemetry_internal.h) 的 TX 处理 → [control_runtime.hpp](include/rk3588_onboard/control_runtime.hpp) 的 `sent()`、`tx_result()` → [发送审计](docs/operations.md#log-v2) | 从 [test_control.cpp](test/test_control.cpp) 选一个成功场景，再从 [test_control_transport_fault.py](test/test_control_transport_fault.py) 选一个 PTY 异常场景。用可关联的日志字段讲清周期决策、候选报文和本地写入结果，指出判定 PX4 采用还需要哪一侧的记录。 |
| 8. 配置、构建来源与结课 | [配置说明](config/README.md) → [构建脚本](tools/build_runtime.sh) → [程序来源记录](tools/runtime_provenance.py) → [台架证据](docs/README.md#status-2026-11-20) | 选一组本机夹具或已有会话，完成下面的结课记录。能说明配置从哪里读入、在哪个快照可核对、产物属于主机还是 ARM64，以及日志对应哪一次构建。 |

先从入口顺调用关系读，再回到类型定义核对数据语义。第 6–7 课读回调和 lambda 时，记下谁登记、谁调用、上下文对象活到什么时候。

想追配置加载时，从 `control_main()` 跳到 [json_runtime.hpp](../bearing_only_guidance_core/include/bearing_only_guidance_core/runtime/json_runtime.hpp)。想追聚合报告时，从 [报告输入速查](TEST_COMMANDS.md#10-报告输入速查) 找到对应的 [时间分析](tools/analyze_time.py)、[控制报告](tools/report_control.py) 或 [双路稳定性报告](tools/report_stability.py)，再挑一个指标反查原始记录。

## 第一课 · 从原始字节读到 JSON

从仓库根目录执行。主机调试构建放在临时目录，依赖现有 CMake、C/C++ 编译器、Eigen3、nlohmann_json、Python 解释器和 MAVLink 生成头文件。

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
reading_build=$(mktemp -d /tmp/rk3588-reading.XXXXXX)
cmake -S rk3588_onboard -B "$reading_build" -DCMAKE_BUILD_TYPE=Debug \
  -DMAVLINK_HEADERS="${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}"
cmake --build "$reading_build" --target onboard_runtime --parallel 4
"$reading_build/onboard_runtime" --help
ctest --test-dir "$reading_build" -R '^onboard_inspect_cli$' --output-on-failure
```

先读 [test_inspect_cli.py](test/test_inspect_cli.py) 中构造 `mixed` 的几行，写下你预期被计数的帧和最终 `px4_system`。再到 `main()` 找 `inspect` 分支，沿 `offline_input() → Receiver::byte() → JSON 输出` 对照你的预测。最后用测试断言验算，并回答：

1. `frames` 和 `px4_system` 分别在什么条件下变化？请各指一处代码。
2. 混合输入里含有损坏帧。哪些字节仍会形成有效帧？为什么后面的另一个系统 ID 不会替换已识别值？
3. 即使报告读到了有效帧，完整的核心输入还缺什么信息？`inspect` 返回 0、1、2 分别表示哪类结果？

后续课程可以在同一临时目录用 `ctest --test-dir "$reading_build" -N` 查测试名。按课选跑 `mavlink_codec`、`onboard_time_contract`、`onboard_time_cli`、`onboard_vision_protocol`、`onboard_end_to_end`、`state_machine`、`onboard_control_contract` 和 `serial_control_transport_fault`。其中部分 Python 集成用例固定读取项目的 `artifacts/build/runtime/onboard_runtime`，可先读夹具和断言。

## 第二课 · 正式运行分支 `control`

从实机运行时使用的 `control` 子命令开始读。主机同机 SITL 也走这个入口，串口设备换成伪终端（PTY）。第一课的 `inspect` 是读取原始报文字节的诊断入口。

1. **看程序如何选中分支。** 打开 [runtime.cpp](src/runtime.cpp) 的 `main()`。命令行首个参数是 `control` 时，程序进入 `onboard::control_main()`。先用第一课编译的主机版看参数说明。这个帮助入口在打开串口前返回。

   ```bash
   "$reading_build/onboard_runtime" control --help
   ```

2. **顺着启动代码读到串口循环。** 在 [control_runtime.hpp](include/rk3588_onboard/control_runtime.hpp) 文件末尾找到 `control_main()`。它读取并校验控制配置和可选视觉配置，创建会话目录，把本次实际配置写入 `control.resolved.json`，然后构造 `BoardControl`、登记回调，进入 `onboard_mavlink_main()`。先记住这个顺序，串口的逐字节解析留到第 6 课。
3. **跟一个控制周期。** 回到同一文件的 `BoardControl::sample()` 和 `BoardControl::cycle()`。前者接收通信层交来的时间同步与里程计状态。后者按 **20 ms** 的计划周期检查心跳、同步和里程计时效，再更新 LOS 估计并调用共享 C++ 核心的 `Guidance::tick()`。在 `control.jsonl` 中找一条 `control_cycle`，用 `state`、`reason` 和 `output_interface` 解释这一周期的决定。

**练习。** 用第一课的临时构建目录跑控制契约测试。它通过本机夹具驱动控制逻辑。

```bash
cmake --build "$reading_build" --target test_control --parallel 4
ctest --test-dir "$reading_build" -R '^onboard_control_contract$' --output-on-failure
```

读完能回答三题就可以进第 3 课。

1. `control` 从哪个文件读取配置？本次实际采用的配置保存在哪里？
2. 谁调用 `BoardControl::sample()`？谁调用共享核心的 `Guidance::tick()`？
3. 串口已打开时，在哪里查看本次会话是否授权发送，以及某个周期为什么阻止输出？分别找出 `enable_control_tx` 和 `tx_block_reason`。

第 6 课再沿 [communication.c](src/communication.c) 和 [telemetry_internal.h](src/telemetry_internal.h) 追 `poll → read → HEARTBEAT`，对照 [test_probe.py](test/test_probe.py) 区分读到字节、解出有效帧和识别 PX4 身份。部分写入与报文发送审计放在第 7 课。

## 阅读时随手查的语义

| 字段或设置 | 属于 | 单位、参考与来源 | 在哪里核对 |
| --- | --- | --- | --- |
| `ODOMETRY.time_usec` / `sample_ns` / `received_ns` | 观测时间 | PX4 采样微秒 / 同一采样映射到板端单调时钟的纳秒 / 板端接收纳秒 | `odometry.h` 的 `mapped` 检查与 `timing.jsonl`；先有有效 TIMESYNC，再使用映射。 |
| `capture_time_ns` / `result_time_ns` | 观测时间 | v1 帧携带的采集、处理完成时刻，板端单调时钟纳秒。适配器另记接收时间。 | `VisionAdapter::ingest()` 逐帧检查。bit1 表示采集时间有效，bit2 标注近似，bit3 表示结果时间有效。满足其他校验的近似采集时间可被使用。 |
| `alpha` / `beta` | 观测角 | 以相机为参考。X 向右、Y 向上，输入以度表示时，当前夹具映射为 `alpha = Y × π/180`、`beta = −X × π/180`。 | 选定的视觉配置启动时载入，逐帧转换。看 [视觉夹具](config/vision_hezi_v1.json) 和会话解析配置。估计器配置同名系数是无量纲权重。 |
| `--enable-control-tx` | 控制入口参数 | 启动时给出的会话级布尔许可 | 解析快照看 `board_runtime.enable_control_tx`；逐周期看 `tx_block_reason`；写出结果看 `control_write`。 |

第 3、5 课各追一遍匹配。诊断入口使用 `TimeMatcher`。在线视觉接入时的匹配诊断使用 `BoardControl::match_states_`，共享估计器处理观测时也使用自己的历史状态。读到插值时，标出是谁发起查询、用哪个时刻、查询结果交给谁。

## 结课记录与后续带读

任选一段已有会话或一个本机夹具。用半页记录输入来源、配置快照、时钟域和连续段，再顺着一条事件写下源码入口、核心输出、本地写入和已有的飞控侧证据。若某环节没有记录，把能够下结论的最远一步写出来。补做一个异常样例，例如重复观测、同步无效或部分写入，先写预测，再用测试或日志核对。

每课可以贴出你画的调用链、一条测试或日志结果，以及最卡的一行代码。我会先核对你对数据和时间的解释，再用一个反例帮你检验理解，随后带你读下一课。第一轮可以只交第一课的前两题。
