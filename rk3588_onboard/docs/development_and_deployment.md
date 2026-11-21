# 构建、运行与部署

电脑维护源码、交叉编译和上传；RK3588 执行 ARM64 程序。本目录独立使用 CMake，**不使用 colcon**。

## 电脑：构建

从仓库根目录执行：

```sh
sh rk3588_onboard/tools/build_runtime.sh
 # 旧探针构建入口现转发到统一构建，不再生成独立探针
```

运行程序构建脚本先运行主机 CTest，再生成 ARM64 静态程序。需要已有 CMake、C/C++ 编译器、Eigen3、nlohmann_json 和独立工具 python-zig；脚本不负责安装依赖。MAVLink 头文件默认 /home/lazzzy/Projects/mavlink/out，可通过 MAVLINK_HEADERS 环境变量指定。

|产物|电脑位置|
|---|---|
|主机运行程序|rk3588_onboard/artifacts/build/runtime/onboard_runtime|
|ARM64 运行程序|rk3588_onboard/artifacts/build/onboard_runtime_aarch64|
|统一构建记录|rk3588_onboard/artifacts/build/runtime-provenance.json|

ARM64 程序静态链接，板端无需安装 ROS、Python 或开发头文件。配置用现有 resolved_core_config.py 导出完整 JSON 快照，见[运行接口](mavlink_runtime.md)。

## 板卡：运行

统一运行程序部署至固定入口 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`；配置在 `/root/rk3588_onboard/configs/`，会话日志在 `/root/rk3588_onboard/logs/`。旧探针仅在 `/root/rk3588_onboard/tools/mavlink_probe/` 保留历史用途。

进入运行程序目录后执行；示例文件名需替换为实际路径：

```sh
# 离线回放：stdout 为核心结果，stderr 含测试消息，不向飞控发送。
./onboard_runtime_aarch64 replay resolved.json < events.jsonl

# 解析已保存的原始消息。
./onboard_runtime_aarch64 inspect resolved.json < rx.bin

# 跟随探针日志，每秒显示预览，Ctrl+C 退出。
./onboard_runtime_aarch64 preview resolved.json /path/to/session/rx.bin
```

采集按[探针操作说明](../tools/mavlink_probe/README.md)执行。先检查 hezi、看护和串口持有者，不停止用户正在使用的会话。预览不打开串口；mavlink、run、control同一时刻只运行一个串口所有者，独立vision只占UDP端口。

## 怎样判断生效

- 构建：CTest 通过，部署产物架构正确。
- 通信：识别 PX4、保持未解锁；结合日志检查实际频率、消息年龄和退出恢复，退出码 0 不能代替这些检查。
- 预览：持续读取增长日志，显示 core_input_ready=false、send=false、physical_control_tx=0。显示周期不是传感器采样周期。
- 闭环：control已实现显式许可发送并逐帧记录写结果；软件实现和诊断检查不能验收实机控制或飞行效果。

## 部署与回退

按用户要求更新固定入口 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，配置用configs、会话用logs，替换前保留回退并校验新旧散列，不另设并行运行文件名。本轮用户明确授权的/root/hezi替换也已备份并校验；后续不自动改厂家程序或启动项。

当前链路实测 460800 bit/s、ODOMETRY 读回 10000 µs，MAV_0_RATE 沿用既有 30000 B/s 记录（本轮未重新读该持久参数）；57600/4000 B/s 是早期阶段。详见[2026-11-16 测试汇总](test_summary_2026-11-16.md)。高频参数与回退步骤见[专门说明](../../docs/design/guidance_telemetry_profile.md)。恢复二进制不能代替飞控参数回退，现场配置须重新读回。

artifacts/logs/ 与 artifacts/packages/ 中的验收证据、源码快照、配置和哈希需一起保留并单独备份；构建目录可重建，原始日志不作为临时文件清理。[备份与恢复](backup_inventory.md)。

## 统一程序（本轮整合）

CMake是唯一源码清单；build_runtime.sh先构建本机程序并运行全部CTest，再通过Zig交叉编译ARM64静态程序。
唯一正式板端产物为artifacts/build/onboard_runtime_aarch64。旧探针脚本仅转发，不再生成mavlink_probe_aarch64。

板端命令：

```sh
./onboard_runtime_aarch64 --help
./onboard_runtime_aarch64 mavlink /dev/ttyS9 30 57600
./onboard_runtime_aarch64 mavlink time-telemetry /dev/ttyS9 60 57600 /root/rk3588_onboard/logs/NEW_SESSION
./onboard_runtime_aarch64 run /dev/ttyS9 60 57600 /root/rk3588_onboard/logs/ANOTHER_NEW_SESSION
```

mavlink后面的参数保持原探针语义。run使用相同时间遥测配置，支持原有时间链路选项，会话目录必须不存在。
仅生产端采样时间语义已确认时才能加--sample-verified，默认关闭。波特率和持续秒数必须显式提供，不改变历史默认频率。
run通过C回调直接传递同步状态与里程计结构体，由C++适配层更新同一个TimeMatcher；不读取日志作为在线输入。
日志仍保留原始时间与映射用于复现。显示约1Hz不等于采样频率。没有视觉观测，诊断以当前单调时间查询，可能等待右样本。
`run`/`preview` 路径不接入视觉和发送；`control` 已实现显式许可的设定值发送，实机飞行仍未验收。不把通信就绪视为跟踪控制就绪。
各离线子命令保持兼容。只允许一个进程持有串口，退出仍执行原有恢复状态机。

|参数|类别|单位与参考|唯一来源、生效|
|---|---|---|---|
|串口、波特率|通信|路径、bit/s，无坐标|命令行，启动生效|
|持续时间|运行管理|单调时间秒|命令行，启动生效|
|sample-verified|观测语义|生产采样时间经核实|显式命令行，默认关闭|
|odometry-hz|观测请求|Hz，原NED检查不变|原时间模式选项，默认不变|
|live_diagnostic|显示|约1Hz，板端单调时间|内部显示周期|
