# 构建、运行与部署

电脑维护源码、交叉编译和上传；RK3588 执行 ARM64 程序。本目录独立使用 CMake，**不使用 colcon**。

## 电脑：构建

从仓库根目录执行：

```sh
sh rk3588_onboard/tools/build_runtime.sh
sh rk3588_onboard/tools/mavlink_probe/build.sh
```

运行程序构建脚本先运行主机 CTest，再生成 ARM64 静态程序。需要已有 CMake、C/C++ 编译器、Eigen3、nlohmann_json 和独立工具 python-zig；脚本不负责安装依赖。MAVLink 头文件默认 /home/lazzzy/Projects/mavlink/out，可通过 MAVLINK_HEADERS 环境变量指定。

|产物|电脑位置|
|---|---|
|主机运行程序|rk3588_onboard/artifacts/build/runtime/onboard_runtime|
|ARM64 运行程序|rk3588_onboard/artifacts/build/onboard_runtime_aarch64|
|探针及构建记录|rk3588_onboard/artifacts/build/，详见[探针说明](../tools/mavlink_probe/README.md)|

ARM64 程序静态链接，板端无需安装 ROS、Python 或开发头文件。配置用现有 resolved_core_config.py 导出完整 JSON 快照，见[运行接口](mavlink_runtime.md)。

## 板卡：运行

已记录部署目录：探针在 /root/rk3588_onboard/tools/mavlink_probe/，运行程序及配置在 /root/rk3588_onboard/tools/runtime/，会话日志在 /root/rk3588_onboard/logs/。

进入运行程序目录后执行；示例文件名需替换为实际路径：

```sh
# 离线回放：stdout 为核心结果，stderr 含测试消息，不向飞控发送。
./onboard_runtime_aarch64 replay resolved.json < events.jsonl

# 解析已保存的原始消息。
./onboard_runtime_aarch64 inspect resolved.json < rx.bin

# 跟随探针日志，每秒显示预览，Ctrl+C 退出。
./onboard_runtime_aarch64 preview resolved.json /path/to/session/rx.bin
```

采集按[探针操作说明](../tools/mavlink_probe/README.md)执行。先检查 hezi、看护和串口持有者，不停止用户正在使用的会话。预览不打开串口，探针是唯一串口所有者。

## 怎样判断生效

- 构建：CTest 通过，部署产物架构正确。
- 通信：识别 PX4、保持未解锁；结合日志检查实际频率、消息年龄和退出恢复，退出码 0 不能代替这些检查。
- 预览：持续读取增长日志，显示 core_input_ready=false、send=false、physical_control_tx=0。显示周期不是传感器采样周期。
- 闭环：当前没有实机控制发送，以上检查不能验收飞行效果。

## 部署与回退

记录源码、依赖、配置与二进制哈希 → 上传独立目录并保留旧版本 → 核对架构与依赖 → 未解锁验证 → 拉回日志并核对哈希。不覆盖 /root/hezi，不修改启动项。

最新已记录实机基线为 57600、MAV_0_RATE=4000 B/s。高频参数与回退步骤见[专门说明](../../docs/design/guidance_telemetry_profile.md)。恢复二进制不能代替飞控参数回退，现场配置须重新读回。

artifacts/logs/ 与 artifacts/packages/ 中的验收证据、源码快照、配置和哈希需一起保留并单独备份；构建目录可重建，原始日志不作为临时文件清理。[备份与恢复](backup_inventory.md)。
