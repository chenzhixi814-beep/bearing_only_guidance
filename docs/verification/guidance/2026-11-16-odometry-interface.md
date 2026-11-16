# 统一里程计接口：阶段实现与验证

本轮是阶段实现，不是完整板端控制运行版本。共享核心新增 `OdometryState` 入口，ROS2 估计器和制导节点使用 `/fmu/out/vehicle_odometry`。旧分项接口、回放格式尚未删除，板端周期调度与 Offboard 发送尚未完成。

## 参数与输入语义

|字段或参数|类型、单位与坐标|来源与生效|
|---|---|---|
|stamp|观测，ns；ROS2 仿真时间域|VehicleOdometry.timestamp_sample × 1000|
|attitude|观测，Hamilton wxyz，机体 FRD → 本地 NED|同条 VehicleOdometry.q|
|position / velocity|观测，m / m/s，本地 NED；位置相对局部估计原点|同条消息；分别检查有限性|
|epoch|连续性段，无量纲|适配器发现 reset_counter 变化或采样时间倒退时递增|
|控制计算周期|控制，20 ms（50 Hz 仿真时间）|既有 ROS2 定时器，未改变|
|消息 DDS 发布上限|通信，100 Hz|本机 PX4 dds_topics.yaml 已包含该话题；不等于实测接收频率|

ROS2 两个节点不再从独立位置有效位或分轴重置计数构造状态；全局连续性变化时清缓存。Odometry `quality` 不作为门槛。仅支持 NED 位姿、NED 速度；不支持帧不进入核心，已有状态随后按时效规则过期。

## 验证结果

所有 colcon 命令均从 `/home/lazzzy/Projects/ros2_ws` 执行，并先确认 pwd。

- 构建：`colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3`，4 包成功。构建修复了 ROS2 Lyrical 对 mutable lambda 回调的识别问题。
- 核心：`ctest --test-dir build/bearing_only_guidance_core --output-on-failure`，3/3 套件通过。新增用例覆盖无独立有效位启动追踪、全局段变化锁存、位置缺失仍可追踪、状态过期禁止输出和 LOS 重置。
- 包回归：`colcon test --packages-select bearing_only_guidance_core bearing_only_guidance_sim`。sim 范围 `colcon test-result --test-result-base build/bearing_only_guidance_sim --verbose`：1068 项、0 errors、0 failures、52 skipped；加核心为 1071 项。条件跳过不代表已验收。
- 独立 SITL：`GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py -k 'guidance_session and pn and target_point'`。真值组首次初始化超时，缺完整时钟、真值和相机数据，退出时 camera bridge 记录 -11；LOS 组通过。无其他测试负载时单独重跑真值组通过（17.16 秒墙钟）。不能据此断言首次失败原因已消除。
- 成功会话均 status=stopped、shutdown_complete=true。结束后未发现本次 PX4、Gazebo server、MicroXRCEAgent 残留。

上述 SITL 用例未解锁、不切 Offboard、不起飞。LOS 用例允许视场外等待，因此通过不证明有效目标追踪。未测首次接近最短距离、飞行失视或推力/倾角饱和，不报告飞行闭环通过。

## 日志与后续

原始产物集中在 `rk3588_onboard/artifacts/verification/odometry-interface-20261116/`：构建和包测试日志、核心 LastTest.log、首轮 sitl 与 sitl-retry 的 pytest 输出和完整会话目录。保留首轮失败与成功复跑两份证据；这些是复现产物，不是源码。文档与新增回归用例属于源码交付。

继续实施前应清理旧状态契约、迁移回放，完成无视觉位置保持、板端调度与真实发送；不能把本次 ROS2 检查当作这些未实现部分的验收。所有改动未提交、未推送，未部署 RK3588。
