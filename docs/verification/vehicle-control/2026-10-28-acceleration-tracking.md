> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 加速度跟踪接入验证（2026-10-28）

实现与参数语义见 [设计文档](../../history/2026-11-08-retired-acceleration_tracking.md)。日志、参数快照、对照数据与复现工具集中在 验证目录（`artifacts/2026-10-28-acceleration-tracking/`；原始产物已清理，仅保留报告）。未提交、未推送，未修改 PX4 源码或启动前已有会话。

## 数学与保护

新增测试覆盖静止、自由落体、倾斜/旋转、SLERP、负采样偏移、禁止未来括点/外推、超过 100 ms 括区与年龄、重复、乱序、clipping、校准/姿态/估计重置、仿真回退、解除 armed、参考阶跃、确定性噪声与 40 ms 延迟、恒定扰动消除、模长/倾角/推力限制、退出饱和、最终视场/jerk 复核转保持、发布异常不提交积分，以及监视 LOS 消息类型。

数学对象测试使用一阶对象，证明实现与保护机制，不提供真实飞机的稳定裕度或带宽。噪声和延迟用例使用固定随机种子，便于复现。原固定算法 fixture 显式关闭跟踪，作为可恢复的开环算法基线；用户默认配置保持开启。

## 构建与未解锁启动

按项目命令构建、source 新安装环境后，校验配置、控制器、节点、约束模块和 launch 的源/安装 SHA256，见 `installed-identity.json`。最终未解锁会话使用 ROS domain 183、独立 Gazebo partition、禁用 GUI/QGC/Bridge；检查 ready、IMU、反馈、新话题和零发送指令，然后仅向该 launch 父进程发送 SIGINT。

`unarmed-final/` 是最终有效的未解锁证据。早期 `unarmed/` 使用 shell timeout 对整个进程组发信号，虽然 ready 探针成功，但生命周期报告未完成；该产物仅留作排查记录，不能作为干净退出证据。后续脚本已改为仅向启动父进程发信号。

## 隔离闭环对照

显式隔离的 SITL 自动解锁、起飞、进入 Offboard 并请求降落。原实际用户会话不参与自动控制。`manual_los_flight.py` 增加了 enabled 开关对照、窗口时长和同步真值归档。

复现（当前无其他 PX4 会话时逐条执行）：

```bash
source /opt/ros/lyrical/setup.bash
source /home/lazzzy/Projects/ros2_ws/install/setup.bash
python3 bearing_only_guidance_sim/test/manual_los_flight.py pn_truth <新旁路目录> --tracking off --flight-seconds 12
python3 bearing_only_guidance_sim/test/manual_los_flight.py pn_truth <新跟踪目录> --tracking on --flight-seconds 12
python3 bearing_only_guidance_sim/scripts/analyze_acceleration_tracking.py <新旁路目录> <新跟踪目录> --output <结果.json>
```

工况为默认自定义机体、固定点 `(x,y,z)_ENU=(60,0,60) m`、默认 PN 参数、关闭视场约束；按原工具相同起飞高度条件接管。参数除 enabled 外保持一致，但两次接管姿态/位置及消息到达顺序不完全相同；一次对照不是统计结论。测试仅在各自 rootfs 内关闭 RC 要求及 GCS-loss action，覆盖值见 `result.json`。此举不改变项目默认飞行配置。

误差采用导引参考减 Gazebo 同步运动加速度；按控制仿真时间选取最近真值，最大配对差 20 ms。报告整个成功发布 tracking 窗口；末 2 秒均值和峰峰值可能包含目标通过及转向，不能称为稳态误差或稳态振荡。未执行独立静态飞行带宽扫描。首次接近以相对距离由减小转为增大的首次过零为界，同时报告采样最短距离和线性弦插值值。

目标在该工况下全程不满足相机可见性诊断，失视比例必须与误差同时阅读。不能把真值 PN 的此次跟踪结果当成视觉闭环验收。受限工况目前由数学保护用例覆盖，尚无单独的飞行饱和工况验收。

## 本轮结果

- 最终完整 pytest：505 passed、64 skipped；新增跟踪测试 37 项通过。跳过项为项目原有 opt-in 集成检查，另单独执行了本轮的隔离启动和飞行。
- 构建通过；最终 colcon 汇总为 664 tests、0 errors、0 failures、64 skipped，见 `colcon-test-result.log`。最终源码/安装身份核对见 `installed-identity.json`。
- 最终未解锁探针：1266 个状态、1010 个反馈向量、5205 个 SensorCombined；ready 已出现，armed/Offboard 均为 false，发送指令为 0；干净退出。计数受启动等待和墙钟窗口影响，不作为采样频率标定。
- 旁路与最终跟踪飞行均完成约 12 秒仿真 tracking 窗口、无接管期 fault、正常退出。最终跟踪 616 个状态报告发布；JSON/真值配对 617 条，监视流与状态流到达/采样边界不同，不能混作物理执行计数。

| 指标 | 旁路 | 跟踪 |
|---|---:|---:|
| N/E/D RMSE（m/s²） | 0.458 / 2.160 / 1.334 | 0.235 / 1.527 / 0.933 |
| 末 2 s 分轴偏差（m/s²） | 0.542 / -0.757 / 0.355 | 0.006 / -1.111 / 0.659 |
| 末 2 s 分轴峰峰值（m/s²） | 2.179 / 2.729 / 1.401 | 0.027 / 0.739 / 0.495 |
| 平均补偿模长（m/s²） | 约 0 | 2.545 |
| 限幅比例 / 倾角边界 / 推力边界 | 0 / 0 / 0 | 0 / 0 / 0 |
| 首次接近采样最短距离（m） | 0.362 | 0.636 |
| 首次接近弦插值最短距离（m） | 0.344 | 0.627 |
| 失视比例 | 100% | 100% |

本轮可确认加速度跟踪 RMSE 改善，不能确认拦截改善：首次接近距离变差，末窗口 E/D 偏差也未改善。当前默认增益仍是试验初值，保留旁路供控制变量复现；未调整导引公式以追求单次结果。

最终飞行后修正了一项诊断判据：float32 舍入不应被计为限幅。`tracking-final/constraints.jsonl` 保留采集时的原始 `limited` 标志，`comparison.json` 根据同一原始反算差以 1e-5 m/s² 阈值重新统计。最终源码采用该阈值；此项变更仅影响诊断标志，不改变控制指令和积分。`tracking/` 是此前开发中间版本的复核记录，正式对照采用 `bypass/` 与 `tracking-final/`。

## 产物保留

需保留：源码、YAML、两份 PJ 布局、设计与验证文档。`comparison.json`、测试/构建日志、安装哈希及 `*/result.json` 为结果摘要；`constraints.jsonl`、`truth.jsonl`、`parameters/` 为可复算数据与配置快照。隔离会话 `ros/` 内含 SDF、PX4 rootfs、ULog 等较大复现产物，仅供复现，不是项目源文件；本轮未自动清理。
