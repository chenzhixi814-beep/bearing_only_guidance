> 历史文档：用于追溯旧实现，当前运行与配置请从[总入口](../README.md)查阅。

> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-19 理想测角与人工速度 Offboard 验证

> 历史记录中的 `enable_velocity_guidance` 已更名为 `enable_guidance`；重跑命令时请使用新名称。

实施前在 main 提交并成功推送 origin/main：
`bcf51c052d260b5c3091e04ec1983af886d4aca3`，说明为
`sim: save plotting and guidance design baseline`。实施后的修改保持未暂存、未提交、未推送；未修改仓库外 PX4 源码或控制器限制。

## 实现范围

同一真值快照生成质心到 target_point 的理想全空间 C 系测角（rad，无噪声/延迟、零杆臂）。控制器只订阅测角与 PX4 估计/控制状态，在 2 s 姿态缓存内按测角采样时刻做最短弧 SLERP，括区 ≤100 ms，不外推；重建 NED 单位方向并以默认 1 m/s 生成速度。独立评估链路计算世界 NED 目标相对位置，未回流控制器。

50 Hz 仿真时钟发布 velocity-only 心跳，连续 >1 s 后 ready。手动模式不发轨迹；Offboard 且 armed 且 ready 才发布速度。每次接管锁存估计航向（rad），position/acceleration/jerk 全 NaN，yawspeed=0。切回停速度；接管故障锁定到新收到非 Offboard 状态并重新准备。不发送 VehicleCommand。

**经用户明确选择的计划调整：仅控制模式超时从 0.5 s 改为 0.6 s。** 本机 Commander.cpp 使用 500 ms 稳态发布条件，实际控制模式间隔为 504 ms（DDS 的 rate_limit=50 并不提升源发布频率）。原 0.5 s 阈值会周期性断心跳并锁定已接管状态；其余输入仍为 0.5 s。测试同时覆盖 600 ms 边界和超时锁定。

DDS 可能比 `/clock` 早到一个 4 ms 物理步：先缓存未来样本，时钟到达后再使用；没有改写时间或外推。新观测等候姿态右括点时，使用最近仍新鲜的已匹配观测。控制周期间隔超过 0.5 s 也清缓存，不能算作连续心跳。

首次 SITL 暴露的 NumPy 标量到 geometry_msgs 原生序列化问题已通过输出 float 转换解决，并加入真实 CDR 序列化测试。旧骨架测试与 Foxglove 探针已改为有效理想测角约定。

## 自动检查

工作区根目录、ROS Lyrical 的既有系统 Python/ament 工具链：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
```

构建三个包通过；最终 colcon 汇总 **126 tests，0 errors，0 failures，0 skipped**。覆盖测角重建与轴变换、四元数符号、SLERP/时间边界、速度模长、航向锁存、NaN 字段/CDR 序列化、手动/未解锁发布隔离、超时/时间回退/段变化/无效输入与重新接管。角度显示覆盖 0、±π/2、±π → 0、±90、±180 deg，NaN 保留；检查布局由 8 页增为 12 页，曲线源、deg 派生公式与三轴范数计算正确。`git diff --check` 通过。

## 真实 SITL 与 Foxglove 抓流

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py world:=default enable_qgc:=false enable_gui:=false enable_velocity_guidance:=true
python3 bearing_only_guidance_sim/test/manual_velocity_guidance.py --duration 12 --output docs/verification/artifacts/2026-10-19-velocity-guidance.json
python3 bearing_only_guidance_sim/test/probe_plotting_streams.py --expect-guidance --duration 12 > docs/verification/artifacts/2026-10-19-guidance-foxglove.json
```

最终运行目录：`/home/lazzzy/.ros/log/2026-10-19-02-15-16-969531-lazzy-173509`。
日志出现完整会话 READY 和“可拨杆切入 Offboard”。未解锁，未发送模式或飞行命令。

| 检查 | 结果 |
|---|---|
| ROS 只读探针 | 547 个 ready 周期，547 个心跳与 LOS，548 个测角；无错误 |
| 连续性 | 抓流期间全部状态 ready，心跳最大间隔 20,000 仿真微秒 |
| 手动隔离 | trajectory 与 velocity_setpoint 均 0 条 |
| 采样对齐 | 414 个测角/LOS/独立相对位置共同时间戳 |
| LOS 与独立真值方向 | 最大夹角 0.0017525 rad；包含估计姿态误差，非精确飞行精度结论 |
| Foxglove CDR | 三路真值、测角、状态、LOS、独立相对位置各 600 条；IMU 2998 条，共同真值时间戳 600 个 |
| 停止 | 向 launch 发送 SIGINT，Python 制导/测角/真值与 Bridge 正常退出；会话状态 stopped，无残留仿真进程 |

证据：ROS 抓流（`artifacts/2026-10-19-velocity-guidance.json`；原始产物已清理，仅保留报告）、Foxglove 抓流（`artifacts/2026-10-19-guidance-foxglove.json`；原始产物已清理，仅保留报告）。启动配置和 UXRCE_DDS_SYNCT=0 记录在运行目录 launch.resolved.json。

## 待人工验收

- 用 QGC/拨杆手动起飞，等待 ready，切入 Offboard 后观察速度、轨迹与距离变化；切回确认实际速度话题停发，再次接管确认航向重新锁存。自动测试只验证接口与状态机，未代替实际拨杆飞行。
- 原生桌面控制在本次工具环境中不可用。PJ 已交付保留原八页并新增四页的布局，结构/来源/单位/公式检查和 Foxglove 抓流通过；桌面加载、曲线显示和轴标注视觉检查待人工完成。
- 当前无 FOV、到达判定或自动减速，目标附近需人工切回。真实飞行接近与 Offboard 丢失处置尚未做人工验证。

启动、心跳准备和 PJ 设置见[包 README](../../bearing_only_guidance_sim/README.md#测角与制导如何工作)。

## 后续调整：手动阶段的期望速度预览

用户反馈 PJ 首次加载缺少 velocity_setpoint 三轴曲线，并明确要求手动阶段也发布。现已将 `/sim/guidance/velocity_setpoint` 改为输入有效时持续发布计算出的期望速度（当前控制周期时间，包括手动和心跳准备阶段）。实际 `/fmu/in/trajectory_setpoint` 仍受 Offboard、armed 和 ready 门控；`status.setpoint_published` 仍表示实际向 PX4 发送轨迹。输入无效时预览停发。

新增节点发布边界测试覆盖准备阶段预览、手动阶段不向 PX4 发轨迹、接管时预览与指令一致、切回后继续预览和输入失效停预览。只读抓流探针现在要求手动阶段有 velocity_setpoint，并仅将实际 PX4 trajectory 作为手动隔离检查。

以上抓流 JSON 和表格保留调整前历史证据（当时 velocity_setpoint 为零）；不代表本次预览行为已重新做真实 SITL 抓流。当前用户会话需重启仿真加载新脚本，再在 PJ 连接并加载布局。

预览调整后重新构建通过，colcon 汇总 127 tests，0 errors，0 failures，0 skipped。


## 后续调整：三类速度上限统一 30 m/s

按用户明确要求，启动器将 MPC_XY_VEL_MAX、MPC_Z_VEL_MAX_UP、MPC_Z_VEL_MAX_DN
统一设置为 30 m/s；MPC_XY_VEL_ALL 与 MPC_Z_VEL_ALL 设为 -1，避免综合参数覆盖。
水平参数约束 XY 合速度模长。制导速率仍由 guidance_speed 单独指定；加速度、倾角和推力限制不变。
构建通过；以 default 世界、无 GUI/QGC、guidance_speed=10 启动 SITL 后达到会话 READY
与制导 ready。通过 PX4 原生 px4-param show 读回三个上限均为 30.0000、两个综合参数均为 -1.0000，
并核对 launch.resolved.json。未解锁或切模式；验证后向本次 launch 发送 SIGINT 结束。
运行目录：/home/lazzzy/.ros/log/2026-10-19-02-47-07-099343-lazzy-195124。
该配置可能保存至 SITL 参数文件，重启启动器也会重复覆盖；不是新的 30 m/s 实际飞行验收。
