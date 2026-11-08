# 制导指令接口

`guidance.yaml` 的 `command_mode` 仅接受 `acceleration`（缺省）和 `attitude`，修改后重新 build、source 并启动新会话。PN、pursuit、parallel_truth 输入和制导律共用；不支持飞行中切换。

|配置|单位、坐标及参考点|acceleration|attitude|
|---|---|---|---|
|accel_max|m/s²，NED 惯性质心运动加速度模长|原执行路径|限制制导参考，不代表实际执行加速度|
|hover_thrust、thrust_min/max|无量纲，机体配置及现有标定合并至 resolved YAML|原映射|比力模长转归一化推力|
|tilt_max_deg|度，机体下轴相对 NED 下轴|原执行包线|不限制 tracking；holding 仍使用 PX4 位置控制限制|
|enable_fov_constraints|观测几何约束开关|支持|必须 false|
|acceleration_tracking.enabled|加速度 PI 控制开关|支持|必须 false|
|acceleration_decoupled|PX4 映射配置|启动要求 false|同样要求 false；新转换不使用它|

FD_FAIL_R/P 在 acceleration 模式沿用原请求。attitude 模式有效请求为 0，关闭相应姿态角故障判据，其他保护不变。机体 `failure_angle_deg` 原值及校验不变。会话 `command_mode.resolved.json` 记录配置值和有效请求，`px4_parameters.requested.json`、`px4_parameters.actual.tsv` 及 monitor 审计记录请求和读回。原 X500 没有机体 failure_angle 配置时配置值为 null。

## 转换与入口

[attitude_conversion.py](../../bearing_only_guidance_sim/scripts/attitude_conversion.py) 不依赖 ROS。令 NED 参考运动加速度为 a，g 沿 NED 下轴，s=a−(0,0,g)，n=|s|。推力 u=clip(hover_thrust·n/g, thrust_min, thrust_max)。n≥0.1 m/s² 时机体下轴 b3=−s/n，以 yC=(−sin h,cos h,0) 构造 x=normalize(yC×b3)，y=b3×x，R=[x,y,b3]。

叉积模长小于 1e-6 时，依次投影上一成功发布姿态 X 轴、实际姿态 X 轴，最后投影与 b3 最不平行的坐标轴。输出 FRD→NED Hamilton wxyz 四元数；与上一成功发布四元数点积保持非负。不翻转负 b3.z，不作倾角余弦除法。倾角可超过 90°。

n<0.1 时先避开除零，保持上一发布姿态，首次使用实际姿态；推力仍限幅，`degenerate=true`。最小推力不是零推力，阈值两侧不保证姿态连续。所有使用的数据必须有限，四元数范数有效。实际姿态仅在接管/重捕获初始化及必要回退时要求年龄≤100 ms；普通 tracking 不新增实际姿态超时门。

[guidance_node.py](../../bearing_only_guidance_sim/scripts/guidance_node.py) 的 `mapped_attitude()` 统一诊断映射，`acceleration_tick()` 按接口执行。attitude 绕过旧 selector 执行限制、正立映射和最终执行投影，独立复核参考有限、模长≤accel_max（1e-6 容差）及航向有限。

## 消息及状态

- tracking：attitude-only OffboardControlMode；发布 `/fmu/in/vehicle_attitude_setpoint_v1`，q_d=wxyz，thrust_body=[0,0,−u]，yaw_sp_move_rate=0。沿用仿真时间 now_ns//1000。
- preview：首个心跳即选定接口，不发控制 setpoint。仅 armed+Offboard 创建控制消息。
- holding：位置快照和 `/fmu/in/trajectory_setpoint`，OCM 仅 position=true，不发姿态指令。有效 LOS 重捕获后以新鲜实际姿态初始化历史。
- fault：沿用锁存、停止心跳及控制；mapping_wait 仅 acceleration 可启用。真值制导不因模拟导引头失视中断。

发布顺序为心跳→控制→状态及监视。`published_attitude()` 只在 publish 返回后更新历史、时间和 executed 诊断；重复物理时间不重复发布。ROS 成功发布不能证明 PX4 接受。tracking↔holding 没有新增交接状态机或最坏切换时限。

constraints JSON 的 `command_mode` 区分模式，`guidance_reference` 为参考；attitude 的 `executed.interface=attitude_tracking` 包含 quaternion、thrust、limited、degenerate，不含 executed.acceleration。未接管且制导输入有效时，同 acceleration 模式发布筛选后的参考预览；tracking 时仅在姿态消息成功发布后更新。`acceleration_command_ned` 发布本次转换前的质心运动加速度参考（m/s²，NED），`acceleration_command_frd` 使用当前实际姿态将同一参考旋转到 FRD；实际姿态不可用时不发布 FRD。两者均为观测消息，不代表推力限幅后或飞机实际实现的加速度；预览仍使用 acceleration_setpoint 话题。普通试验按 resolved 配置选择必需输入控制话题，不要求不存在的姿态目标输出 DDS 回显。专用 response 分析独立保留。

## 运行与验收

```bash
# 在 guidance.yaml 设置 command_mode: attitude，并关闭 FOV 和 PI
source /opt/ros/lyrical/setup.bash
cd /home/lazzzy/Projects/ros2_ws
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

检查新会话 guidance.resolved.yaml、FD 请求/实际读回、OCM 标志及实际姿态输入消息；用 VehicleAttitude、位置反馈、录包及 ULog 验证实际飞行。50 Hz 是仿真定时器频率，不等于 DDS 接收或界面刷新频率。数学测试通过不等于倒置飞行通过；需分别记录实际超过 90°、失锁 holding、重捕获、切换延迟和响应。本实现不增加阻力补偿、坐标自动对齐、方向限速或固件修改，不承诺解决高速减速及倒置恢复。
