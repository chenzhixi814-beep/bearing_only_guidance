> 历史实现：2026-11-08 起停止作为当前运行说明。当前实现见[姿态三模式](../design/command_modes.md)。

# 统一制导加速度预算

`accel_max` 是不含重力补偿的 NED 三维加速度模长上限，单位 m/s²，参考机体质心。它约束软件指令；最终执行门另行检查未饱和耦合映射、倾角、推力上下限和该模长，但不保证 PX4 `_velocityControl()` 的竖直优先水平余量、姿态跟踪、电机或角速率饱和，也不保证最终指令保有最低前向分量。数值只在 `config/guidance.yaml` 维护，本次保留原数值及 PI/FOV 开关。

| 参数 | 类别 | 单位、参考 | 来源、生效 |
|---|---|---|---|
| `accel_max` | 控制 | m/s²，NED，质心指令 | `guidance.yaml`，启动读取 |
| `forward_accel_min` | 控制 | m/s²，沿 LOS 起步预留 | `methods.pn`，启动读取 |
| `startup_speed` | 控制 | m/s，主机三维速度模长 | `methods.pn`，启动读取 |
| `correction_max` / `integral_max` | 控制 | m/s²，NED 补偿/积分模长 | `acceleration_tracking`，启动读取 |

## 计算顺序与入口

1. `pn_math.acceleration()`：主机速度严格低于 `startup_speed` 且接近速度不足时预留 `forward_accel_min`。要求 `0 ≤ forward_accel_min ≤ accel_max`；零预留不改变速度门槛。前向需求最多 A，侧向使用 `sqrt(A²-reserve²)`，前向使用剩余额度。其他名义律保持原模长限幅。
2. `static_constraints.StaticSelector`：FOV 开启时，在名义检查、SLSQP 约束及候选复核中共同加入 `A-||a|| ≥ 0`。固定航向，不新增推力/倾角约束，不在求解后缩放候选。
3. `acceleration_tracking.AccelerationTracking.propose()`：PI 开启时保留补偿、积分限幅、倾角/推力包线恢复及抗饱和，最终模长使用公共 A。PI 后再次验证适用的 FOV。
4. FOV 路径：开启时先按原名义调用 `StaticSelector.select`；仅当原始名义映射无效且其他输入（含实际可见性）有效时，用 `limit_command(raw)` 生成投影种子重试一次。两次调用共享同一绝对 deadline，重试的优化目标是投影种子；`nominal_feasible/nominal_checks` 始终描述原始名义，种子检查单列 `execution_seed_*`。FOV 关闭时不做此重试。
5. **最终执行门（始终，tracking/preview）**：调用现有 `acceleration_tracking.limit_command()`。候选可行时仅做 float32 归一；不可行时沿 hover→request 射线径向缩放，保留名义侧向/前向比例，但不重新分配，也不保证最终执行量仍“侧向最大化”。发布前用完整物理包络复核 wire 三分量；FOV 开启时再用 `verify(..., check_accel_budget=False)` 复核视场，失败进入既有 holding。`projected` 不把普通 float32 舍入算作物理投影；零向量 `scale=1`。holding/mapping_wait 不走加速度执行门，`execution_constraints_checked=false`、`execution_validation=null`。
6. 发布成功后才提交 PI 状态及执行遥测。`executed` 证明 ROS 发布确认，不证明 PX4 采纳或飞行效果。

删除 `methods.pn.forward_accel_max` 和 `acceleration_tracking.command_accel_max`；旧字段明确报错并提示使用公共 `accel_max`。历史会话和验证报告保留。原独立上限等于 A 时，分配及 PI 保持原公式；原前向上限小于 A 时，前向需求变化属于预期行为。

## 部署与验证

在工作区根目录执行：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

包内配置修改后重建并重启；外部 `guidance_config:=/绝对路径/guidance.yaml` 修改后重启。核对 install 配置及新会话 `guidance.resolved.yaml`：仅公共上限，预留不大于 A，PI/FOV 开关符合预期。求解阶段诊断 `accel_budget` 为预算余量，最终 FOV 复核不包含此项。仿真采样、ROS 接收、界面刷新频率不同，本次未修改频率。

数学测试覆盖速度门槛、接近速度、零/全预算预留、侧向饱和和 FOV/预算交集；消息测试覆盖四种开关组合、PI 后失视、float32 边界及量化预算舍入不触发保持。未解锁启动仅证明运行与配置链路。飞行闭环需另行固定工况比较首次接近最短距离、失视及推力/倾角饱和，记录仿真时间及墙钟时间。

验证日志集中在工作区 `log/unified_accel_20261103/`，仅用于复现；源码和本文为需保留内容。本轮不提交、不推送。
