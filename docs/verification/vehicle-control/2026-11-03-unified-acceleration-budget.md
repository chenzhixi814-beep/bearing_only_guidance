# 公共加速度预算验证（2026-11-03）

本轮在现有 checkout 修改，保留既有未提交工作，未提交、未推送。历史报告和会话未修改。入口与运行方法见 [设计说明](../../history/2026-11-08-retired-unified_acceleration_budget.md)。

## 配置与行为

源码、安装配置、新会话 resolved 配置均核对：`accel_max=100` m/s²、`forward_accel_min=5` m/s²、`startup_speed=2` m/s，PI=false、FOV=false，均保持本轮开始时数值。删除原前向独立上限 30 和 PI 最终独立上限 100。前向需求现在最多可取公共 100，因此较旧配置可能增加；本次没有调参。两种旧上限等于公共值时的 PN/PI 数值回归已覆盖。

旧字段拒绝并提示迁移。安装文件路径为工作区 `install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/config/guidance.yaml`。运行核对日志为 `log/unified_accel_20261103/config-runtime.log` 和 `runtime-evidence.json`。

## 验证层级

| 层级 | 结果及边界 |
|---|---|
| 数学 | 覆盖起步门槛两侧、接近速度不足/充足、预留零/等于总预算、侧向饱和；FOV 与球形预算共同可行/不可行；统一容差边界 |
| ROS 消息及控制逻辑 | PI/FOV 四组合均检查有效 float32 加速度；PI 后失视、越界候选、仅量化造成越界时保持位置，不发送失败加速度；位置保持 NaN 字段不作为有效加速度 |
| 构建和安装 | `colcon build --packages-up-to bearing_only_guidance_sim` 成功，源/安装/新会话配置契约一致 |
| 包级测试 | `colcon test --packages-select bearing_only_guidance_sim` 后修正旧契约断言并重跑受影响测试；最终 `colcon test-result --verbose` 为零错误、零失败，68 skipped（含 opt-in 集成） |
| 未解锁启动 | 使用 world=default、无 GUI/QGC/Bridge，独立 ROS domain 185、Gazebo partition；收到真值、制导诊断、VehicleStatus，arming_state=DISARMED，ready=true、state=preview |
| 飞行闭环 | 未执行，未验收实际加速度、首次接近最短距离、失视及推力/倾角饱和 |

测试使用项目既定 ROS Python/colcon 环境，没有安装依赖或创建新 Python 环境。日志集中于工作区 `log/unified_accel_20261103/`；保留用于复现，未清理用户数据。采样/接收/界面刷新频率未改变。

## 启停限制

启动日志出现无 GCS 的预检提示（本轮显式关闭 QGC），未发送解锁或 Offboard 切换。通过 SIGINT 结束本轮启动会话后，相机 `ros_gz_bridge/parameter_bridge` 退出码 -11，日志标记 SHUTDOWN ERROR。因此仅确认未解锁启动和运行证据，不声称退出链路完全正常；此异常未在本次加速度预算任务中定位或修复。详见 `startup.log` 和会话 `session-status.json`。

公共指令上限不等于机体能力。float32 量化后超过 `1e-7` 容差也可能触发 holding；不会在 FOV 求解后再缩放候选。后续飞行应在固定工况记录配置快照、仿真时间及墙钟时间，独立评价效果。
