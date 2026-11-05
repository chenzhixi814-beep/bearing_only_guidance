# 仅 FOV 筛选的运行与诊断

参数单位、参考点、公式和代码入口见 [设计说明](../design/static_fov_guidance.md)。
保持三个独立开关、配置优先级和默认值；`enable_fov_constraints` 只控制 FOV 筛选。
修改源码包 YAML 后，从工作空间构建，再在新终端 source install/setup.bash 并按原方式启动：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

外部 `guidance_config:=/绝对路径/guidance.yaml` 只需重启，并核对会话 `guidance.resolved.yaml`。
PI 开启时，原配置校验仍要求 `command_accel_max >= accel_max`；不满足时会拒绝加载。
由用户根据实验目标选择相容参数，不能以绕过校验代替调参。

| 输入 | FOV 开启 | FOV 关闭 |
|---|---|---|
| seeker 有效 | 完整 FOV 筛选，PI 后复核 | 直接绕过 FOV |
| seeker 失锁 | 保持，恢复后恢复制导 | 保持，恢复后恢复制导 |
| 真值有效、可见或不可见 | 始终完整筛选；失败保持 | 直接绕过 FOV |

真值缺失、非法输入、反馈故障、时间重置沿用原处理。没有非 FOV 重试或上一指令后备。
实际失视不会单独清空真值制导；筛选失败造成的真正保持仍按原规则重置 PI。

在 `/sim/guidance/constraints` JSON 与 PJ 中核对：

- `actual_visible/actual_loss`：实际 seeker 几何可见性。
- `fov_applied`：本周期是否启用完整 FOV；不再有 `fov_fallback_reason`。
- `nominal_fov_residuals`、`residuals`：名义及最终 FOV 余量。
- `acceleration_deviation`：最终指令相对名义的差模长，m/s²。
- `solver_converged`：求解器收敛，未调用为 null；可行未收敛单独标记。
- `final_validation`、`reason`、`execution_reason`：最终验证与保持原因。
- `execution`、`execution_constraints_checked`、`execution_validation`：tracking/preview 的始终生效执行门（未饱和映射/倾角/推力/accel_max/float32）；holding/mapping_wait 不适用时为 false/null。`execution.projected` 不含普通 float32 舍入。
- `guidance_reference`、`selected`、`executed`：PJ 蓝线仍是 `guidance_reference`（筛选后/PI 前），`selected` 是最终 float32 候选，`executed` 只有实际成功发布后才填写；PI commit 也只在发布确认后执行。

图像标注保持原 seeker 内绿、外红；黄色框、字号和快照匹配规则不变。
图像颜色不表示估计器已恢复锁定。仿真采样、接收和界面刷新频率是不同量，不能互相替代。

本阶段验收仅到静态数学、消息与构建。没有自动飞行、停止已有会话或 PJ 新会话验收。
后续由用户结束旧会话后重启，对比解析配置与实际 PX4 映射参数；固定工况记录仿真时间、
墙钟时间、首次接近最短距离、失视及推力／倾角饱和。测试通过不代表持续可见或闭环效果。

本次构建、测试、安装审计及红绿示例见 [验证记录](../verification/camera-fov/2026-11-01-fov-only.md)。
