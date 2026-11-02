> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 公共目标接口与 PlotJuggler 布局修复

## 问题与修改

单目标会话只生成红球或靶机。原布局的 target_distance 强制依赖 `/sim/evaluation/target_point/relative_position`，靶机场景没有该话题，PJ 因变换恢复失败而拒绝应用布局。原 q_beta_deg/q_alpha_deg 变换也强制要求 seeker，即使只是观察基础仿真数据，关闭 seeker 仍会导致恢复失败。

`sim_truth` 现在发布当前选中目标的公共接口：

| 话题 | 含义 |
|---|---|
| `/sim/truth/target/state` | 同一快照中的选中目标 EntityState，世界 NED 原点 |
| `/sim/evaluation/target/relative_position` | 选中目标减主机，双方取自同一世界真值快照，保留快照 Header |

公共目标状态只要求目标有效；相对位置要求主机与目标都有效。没有使用 EKF 补偿后的主机坐标混算。只发布公共 target 接口，移除两个模型名的状态别名和旧红球评估别名，不增加运动或真值生产者。快照消息结构、控制输入与目标选择规则没有改变。

两个 PJ 布局统一使用公共目标接口，`target_pos&vel` 六个图分别绑定 NED 三轴速度和位置；距离仍在 PJ 计算。测角页直接显示原始 rad，去掉强制依赖可选 seeker 的角度换算。主机姿态页仍为 deg。抓流探针也改为检查主机与公共目标两路真值。

## 验证

- ROS Lyrical/ament 构建通过。
- 移除旧别名后最终快速测试汇总 248 项，0 错误、0 失败，18 项重型验收默认跳过。
- 两种目标分别通过独立 ROS domain 的真实消息传输测试；只存在选中目标时，公共状态与相对位置均能发布，两个旧模型状态及红球评估发布器数量均为 0。
- 聚焦回归验证相对坐标没有混用 EKF 原点，目标/主机失效时正确停发，并检查两个布局不再依赖模型专属目标接口。
- 实际 PJ CLI 恢复：旧布局对公共目标、无 seeker 的离线 MCAP 返回 1，诊断复现 target_distance 与角度变换输入缺失；新基础布局与相机布局在 seeker 有/无两种情况下均返回 0，没有 transform-restore-failed。

离线 MCAP 包含主机姿态、主机真值、公共目标与相对位置数据；有 seeker 的版本额外包含 BearingObservation。只在临时测试布局中移除 Foxglove 数据源限定并加入 MCAP 来源，生产布局保留原 `[stream] Foxglove Bridge` 绑定。未提供的相机/制导/IMU 曲线出现未绑定警告并留空，不再使变换恢复失败。这些测试不等于实际桌面所有曲线及图像的视觉验收。

结果数据（`artifacts/2026-10-24-unified-target-layout.json`；原始产物已清理，仅保留报告）。测试没有停止用户正在运行的会话；本轮未再次启动完整 PX4 SITL。改动保持未提交。

## 使用方式

已运行的 sim_truth 不会热更新。重新启动仿真后，在 PJ 停止旧数据源、清空旧数据集，再重新连接 Foxglove Bridge，选择公共目标状态、公共相对位置、主机真值与估计姿态，再加载仓库中的 `plotjuggler/IMU_Data_camera_up.pj4.xml`。切换目标继续使用同一文件。未开启 seeker/guidance 时相应页面可以留空。
