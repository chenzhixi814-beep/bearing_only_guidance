# EKF 参考时刻真值平移修复验收

## 实现

X500 仅发布 `/sim/truth/x500_0/state`，其位置为当前物理真值减去 EKF 参考建立时刻对应的物理真值位置。删除 `state_spawn_relative`；世界坐标原始状态保留在 `/sim/truth/snapshot.x500`。两个目标的 `state` 保持世界原点。

PX4 仅提供有效参考标志与原始 `ref_timestamp`，不使用估计位置、参考经纬高计算平移。在当前 Gazebo lockstep 配置下，原始 HRT 与 Gazebo 仿真时间同步，DDS 不调整 `ref_timestamp`。通过最多 3000 个真值样本的历史查找并插值，括区最大 40 ms；缺失历史不回退到首帧或外推。平移量确定后固定，参考变化后停发并要求重启。

`ref_timestamp` 是水平参考建立时间，本阶段仍要求初始化期间机体静止；不将其宣称为独立的高度初始化时间戳。估计误差不通过曲线拟合或估计值归零来消除。

## 验证

- `test_sim_truth.py` 与 `test_plotting_probe.py`：21 项通过。覆盖出生后下落再建立参考、DDS 延迟、历史插值、缺失/过大括区拒绝、新时间段重建、参考变化停发、输入数据不变及 PJ/CDR 帧检查。
- 工作区 `colcon build --packages-select bearing_only_guidance_sim` 成功。
- 启动实际 Baylands SITL，关闭 GUI、QGC 和 Bridge。采集器先于会话启动，读取聚合快照、补偿 state 和 PX4 局部参考。
- 会话达到 `[READY]`，共记录 557 条世界快照、250 条补偿状态；250 对相同采样时间的世界/补偿样本用于检查固定平移。
- 参考时间为 `2.336000 s`，独立地从采集到的真值括区重算原点：`(-0.0007039519713914003, 0.007568937115024765, -0.1410381161431689) m`。与实际发布使用的原点逐轴一致，检查差值为 0；发布期间平移量变化为 0。
- 最后一个静止补偿样本的位置约为 `(-0.0000021, 0.0000118, 0.0000041) m`。这说明采用了初始化参考时刻的真实位置，不代表 PX4 估计误差必须为零。
- ROS 图中不存在 `/sim/truth/x500_0/state_spawn_relative`。
- 验证后发出 SIGINT，launch 返回 0，会话正常关闭。

原始记录：[ekf-reference-origin-fix.json](artifacts/2026-10-18-ekf-reference-origin-fix.json)。本次没有启动 PJ 桌面；绑定通过 XML 检查，Bridge CDR 检查通过包内探针用例。本次未验收飞行过程的精确时间误差。
