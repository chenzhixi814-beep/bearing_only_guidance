> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 新版 PN 重新启用

> 后续状态：固定点试飞出现近圆绕行，已按用户意向暂时停用新版，在线与离线重新使用旧版 `acceleration_legacy()`。本页其余内容记录当时的切换与未解锁验证，不代表当前运行配置。

按用户要求，在线 `truth_tick()`、离线 `static_constraints.nominal()` 和 `analyze_static_guidance.py` 已切回 `pn_math.acceleration()`。`acceleration_legacy()` 保留供历史公式对照；YAML 中 `legacy_*` 参数仍保存，但不参与当前 PN 指令。旧 CLI 参数继续明确拒绝。

新版名义指令按侧向优先、前向余量分配；`/sim/guidance/constraints` 的 PN `saturation_ratio=null`，`pn_allocation` 记录分配分量，`allocation_limited` 表示需求被额度削减。`unsaturated`、`nominal`、`selected`、`executed` 阶段与 Offboard 门控保持。当前配置仍为 `closing_speed=10`、`closing_speed_gain=1`、`forward_accel_max=20`、`forward_accel_min=2`、`startup_speed=2`、`gain=3`；公共 `accel_max=30`、`enable_fov_constraints=false`。这些数值尚未完成飞行调参。

四个电机 `motorConstant` 已恢复为 `8.54858e-06`，启动时标定的悬停推力约 `0.592026`。源码 YAML 的悬停推力注释和静态分析默认值已与此模型对齐。与 旧版固定点在线基线（`artifacts/2026-10-26-pn-fixedpoint-live/README.md`；原始产物已清理，仅保留报告）比较时，须核对初始位置与速度、模型、目标及参数；那次基线从飞行中途开始采集。

验证：聚焦回归 `269 passed`；`colcon build --packages-up-to bearing_only_guidance_sim` 通过；`colcon test --packages-select bearing_only_guidance_sim` 与 `colcon test-result` 报告 516 tests、0 failures、46 skipped；固定点 PN 的视场筛选开/关两种未解锁 SITL 均通过（2 passed）。构建后的安装目录与源码 PN、在线制导及 YAML 内容逐字一致。未进行新的解锁飞行或空中响应验收。
