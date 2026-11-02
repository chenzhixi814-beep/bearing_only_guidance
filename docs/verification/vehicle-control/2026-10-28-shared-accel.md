> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PN 统一使用公共加速度上限

删除 `methods.pn_truth.legacy_accel_max` 和 `methods.pn_los.legacy_accel_max`。所有方法仅使用 `guidance.yaml` 顶层 `accel_max`，单位 m/s²，表示 NED 加速度指令的欧氏模长上限；模长不依赖坐标系。旧字段会报错，需从外部实验 YAML 删除。旧数值 CLI 参数仍拒绝，并指向公共 `accel_max`。

当前 PN 公式保持 `gain * max(Vc, 0) * u_dot + legacy_forward_accel * u`，合成后按公共上限整体缩放。在线真值/LOS、筛选名义指令、离线分析及诊断统一使用同一额度；固定前向参数不变。当前公共上限为 60，真值 PN 额度不变，LOS PN 从原有独立 20 提升到 60，飞行表现未经验证。历史试验与归档配置保留原貌，不能直接作为新配置使用。

## 生效与验证

源码修改后按项目 README 在工作区重建，source install/setup.bash，再重启启动会话；已有会话不会热更新。构建成功，安装配置经生产加载器解析后，pn_truth 与 pn_los 对象均读取公共 60，方法配置均无旧字段。检查过程中未启动 SITL、未解锁，也未停止任何用户会话。

验证覆盖数学公式、制导对象、配置传递与安装内容，不覆盖 ROS 消息运行、未解锁启动或飞行闭环。重启后应检查新会话 `guidance.resolved.yaml` 顶层额度和方法字段，以及 `/sim/guidance/constraints` 中 PN `pn_allocation.accel_max` 是否等于公共值。

日志保存在 artifacts/2026-10-28-shared-accel/（`artifacts/2026-10-28-shared-accel/`；原始产物已清理，仅保留报告），用于复现验证；不是飞行评价数据。构建和测试沿用项目 ROS 系统 Python 工具链，无新增依赖。
