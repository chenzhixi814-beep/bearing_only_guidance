> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 本轮验证产物

结论、运行方式和边界见 [验证文档](2026-10-29-offboard-feedback.md)。

- `latest-session-*`、顶层 PX4/vehicle/launch 快照：只读保留的用户最近历史会话；不是本轮试验。
- `baseline-5-guidance.yaml`：旧 5 m/s² 配置，不能混入 20 m/s² 对照。
- `unarmed-final/` 与 `unarmed-validation.json`：最终未解锁消息及干净退出证据。`unarmed-camera-shutdown/` 是相机 Bridge 退出异常的早期记录。
- `tracking-20/`、`bypass-20/`、`tracking-20-repeat/`：本轮基线、enabled 对照与重复验证。
- `cutoff-5/`、`cutoff-5-ki-1/`、`pn-gain-3/`、`forward-10/`、`forward-10-repeat/`：明确单变量试验。可运行的候选为顶层 `forward-10-guidance.yaml`，默认项目配置未改。
- `tuning-results.json`：全部飞行的完整窗口和首次接近窗口指标；`report_tuning.py` 可复算并核对配置、退出与安装身份。
- `audit_feedback.py` / `feedback-pairing*.json`：ULog 原始比力重建与 JSON 滤波反馈按采样时间对比真值。
- `audit_ulog.py` / `*-ulog-summary.json`：PX4 模式门控后的姿态、推力和分配统计；ULog 路径与哈希可追溯。
- `quadratic-drag*.json*`：恒定参考下的简化平动模型。重跑使用包内 `scripts/audit_acceleration_drag.py`，不是飞行数据。
- `build.log`、`focused-tests.log`、`colcon-test*.log`、`installed-identity.json`：验证证据；`regression-tests.log` 为前期完整 pytest，不替代最终 colcon。

原始 `ros/` 含生成模型、PX4 rootfs 和 ULog，体积较大，仅供复现；本轮未清理。源码修改与这些临时运行产物分开。所有脚本使用项目现有 ROS Python 工具链，未安装或升级依赖。
