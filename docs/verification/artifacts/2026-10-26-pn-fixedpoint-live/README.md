# 固定点旧版 PN 在线基线

只读采集运行中的 `target_point` / `pn_truth` 会话。开始采集时飞行已经进行约 10 分钟；没有重置初始条件、发布控制指令或改变模式。准确会话路径见 `session_path.txt`。`guidance.resolved.yaml`、`targets.resolved.yaml`、`launch.resolved.json`、`px4_parameters.actual.tsv` 保存当次配置和 PX4 参数读回；`installed_code.sha256` 保存运行安装版的两个关键代码文件哈希。

`rosbag/` 录制约 44.6 秒，包括同步目标/主机真值、制导诊断和状态、加速度预览、PX4 接收的轨迹设定值、飞控位置/姿态及控制模式。`bag_summary.json` 仅统计诊断中的 `executed.interface=tracking` 样本，使用真值距离和速度；`constraints.jsonl` 与其摘要是独立的、到 10 米处停止的短段采集。

这段数据的 2182 个执行样本覆盖 43.62 秒仿真时间，最近真值距离约 0.0187 米，7 次进入 1 米邻域。它可作为旧版飞行的观察基线；之后新版试验需要核对目标、参数、PX4 模型与接管状态，并记录不同初始状态的限制，不能直接把两段闭环轨迹当作受控 A/B。

归档说明：原始 rosbag 临时录制已在仓库清理时移至本地回收站；本目录保留统计摘要、配置与独立采样记录，无法从仓库重放原始录制。
