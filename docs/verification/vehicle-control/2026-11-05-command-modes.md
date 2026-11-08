# command_mode 实现及验证（2026-11-05）

实现与运行见[模式说明](../../design/command_modes.md)。源码改动未提交、未推送；生产默认仍为 acceleration。

## 自动检查及安装配置

按工作区既有 ROS 2 Lyrical / colcon 流程构建成功，未安装新依赖或迁移 Python 工具链。完整 `colcon test-result --verbose`：992 tests、0 errors、0 failures、68 skipped（既有 opt-in 等条件）。随后补充同一节点测试中的未解锁 Offboard、实际姿态超过 100 ms 仍正常 tracking 断言，重跑两个注册 attitude 测试套件通过，共 33 个 pytest 用例。

覆盖配置缺省/枚举/互斥及 resolved 重载、全姿态数学与推力限幅、退化回退、preview/armed 门、旧执行包线绕过、holding/重捕获/锁存、发送失败/顺序/重复物理时间、模式对应分析话题。既有加速度、PI、mapping 与配置测试同时通过。

[完整构建日志](../../../data/command-mode-verification/checks/command-mode-build.log)、[完整测试日志](../../../data/command-mode-verification/checks/command-mode-test.log)、[完整结果](../../../data/command-mode-verification/checks/command-mode-test-result.log)。最新 focused 日志在同目录 `command-mode-focused.log`。

源码与安装版 guidance_node、attitude_conversion、static_constraints、launch、guidance.yaml 字节一致；新 shell source 后安装配置解析为 acceleration。实际试验会话的 guidance.resolved.yaml 均可重新 load_limits；机体配置原 failure_angle_deg=85 未改动。每轮 guidance / targets / camera 请求对实际 resolved 配置逐项核对通过，其中 `default_method` 按 launch 显式所选 pursuit 核对。

## SITL 工况与结果

所有会话由本轮单独创建，顺序运行，无已有用户会话被停止。探针使用独立 ROS domain 183 和 Gazebo partition。保留原始 ULog、ROS 会话日志、truth/status/constraints JSONL。

|试验|参数与工况|结果|
|---|---|---|
|acceleration 未解锁启动|现有源配置|READY；FD_FAIL_R/P 请求、读回均 85|
|acceleration 低速失锁恢复|pursuit LOS，speed=1 m/s，gain=3/s；相机 tilt=45°、seeker FOV=60°，接管航向 90°；目标 ENU (60,0,60) 移至 (-60,0,60) 后返回|86 tracking、60 holding 样本，无 fault；正常降落解锁；FD=85|
|attitude 低速失锁恢复|相同几何、速度和增益；FOV selector 关闭、PI 关闭|84 tracking、60 holding 样本，无 fault；正常降落解锁；FD=0|
|attitude 超过 90°|pursuit truth，speed=10 m/s、gain=3/s；起飞 30 m，目标 ENU (0,0,-50)，接管航向 90°；tracking 1 s|目标最大 179.960°；tracking 中实际最大 164.797°，接管后 0.364 s 首次实际超过 90°；55 tracking 样本，无 guidance fault。随后 Land 在 60 s **墙钟**预算内未观察到解锁，降落/倒置恢复不通过验收|

acceleration 失锁探针沿用既有行为自动开启 FOV selector；attitude 必须关闭它。因此这些是接口与状态流程 smoke checks，不能作为两种控制接口的同参数性能优劣比较。未测首次接近最短距离，也没有宣称拦截、高速减速或倒置恢复成功。

ULog 实收 OCM 的 (position, acceleration, attitude) 组合：acceleration 为 (0,1,0)/(1,0,0)，attitude 为 (0,0,1)/(1,0,0)。VehicleControlMode 同时确认位置控制开/关；holding 中低速飞机保持在接管附近，重捕获后继续朝目标运动。未依赖不存在的姿态目标 DDS 输出回显。

相对 GuidanceStatus 状态切换时间，最近匹配的 ULog VehicleControlMode 样本偏移如下（仿真时间）：

|模式|首次 tracking|holding|重新 tracking|
|---|---:|---:|---:|
|acceleration|-4 ms|+20 ms|+272 ms|
|attitude|-12 ms|+12 ms|+244 ms|

这些是**采样后的带符号时间差**，不是精确端到端延迟或最坏切换时限。ULog 的 OCM/控制模式采样稀疏，首次模式改变可能早于对应状态采样；重捕获后的精确控制生效时刻尚未用高频同步录包测定。50 Hz 仿真定时器、DDS 接收频率、ULog 采样率和 UI 刷新率不能混为一谈。

## 原始失败及工具限制

1. 首次将 ROS_LOG_DIR 放在 /tmp，触发项目已有跨文件系统日志迁移拒绝；尚未启动飞行。原始目录复制保留在 `data/command-mode-verification/initial-tmp-run/`。
2. 默认相机 tilt=15° 与历史 smoke 目标不匹配，且初始实际航向约 90°，探针默认接管参考为 0°；初始 attitude / inverted 探针未通过接管状态门，未进入 Offboard。这些结果未删除。后续使用明确的几何及 90°航向参考，不放宽门限。
3. 既有 `manual_los_flight.py` 最终只在 `<trial>/ros` 搜索 resolved 文件，而 launch 将它们迁至 `data/sessions/<session>`，所以原始 result.json 对两次低速成功流程仍报告 configuration mismatch。本轮未顺带重构此工具；原始报告不改写，另从日志 `[SESSION DATA]` 路径核对实际快照，完整证据见下文。launch 还会按显式方法选择覆盖 default_method，核对时已计入这一既有行为。
4. 倒置后的降落观察超时是独立未完成项；没有通过调参、关电机或改固件掩盖。

## 保留与复现

需保留：源码、测试、本文及模式说明；`data/command-mode-verification/` 中请求配置、原始试验报告、truth/status/constraints JSONL，以及对应 `data/sessions/` 的 resolved 配置、FD 请求/读回、ULog 和会话日志。数据目录按仓库规则忽略，不会随源码提交。

[证据汇总 JSON](../../../data/command-mode-verification/checks/flight-evidence.json) 包含各试验对应实际会话绝对路径、原始报告、独立配置核对和 ULog 指标。[复现分析脚本](../../../data/command-mode-verification/checks/analyze_commands.py) 仅为本轮验证产物，不属于运行时依赖。

两次低速原始报告：[acceleration](../../../data/command-mode-verification/acceleration-aligned-flight/result.json)、[attitude](../../../data/command-mode-verification/attitude-aligned-flight/result.json)。[倒置报告](../../../data/command-mode-verification/inverted-aligned-flight/result.json) 保留降落超时状态。

完整运行命令保存在各试验 launch.log / launch.resolved.json，复现示例：

```bash
source /opt/ros/lyrical/setup.bash
source /home/lazzzy/Projects/ros2_ws/install/setup.bash
# 使用新的输出目录，且确认无其他 PX4 会话占用资源。
python3 bearing_only_guidance_sim/test/manual_los_flight.py pursuit <new-output> \
  --guidance-config data/command-mode-verification/attitude-aligned-flight/guidance.yaml \
  --camera-config data/command-mode-verification/camera-test.yaml \
  --takeover-heading-deg 90 --loss-recovery --flight-seconds 3
python3 data/command-mode-verification/checks/analyze_commands.py
```

本轮验证到了数学、消息发布、安装/新会话配置、PX4 实收控制模式、低速飞行闭环及实际超过 90°；没有验证倒置后可靠恢复、精确切换延迟或所有制导方法的完整飞行包线。
