> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 两种目标统一制导验收

目标和算法独立选择；启动器向制导传递公共 targets.resolved.yaml。计算类默认 target_point 兼容直接调用。PN 和 LOS 角速率诊断均读取选中目标，同一快照中完整相对速度用于 PN。速度控制仍仅用 seeker 和 PX4 估计。

保留当前 targets.yaml 的位置、速度、波长及算法默认值。旧配置测试的起点预期由 500 更新为当前 200 m，没有改配置。

- ROS Lyrical colcon build：3 个包成功。
- ament：254 tests，0 errors，0 failures，24 skipped（包含可选仿真测试）。
- 独立启用 test_sitl_acceptance.py -k guidance_session：6 passed，4 deselected，106.20 s。
- 六个会话为 target_point、target_drone straight、target_drone sine 各配 velocity_los / pn_truth。
- 均达到会话 READY、制导 ready，发布有限速度/加速度预览与心跳；未解锁、未切模式、未发布轨迹，退出后分区内无残留进程。
- 自动计算测试覆盖四组合的 armed/Offboard 门控、切出、故障锁定、重新准备；双目标字段同时有效时的选择、选中目标失效/非有限、未选目标无效；运动目标相对速度、共同速度平移不变性、速度控制不依赖真值速度。PN 测试不提供 seeker 输入。

关闭结果有已保留的异常：六组 camera ros_gz_bridge 均在关闭阶段返回 -11；sine + velocity_los 的 sim_seeker 返回 1、PX4 返回 2。session 最终状态均为 stopped，进程清理通过，但这些结果不表示所有组件干净退出。本轮未扩展修改相机桥或 PX4 关闭流程。

会话摘要与退出记录（`artifacts/2026-10-24-guidance-targets.json`；原始产物已清理，仅保留报告） 包含各组件退出码和本机原始日志路径。

本轮只验收接口和控制链路兼容，不承诺实际拦截成功；没有自动解锁、起飞、切模式或调整主机速度。
