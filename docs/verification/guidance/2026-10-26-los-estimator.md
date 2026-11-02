> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# LOS 估计器与五种加速度制导验证

本次实现独立 `los_estimator`、`LosEstimate` 接口，以及 `pursuit_los`、`pn_los`。保留三种真值方法，默认仍为 `pn_truth`；五种方法共用加速度筛选、保持及发布确认链路。`velocity_los`、速度预览和专用手动抓流工具已删除。未执行 Git 提交。

证据目录：2026-10-26-los-estimator（`artifacts/2026-10-26-los-estimator/README.md`；原始产物已清理，仅保留报告）。运行入口和新鲜度/有效标志契约见[包 README](../../../bearing_only_guidance_sim/README.md)。

## 单元与接口

按仓库命令完成 colcon build、colcon test 和 colcon test-result。结果为 **555 tests，0 errors，0 failures，57 skipped**；跳过项为显式启用的完整 Gazebo/PX4 集成场景。单独启用的节点退出策略测试为 **2 passed**。日志见证据目录的 `colcon-*.txt` 与 `lifecycle-pytest.txt`。

已覆盖：

- 相机安装解耦、SLERP、不外推、未来右括点等待、旧结果有效期及 100 ms 等待预算。
- 第一帧初始化、第二帧实际间隔角差、非均匀采样、标准 α–β 更新、方位跨 ±π、重复旧观测、竖直退化、失视与间隔重初始化。
- 合成同坐标系数据中的 u_dot 有限差分与正交性；PN 符号、非正接近速度仍保留前向项、整体限幅与真值公式回归。
- 观测时刻速度用于 pn_los，当前速度用于 pursuit_los 阻尼及公共约束；估计器发布、观测、当前位置/速度、模式和轨迹间隔超时。
- 普通失视/等待不锁定并自动恢复；RESET、无效输入和超时接管锁定；保持位置过期禁止发布；PX4 航向重置也锁定。
- LOS 节点和 LOS 制导节点的订阅隔离；固定 LOS/PX4 输入时改变评估真值不改变控制输出；消息实际序列化、预检注册、独立配置 schema、参数初值对照及 JSON null。

没有把 `local_ned` 与 `gazebo_world_ned` 的角速率直接相减。解析精度仅由已知同坐标系合成数据验收，SITL 曲线不用于未标定的定量精度结论。

## 实际闭环飞行

独占 default 世界，固定目标 ENU `(60, 0, 60)` m，相机 45°；无 QGC、GUI 或图像桥。SITL 真值系统保持运行，继续生成测角和 /clock。每个试飞使用独立会话 rootfs。启动初期 PX4 reset 与缺流状态仅等待，准备完成后才解锁和起飞；约 10 m 高度切入 Offboard，随后观察约 5 秒仿真时间。

| 场景 | 实际结果 |
|---|---|
| pursuit_los，约束关闭 | 268 个 tracking 发布状态，接管期间无 fault；会话干净关闭 |
| pn_los，约束关闭 | 268 个 tracking 发布状态，接管期间无 fault；会话干净关闭 |
| pursuit_los，约束开启、失视恢复 | 最终复跑 277 个 tracking、61 个 holding 发布状态；目标移出视场后保持，移回后自动恢复，无 fault |
| pn_truth 回归 | 268 个 tracking 发布状态，接管期间无 fault；会话干净关闭 |

最终失视场景的状态时间为：tracking 18.460 s → holding（target lost）18.940 s → tracking 20.240 s。证据为 `final-loss-recovery/result.json`，不是跨坐标系精度评估。退出前请求降落，然后 Ctrl+C 关闭整个会话；本次不声称验收了完整着陆过程。

首次试跑中目标不在相机视场内，并因无 GCS 且默认失联策略要求链路而未解锁，记录在 `initial-startup/`。后续闭环工具仅在独立测试会话设置 `COM_RC_IN_MODE=4`、`NAV_DLL_ACT=0`，用于无遥控器/GCS 的自动冒烟；项目启动默认配置未改变。映射参数和实际方法配置随各会话归档，初始 LOS 控制参数与对应真值版本一致，允许后续独立调整。

真实退出策略也已验证：pn_los 必需处理节点被终止时会话失败；pn_truth 旁路处理节点被终止时仅报告 DEGRADED，会话继续运行。

## 未验证项

未运行全部目标运动/方法/约束组合的慢矩阵，未做长时间拦截、完整着陆、真实测角噪声/异常值鲁棒性或 PlotJuggler 桌面视觉验收。消息与布局契约已验证。首版滤波没有跳变门限、滞回或收敛判据；pn_los 的接近速度为本机速度点乘视线的近似，不是目标相对速度估计。没有实机时间/旋转标定，因此不报告 SITL LOS 定量精度。
