> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-25 三类制导与即时视场约束验证

> 本页是位置保持改动前的历史验证；当前行为与本轮结果见 [可见执行与位置保持验证](../camera-fov/2026-10-25-visibility-hold.md)。旧离线结果不代表当前速度前向约束和执行历史。

## 交付与 GitHub 基线

功能修改前，按要求将已有仿真源码、配置、测试和文档提交并推送 `origin/main`，完整哈希为 `27c23a4ad5b8a10ed8636c454335cc36b5f7e73b`；`git rev-parse HEAD` 与 `git ls-remote origin refs/heads/main` 核对一致。`structure/` 下模型、备份和网格未提交。之后功能改动保持未提交，不创建 worktree。

已实现统一零杆臂针孔相机、有限矩形视场 seeker、三类同步真值加速度制导、四维 SLSQP 即时选择器、off/static_preview/static_filter 三模式、静态扫描/离线对照、只读人工试验记录器和设计/操作文档。实现与边界见 [设计说明](../../history/2026-11-08-retired-static_fov_guidance.md)。未添加预测窗口、姿态过渡模型、延迟补偿或纯方位状态估计。

## 构建与数学回归

从 `/home/lazzzy/Projects/ros2_ws` source ROS 2 Lyrical 后执行项目规定的 colcon build，3 个包构建成功。source install/setup.bash 后执行 pytest：**301 passed、54 skipped**。跳过项为需要显式启用的 Gazebo/SITL 等集成测试，不是宣称全部自动飞行测试通过。

`colcon test --packages-select bearing_only_guidance_sim` 与 `colcon test-result --verbose`：**372 tests、0 errors、0 failures、54 skipped**。CTest 与 pytest 的计数口径不同，不能相加。证据为 构建记录（`artifacts/2026-10-25-static-guidance/build.txt`；原始产物已清理，仅保留报告）、ament 日志（`artifacts/2026-10-25-static-guidance/ament-log.txt`；原始产物已清理，仅保留报告）、汇总（`artifacts/2026-10-25-static-guidance/ament-result.txt`；原始产物已清理，仅保留报告）、pytest（`artifacts/2026-10-25-static-guidance/unit-pytest.txt`；原始产物已清理，仅保留报告）。

新增 40 项聚焦测试覆盖 4 种安装角 × 3 组分辨率/宽高比/水平视场、像素投影与内参校验、精确图像/裕量边界、后方目标、无效配置、零杆臂限制、PX4 耦合/解耦映射、竖直视线、三类名义公式、无需居中即可修正的候选、当前速度/变化约束、异常/假成功/迟到求解、上一指令重新验证、非有限指令拒绝、同步未来样本整体延后、未解锁和接管门控。已有 PN 和速度接口回归仍通过。

## 未解锁 SITL

`GUIDANCE_SITL_TEST=1 pytest test_sitl_acceptance.py -k guidance_session`：**30 个独立会话通过**。三个真值方法 × 三个约束模式 × 红球/straight/sine 为 27 会话，另加三场景 velocity_los 基线。靶机使用现有默认 10 m/s；无 GUI/QGC/Foxglove，开启相机和 seeker，world=default。所有会话未解锁、不起飞、不切模式，验证相机监控 READY、有限预览、适用心跳、零 PX4 轨迹发布、Ctrl+C 有界停止和无会话残留后代。详见 完整会话结果（`artifacts/2026-10-25-static-guidance/unarmed-matrix.json`；原始产物已清理，仅保留报告）、汇总（`artifacts/2026-10-25-static-guidance/unarmed-matrix-summary.json`；原始产物已清理，仅保留报告）、pytest（`artifacts/2026-10-25-static-guidance/unarmed-matrix-pytest.txt`；原始产物已清理，仅保留报告）。

27 个加速度会话均达到制导 ready。三个 velocity_los 会话的默认初始几何不满足有限视场，因此没有制导 ready；不再把图像外理想测角当作可用输入。这是有限视场后的预期变化，人工飞行时需先使目标进入画面。

最终快照缓存/诊断、数值边界与会话 PX4 rootfs 隔离完成后，再做 4 个会话复测：

| 方法 | 模式 | 目标 | 诊断样本 | 最大计算周期 ms | PX4 轨迹 |
|---|---|---|---:|---:|---:|
| pursuit_truth | static_preview | 红球 | 61 | 18.414 | 0 |
| pn_truth | static_filter | straight | 84 | 0.701 | 0 |
| parallel_truth | static_filter | sine | 64 | 6.362 | 0 |
| velocity_los | off | straight | 不适用 | 不适用 | 0 |

复测同时检查心跳控制标志、JSON 诊断的真值来源/方法/模式/会话标识及筛选结果可行性。见 最终结果（`artifacts/2026-10-25-static-guidance/final-unarmed.json`；原始产物已清理，仅保留报告） 和 pytest（`artifacts/2026-10-25-static-guidance/final-unarmed-pytest.txt`；原始产物已清理，仅保留报告）。解析相机（`artifacts/2026-10-25-static-guidance/camera.resolved.yaml`；原始产物已清理，仅保留报告）、能力配置（`artifacts/2026-10-25-static-guidance/guidance.resolved.yaml`；原始产物已清理，仅保留报告）、启动配置（`artifacts/2026-10-25-static-guidance/launch.resolved.json`；原始产物已清理，仅保留报告） 和 PX4 会话脚本（`artifacts/2026-10-25-static-guidance/px4_guidance_startup.sh`；原始产物已清理，仅保留报告） 已归档。

**退出限制：**30 会话中 28 次、最终 4 次复测均出现 camera ros_gz_bridge 在关闭时退出 -11。所有其他组件和后代回收检查通过；只有 2/30 会话 clean_shutdown=true。此为 [此前已记录的系统依赖问题](../simulation-runtime/2026-10-24-shutdown.md)，本轮没有修改系统库或隐去异常。不能把这些结果表述为全部干净退出。

## 静态可行域与离线对照

运行 `scripts/analyze_static_guidance.py --output ...`，先扫描静态几何，再运行选择器/理想加速度积分对照。数据见 静态切片 CSV（`artifacts/2026-10-25-static-guidance/static_scan.csv`；原始产物已清理，仅保留报告）、完整 JSON（`artifacts/2026-10-25-static-guidance/comparison.json`；原始产物已清理，仅保留报告）、30 组详细对照表（`artifacts/2026-10-25-static-guidance/comparison.md`；原始产物已清理，仅保留报告）。

静态扫描为 169 个 LOS 方向、每方向 121 个 aN/aE 网格点，共 20,449 候选；固定 aD=0、yaw=0 的切片中 4,504 点可行。四维选择器找到可行候选的 LOS 为 156/169；该搜索允许改变 yaw/aD，不能直接与固定切片的覆盖率等同，也不能把局部搜索失败视为全域无解证明。扫描选择器最大耗时 18.102 ms，无超过 20 ms 的调用。

离线比较统一初态 NED (0,0,-10)、速度零，目标 ENU (200,0,50)，guidance_speed=10、相同能力限制；静止点及 straight/sine 的 10/20 m/s 各比较三方法的 off/static_filter，共 30 组。评估阈值为距离 10 m 或 120 s。模型假设加速度立即执行、姿态立即到达 PX4 期望值，**不是 PX4 闭环结果**。

在这组理想模型中，15 个 static_filter 组合中 13 个达到 10 m 阈值；pursuit_truth/straight/20 m/s 和 pn_truth/sine/20 m/s 未找到可继续执行的可行候选，按规则终止，最近距离分别约 18.16 m 和 14.75 m。static_filter 已执行候选的期望姿态无图像外失视；裕量最小值接近零，存在数值容差内的微小负值。无约束方法在多个动态场景出现期望姿态失视。不能据此推断实际姿态过渡连续可见，或给三种方法作一般性能排名。

本次离线比较选择器最大 18.143 ms、超过 20 ms 的调用为 0；最终未解锁 SITL 整周期最大 18.414 ms。开发初期 20 ms 求解预算曾使复核后的耗时略超过 20 ms，因此改为 18 ms，为复核和诊断留余量。普通 Python/SLSQP 和 OS 调度仍不提供硬实时保证；求解耗时也会改变后备指令轨迹，重跑的退出时刻可能不同。

## 待人工接管完成的验证

本轮遵守人工接管约束，没有自动解锁、起飞或切换模式。实际 PX4 闭环的三方法 × off/static_filter × 静止点/straight/sine（10/20 m/s）对照仍待用户人工执行。使用包 README 中的只读 `record_guidance_comparison.py` 记录 `/sim/guidance/constraints`，得到实际/期望像素裕量、实际失视、接近效果、修正、名义饱和和耗时；记录器以 10 m、120 s、门控丢失或会话变更结束统计，不控制飞行器。评估结束仍需人工切出 Offboard。

尚未验证 GUI/QGC 可视操作、带裕量视场在实际姿态过渡中持续成立、非默认相机配置的完整 Gazebo 实飞，以及 50 Hz 的硬截止保证。参数化数学/内参测试不替代这些飞行验证。
