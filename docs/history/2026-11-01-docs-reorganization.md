# 文档分类与原始产物清理记录（2026-11-01）

[总阅读入口](../README.md)

## 范围与分类

保留 design、operations、verification、history、references；根目录仅放总索引（用户在整理期间主动删除待办清单，依其最新指示不恢复）。验收分为 guidance、camera-fov、vehicle-control、simulation-runtime、configuration-testing，各类完整索引按日期倒序。跨主题报告只存一份，其他主题交叉链接。旧速度制导、旧 PN 讲解、旧 SITL 说明和历史解耦修复归入 history；需求草案明确标记未全部实现或验收。

本轮未调整显示、观测或控制参数，无单位、坐标系、参考点或运行配置生效步骤变更。只把机体性能固定基线迁入测试夹具，原字节和严格断言保持不变；不读取当前配置替代固定基线。

## 清单核对与清理结果

- 删除前清点 docs 内文件路径、大小、占用块及 Markdown 哈希；检查迁移目标不存在且无重名。
- 删除前共有 **103 份 Markdown**；除用户主动删除的待办清单外，其余 **102 份** 均保留对应文档（索引按本轮要求重建）；迁移 **77 份**，包括从 artifacts 救出的全部 **7 份**。报告原结论、数值、限制及历史命令保持，另加清理说明。
- 删除 **2908 个非 Markdown 文件/符号链接**，包含已跟踪、未跟踪和忽略的原始产物；逻辑大小合计 **760,836,000 字节（725.59 MiB）**。删除前分配块合计 **726,261,760 字节（692.62 MiB）**，作为回收空间估计；未把文件系统空闲量变化当作精确实测。
- 唯一迁出而非删除的原始配置是正式测试夹具；其余原始产物未转存。验收目录仅剩 Markdown，artifacts 与空目录已移除，参考论文 PDF 保留。
- 清除 .gitignore 中两个专属 docs 产物规则，保留 `/data/` 与其他既有规则。docs 外没有清理数据，无提交、推送或额外备份副本。
- 此前未提交的源码与配置修改保留；本轮源码变更仅测试夹具路径，另更新仓库文档引用。

## 测试夹具

旧路径：`docs/verification/2026-10-29-pn-tuning/config-baseline/custom_drone.yaml`。

新文件：[2026-10-29-custom-drone.yaml](../../bearing_only_guidance_sim/test/fixtures/vehicle-performance/2026-10-29-custom-drone.yaml)，[夹具约定](../../bearing_only_guidance_sim/test/fixtures/vehicle-performance/README.md)。

SHA-256：`09471f31913017832951aebeccf40340d2331115990b6640cde45e6a57803cbe`。

## 验证结果与边界

- 迁移前、迁移后机体性能测试均为 **8 passed**；沿用项目 ROS Python 工具链，未安装依赖。已有 protobuf UTC API 弃用警告 1 条。
- 首次仅 source ROS 时因未加载工作区消息包而收集失败；source 工作区后测试通过。
- 核对全部应保留 Markdown 的新路径（排除用户删除的待办清单）、论文保留、验收目录无非 Markdown、无空目录；通过。
- 仓库本地 Markdown 文件/目录链接及章节锚点检查通过；修复旧“本轮验证结果”章节引用。源码 `#L` 行号不作为 Markdown 章节检查。
- 原有 7 处历史源码失效引用（指向已不存在的 `test_pn_legacy.py`、`velocity_guidance.py`）改成普通文本并逐处标注“当前仓库不存在”，不伪造当前代码入口。
- `git diff --check` 通过。验证止于文档静态检查与机体性能回归；未启动 SITL，未验收新会话、消息流或飞行闭环。

运行测试（从仓库根目录）：

```bash
source /opt/ros/lyrical/setup.bash
source /home/lazzzy/Projects/ros2_ws/install/setup.bash
/usr/bin/python3 -m pytest bearing_only_guidance_sim/test/test_vehicle_performance.py -q
git diff --check
```

本记录集中保存本次核对与测试摘要，不新增原始验证产物。需保留分类后的报告、索引、夹具和读取路径修改；历史报告中的已清理文件路径仅供追溯，不能再直接重放或复算。

## 旧新路径映射

下表旧路径均相对于 `docs/`，仅作迁移记录；新路径可点击。

| 旧路径 | 新路径 |
|---|---|
| `design/px4_acceleration_decoupling.md` | [history/px4_acceleration_decoupling.md](px4_acceleration_decoupling.md) |
| `operations/sitl_runtime_details.md` | [history/sitl_runtime_details.md](sitl_runtime_details.md) |
| `operations/test_inventory.md` | [verification/configuration-testing/2026-10-28-test-inventory.md](../verification/configuration-testing/2026-10-28-test-inventory.md) |
| `references/2026-10-22-velocity-guidance-code-walkthrough.md` | [history/2026-10-22-velocity-guidance-code-walkthrough.md](2026-10-22-velocity-guidance-code-walkthrough.md) |
| `references/2026-10-23-pn-ned-acceleration-walkthrough.md` | [history/2026-10-23-pn-ned-acceleration-walkthrough.md](2026-10-23-pn-ned-acceleration-walkthrough.md) |
| `verification/2026-10-16-handoff.md` | [verification/simulation-runtime/2026-10-16-handoff.md](../verification/simulation-runtime/2026-10-16-handoff.md) |
| `verification/2026-10-16-startup-repair.md` | [verification/simulation-runtime/2026-10-16-startup-repair.md](../verification/simulation-runtime/2026-10-16-startup-repair.md) |
| `verification/2026-10-18-ekf-reference-origin-fix.md` | [verification/simulation-runtime/2026-10-18-ekf-reference-origin-fix.md](../verification/simulation-runtime/2026-10-18-ekf-reference-origin-fix.md) |
| `verification/2026-10-18-plot-sample-time.md` | [verification/simulation-runtime/2026-10-18-plot-sample-time.md](../verification/simulation-runtime/2026-10-18-plot-sample-time.md) |
| `verification/2026-10-18-position-origin-inspection.md` | [verification/simulation-runtime/2026-10-18-position-origin-inspection.md](../verification/simulation-runtime/2026-10-18-position-origin-inspection.md) |
| `verification/2026-10-19-velocity-guidance.md` | [history/2026-10-19-velocity-guidance.md](2026-10-19-velocity-guidance.md) |
| `verification/2026-10-19-world-owned-infrastructure.md` | [verification/simulation-runtime/2026-10-19-world-owned-infrastructure.md](../verification/simulation-runtime/2026-10-19-world-owned-infrastructure.md) |
| `verification/2026-10-22-bridge-shutdown-analysis.md` | [verification/simulation-runtime/2026-10-22-bridge-shutdown-analysis.md](../verification/simulation-runtime/2026-10-22-bridge-shutdown-analysis.md) |
| `verification/2026-10-22-camera-tilt.md` | [verification/camera-fov/2026-10-22-camera-tilt.md](../verification/camera-fov/2026-10-22-camera-tilt.md) |
| `verification/2026-10-22-camera-up.md` | [verification/camera-fov/2026-10-22-camera-up.md](../verification/camera-fov/2026-10-22-camera-up.md) |
| `verification/2026-10-23-pn-truth.md` | [verification/guidance/2026-10-23-pn-truth.md](../verification/guidance/2026-10-23-pn-truth.md) |
| `verification/2026-10-23-single-target.md` | [verification/simulation-runtime/2026-10-23-single-target.md](../verification/simulation-runtime/2026-10-23-single-target.md) |
| `verification/2026-10-24-guidance-targets.md` | [verification/guidance/2026-10-24-guidance-targets.md](../verification/guidance/2026-10-24-guidance-targets.md) |
| `verification/2026-10-24-shutdown.md` | [verification/simulation-runtime/2026-10-24-shutdown.md](../verification/simulation-runtime/2026-10-24-shutdown.md) |
| `verification/2026-10-24-unified-target-plotting.md` | [verification/simulation-runtime/2026-10-24-unified-target-plotting.md](../verification/simulation-runtime/2026-10-24-unified-target-plotting.md) |
| `verification/2026-10-25-execution-chain.md` | [verification/vehicle-control/2026-10-25-execution-chain.md](../verification/vehicle-control/2026-10-25-execution-chain.md) |
| `verification/2026-10-25-static-guidance.md` | [verification/guidance/2026-10-25-static-guidance.md](../verification/guidance/2026-10-25-static-guidance.md) |
| `verification/2026-10-25-visibility-hold.md` | [verification/camera-fov/2026-10-25-visibility-hold.md](../verification/camera-fov/2026-10-25-visibility-hold.md) |
| `verification/2026-10-26-fov-switch.md` | [verification/camera-fov/2026-10-26-fov-switch.md](../verification/camera-fov/2026-10-26-fov-switch.md) |
| `verification/2026-10-26-los-estimator.md` | [verification/guidance/2026-10-26-los-estimator.md](../verification/guidance/2026-10-26-los-estimator.md) |
| `verification/2026-10-26-pn-allocation-decision.md` | [verification/guidance/2026-10-26-pn-allocation-decision.md](../verification/guidance/2026-10-26-pn-allocation-decision.md) |
| `verification/2026-10-26-pn-allocation.md` | [verification/guidance/2026-10-26-pn-allocation.md](../verification/guidance/2026-10-26-pn-allocation.md) |
| `verification/2026-10-26-pn-flight-diagnosis.md` | [verification/guidance/2026-10-26-pn-flight-diagnosis.md](../verification/guidance/2026-10-26-pn-flight-diagnosis.md) |
| `verification/2026-10-26-pn-law-comparison.md` | [verification/guidance/2026-10-26-pn-law-comparison.md](../verification/guidance/2026-10-26-pn-law-comparison.md) |
| `verification/2026-10-26-pn-legacy.md` | [verification/guidance/2026-10-26-pn-legacy.md](../verification/guidance/2026-10-26-pn-legacy.md) |
| `verification/2026-10-26-pn-orbit.md` | [verification/guidance/2026-10-26-pn-orbit.md](../verification/guidance/2026-10-26-pn-orbit.md) |
| `verification/2026-10-26-pn-reactivated.md` | [verification/guidance/2026-10-26-pn-reactivated.md](../verification/guidance/2026-10-26-pn-reactivated.md) |
| `verification/2026-10-26-pn-version-comparison.md` | [verification/guidance/2026-10-26-pn-version-comparison.md](../verification/guidance/2026-10-26-pn-version-comparison.md) |
| `verification/2026-10-27-custom-airframe.md` | [verification/vehicle-control/2026-10-27-custom-airframe.md](../verification/vehicle-control/2026-10-27-custom-airframe.md) |
| `verification/2026-10-27-default-airframe.md` | [verification/vehicle-control/2026-10-27-default-airframe.md](../verification/vehicle-control/2026-10-27-default-airframe.md) |
| `verification/2026-10-27-mesh.md` | [verification/vehicle-control/2026-10-27-mesh.md](../verification/vehicle-control/2026-10-27-mesh.md) |
| `verification/2026-10-27-performance.md` | [verification/vehicle-control/2026-10-27-performance.md](../verification/vehicle-control/2026-10-27-performance.md) |
| `verification/2026-10-27-yaw-allocation.md` | [verification/vehicle-control/2026-10-27-yaw-allocation.md](../verification/vehicle-control/2026-10-27-yaw-allocation.md) |
| `verification/2026-10-28-acceleration-monitoring.md` | [verification/vehicle-control/2026-10-28-acceleration-monitoring.md](../verification/vehicle-control/2026-10-28-acceleration-monitoring.md) |
| `verification/2026-10-28-acceleration-tracking.md` | [verification/vehicle-control/2026-10-28-acceleration-tracking.md](../verification/vehicle-control/2026-10-28-acceleration-tracking.md) |
| `verification/2026-10-28-config-consolidation.md` | [verification/configuration-testing/2026-10-28-config-consolidation.md](../verification/configuration-testing/2026-10-28-config-consolidation.md) |
| `verification/2026-10-28-configuration-testing.md` | [verification/configuration-testing/2026-10-28-configuration-testing.md](../verification/configuration-testing/2026-10-28-configuration-testing.md) |
| `verification/2026-10-28-shared-accel.md` | [verification/vehicle-control/2026-10-28-shared-accel.md](../verification/vehicle-control/2026-10-28-shared-accel.md) |
| `verification/2026-10-28-solver-budget.md` | [verification/guidance/2026-10-28-solver-budget.md](../verification/guidance/2026-10-28-solver-budget.md) |
| `verification/2026-10-29-offboard-feedback.md` | [verification/vehicle-control/2026-10-29-offboard-feedback.md](../verification/vehicle-control/2026-10-29-offboard-feedback.md) |
| `verification/2026-10-29-pn-law-offline.md` | [verification/guidance/2026-10-29-pn-law-offline.md](../verification/guidance/2026-10-29-pn-law-offline.md) |
| `verification/2026-10-29-pn-tuning/README.md` | [verification/guidance/2026-10-29-pn-tuning/README.md](../verification/guidance/2026-10-29-pn-tuning/README.md) |
| `verification/2026-10-29-pn-tuning/default-landing-status.md` | [verification/guidance/2026-10-29-pn-tuning/default-landing-status.md](../verification/guidance/2026-10-29-pn-tuning/default-landing-status.md) |
| `verification/2026-10-29-pn-tuning/implementation-status.md` | [verification/guidance/2026-10-29-pn-tuning/implementation-status.md](../verification/guidance/2026-10-29-pn-tuning/implementation-status.md) |
| `verification/2026-10-29-pn-tuning/offboard-continuity-review.md` | [verification/guidance/2026-10-29-pn-tuning/offboard-continuity-review.md](../verification/guidance/2026-10-29-pn-tuning/offboard-continuity-review.md) |
| `verification/2026-10-29-pn-tuning/offboard-ekf-reset-review.md` | [verification/guidance/2026-10-29-pn-tuning/offboard-ekf-reset-review.md](../verification/guidance/2026-10-29-pn-tuning/offboard-ekf-reset-review.md) |
| `verification/2026-10-29-pn-tuning/work-report.md` | [verification/guidance/2026-10-29-pn-tuning/work-report.md](../verification/guidance/2026-10-29-pn-tuning/work-report.md) |
| `verification/2026-10-30-gazebo-gui-fps.md` | [verification/simulation-runtime/2026-10-30-gazebo-gui-fps.md](../verification/simulation-runtime/2026-10-30-gazebo-gui-fps.md) |
| `verification/2026-10-30-gps-delay-ekf-reset.md` | [verification/simulation-runtime/2026-10-30-gps-delay-ekf-reset.md](../verification/simulation-runtime/2026-10-30-gps-delay-ekf-reset.md) |
| `verification/2026-10-31-fov-constraint-validation/README.md` | [verification/camera-fov/2026-10-31-fov-constraint-validation/README.md](../verification/camera-fov/2026-10-31-fov-constraint-validation/README.md) |
| `verification/2026-10-31-fov-constraint-validation/incident-analysis.md` | [verification/camera-fov/2026-10-31-fov-constraint-validation/incident-analysis.md](../verification/camera-fov/2026-10-31-fov-constraint-validation/incident-analysis.md) |
| `verification/2026-10-31-pursuit/README.md` | [verification/guidance/2026-10-31-pursuit/README.md](../verification/guidance/2026-10-31-pursuit/README.md) |
| `verification/2026-11-01-first-approach-twitch.md` | [verification/camera-fov/2026-11-01-first-approach-twitch.md](../verification/camera-fov/2026-11-01-first-approach-twitch.md) |
| `verification/2026-11-01-fov-only.md` | [verification/camera-fov/2026-11-01-fov-only.md](../verification/camera-fov/2026-11-01-fov-only.md) |
| `verification/2026-11-01-heartbeat-io.md` | [verification/vehicle-control/2026-11-01-heartbeat-io.md](../verification/vehicle-control/2026-11-01-heartbeat-io.md) |
| `verification/2026-11-01-latest-twitch.md` | [verification/camera-fov/2026-11-01-latest-twitch.md](../verification/camera-fov/2026-11-01-latest-twitch.md) |
| `verification/2026-11-01-loss-fov.md` | [verification/camera-fov/2026-11-01-loss-fov.md](../verification/camera-fov/2026-11-01-loss-fov.md) |
| `verification/2026-11-01-mapping-heartbeat.md` | [verification/vehicle-control/2026-11-01-mapping-heartbeat.md](../verification/vehicle-control/2026-11-01-mapping-heartbeat.md) |
| `verification/2026-11-01-session-pursuit-fix.md` | [verification/simulation-runtime/2026-11-01-session-pursuit-fix.md](../verification/simulation-runtime/2026-11-01-session-pursuit-fix.md) |
| `verification/2026-11-01-speed-limits.md` | [verification/guidance/2026-11-01-speed-limits.md](../verification/guidance/2026-11-01-speed-limits.md) |
| `verification/artifacts/2026-10-25-static-guidance/comparison.md` | [verification/guidance/2026-10-25-static-guidance-comparison.md](../verification/guidance/2026-10-25-static-guidance-comparison.md) |
| `verification/artifacts/2026-10-25-visibility-hold/offline/comparison.md` | [verification/camera-fov/2026-10-25-visibility-hold-comparison.md](../verification/camera-fov/2026-10-25-visibility-hold-comparison.md) |
| `verification/artifacts/2026-10-26-los-estimator/README.md` | [verification/guidance/2026-10-26-los-estimator-evidence.md](../verification/guidance/2026-10-26-los-estimator-evidence.md) |
| `verification/artifacts/2026-10-26-pn-fixedpoint-live/README.md` | [verification/guidance/2026-10-26-pn-fixedpoint-live-evidence.md](../verification/guidance/2026-10-26-pn-fixedpoint-live-evidence.md) |
| `verification/artifacts/2026-10-26-pn-fixedpoint-new-live/README.md` | [verification/guidance/2026-10-26-pn-fixedpoint-new-live-evidence.md](../verification/guidance/2026-10-26-pn-fixedpoint-new-live-evidence.md) |
| `verification/artifacts/2026-10-27-acro-monitor/README.md` | [verification/vehicle-control/2026-10-27-acro-monitor-evidence.md](../verification/vehicle-control/2026-10-27-acro-monitor-evidence.md) |
| `verification/artifacts/2026-10-29-offboard-feedback/README.md` | [verification/vehicle-control/2026-10-29-offboard-feedback-evidence.md](../verification/vehicle-control/2026-10-29-offboard-feedback-evidence.md) |
| `verification/camera_dual_fov.md` | [verification/camera-fov/camera_dual_fov.md](../verification/camera-fov/camera_dual_fov.md) |
| `verification/camera_fov_overlay.md` | [verification/camera-fov/camera_fov_overlay.md](../verification/camera-fov/camera_fov_overlay.md) |
| `verification/camera_optical_origin.md` | [verification/camera-fov/camera_optical_origin.md](../verification/camera-fov/camera_optical_origin.md) |
| `verification/camera_split_fov.md` | [verification/camera-fov/camera_split_fov.md](../verification/camera-fov/camera_split_fov.md) |
| `verification/image_fov_annotations.md` | [verification/camera-fov/image_fov_annotations.md](../verification/camera-fov/image_fov_annotations.md) |
