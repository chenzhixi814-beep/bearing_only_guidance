> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PN 侧向优先分配验证

在当前 checkout 上保留已有未提交改动完成实现；未创建 worktree、未执行 commit，未解锁、起飞或切换模式。

PN 保留 NED 同步真值几何和侧向公式，先保留低速且接近速度不足时的最低起步额度，再分配侧向项，最后向接近速度正误差需求提供前向余量。达到期望接近速度后不产生前向需求或负向制动。没有新增阶段状态或斜坡，也没有合成后的第二次整体缩放。配置为计划中的试验初值，共用 accel_max=20、tilt_max_deg=65 保持。详见[公式与诊断](../../design/pn_allocation.md)。

在线与离线调用已更新，移除旧 PN 元组和构造器覆盖；旧 YAML forward_accel 与 CLI/launch 数值参数明确拒绝并给出迁移提示。PN 一次计算生成 unsaturated、nominal 与 pn_allocation；saturation_ratio=null，allocation_limited 表示需求是否被削减。纯追踪/平行接近、筛选开关、推力标定和人工门控语义保持。历史 ULog 工具仍使用旧公式，并明确拒绝新分配会话。

| 检查 | 结果 | 证据 |
| --- | --- | --- |
| 独立公式与配置边界 | 52 passed | 公式回归（`artifacts/2026-10-26-pn-allocation/formula.txt`；原始产物已清理，仅保留报告） |
| 完整 pytest | 415 passed、46 skipped | 日志（`artifacts/2026-10-26-pn-allocation/pytest.txt`；原始产物已清理，仅保留报告） |
| 构建 | 3 packages finished | 日志（`artifacts/2026-10-26-pn-allocation/build.txt`；原始产物已清理，仅保留报告） |
| ament | 480 tests、0 errors、0 failures、46 skipped | 汇总（`artifacts/2026-10-26-pn-allocation/ament-result.txt`；原始产物已清理，仅保留报告） |
| PN 未解锁 SITL：false / true | 2 passed，30 deselected | 日志（`artifacts/2026-10-26-pn-allocation/sitl.txt`；原始产物已清理，仅保留报告） |
| 最终显式参数测试调整后的聚焦回归 | 95 passed | 日志（`artifacts/2026-10-26-pn-allocation/final-focused.txt`；原始产物已清理，仅保留报告） |

pytest 与 ament 的计数口径不同，不相加。使用项目既有 ROS 2 Lyrical 解释器与依赖，未安装或迁移 Python 环境。git diff --check 通过。

独立测试覆盖零侧向、额度充足、侧向超限、起步预留、前向受剩余额度限制、总模长、严格低速阈值两侧及相等、接近速度不足/达到/超过期望、远离、零输出、竖直 LOS 和任意旋转。校验拒绝非有限、错误类型、负值、正参数为零、错误额度关系及旧 YAML。在线测试覆盖首次 armed+Offboard 立即执行及诊断发布确认。已有完整回归覆盖两种筛选设置的手动零轨迹、保持/恢复、退出、解除 armed、无效真值和停更。旧测试中的速度边界改为显式参数，避免依赖当前调参值。

公式样本及离线点目标比较（`artifacts/2026-10-26-pn-allocation/formula-and-offline.json`；原始产物已清理，仅保留报告）记录分配前需求、名义输出与可还原诊断；离线比较是理想加速度积分和瞬时期望姿态，不是 PX4 飞行验收。默认值下静止主机与目标产生 (10,0,0) m/s²；原始侧向超限且启用起步预留的样本保持至少 2 m/s² 前向名义分量。

SITL 会话数据（`artifacts/2026-10-26-pn-allocation/sitl-sessions.json`；原始产物已清理，仅保留报告）保存末条公式诊断与 ROS 预览；会话目录（`artifacts/2026-10-26-pn-allocation/sessions`；原始产物已清理，仅保留报告）保存启动日志、最终 YAML、PX4 参数请求/读回与关闭状态：

- 关闭筛选：184 条预览、53 条心跳、0 条轨迹。
- 开启筛选：167 条预览、54 条心跳、0 条轨迹。
- 两会话均为 stopped，测试确认无该会话进程残留，约 1.17 秒关闭。
- 两会话关闭时均复现此前已有 camera ros_gz_bridge 返回 -11，clean_shutdown=false；不报告依赖异常已修复或干净关闭。

验收仅涵盖公式输出、合成状态机发布及未解锁 ROS 链路。没有发送解锁/起飞/模式切换命令；PX4 空中实际采用的指令和运动响应由操作者另行验收。起步最低量仅保证新名义分配，后续筛选与 PX4 饱和可能改变该分量。

复现：先 source ROS 与工作区，运行 python3 -m pytest -q bearing_only_guidance_sim/test。未解锁 SITL 使用 GUIDANCE_SITL_TEST=1 python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py -k 'test_guidance_session and pn_truth and target_point'。构建与 ament 按仓库 AGENTS.md 执行。
