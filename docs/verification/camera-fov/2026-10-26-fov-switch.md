> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 单一 YAML 视场约束开关验证

本轮直接在当前 checkout 实施，保留已有未提交改动；未创建 worktree、未执行 commit，也未发送解锁、起飞或模式切换命令。

`guidance.yaml` 增加 `enable_fov_constraints: false`，统一作用于 PN、纯追踪和平行接近。删除方法级 `constraint_mode` 与独立 static_preview；旧命令行模式参数报错并指向全局 YAML 开关。PN 增益 3、forward_accel 10、accel_max 20 和原有能力参数、推力标定均保持。启动打印最终配置，并保存会话 guidance.resolved.yaml；修改 YAML 后重启生效。

关闭时直接执行合模长限幅后的名义加速度，绕过选择器、优化器、约束复核和失视清理执行历史。实际视场只作诊断，出画面、后方/非正深度与超过筛选速度包络不会进入保持。开启时保留实际失视、候选失败/超时的固定 PX4 局部位置保持，重新可见且候选可用后立即恢复。两种设置均保留手动零轨迹、armed+Offboard 直接执行、人工退出/解除 armed、输入失效与过期处理。

诊断保留未限幅公式 unsaturated、限幅后 nominal 与发布确认后的 executed。旁路明确记录 constraints_checked=false、三项可行性 null、空余量与零选择器耗时，避免把未检查写成可行。

## 自动验证

| 检查 | 结果 | 证据 |
| --- | --- | --- |
| 独立公式、旋转与旁路执行矩阵 | 10 passed | 公式回归（`artifacts/2026-10-26-fov-switch/formula-regression.txt`；原始产物已清理，仅保留报告） |
| 完整 pytest | 369 passed、46 skipped | 日志（`artifacts/2026-10-26-fov-switch/pytest.txt`；原始产物已清理，仅保留报告） |
| colcon build | 3 packages finished | 构建（`artifacts/2026-10-26-fov-switch/build.txt`；原始产物已清理，仅保留报告） |
| ament | 433 tests、0 errors、0 failures、46 skipped | 汇总（`artifacts/2026-10-26-fov-switch/ament-result.txt`；原始产物已清理，仅保留报告） |
| 未解锁 SITL | 7 passed：三方法×false/true + velocity_los，静止红球 | 日志（`artifacts/2026-10-26-fov-switch/sitl-pytest.txt`；原始产物已清理，仅保留报告）、逐会话数据（`artifacts/2026-10-26-fov-switch/sitl-sessions.json`；原始产物已清理，仅保留报告） |

pytest 与 ament 计数口径不同，不相加。默认跳过显式启用的集成测试；SITL 单独执行。测试使用项目既有 ROS 2 Lyrical 系统解释器与依赖，不安装或迁移 Python 环境。

新增测试独立通过向量投影计算 PN，核对纯追踪与平行接近速度误差公式；三方法逐一覆盖可见、出画面、后方、零深度与速度超包络。旁路期间将 select、verify、constraints、minimize 和首次执行后的 reset 替换为调用即失败，检查持续 acceleration 心跳、正确限幅、发布确认和历史保留。开启时回归固定保持不漂移、无候选/超时、恢复和再次失视；两设置×三方法覆盖手动、退出、解除 armed、无效/过期真值及无效局部输入。另保留原有假成功、迟到、后备复核、重复时间与发布故障测试。

SITL 六个真值会话均观察到有限预览和 acceleration 心跳，轨迹数为零；检查诊断未检查语义、开关最终值落盘、标定参数请求与 PX4 实值一致及 HTE 已停止。旁路最大周期计算耗时为 0.831 ms，三方法选择器耗时均为 0；这些仅为本轮样本，不是实时性承诺。velocity_los 因初始目标不在视场而没有有效预览或心跳，仍为零轨迹。

全部会话 stopped，退出后无该会话进程残留。5/7 会话关闭时复现既有 camera ros_gz_bridge 的 -11 异常，因此仅 2/7 clean_shutdown；未宣称修复此依赖异常。详细启动日志、最终 YAML、参数请求/读回和关闭状态保存在 sessions（`artifacts/2026-10-26-fov-switch/sessions`；原始产物已清理，仅保留报告）。

## 验收边界

- **公式输出**：独立数学与合成 armed+Offboard 状态机测试通过，限幅后发布消息与公式一致；ROS float32 字段按浮点容差比较。
- **PX4 接收指令**：未解锁 SITL 验证 ROS `/fmu/in` 心跳与零轨迹，并读回 PX4 映射参数。合成测试验证节点发布内容，未证明空中 PX4 内部实际采用的加速度与公式一致。
- **实际运动响应**：未解锁、不起飞、不切模式，未执行空中闭环验收。仍由操作者人工进入 Offboard，分别记录 PX4 内部接收/采用指令及实际运动响应；本次不能报告空中响应通过。

复现命令（先 source ROS 和工作区）：

```bash
python3 -m pytest -q bearing_only_guidance_sim/test
GUIDANCE_SITL_TEST=1 python3 -m pytest bearing_only_guidance_sim/test/test_sitl_acceptance.py -k 'test_guidance_session and target_point' -q
```

构建和 ament 从工作区根目录按仓库 AGENTS.md 的命令执行。
