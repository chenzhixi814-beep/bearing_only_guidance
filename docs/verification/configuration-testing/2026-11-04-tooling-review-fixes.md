# 2026-11-04 工具复核与修复验证

[配置与测试体系](README.md) · [总阅读入口](../README.md)

## 范围与结论

本次复核针对落地验收、会话生命周期/归档、环境清单、物理边界和离线评估五个工具，先补回归测试再改实现。没有调整制导算法、增益或默认飞行参数，没有修改已有验证报告的内容，没有提交或推送。

P1/P2 缺陷均已修复；新增回归、完整离线测试、构建/安装核对和部分真实 SITL/Gazebo 集成均通过。真实飞行和全部 SITL 矩阵未执行，相关阈值仍需飞行数据校准。

## 基线与环境

- 原基线日志记录为 **742 passed, 68 skipped**。后续 review 分批计数与全目录单次计数存在差异，不能据分批相加断言该记录少计了终端测试；各次结果须结合命令范围独立解释。
- 基线 colcon：**862 tests, 0 errors, 0 failures, 68 skipped**。
- 复核前工作区约有 59 个未提交文件；已在 `/tmp/bog_review_20261104-172607/` 建立目标文件备份、`git status`、`git diff --binary` 和文件 SHA-256。未使用 `git checkout/reset/clean`。

## 修复内容

### 1. 落地验收 `landing_acceptance.py`

- 接地连续性单独使用 `MAX_LAND_GAP_NS=2.5 s`（land 约 1 Hz；丢一帧约 2 s，再留 0.5 s 抖动余量），不再套用 truth 的 100 ms。
- 观察窗口终点统一为 `max(contact, disarm)+10 s`；coverage 行覆盖窗口两端，指标行限制在窗口内；不设样本数下限。
- `run_id` 必须是非空字符串，`epoch` 必须是非负整数，`epoch=0` 合法；窗口内身份一致。
- truth 的 `header.stamp` 严格递增、相邻间隙不超过 100 ms；`|receipt - header|` 不超过 500 ms（工程默认，待飞行校准）。
- `custom_drone_valid` 必须为真；位置/速度有限；四元数模长必须接近 1 且非退化，归一化后再算倾角。
- 指标为空时返回 `acceptance_passed=false` 和 `reason/detail`，不再触发 `max([])`。
- 调用方保留 disarm 后 10 s 等待；仅在“末端数据尚未覆盖窗口”（`short_observation`/`window_end_not_covered`）时做最多 5 s 墙钟重试；首点过晚、内部缺口、身份变化、非法姿态直接失败。

### 2. 会话生命周期与归档

- `SessionLifecycle` 只维护一张 `component_states` 表，覆盖 `pending/scheduled/running/exited/start_failed/canceled`；`pending_components` 和 `shutdown_complete` 从表派生。
- 新增 `TrackedExecuteProcess`：调度时记录 scheduled；已 shutdown 时直接标记 canceled 且不调用父类 `prepare()`；启动失败只以实际 pid 缺失判定，future 回调不模拟正常退出，正常退出只走 `ProcessExited`，所有迁移幂等。
- `shutdown_complete=true` 仅在全部受管组件终止后出现；`status=stopped`、`clean_shutdown` 的既有语义不变。状态文件用临时文件 + `os.replace` 原子写。
- `archive_performance_trial.py` 只读取指定会话的 `session-status.json`；等待 `shutdown_complete=true` 后才复制；文件缺失/半截 JSON 有限轮询，合法旧格式缺完成字段立即标记 unknown；manifest 写入 `session_shutdown_complete`（true/false/null）。删除固定 settle 等待。

### 3. 环境清单 `environment_manifest.py`

- 每个 `lib/` 键按 `prefix/relative` 定位，truth 插件和阻力插件分别核验存在性与哈希。
- `_default_prefix` 只使用 `share/` 布局或 `ament_index_python`；不再猜测同工作区 `install/<pkg>`。CLI 增加 `--prefix`/`--package-share`，无法确定前缀时明确报错。

### 4. 物理边界 `vehicle_bounds.py`

- 逐字段显式惰性回退，消除 `dict.get(key, eager_default)` 造成的提前求值；缺必要输入抛带字段名的 `ValueError`。
- 阻力优先使用 `report.config.drag_coefficient`（仿真实际值），其次 airframe，最后 `theoretical_drag_coefficient`；新增 `drag_coefficient_source` 和 `theoretical_drag_coefficient` 对比字段。阻力派生量全部改用实际值。
- 数值统一校验有限/正；tilt 在 (0,90)，`thrust_min < hover < thrust_max <= 1`，惯量对角为正。

### 5. 离线评估 `aligned_evaluator.py`

- `validate_transform` 先检查 3×3/3 形状、逐元素数值类型和有限性（矩阵与平移），再验证正交性与行列式；错误统一为 `ValueError`，CLI 转 `SystemExit`。
- 新增 `match_truth`：精确命中首/中/末样本直接使用（重复时间戳取稳定排序后的第一条），不要求括点或 gap；仅插值要求有效双侧括点。`times_by_key` 预计算，避免每个 estimate 重建列表。

### 6. 文档与低风险清理

- README 将“五种方法”明确为 3 个方法名 × `truth` 的 5 种输入/执行组合；`session-status` 字段表加入 `component_states`、`pending_components`、`shutdown_complete`；归档说明改为等待 `shutdown_complete`。
- 修正当前设计/操作文档中的 `pn_los`、`pn_truth`、`law`、`acceleration_legacy`、X500 等旧名；`pn_fov_implementation_summary.md` 加“已被当前 PN 文档取代”横幅；`pn_tuning_protocol.md` 加 `law` 删除注记，不改冻结门限。
- 清理确认未使用的 production import/局部变量（`acceleration_interface_test`、`sim_seeker`、`run_tuning_campaign`、`measure_performance_response`）及若干测试 import。历史 `docs/verification/**`（已有报告内容）和 `docs/history/**` 不改。

## 回归测试

新增或扩展：

- `test/test_landing_acceptance.py`：稀疏双点、空窗口、land 间隙、truth 间隙、run/epoch、header 回退、零/非单位四元数、validity 缺失、陈旧样本、正负接收偏差、drift/speed、窗口终点、窗口外姿态、畸形 JSON、50 Hz 通过。
- `test/test_startup.py`：scheduled/running 阻塞、pending/canceled、scheduled 不被 shutdown 单方面取消、无异步任务时显式取消、start_failed、degraded、未 start 退出、重复退出、原子写、半截 JSON。
- `test/test_archive_performance_trial.py`：complete/failed、请求未完成超时、缺失文件、半截 JSON 后完成、旧格式 immediate unknown、只读指定会话文件。
- `test/test_session_shutdown_race.py`：pending 取消 + running 阻塞、running 退出后完成、无效可执行文件 start_failed 完成。
- `test/test_environment_manifest.py`：两个 lib 独立路径/哈希、缺失 drag、包内相对键、share/ament/未知前缀、CLI 报错。
- `test/test_vehicle_bounds.py`：最大推力无电机字段、无顶层 airframe、缺 mass、空 report、实际阻力优先。
- `test/test_aligned_evaluator.py`：NaN/inf/字符串/None 变换、精确首/中/末命中、外推/gap 拒绝、空 truth、重复时间戳、CLI 精确首末命中。

## 验证结果

| 层级 | 命令/对象 | 结果 |
|---|---|---|
| 直接 pytest（原实施记录） | 原日志报告范围 | **806 passed, 68 skipped** |
| colcon | build → source → `colcon test` | **930 tests, 0 errors, 0 failures, 68 skipped**（基线 862/0/68；新增 68） |
| SITL terminal shutdown | `-k "terminal_shutdown"` | **6 passed**（startup/ready/paused × camera false/true） |
| SITL 单目标 | `-k "single_target_session and custom_drone and target_point"` | **2 passed**（interrupt/delete） |
| SITL LOS 退出策略 | `-k "los_estimator_exit_policy"` | **2 passed**（required/degraded） |
| Gazebo 集成 | `GUIDANCE_GZ_TEST=1 test_gazebo_integration.py` | **15 passed** |
| 安装一致性 | `cmp` 源码 vs 安装 scripts/launch | 9/9 文件一致 |
| provenance | `build_provenance.json` + 安装版 CLI | 两个 lib 键分别解析到 truth/drag，`matches_build=true` |
| 真实会话 | SITL 状态文件 + `wait_for_shutdown` | stopped/failed 均 `shutdown_complete=true`；failed 会话可完成归档等待 |

真实 `session-status.json` 示例包含 `component_states`（全部 `exited`）、`pending_components=[]`、`shutdown_complete=true`；失败会话 `status=failed`、`clean_shutdown=false`、`shutdown_complete=true`。

## 阈值与兼容性

- 保留：接触保持 500 ms、观察 10 s、tilt ≤10°、漂移 ≤0.2 m、水平速度 ≤0.2 m/s。
- 新增工程默认、待实测校准：truth 间隙 100 ms、land 间隙 2.5 s、采样到接收偏差 500 ms。
- 兼容：`status=stopped` 和 `clean_shutdown` 语义不变，新增字段为增量；`vehicle_bounds` 新增 `drag_coefficient_source`/`theoretical_drag_coefficient`，实际阻力字段语义按修复目标改变；`aligned_evaluator` 精确命中由拒绝变为接受，非精确路径不变；制导/消息/飞行参数未改。

## 未验证与限制

- 未执行真实飞行；未执行全部 8 个单目标组合、全部 30 个 guidance session 组合和完整 `GUIDANCE_SITL_TEST` 套件。
- 未用实际 ULog 做归档复制端到端验收；只确认 `wait_for_shutdown` 在真实 SITL 状态文件上返回 complete，归档等待逻辑由单元测试覆盖。
- land 间隙 2.5 s、采样到接收偏差 500 ms 尚未用真实飞行/大量日志校准。
- 历史 `states.jsonl` 未找到，无法回放旧 landing 数据。

## 日志与证据

- 基线直接 pytest：`/tmp/bog_review_pytest_baseline.txt`
- 修复后直接 pytest：`/tmp/bog_review_pytest_after.txt`、最终复跑 `/tmp/bog_review_pytest_final2.txt`
- SITL 关闭：`/tmp/bog_review_sitl_terminal.txt`、`/tmp/bog_review_sitl_terminal_ready.txt`
- SITL 单目标：`/tmp/bog_review_sitl_single.txt`
- SITL LOS 退出：`/tmp/bog_review_sitl_los_exit.txt`
- Gazebo：`/tmp/bog_review_gz.txt`
- 安装环境清单：`/tmp/bog_environment_check.json`
- 备份与 diff：`/tmp/bog_review_20261104-172607/`

## Review 后续修复

- 缺失、非数字或非有限接收时间的 land/truth 记录返回结构化失败，避免静默跳过损坏记录后误通过验收。
- 归档超时边界的最后一次读取同样接受 shutdown_complete=true。
- 新增 9 个回归用例；相关测试 34 passed。全目录单次运行（清除三个 opt-in 变量）：815 passed、68 skipped；仅有第三方 protobuf 弃用警告。该单次结果不与此前分批计数相加。
- colcon build --packages-up-to bearing_only_guidance_sim 成功；两个修改脚本的源码与安装版 SHA-256 一致。未重跑 Gazebo/SITL、飞行或实际 ULog 归档闭环。
- 日志与修改前文件副本：/tmp/bog_review_followup_20261104/（pytest.log、build.log）。没有修改验收阈值或飞行参数，没有提交或推送。
