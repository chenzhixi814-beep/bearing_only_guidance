> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 配置生效、算法回归与飞行评价

本项目按三个问题分别验证：当前用户配置是否被消费，算法在已知输入下是否正确，本次飞行评价使用了哪些实际参数。调整合法参数不要求修改算法测试的预期值；输入非法或相互冲突仍应报错。

## 配置参数语义

| 参数 | 所属层 | 单位、坐标与参考 | 唯一用户配置来源 | 生效方式 |
|---|---|---|---|---|
| `video_fov`、图像尺寸 | 显示/渲染 | 全视场角 °、像素；光学图像 | `config/camera_up.yaml` | 构建安装后启动新会话，核对 `camera.resolved.yaml` |
| `seeker_fov`、`tilt_deg`、`position_flu_m` | 观测，同时影响视场约束 | 全角/安装角 °；位置 m，机体 FLU；投影参考光心 | 同上；质心由最终模型解析 | 同上，不能用视频视场替代观测视场 |
| 方法增益、加速度上限、视场开关 | 控制 | 增益依公式；加速度 NED、m/s²；合向量上限 | `config/guidance.yaml` | 新会话的 `guidance.resolved.yaml`，不热加载 |
| 速度、倾角、推力限制及机体几何 | 控制/物理 | m/s、°、归一化推力；CAD/机体坐标按模型说明 | `config/custom_drone.yaml` | 构建安装后重启；核对 `vehicle_performance.resolved.json` 和标定后的制导配置 |
| `alpha`、`beta` | 观测估计 | 无量纲滤波系数；在观测时间戳上更新 | `config/los_estimator.yaml` | 新会话的 `los_estimator.resolved.yaml` |
| 目标选择、位置和轨迹 | 仿真工况 | 世界坐标按目标配置约定；位置 m、速度 m/s | `config/targets.yaml` 加本次启动覆盖 | 核对 `targets.resolved.yaml` |

## 用户配置检查

入口是 [`test_configuration_contract.py`](../../bearing_only_guidance_sim/test/test_configuration_contract.py)。

- 读取当前 YAML，通过生产加载器合并机型限制，将配置送入制导对象，核对值完整传递，不断言增益必须为 3、安装角必须为 45° 等临时值。
- 相机分别核对视频/观测视场及焦距，估计器核对当前滤波系数；目标选择与当前配置相符。
- 保留有限值、类型、正负、视场边界、PN 与公共加速度上限等合法性检查。
- 会话解析文件重新加载时保留标定结果，不被默认机型重新覆盖。
- 两组替代增益/安装角验证临时调参可被消费；这只是参数传递检查，不代表效果更好。

该测试检查源码配置与对象消费。安装是否同步需另行核对，真实会话的启动覆盖与模型标定需读取该会话解析文件。未完成新会话核对时，不把对象测试通过写成运行参数已确认。

## 算法测试输入

固定输入保存在 [`test/fixtures/algorithm/`](../../bearing_only_guidance_sim/test/fixtures/algorithm)，通过 [`algorithm_inputs.py`](../../bearing_only_guidance_sim/test/algorithm_inputs.py) 显式加载。它们是可重复的数学场景，不是另一套运行配置，不随用户调参自动同步。

制导公式、模式门控、故障锁存、相机几何、目标轨迹、CAD 聚合和滤波带宽测试使用这些输入或函数内的明确数值。预期结果仍依据解析式、有限差分、独立几何和状态规则；不直接照抄被测函数输出。

例如固定参数下的 2 Hz 带宽检查只约束该测试输入，不约束用户 `alpha/beta` 每次调整后仍须有相同带宽。修改算法或配置结构时可有意识地维护测试输入；单纯调运行增益不应改这些文件。

## 飞行评价快照

优先使用现有 `archive_performance_trial.py`。归档前，从用户指定的实际启动会话复制 `*.resolved.*` 文件及构建来源信息到试验目录的 `parameters/`，写入 `snapshot.json`，列出路径、SHA-256、完整性及缺失项。它不从当前源码猜测当时的参数。复制会话前等待该会话 `session-status.json` 的 `shutdown_complete=true`；超时或旧格式缺字段时仍复制，但在 manifest 中标记 `session_shutdown_complete=false/null` 和归档不完整。

必需文件为启动、制导、相机与目标解析配置；启用估计器时还需滤波配置，选用性能机型时还需性能解析报告。缺失必需项则停止录制，保存缺失说明，不把它记成完整试验。原有完整会话日志和 PX4 ULog 归档仍保留。

直接使用记录器时，新增必需的会话参数：

```bash
# 从仓库根目录，在已加载工作区的 ROS 环境中执行。
python3 bearing_only_guidance_sim/scripts/record_guidance_comparison.py \
  --session-dir /absolute/session/log/directory \
  --output /absolute/new_trial/diagnostics.jsonl \
  --stop-mode first-approach --target target_point --post-approach-seconds 2
```

直接录制生成 `diagnostics.jsonl.parameters/`；归档器调用记录器时通过 `--parameter-snapshot` 复用已经保存的快照，避免重复复制。记录摘要保存快照位置、目标、停止模式、墙钟超时与仿真后窗口；方法、run/epoch 和首次接近统计沿用实际消息。离线分析把快照信息带入 `offline-results.json`，老试验没有快照时明确标为不完整。

首次接近距离、失视、指令饱和与耗时仍按原指标统计。参数快照只保证可追溯，不能代替飞行闭环效果验收；此次改动不改变制导公式、用户参数或评价阈值。

## 运行检查

从工作区根目录按包 README 构建并 source 环境，然后执行：

```bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose

# 单独核对当前配置及快照行为。
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_configuration_contract.py
```

本轮验证记录见[配置与算法测试分离验证](../verification/configuration-testing/2026-10-28-configuration-testing.md)。未显式启用的 Gazebo、SITL 和图像渲染验收仍跳过。

## 调参 campaign

PN 与加速度反馈的调参协议见 [PN 调参协议](../design/pn_tuning_protocol.md)；冻结的工况、参数网格、损失尺度与判决门限见
campaign.json（`../verification/2026-10-29-pn-tuning/campaign.json`；原始产物已清理，仅保留报告）。原则：

- 调参前先冻结场景、接管状态、目标相位、损失口径与分析工具；每次飞行只改一个 YAML 字段。
- `manual_los_flight.py` 写 `targets.requested.yaml`、`guidance.yaml`、`takeover.json`、`trial.json`、
  `truth.jsonl`、`target.jsonl`、`status.jsonl`、`constraints.jsonl` 和结果；`trial.json` 记录 manifest SHA、
  请求/解析配置 SHA、commit、scenario 与参数差。
- `target_release_gate:=true` 时目标在 `/sim/target/release` 前保持 phase-0 位姿；释放后首个 `PreUpdate`
  设置运动起点。无释放门时等待目标到达 phase-0 并记录实际相位。
- 损失为 `0.7*(弦插值脱靶/d_ref)+0.3*(接近时间/t_ref)`；`d_ref/t_ref` 由律 A/B 胜者的 3 次直线重复中位数
  冻结；无 crossing 标记 invalid。`analyze_tuning_campaign.py` 拒绝哈希不一致、配对不足或配置不是单变量的 trial。
- constraint-on 验证使用当前实际相机配置 `config/camera_up.yaml`；需要其他安装方向时，从该配置生成实验副本并记录快照。
- 原始 trial、ULog 和生成模型留在 `experiment_data/`，不提交；只提交 manifest、汇总和日期报告。
