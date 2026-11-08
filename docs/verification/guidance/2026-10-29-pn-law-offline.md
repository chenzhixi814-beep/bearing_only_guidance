> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PN 可选择律与离线筛选（2026-10-29）

本轮按 astra 方案实现 PN 律的按方法选择，并完成离线回放、执行环表征与理想质点筛选。**默认律仍是 `legacy_fixed_forward`；未执行新的飞行验证。** 设计语义见 [PN 分配说明](../../design/pn_allocation.md)，执行环见 [加速度跟踪设计](../../history/2026-11-08-retired-acceleration_tracking.md)。

## 参数与变更

| 参数 | 本轮值 | 说明 |
|---|---:|---|
| `accel_max` | 30 m/s² | 由 20 提高；legacy 的限幅阈值随之改变，历史 20 m/s² 结果不再直接可比 |
| `gain` | 6 | 保持 |
| `legacy_forward_accel` | 20 m/s² | 默认律使用 |
| `closing_speed` | 30 m/s | 仅在 `priority_allocation` 生效 |
| `closing_speed_gain` | 1 s⁻¹ | 同上 |
| `forward_accel_max` / `min` | 15 / 2 m/s² | 同上；满足 `0≤min≤max≤accel_max` |
| `startup_speed` | 2 m/s | 同上 |
| `kp` / `ki` / 低通 | 0.15 / 0.5 s⁻¹ / 2 Hz | 保持；`ki=0` 现为真正的 P（反算与提交修正同时门控） |

`methods.pn_truth.law` 与 `methods.pn_los.law` 可选 `legacy_fixed_forward`（默认）或 `priority_allocation`；旧配置无 `law` 时按 legacy 加载。`command_accel_max=30` 与新的 `accel_max` 相等，PI 不能把发送指令抬到导引预算之上；若后续执行环显示该上限导致饱和，需单独讨论。

## 离线律回放

工具：`bearing_only_guidance_sim/scripts/replay_pn_laws.py`。在记录的 tracking 窗口上逐样本重算两条律；`legacy_reproduction_max_abs_error=0.0` 表示回放接线与记录 `nominal` 一致。**这是记录轨迹上的开环反事实，不是闭环结果。**

主候选（A=30、cs=30、fmax=15）在三条记录轨迹上的对比：

| 轨迹 | 样本 | 前向均值 legacy/allocated | 侧向均值 | 指令模长 | 指令差 RMSE | 分配受限 |
|---|---:|---:|---:|---:|---:|---:|
| tracking-20 | 617 | 19.76 / 11.60 | 2.04 / 2.10 | 20.49 / 12.87 | 9.67 | 3.1% / 1.9% |
| tracking-20-repeat | 615 | 19.73 / 11.57 | 2.11 / 2.17 | 20.51 / 12.88 | 9.68 | 3.3% / 2.1% |
| forward-10 | 617 | 10.00 / 12.60 | 0.36 / 0.36 | 10.02 / 12.62 | 4.71 | 0 / 0 |

- 100% 样本两律指令不同；allocated 前向为 0 占 11.8–12.0%，为 15 上限占 61.8–62.2%；legacy 明显缩放（<0.99）仅 3.1–3.3%。
- **侧向优先在当前静态目标轨迹上是次要杠杆**：平均侧向仅 2.04→2.10 m/s²。主要变化是前向需求下降，不是侧向额度回收。
- 过靶后 `Vc<=-10` 占约 28%，allocated 前向重新升到 15 上限；新律没有负向制动或终端停车。
- 回放也确认 `Vc>=30` 约占 10.5%，因此 `closing_speed=30` 下前向为 0 的比例不高；这与 `closing_speed=10`（前向零占 45.9%）形成对比。

## 执行环离线表征

工具：`bearing_only_guidance_sim/scripts/audit_acceleration_drag.py --profile ramp|step`。平动 + 二次阻力，无姿态/电机/分配动态。

斜坡 0→10 m/s²（2–6 s），不同初始速度下的跟踪滞后：

| 初始速度 | off | P（ki=0） | PI | PI 饱和比例 |
|---:|---:|---:|---:|---:|
| 0 m/s | 0.836 s | 0.757 s | 0.576 s | 3.5% |
| 10 m/s | 1.435 s | 1.359 s | 1.020 s | 12.0% |
| 20 m/s | 1.703 s | 1.656 s | 1.266 s | 20.7% |

PI 相对 P/off 把斜坡滞后降低约 24–33%，代价是饱和；这支持保留 PI 作为候选，但需在新律参考尺度下重新做飞行对照。阶跃测试在无界平方阻力下多数样本无法达到 90% 或 2% 稳态，`rise/settling` 返回 `None`；这本身说明恒定参考在阻力增长下不可持续，不能当作 PI 失效。

## 理想质点筛选

`analyze_static_guidance.py --guidance-config`，200 m 点目标、瞬间姿态、无阻力，终止于剩余 10 m：

| 律 | 结束时间 | 终止原因 | 最近距离 |
|---|---:|---|---:|
| legacy_fixed_forward | 4.42 s | 10 m | 8.60 m |
| priority_allocation | 7.72 s | 10 m | 9.69 m |

200 m 场景比值约 **1.75×**，超过计划中 ≤1.6× 的筛选门限。记录轨迹的初始距离约 85 m，按同一理想模型估算比值约 1.35–1.40×；记录的 legacy 实际接近约 3.29 s，allocated 预计约 4.5–5 s。**长距离场景的减速更明显，这是 `closing_speed=30` + `forward_accel_max=15` 的固有折中；是否接受由后续飞行决策确认，本轮不改变参数。**

另：`accel_max=30` 下理想筛选可出现非朝上加速度请求，`analyze_static_guidance.py` 已记录 `stop='non-upright'` 而不是崩溃；真实节点在关闭视场筛选时仍会发布该指令，PX4 是否可实现不在离线模型内。

## 结论与后续

- 代码基础完成：按方法 `law`、统一分派、诊断兼容、LOS 正交投影/粗差、`ki=0` 真 P、配置与测试。默认飞行行为除 `accel_max=30` 外未改变。
- 离线证据支持"前向需求是主要矛盾、侧向优先次要"；新律在记录轨迹上把平均前向从约 19.8 降到 11.6 m/s²，但接近时间在长距离场景明显变慢。
- 下一步（需用户确认，不在本轮）：隔离飞行 legacy@30 vs allocated，3 次交错重复，按首次接近 RMSE、接近时间、失视、全窗口与 fault 判据决策；pn_los 飞行前先给 `manual_los_flight.py` 增加 `los_estimate.jsonl` 归档。
- 本轮未执行飞行；所有结论限于离线反事实与理想质点模型，不能证明闭环稳定性、脱靶量或视觉拦截能力。原始回放/表征输出可复算，不作为仓库产物提交。

```bash
# 复算
python3 bearing_only_guidance_sim/scripts/replay_pn_laws.py \
  docs/verification/artifacts/2026-10-29-offboard-feedback/tracking-20 \
  --window tracking --set accel_max=30 \
  --set methods.pn_truth.closing_speed=30 \
  --set methods.pn_truth.forward_accel_max=15 \
  --output /tmp/pn-replay/replay.json

python3 bearing_only_guidance_sim/scripts/audit_acceleration_drag.py \
  --resolved bearing_only_guidance_sim/config/guidance.yaml \
  --vehicle-report docs/verification/artifacts/2026-10-29-offboard-feedback/vehicle_performance.resolved.json \
  --profile ramp --reference 0 --ramp-to 10 --ramp-start 2 --ramp-seconds 4 \
  --initial-speed 0 --initial-speed 10 --initial-speed 20 --modes off,p,pi \
  --output /tmp/accel-characterization/ramp
```
