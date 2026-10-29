# PN 与加速度反馈调参协议

状态：**工具与协议已就绪，尚未执行调参飞行。** 冻结的战役清单见
[2026-10-29-pn-tuning/campaign.json](../verification/2026-10-29-pn-tuning/campaign.json)。
本页定义场景、接管、损失、参数网格与判决门限；历史飞行结果不混用。

## 1. 场景矩阵（ENU）

| ID | 目标 | 运动 | 速度 | 起始位姿 | 用途 |
|---|---|---|---:|---|---|
| P0 | `target_point` | 静止 | 0 | (200,0,50) | 健康检查/接管调试，不计分 |
| S10 | `target_drone` | straight | 10 m/s | (200,0,50) | 调参集 + 律 A/B |
| S20 | `target_drone` | straight | 20 m/s | (200,0,50) | 调参集 + 律 A/B |
| N10 | `target_drone` | sine | 10 m/s | (200,0,50) | 验证集，不调参 |
| N20 | `target_drone` | sine | 20 m/s | (200,0,50) | 验证集，不调参 |

固定档：`amplitude=50 m`、`wavelength=200 m`、`route_offset=0`、
`start_distance=200 m`；直线/正弦 phase 0 从 (200,0,50) 向 −x 运动。
飞行 20 s，P0 12 s；核心调参 `enable_fov_constraints=false`。
正弦验证不参与律选择或调参；一旦用于调参，holdout 作废。

## 2. 接管状态与目标释放门

| 量 | 名义 | 容差 |
|---|---:|---:|
| 自身位置 NED | (0,0,−10) m | ±0.5 m/轴 |
| 自身速度 | 0 | ≤0.5 m/s |
| 自身航向 | 0 rad | ±5° |
| 目标相位（沿航迹） | 0 | ≤1.0 m |
| 目标速度 | 10/20 m/s | ±2% |
| 目标高度 | 50 m ENU | ±0.1 m |
| 真值 segment | 不变 | 无 run_id/epoch 变化 |

`manual_los_flight.py` 在起飞后等待自身状态与目标相位，满足后才进入 Offboard。
目标释放门（`target_release_gate:=true`）让 `truth_system.cpp` 在释放前保持
phase-0 位姿和零速度；收到 `/sim/target/release` 后的第一个 `PreUpdate` 设置
`start_ns`，因此释放时相位精确为 0。runner 在目标仍被保持时进入 Offboard 并
记录接管，然后释放。无释放门时等待目标到达 phase-0 位姿（容差可放宽到 3 m），
记录实际相位；超时或超差标记 invalid。

## 3. 损失函数

```text
takeover_ns = 首个 executed.interface=="tracking" 的 control_stamp_ns
d_miss      = FirstApproach.interpolated_minimum.range_m   # 弦插值
t_app       = (first_approach.crossing_ns - takeover_ns) / 1e9
d_ref       = max(median(d_miss baseline repeats), 0.02 m)
t_ref       = max(median(t_app  baseline repeats), 1.0 s)
J           = 0.70 * (d_miss/d_ref) + 0.30 * (t_app/t_ref)
```

- baseline 是律 A/B 胜者的 3 次直线重复（未分胜负时用 legacy@30）；尺度在
  Phase 2 后冻结，Phase 3/4 不重算；正弦验证复用同一组尺度。
- 同时报告原始脱靶/接近时间、采样最小值、横向相对速度、首次接近向量 RMSE、
  全窗口 RMSE、失视、限幅、tilt/thrust 边界、fault 与 clean shutdown。
- 无 crossing 的 trial 标记 invalid，不参与通过判定；候选的 no-crossing 次数
  多于 incumbent 时直接拒绝。
- 只用首次接近（closing 首次正→非正），不用反复追逐后的历史最小距离；20 ms
  采样在 20 m/s 闭合时弦分辨率约 0.4 m，低于该量不判优。

## 4. 机体参数与物理边界

调参使用当前 `config/custom_drone.yaml` 的质量、质心、惯量；不主动修改。
`vehicle_bounds.py` 从 `vehicle_performance.resolved.json` 生成：

| 量 | 当前值 |
|---|---:|
| 质量 | 1.2309012 kg |
| T_max / 比推力 | 72.426 N / 58.84 m/s² |
| 水平推力边界 | 58.02 m/s² @80.41° |
| 向上 / 向下边界 | 49.03 / 8.04 m/s² |
| c/m | 0.0187975 m⁻¹ |
| 10/20/30 m/s 阻力 | 1.88 / 7.52 / 16.92 m/s² |
| fmax=15 的平飞平衡速度 | 28.25 m/s |
| 静态力矩 (roll/pitch/yaw) | 3.00 / 3.01 / 0.579 N·m |
| 角加速度（忽略电机/rate loop） | 301 / 300 / 101 rad/s² |

- 质心是 IMU、真值加速度和相机杆臂的参考点；`verify_sensor_origin()` 要求
  IMU = base_link 惯性质心。改 mass/COM/inertia 必须重新生成 SDF、标定 hover、
  重跑 origin 检查、重测姿态响应，并作废此前调参。
- 惯量只通过实测姿态 τ/delay 间接进入；`measure_performance_response.py` 的
  `K(τ+delay)≤0.2` 是外环增益上限，`kp_max=min(1.0, 0.1/(τ+delay))` 为调参余量。
- `jerk_max/yaw_rate_max` 只在 constraint-on 时生效；核心调参报告实际指令变化率。

## 5. 参数网格与顺序

| 顺序 | 参数 | 网格 | 适用 |
|---:|---|---|---|
| 2.0 | `law` | legacy / allocated | A/B |
| 3.1 | `gain` | 3, 4.5, 6, 8, 10 | 两律 |
| 3.2 | `closing_speed` | 15, 20, 25, 30, 40 | allocated |
| 3.3 | `closing_speed_gain` | 0.5, 0.75, 1, 1.5, 2 | allocated |
| 3.4 | `forward_accel_max` | 8, 10, 12, 15, 20 | allocated |
| 3.5 | `forward_accel_min` | 0, 1, 2, 4 | allocated |
| 3.6 | `startup_speed` | 1, 2, 4, 6 | allocated |
| 3.7 | `legacy_forward_accel` | 8, 12, 16, 20, 24 | legacy |
| 4.1 | `command_accel_max` | 30, 35, 40 | 反馈 |
| 4.2 | P vs PI (`ki`) | 0, 0.25, 0.5, 1.0 | 反馈 |
| 4.3 | `feedback_cutoff_hz` | 1, 2, 3, 5 | 反馈 |
| 4.4 | `kp` | 0.15, 0.25, 0.4, 0.6, 0.8（≤kp_max） | 反馈 |
| 4.5 | `correction_max` | 10, 15, 20 | 反馈 |
| 4.6 | `integral_max` | 5, 10, 20（≤correction_max） | 反馈 |

`accel_max=30` 本轮固定；改它需同步 `command_accel_max` 并重建 baseline。
每次飞行只改一个 YAML 字段；离线预筛（`replay_pn_laws.py`、
`analyze_static_guidance.py`、`audit_acceleration_drag.py`）只用于排除粗差，
不用于精细排名。

## 6. 判决门限

- **律 A/B**：`J_alloc ≤ 0.95 J_legacy`、每场景 ≤1.05×、paired bootstrap 95% CI
  不含 0、no-crossing 不增加、平均脱靶/接近时间不劣化 >1 m/1 s、限幅不增
  >10 个百分点、无 fault/clean shutdown。否则保留 legacy。
- **单参数**：`J ≤ 0.95 J_incumbent` 或 CI 不含 0；S20 不劣化 >5%；饱和不增
  >10 个百分点；无 fault/no-crossing 增加。否则保留 incumbent。
- **反馈**：`command_accel_max` 只在 J 不劣化 >2% 且限幅降 ≥5 pp 或 RMSE 改善
  ≥5% 时采纳；P 仅在 J 与 PI 差 ≤1% 且限幅低 ≥10 pp 时采纳。
- **Holdout**：每个正弦场景 `J_tuned ≤ 1.05 J_baseline`，平均 ≤1.03；绝对脱靶
  ≤5 m、接近 ≤12 s；无 fault/hold。任一失败保持当前默认。

## 7. 飞行阶段与目录

| 阶段 | 次数 |
|---|---:|
| Phase 1 姿态响应（非制导） | 3 |
| Phase 2 P0 2 + 直线 A/B 12 | 14 |
| Phase 3 PN（legacy ~8 / allocated ~12） | 8–12 |
| Phase 4 反馈 | 6–8 |
| Phase 5 holdout 6 + constraint-on 3 | 9 |
| **合计** | **约 40–46（+4–6 应急）** |

原始 trial 放在 `experiment_data/pn_tuning_<date>/`（不入库）；入库的只有
`campaign.json`、`campaign-summary.json/md`、选定图和报告。每个 trial 记录
`trial.json`（campaign/config SHA、commit、scenario、parameter_delta、takeover）。

## 8. 入口

```bash
# 机体边界
python3 bearing_only_guidance_sim/scripts/vehicle_bounds.py \
  --vehicle-report <session>/vehicle_performance.resolved.json \
  --guidance-config bearing_only_guidance_sim/config/guidance.yaml \
  --output experiment_data/pn_tuning_<date>/vehicle_bounds.json

# 隔离试验（示例：S10、release gate）
python3 bearing_only_guidance_sim/test/manual_los_flight.py pn_truth \
  experiment_data/pn_tuning_<date>/phase2_law_ab/S10_legacy_r01 \
  --target target_drone --target-path straight --target-speed 10 \
  --target-start-distance 200 --target-amplitude 50 --target-wavelength 200 \
  --target-route-offset 0 --release-gate --command-heading \
  --takeoff-altitude-m 10 --takeover-hold-seconds 1 \
  --takeover-max-position-error 0.5 --takeover-max-speed 0.5 \
  --takeover-max-heading-deg 5 --takeover-max-target-phase-m 1.0 \
  --flight-seconds 20 --tracking on --guidance-config <candidate.yaml> \
  --scenario-id S10 --trial-id S10_legacy_r01 --config-tag legacy30 \
  --campaign-manifest docs/verification/2026-10-29-pn-tuning/campaign.json

# 战役汇总
python3 bearing_only_guidance_sim/scripts/analyze_tuning_campaign.py \
  --campaign docs/verification/2026-10-29-pn-tuning/campaign.json \
  --root experiment_data/pn_tuning_<date> \
  --output docs/verification/2026-10-29-pn-tuning/campaign-summary.json \
  --markdown docs/verification/2026-10-29-pn-tuning/campaign-summary.md
```

## 9. 边界

- 离线模型无姿态/电机/分配动态；惯量只通过实测 τ/delay 间接进入。
- 历史闭环飞行全是静态点 (60,0,60) 且 legacy@20；本协议用 (200,0,50) 和
  legacy@30，旧数据不混用。
- 当前相机朝上；constraint-on 验证必须用
  `config/camera_forward_validation.yaml` 前视相机，且不代表 operational seeker。
- SITL seeker/IMU 无噪声；调参可能对理想观测过拟合，实机需噪声/延迟注入后重调。
- 2–3 次重复的 bootstrap CI 仍宽；OFAT 忽略交互，采用保守门限与 status-quo bias。
