> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# FOV 约束有效性验证：基线与预注册（2026-10-31）

## 状态

- 基线提交：`484aff3`（`sim: snapshot guidance baseline before FOV improvements`），已推送到 `origin/main`。
- 本轮已实施执行链路局部修复，见“代码变更”；**未运行任何飞行仿真**。
- 本文的指标阈值是**预注册提案**，首次飞行前必须由用户确认或修改；未确认前不得把结果作为验收证据。

## 代码变更（本轮）

1. `guidance_node.py`：`mapping_wait` 期间发布的中立设定点现在会刷新传输活性（`last_publish_time`），不再在 100 ms 后误判“trajectory publication gap”并锁存 fault。
2. `mapping_blocked` 时同步修改 `OffboardControlMode` 为 `acceleration=True`、其余控制类型为 False，使心跳声明与最终零加速度设定点一致；若 guidance 已 locked/fault，不把状态改写成 `mapping_wait`。
3. 中立设定点记录为 `executed.interface='mapping_wait'`、`acceleration=[0,0,0]`、`jerk_bypass=true`；它不作为 PI 执行提交，但作为恢复后第一条 tracking 指令的变化限制参考。
4. 关闭 PI 与 FOV 时的开环路径复用 `acceleration_tracking.limit_command()` 的映射/倾角/推力/模长包络，避免发布 `a_D > G` 等不可实现指令；FOV 开启时仍由静态筛选复核，不在通过 FOV 后二次裁剪。
5. 新增/更新测试：`test_execution_mapping.py` 覆盖 mapping 连续性、心跳/设定点一致、fault 不被掩盖、恢复变化限制、开环包络。
6. 当前测试结果：`colcon test` 0 errors、0 failures、64 skipped；全量 `pytest` 通过（含本次新增用例）。

## 实验配置

### 方法

- 诊断台阶：`pn_truth`（隔离几何与执行链路，不作为纯方位能力结论）。
- 最终验收：`pn_los`（同场景观测链路）。

### 相机

- 最终安装方向：当前 `config/camera_up.yaml`，`tilt_deg=0`（正上视），`seeker_fov=30°×20°`。
- 前视诊断配置副本已删除；需要时从主相机配置生成会话副本并设置 `tilt_deg=90`，不替代实际安装方向验收。

### 目标场景（提案）

起飞高度按现有流程取 10 m，目标高度 50 m；`seeker_fov` 垂直半视场为 10°。

| 场景 | 目标 | 几何理由 |
|---|---|---|
| 容易 | `target_drone`，straight，10 m/s，起始 300 m、高度 50 m | 仰角 `atan(40/300)=7.6°`，在 10° 半视场内 |
| 边界 | `target_drone`，sine，10 m/s，起始 200 m、高度 50 m，amplitude 50、wavelength 200 | 起始仰角 `atan(40/200)=11.3°`，接近/超过 10° 半视场 |

若用户希望复用现有 campaign 的 S10/S20 场景，应在首次飞行前替换本表并重新记录几何理由。

### FOV 开关

- FOV-off 基线：`config/guidance.yaml`，`enable_fov_constraints: false`。
- FOV-on：从同一文件生成会话副本，只改 `enable_fov_constraints: true`；不提交重复的完整 YAML，实际参数以该会话的 `guidance.resolved.yaml` 为准。

```bash
cp bearing_only_guidance_sim/config/guidance.yaml \
   docs/verification/2026-10-31-fov-constraint-validation/guidance_fov_on.yaml
sed -i 's/^enable_fov_constraints: false/enable_fov_constraints: true/' \
   docs/verification/2026-10-31-fov-constraint-validation/guidance_fov_on.yaml
```

运行：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_guidance:=true guidance_method:=pn_truth \
  guidance_config:=docs/verification/2026-10-31-fov-constraint-validation/guidance_fov_on.yaml
```

`pn_los` 使用同一配置，只把 `guidance_method` 改为 `pn_los`；不得在 FOV-on/off 对照中同时改变相机、目标或制导参数。

### 接管条件

沿用 `manual_los_flight.py` 的默认接管门槛：位置 ±0.5 m/轴、速度 ≤0.5 m/s、航向 ±5°、目标相位 ≤1 m；目标释放门在 Offboard/tracking 后释放。若使用其他门槛，必须在结果前写入本页。

## 预注册指标（提案，待确认）

| 项目 | 约定 |
|---|---|
| 几何输入 | 同一 `TruthSnapshot` 中的目标位置、机体位置和姿态，结合当次解析后的相机杆臂与安装旋转 |
| 物理可见性 | seeker 实际视场边界，不是视频视场 |
| 安全裕量 | 扣除配置 `margin_x/margin_y` 后的余量，与物理失视分开统计 |
| 失视时长 | 仿真采样时间；缺数据标为未知，不能算作可见 |
| 观察区间 | 接管到首次接近、任务完成或固定超时 |
| 数据资格 | 影响判定的数据缺口使该次实验无效 |

### 判据

- 任务距离阈值：首次接近最短距离 ≤5 m（沿用 `pn_tuning_protocol.md` holdout 的脱靶门限）。
- 超时：从首个实际 tracking 指令起 20 s（沿用现有移动试验）。
- 允许失视：首次接近前不允许失视；首次接近后的失视单独记录，不与接近过程中的失视合并。
- 接近性能允许退化：FOV-on 的首次接近距离 ≤ max(1.1× FOV-off 基线, FOV-off+0.5 m)；接近时间 ≤ FOV-off+2 s。
- 无效异常：fault/lock、接管时 `mapping_wait` 未就绪、影响视场判定的数据缺口、EKF 重置、求解超时、目标释放失败。

### 最低评价指标

- 实际视场：最小水平/垂直余量、首次失视时间、最长连续失视时间；
- 制导效果：首次接近最短距离、是否在规定时间内达到任务判据；
- 执行连续性：tracking/holding 时间占比、PI 最终约束拒绝次数；
- 执行负担：推力/倾角饱和、求解耗时和超时次数。

## 主张边界

- 默认 `pn_truth` + FOV-off 的成功只证明真值制导上限，不证明纯方位实机方案可用。
- `pn_los` + FOV-on 同场景结果才是纯方位算法验收对象。
- 前视相机只用于容易解释的几何诊断，不能替代当前朝上安装方向的最终验收。
- “成功发布”仅指 ROS 发布调用成功，不代表 PX4 已接收或执行；控制效果仍需飞行数据。
