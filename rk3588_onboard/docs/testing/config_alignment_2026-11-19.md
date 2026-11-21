# 2026-11-19 板端配置对齐仿真名义值

> 配置快照，不是实机飞行标定；实机专用配置仍须重新生成。

## 范围

本轮只更新 `rk3588_onboard/config` 下的配置值和文件名引用，没有修改控制代码、共享核心、状态机、时间链或发送门控；没有连接板卡、没有运行 SITL 或实机飞行。

**历史日志不能按本轮对齐后的配置直接配对。** 60 秒、300 秒和 900 秒归档使用的是当时的配置快照；本文只说明当前工作树的配置值。

## 对齐来源

以仿真侧当前配置为唯一来源：

- `bearing_only_guidance_sim/config/guidance.yaml`
- `bearing_only_guidance_sim/config/camera_up.yaml`
- `bearing_only_guidance_sim/config/los_estimator.yaml`
- `bearing_only_guidance_sim/config/custom_drone.yaml`

用仿真的加载器生成 `core.resolved.json`：

```sh
PYTHONPATH=bearing_only_guidance_sim/scripts python3 \
  bearing_only_guidance_sim/scripts/resolved_core_config.py \
  --guidance-config bearing_only_guidance_sim/config/guidance.yaml \
  --camera-config bearing_only_guidance_sim/config/camera_up.yaml \
  --los-config bearing_only_guidance_sim/config/los_estimator.yaml \
  --vehicle-config bearing_only_guidance_sim/config/custom_drone.yaml \
  --output /tmp/sim-core.resolved.json
```

## 对齐结果

`control_dry_run.json` 与仿真生成的核心配置逐项一致：

| 参数 | 值 |
|---|---:|
| `camera_tilt_rad` | `0.17453292519943295`（10°） |
| PN `gain` | 6.0 |
| `closing_speed` | 100.0 |
| `closing_speed_gain` | 3.0 |
| `forward_accel_min` | 5.0 |
| `startup_speed` | 2.0 |
| `target_loss_hold_timeout_s` | 1.0 |
| `attitude_guidance.mode` | `pn` |
| `attitude_guidance.blend_weight` | 0.0 |
| `hover_thrust` | 0.16666666666666666 |
| `thrust_min` / `thrust_max` | 0.03 / 1.0 |
| `speed_max` / `tilt_max_deg` | 60.0 / 82.0 |
| `accel_max` | 60.0 |
| `los_estimator.alpha` / `beta` | 0.85 / 0.182144335206 |
| `guidance.allow_unobserved_hold` | `false`（`control_hold_bench.json` 为 `true`） |
| `methods.pn.truth` | `false` |

`control_hold_bench.json` 与上表相同，唯一差异是 `guidance.allow_unobserved_hold=true`，用于无目标位置保持台架；仿真侧该值为 `false`。这个开关是台架策略，不是仿真名义参数。

逐项比较结果：

- `control_dry_run.json`：差异为空。
- `control_hold_bench.json`：仅 `guidance.allow_unobserved_hold` 差异。

## 文件改名

`vision_hezi_approximate.json` 已改名为 `vision_hezi_v1_approximate.json`，内容保持允许协议声明的近似采集时间。

检查结果：

- CMake、构建脚本和运行时代码没有引用视觉配置文件名；`control`/`vision` 都通过命令行显式传入路径，因此改名不影响编译。
- 测试中只有 `test_vision_control_pipeline.py` 引用 `vision_hezi_v1.json`，该文件仍存在。
- 文档中的当前命令和链接已指向 `vision_hezi_v1_approximate.json`；旧名只保留在历史归档说明中。
- 截至本轮，新文件在当前工作树中是未跟踪文件，旧文件处于删除状态；提交时需要把新文件一起加入 Git，否则干净检出会缺文件。
- 板端部署时需同步上传新文件名，并删除或保留旧文件由操作者自行决定；不要继续引用旧路径。

## 验证

| 项目 | 结果 |
|---|---|
| 仿真加载器生成 `core.resolved.json` | 成功 |
| 参数逐项比较 | `control_dry_run` 零差异；`control_hold_bench` 仅 `allow_unobserved_hold` |
| `onboard_runtime inspect` 加载两份 control 配置 | 均返回 0 |
| `onboard_runtime replay` 加载两份 control 配置 | 均返回 0 |
| `onboard_runtime vision 1` 加载两份视觉配置 | 均返回 0 |
| 重新构建 | 通过 |
| 相关 CTest：control contract、control pipeline、vision control pipeline | 3/3 通过 |

`inspect`/`replay` 只验证离线配置和核心构造，不打开串口、不发送 MAVLink 设定值；`vision` 只监听本地 UDP，不连接 hezi 或飞控。

## 边界

- **一次性复制**：仿真 YAML 后续再修改不会自动更新板端 JSON；需要重新生成并比较。
- **不是实机标定**：10° 是仿真相机安装角，不是实机测量值；`1/6` 悬停推力、PN 增益和 6 g 加速度预算都来自仿真机体。
- **限幅未执行**：`tilt_max_deg`/`speed_max` 在共享核心中只是兼容字段，不执行倾角或速度限幅。
- **历史证据不变**：历史会话按当时快照解释；本文件不改变任何历史报告结论。
- 配置值会改变估计器/跟踪控制输出；本轮未做板端或飞行验证。
