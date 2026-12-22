# SITL 配置速查

这些文件是 [`sitl.launch.py`](../launch/sitl.launch.py) 的默认 ROS 2 和仿真配置。用 `guidance_backend:=ros` 启动 ROS 2 跟踪节点（默认），用 `guidance_backend:=onboard` 启动板载程序的本机仿真。两个后端共用仿真机体和 PX4 参数。

| 配置文件 | 启动入口 | 主要用途 |
| --- | --- | --- |
| [`custom_drone.yaml`](custom_drone.yaml) | `vehicle_performance_config:=<路径>` | Gazebo 机体的质量、质心、惯量、旋翼与阻力，以及 PX4 的速度、倾角和推力限制。 `parameters` 下的 `MC_ROLLRATE_K`、`MC_PITCHRATE_K` 是机体滚转、俯仰角速度内环的无量纲 PID 总增益。 |
| [`guidance.yaml`](guidance.yaml) | `guidance_config:=<路径>` | 跟踪控制。`methods.pn.gain` 是横向 PN 系数。`accel_max` 是 NED 净加速度预算（m/s²），前向使用横向分配后的余量。`truth` 选择同步真值或测角 LOS，板载仿真要求 `false`。 |
| [`los_estimator.yaml`](los_estimator.yaml) | `los_estimator_config:=<路径>` | ROS 2 视线估计。`alpha`、`beta` 是无量纲滤波系数，用于方向与角速度估计。视觉 `center` 使用 `center_los_cutoff_hz` 控制方向低通，默认 5 Hz。 |
| [`camera_up.yaml`](camera_up.yaml) | `camera_config:=<路径>` | 相机与模拟测角设备的安装几何。 `tilt_deg` 从竖直向上起算，朝机头为正。 `position_flu_m` 是相对 `base_link` 原点的前、左、上偏移（m）。 `video_width/video_height` 是全幅像素尺寸，`seeker_width/seeker_height` 是原生窄视场像素尺寸。对应的 `video_fov/seeker_fov` 均为完整视场角（°）。 `rate` 是模拟相机源的配置频率（Hz），接收和显示频率需分别实测。 |
| [`targets.yaml`](targets.yaml) | `target_config:=<路径>` | 单一目标的运动模式和参数，见下文。 |
| [`camera_fastdds.xml`](camera_fastdds.xml) | `enable_camera:=true` 时自动加载 | 视频传输配置，给 Fast DDS 设置共享内存和 UDP。launch 从安装目录复制到会话目录。 |
| [`yolo.yaml`](yolo.yaml) | `enable_yolo:=true`，可用 `yolo_config:=<路径>` 覆盖 | 视觉预览。模型和解释器相对本文件解析，亦可用绝对路径。配置 CUDA 设备编号、输入尺寸（px）、置信度和目标类别。默认模型放在 `yolo_models/`，权重是本机文件。 |

## 改哪份文件才会生效

- **更换 YOLO 权重或修改推理参数**时，改源码目录中的 `yolo.yaml` 或替换其指向的权重，重启仿真即可生效。

- **修改默认值**时，在工作空间根目录重新构建，随后在启动终端执行 `source install/setup.bash` 并重启仿真。默认 launch 读取安装目录里的副本。 [构建步骤](../README.md#依赖准备与构建)
- **临时对比 PN 增益**时，复制一份 `guidance.yaml`，只改 `methods.pn.gain`，通过绝对路径启动。修改指定文件后，重启即可读取。将下面的 `onboard` 换成 `ros`，即可用同一份配置启动 ROS 2 后端。

  ```bash
  ros2 launch bearing_only_guidance_sim sitl.launch.py \
    guidance_backend:=onboard guidance_config:=/绝对路径/guidance.yaml
  ```

- **板载 SITL** 默认读源码目录 `rk3588_onboard/config/` 下的 `flight-control.json` 和 `flight-vision.json`。修改后重启即可生效，也可用 `onboard_control_config` 和 `onboard_vision_config` 显式覆盖。 [板端配置说明](../../rk3588_onboard/config/README.md)

## 查实际生效值

位置保持的倾角上限（°）由 PX4 的 `MPC_TILTMAX_AIR` 管理，在 PX4 控制台执行 `param show MPC_TILTMAX_AIR` 查实际值。直接姿态跟踪发送姿态与推力设定值，绕过位置控制器的倾角限制。旧 YAML 中的 `tilt_max_deg` 已退役，加载时会提示并忽略。

从终端的 `[SESSION DATA]` 找到会话目录。PN 增益查 `core.resolved.json` 中的 `guidance.methods.pn.gain`，板载后端还可核对 `onboard/control-01/control.resolved.json`。PX4 参数的启动请求查 `px4_parameters.requested.json`，飞控启动后的读回值查 `px4_parameters.actual.tsv`。

`guidance_backend:=onboard` 的 SITL 启动时将 PX4 的 `COM_DISARM_PRFLT` 设为 `-1`，允许地面待命持续等待目标，关闭起飞前超时自动上锁。


## 目标运动配置

点位是目标模型原点在 Gazebo 世界 ENU 中的坐标，单位 m，X 东、Y 北、Z 上。选择 `motion.mode` 后读取同名参数块。每次启动保存 `targets.resolved.yaml`。

| 模式 | 参数 |
|---|---|
| `hover` | `position` 固定点位，速度为零。 |
| `straight` | `start` 起点、`heading_deg` 首程方向、`distance_m` 单程距离、`speed_mps` 速度。 |
| `sine` | `start` 中轴起点、`axis_heading_deg` 中轴前进方向、`axis_distance_m` 单程中轴投影、`wavelength_m` 中轴波长、`amplitude_m` 横向幅值、`speed_mps` 曲线名义速度。 |

角度范围为 0–360°，正北为 0°，向东为正，360° 等同 0°。两个折返模式保持起点高度。令方向角为 θ，中轴方向在 ENU 水平面为 `(sin θ, cos θ)`，右侧单位向量为 `(cos θ, -sin θ)`，沿用向西飞行时首个波峰向北的相位。中轴推进距离为 s 时，正弦横移为 `amplitude_m × sin(2πs / wavelength_m)`。直线到达单程端点后立即反向。正弦用弧长查表给出沿曲线的匀速进度，在指定中轴投影处沿原曲线返回，周期为两倍单程弧长除以速度。

迁移旧 YAML 时，将红球或旧悬停的点位移到 `hover.position`。旧 `line` 改为 `straight`，保留起点、速度和单程长度，角度由原方向向量按 `atan2(x, y)` 换算。旧 `straight` 和 `sine` 的起点改为 `(start_distance, route_offset, position.z)`，方向为 270°，单程距离为原 `start_distance` 的两倍。旧 `circle` 需选择一种新模式。
