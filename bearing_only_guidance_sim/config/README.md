# SITL 配置速查

这些文件是 [`sitl.launch.py`](../launch/sitl.launch.py) 的默认配置。用 `guidance_backend:=ros` 启动 ROS 2 跟踪节点（默认），用 `guidance_backend:=onboard` 启动板载程序的本机仿真。两个后端共用机体、PX4 控制参数和制导配置来源。

| 配置文件 | 启动入口 | 主要用途 |
| --- | --- | --- |
| [`custom_drone.yaml`](custom_drone.yaml) | `vehicle_performance_config:=<路径>` | Gazebo 机体的质量、质心、惯量、旋翼与阻力，以及 PX4 的速度、倾角和推力限制。 `parameters` 下的 `MC_ROLLRATE_K`、`MC_PITCHRATE_K` 是机体滚转、俯仰角速度内环的无量纲 PID 总增益。 |
| [`guidance.yaml`](guidance.yaml) | `guidance_config:=<路径>` | 跟踪控制。 `methods.pn.gain` 是无量纲 PN 系数，影响横向加速度请求。 `closing_speed` 是期望接近速度（m/s），`accel_max` 是 NED 净加速度预算（m/s²）。 `truth` 选择同步真值或测角 LOS，板载仿真要求 `false`。 |
| [`los_estimator.yaml`](los_estimator.yaml) | `los_estimator_config:=<路径>` | 视线（LOS）估计。 `alpha`、`beta` 是无量纲滤波系数，影响 LOS 方向和角速度估计。当 ROS 估计器或板载后端启用时读取。 |
| [`camera_up.yaml`](camera_up.yaml) | `camera_config:=<路径>` | 相机与模拟测角设备的安装几何。 `tilt_deg` 从竖直向上起算，朝机头为正。 `position_flu_m` 是相对 `base_link` 原点的前、左、上偏移（m）。 `video_fov` 用于视频，`seeker_fov` 用于测角有效性，两者均为完整视场角（°）。 `rate` 是模拟相机源的配置频率（Hz），接收和显示频率需分别实测。 |
| [`targets.yaml`](targets.yaml) | `target_config:=<路径>` | 目标选择、位置和运动。 `position` 的单位为 m，`x/y` 为 Gazebo 世界水平坐标，`z` 向上。 `motion.speed` 的单位为 m/s。 `target`、`target_speed`、`target_path`、`target_route_offset` 可覆盖适用字段。 |
| [`camera_fastdds.xml`](camera_fastdds.xml) | `enable_camera:=true` 时自动加载 | 视频传输配置，给 Fast DDS 设置共享内存和 UDP。launch 从安装目录复制到会话目录。 |

## 改哪份文件才会生效

- **修改默认值**时，在工作空间根目录重新构建，随后在启动终端执行 `source install/setup.bash` 并重启仿真。默认 launch 读取安装目录里的副本。 [构建步骤](../README.md#依赖准备与构建)
- **临时对比 PN 增益**时，复制一份 `guidance.yaml`，只改 `methods.pn.gain`，通过绝对路径启动。修改指定文件后，重启即可读取。将下面的 `onboard` 换成 `ros`，即可用同一份配置启动 ROS 2 后端。

  ```bash
  ros2 launch bearing_only_guidance_sim sitl.launch.py \
    guidance_backend:=onboard guidance_config:=/绝对路径/guidance.yaml
  ```

- **直接运行板载程序**时，由命令行指定控制 JSON，可使用 [板端 `control.json`](../../rk3588_onboard/config/control.json)。通过 SITL launch 运行板载程序时，控制输入是本次会话生成的 `core.resolved.json`。板载 SITL 的视觉协议配置另由 `onboard_vision_config` 指定。 [板端配置说明](../../rk3588_onboard/config/README.md)

## 查实际生效值

从终端的 `[SESSION DATA]` 找到会话目录。PN 增益查 `core.resolved.json` 中的 `guidance.methods.pn.gain`，板载后端还可核对 `onboard/control-01/control.resolved.json`。PX4 参数的启动请求查 `px4_parameters.requested.json`，飞控启动后的读回值查 `px4_parameters.actual.tsv`。
