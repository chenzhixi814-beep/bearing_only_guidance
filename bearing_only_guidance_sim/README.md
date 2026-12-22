# PX4 / Gazebo 仿真使用指南

这个包启动 PX4 SITL、Gazebo、自定义机体、单个目标和 ROS 2 数据链路。第一次使用先[准备依赖并构建](#依赖准备与构建)。已有安装可直接[开始手动测试](#日常启动与关闭)。

- [手动测试与启动命令](#日常启动与关闭)
- [配置与生效检查](#参数生效复核)
- [YOLO 相机预览](#yolo-相机预览)
- [同机板载后端](#用板载程序运行同机-sitl-闭环)
- [图表、录制与日志](#plotjuggler-与话题)
- [依赖与构建](#依赖准备与构建)
- [启动参数参考](#启动参数说明)
- [自动回归与进一步阅读](#测试与进一步阅读)

## 日常启动与关闭

### 启动桌面仿真

在实际启动的终端运行以下命令。示例使用本地 `default` 世界并开启录包，便于飞完回看。首次构建或修改过源码配置时先[重建安装](#依赖准备与构建)。

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py world:=default record_data:=true
```

| 项目 | 不加覆盖参数时的行为 |
|---|---|
| 世界 | `baylands`，首次可能下载资源 |
| 本机 | `custom_drone_0` 在 Gazebo ENU 原点附近地面出生，机头向东 |
| 目标 | `target_drone`，当前安装默认按 `hover` 在 ENU `(0, 0, 50) m` 悬停 |
| 跟踪控制 | ROS 2 后端运行 C++ `core_nodes`，当前 `pn` 读取模拟测角的 LOS（`methods.pn.truth: false`） |
| 界面 | Gazebo GUI、QGroundControl、Foxglove Bridge 和相机开启。PlotJuggler 手动打开，YOLO 预览按需开启 |

### 从就绪到接管

1. 终端出现 `[SESSION DATA]` 后记下会话目录。等到 `[READY] Complete session`，表示世界、时钟、真值和已启用的基础数据链路就绪。
2. 在 QGroundControl 人工解锁和起飞。观察 PlotJuggler 的全幅画面及黄色测角框。目标进入全幅画面后，还需进入测角有效范围才有有效 LOS。
3. 切入 Offboard 前，查看 `/sim/guidance/status` 的 `ready` 和 `reason`，并确认 `/sim/guidance/los_estimate` 的 `los_valid`、`rate_valid` 和 `velocity_valid` 为 `true`。`ready` 表示跟踪控制端已完成心跳预热。位置预热也可能就绪，因此测试姿态跟踪时还要看 LOS 的有效位。可在已 source 的辅助终端分别运行以下命令。

   ```bash
   ros2 topic echo /sim/guidance/status
   ros2 topic echo /sim/guidance/los_estimate
   ```

4. 在 QGroundControl 人工切入 Offboard，核对 QGC 飞行模式以及 ROS 状态的 `offboard_active: true`、`state: tracking`。试验记录可用 PX4 ULog 复核飞控实际采用的设定值。

### 失视、恢复与结束

| ROS 状态 | 观察要点 |
|---|---|
| `tracking` | 发送姿态和推力，Offboard 心跳选择 `attitude` |
| `holding_last_command` | 遥测有效且有已发送指令时，重发最后一条姿态与推力。当前安装配置的宽限为最后有效 LOS 样本起算 **1.0 s（仿真时间）** |
| `holding` | 宽限到期且位置和航向有效时锁存保持点，Offboard 心跳改选 `position`。重新取得符合条件且连续的有效观测后，可自动恢复跟踪 |
| `hold_unavailable` / `fault` | 查看 `reason` 和遥测。位置保持输入无效时会暂停发送，通信或连续性故障可进入锁存 |

位置保持使用 PX4 的 `MPC_TILTMAX_AIR`。当前本机验证会话读回 **45°**，每次测试以 PX4 控制台 `param show MPC_TILTMAX_AIR` 为准。直接姿态跟踪绕过这层位置控制限幅。当前 SITL 整个会话的 `FD_FAIL_R/P` 启动请求均为 `0`，关闭对应的滚转和俯仰角故障检测。

完成试验后在 QGC 切出 Offboard、降落并上锁，再在 launch 终端按 **Ctrl+C**。核对 `session-status.json` 的 `shutdown_complete` 和 `cleanup_complete`，有异常时查看 `shutdown_errors`。录包和日志的检查见[会话数据与完整录制](#会话数据与完整录制)。

## 按场景选择启动命令

以下命令均在完成上述 `source` 后执行。参数格式是 `参数名:=值`，未写出的参数沿用默认值；多行命令中的 `\` 表示续行。

### 人工飞行，观察目标

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  enable_guidance:=false enable_los_estimator:=false enable_seeker:=false
```

要更换目标轨迹，可复制 `config/targets.yaml`，修改 `motion.mode` 和对应参数块，再指定 `target_config:=/绝对路径/targets.yaml`。如需同时观察模拟测角设备，将 `enable_seeker` 设为 `true`。

### 无桌面窗口的快速启动检查

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  world:=default enable_qgc:=false enable_gui:=false \
  enable_camera:=false enable_bridge:=false
```

用于验证 SITL 启动和数据流。要测试 QGC 手动操作，请使用[桌面仿真](#启动桌面仿真)。

## 参数生效复核

默认配置从安装目录读取，修改源码 YAML 后需[重新构建](#依赖准备与构建)、source 并启动新会话。通过 launch 显式指定的外部文件、以及 YOLO 默认使用的源码配置，在重启时读取。

| 文件 | 用途 | 选择参数 |
|---|---|---|
| [targets.yaml](config/targets.yaml) | 目标点位及悬停、直线、正弦运动 | `target_config` |
| [camera_up.yaml](config/camera_up.yaml) | 安装角、光心和两组相机视场 | `camera_config` |
| [guidance.yaml](config/guidance.yaml) | PN、LOS 或真值、姿态模式及失视宽限 | `guidance_config` |
| [los_estimator.yaml](config/los_estimator.yaml) | LOS 滤波 | `los_estimator_config` |
| [custom_drone.yaml](config/custom_drone.yaml) | 机体质量、几何、惯量、旋翼、阻力和 PX4 参数 | `vehicle_performance_config` |

从 `[SESSION DATA]` 指定的目录查 `targets.resolved.yaml`、`camera.resolved.json` 和 `core.resolved.json`。机体改动对照 `vehicle_performance.resolved.json` 与会话 SDF。PX4 启动请求和读回分别存入 `px4_parameters.requested.json` 和 `px4_parameters.actual.tsv`。详见[配置速查](config/README.md)和[配置测试与评价](../docs/operations/configuration_testing.md)。

## PN 姿态跟踪控制与三模式

跟踪时发送姿态与推力，位置保持时发送位置设定值。修改 [guidance.yaml](config/guidance.yaml) 后重新构建、source 并重启：

```yaml
attitude_guidance:
  mode: pn          # pn / center / blend
  blend_weight: 0.0 # 无量纲 [0,1]，越大越偏向居中
```

PN 公式和输入来源保持独立：`methods.pn.truth: true` 使用同步真值，false 使用模拟测角设备经 LOS 估计后的数据；当前源码配置为 false。三种目标运动模式共用 PN；`guidance_method`、`guidance_speed`、`guidance_interface_test` 已删除，传入会报退役错误。

| 模式 | 姿态 | 推力 |
|---|---|---|
| pn（默认） | 原 PN 加速度转换 | PN 推力 |
| center | 光轴最短旋转对准 LOS | 标定 thrust_max |
| blend | PN 与 center 最短路径插值 | PN 推力 |

center 当前约 6×悬停推力，无速度／高度闭环及角度安全门，仅作受控仿真指向实验。blend 权重为 1 时姿态与 center 相同，推力仍为 PN 推力。三模式不保证动态保视或到达。

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_config:=/绝对路径/guidance.yaml
```

## 目标与相机配置

源码配置为 [config/targets.yaml](config/targets.yaml) 和 [config/camera_up.yaml](config/camera_up.yaml)。修改源码配置后需[重新构建](#依赖准备与构建)并重启；已经运行的会话使用自己的解析副本。自定义目标文件可直接指定 `target_config:=/绝对路径/targets.yaml`。

- **目标无人机**位于 Gazebo ENU 世界坐标中。三种模式为 `hover` 悬停、`straight` 等高度直线折返、`sine` 等高度正弦折返。点位和速度按各自的模式块配置，参数和公式见 [目标运动配置](config/README.md#目标运动配置)。
- **图像相机**：当前 `tilt_deg: 0.0`，固定正上视；0° 正上视、90° 正前视。1920×1080 RGB8、50 Hz；当前飞行预览为 90°×90° 完整视场，叠框参考为 13.2°×7.4°、0.1–1000 m 成像范围。目标是否出现在图像中取决于工况、主机位置和相机朝向。

相机光心位于 CAD 测角设备顶点，即物理模型 base_link 原点；position_flu_m: [0.0, 0.0, 0.0] 为相对 base_link 的前、左、上位置（m），TF 使用同一平移。旧 height_m 字段会报错，需迁移为 position_flu_m。启动时从最终 SDF 读取机身质心，记录 body_com_flu_m 到会话 camera.resolved.yaml/json；该值是生成结果，不是第二套安装配置。video_width/video_height、seeker_width/seeker_height、video_fov（视频流水平/垂直完整视场）、seeker_fov（测角设备水平/垂直完整视场）、安装 tilt_deg 和每侧裕量 margin_x/margin_y 唯一来源为 camera_up.yaml。两组视场均以 deg 配置并分别换算 fx/fy；全幅 Gazebo 相机、CameraInfo 和图像监控使用 video_fov，YOLO 窄视场相机和测角使用 seeker_fov。安装角和光心共用；关闭图像相机不改变测角设备几何。移动参考机是无碰撞、无独立飞控的可视模型，由唯一的 C++ 世界系统驱动运动。

测角以光心为参考点，真值距离以机身质心为参考点。质心到光心的杆臂为 `position_flu_m − body_com_flu_m`。LOS 跟踪使用本机速度近似，近距离快速旋转时需考虑杆臂造成的误差。两组图像内参均由分辨率和视场换算，实物镜头标称的 25 mm 焦距仅用于规格核对。参考点和坐标变换见[坐标定义](../docs/design/coordinate_frames.md)。

### 视频流视场与测角设备视场

camera_up.yaml 中两组参数都是完整视场角，单位 deg：

    video_fov:
      horizontal_fov_deg: 90
      vertical_fov_deg: 90
    seeker_fov:
      horizontal_fov_deg: 13.2
      vertical_fov_deg: 7.4

- video_fov：Gazebo 完整图像、CameraInfo 内参和 PJ 视频显示范围，用于手动飞行观察。
- seeker_fov：模拟测角设备有效性、边缘裕量、YOLO 的原生窄视场和离线分析。测角设备之外的目标即使在完整图像中可见，也会产生无效测角；LOS 估计器按既有目标丢失契约处理。LOS 角度还原和滤波仍共用安装旋转，视场不参与角度缩放。
- PJ 叠框：/sim/camera/up/image_fov 的黄色矩形直接取 seeker_fov；Gazebo 原图在叠加进程内消费，不发布 ROS 原图。两组视场共光心和朝向，各自主点位于对应图像中心。seeker_fov 不得超出 video_fov，以完整展示测角设备范围。

框宽 = width × tan(seeker_hfov/2) / tan(video_hfov/2)，框高同理，进入三角函数前转 rad。当前 1920×1080、90°×90° 视频中的 13.2°×7.4° 框约为 222×70 px。全幅框内仍是全幅视频的采样分辨率。YOLO 另有独立渲染的窄视场图像。

原顶层 horizontal_fov_deg/vertical_fov_deg 以及独立 fov_overlay 已移除，旧配置会明确提示迁移；不自动猜测两组视场含义。修改后重新构建、source 并重启。PJ 图像面板选择 /sim/camera/up/image_fov；布局 XML 未保存图像面板话题，需要切换一次。

## YOLO 相机预览

构建并 source 工作空间后，通过 `enable_yolo` 开启视频预览。板载 SITL 继续使用原有模拟测角输入，YOLO 结果用于 PJ 画面和会话记录。

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_backend:=onboard enable_yolo:=true
```

`enable_yolo` 默认为 `false`。只做手动飞行和预览时，使用以下命令关闭跟踪控制及测角链路：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_yolo:=true \
  enable_guidance:=false enable_los_estimator:=false enable_seeker:=false
```

YOLO 读取源码目录的 [`config/yolo.yaml`](config/yolo.yaml)。默认权重位于 `config/yolo_models/best.pt`。可直接替换权重，或在同目录放入其他 Ultralytics `.pt` 检测权重并修改 YAML 的 `model`，重启仿真生效。需要临时覆盖时，可选传 `yolo_config`、`yolo_model` 或 `yolo_python`。

PJ 加载原 `FPV_Rate_Tuning` 布局，再增加一个图像面板订阅 `/sim/camera/up/image_seeker`。

| 视频话题 | 配置来源 | 画面 |
| --- | --- | --- |
| `/sim/camera/up/image_fov` | `camera_up.yaml` 的 `video_fov`、`video_width`、`video_height` | 全幅画面，保留黄色视场框、真值十字、角度和最近距离 |
| `/sim/camera/up/image_seeker` | `camera_up.yaml` 的 `seeker_fov`、`seeker_width`、`seeker_height` | Gazebo 独立渲染的窄视场画面，对应全幅黄色框，仅 YOLO 预览开启时发布 |

两路使用同一光心和朝向，按原始仿真时间戳配对。YOLO 读取原生窄视场图，用该图的坐标和内参直接计算角度。全幅叠加及 CSV 全幅像素使用两组内参投影。角度单位为度，参考点是相机光心，误差为 YOLO 减真值。从未检出时，YOLO 与两行角度误差均用蓝色显示 `--`。检出时这三行显示绿色。丢失后保留最近一次有效值，三行均改用蓝色并逐行标记 `(last)`。漏检帧的 CSV 误差字段留空。允许的真值采样时间差为 20 ms。修改相机 YAML 后重建安装并重新启动，查 `yolo.resolved.json` 核对窄视场输入尺寸和内参。

`imgsz: null` 默认使用原生窄视场相机尺寸，Ultralytics 按模型步长补齐网络输入。需要指定尺寸时填写像素整数。单类别权重可使用 `target_class: null`，多类别权重需填名称或整数 ID。实际权重哈希、GPU、类别、输入尺寸和内参记录在会话的 `yolo.resolved.json`。逐帧对照数据为 `yolo_angles.csv`，正常退出后生成 `yolo_summary.json`。汇总分别列出仿真与墙钟的接收、推理完成和发布频率，以及队列溢出和通信失败。工作进程发生通信超时后在后台重启，两路视频继续发布，状态记录在 `yolo.status.json`。YAML 的可选 `fp16` 默认关闭，可在支持该精度的 CUDA 环境中开启后重新测量。开环试验可通过 `target_config` 先将参考机设为 `hover` 并放进画面，再用固定直线路径复测。真值点是模型原点，检测点是可见框中心，报告误差时需考虑这两个参考点的差异。CSV 的推理往返时间为墙钟时间，图像和真值时间戳为仿真时间。

窄图回调直接将 Gazebo 的 RGB 字节提交给推理，发布预览时才构造 ROS 图像。`yolo_angles.csv` 中的 `receive_to_submit_ms` 和 `receive_to_result_ms` 以窄图回调进入时的主机单调时钟为起点。`socket_send_ms` 与 `worker_receive_ms` 分别从父、子进程计量同一帧的传输，两段时间可以重叠。`rgb_to_bgr_ms` 是主机侧颜色转换，`preprocess_ms` 包含 Ultralytics 预处理和上传 GPU。

## 用板载程序运行同机 SITL 闭环

先[构建主机版板载程序](#构建主机版板载程序)。目标运动读取安装版 `targets.yaml`，可用 `target_config:=/绝对路径/targets.yaml` 切换工况。

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_backend:=onboard
```

板载后端要求 `methods.pn.truth: false`。无目标时可用有效局部位置预热，飞手切入后固定当前位置和航向。连续匹配视觉且生成有效姿态推力后，切换为姿态设定值。若飞手尚未切入 Offboard，板端持续发送有效姿态推力预热。在 QGroundControl 中人工起飞并让目标进入测角设备视场。确认本次会话的 `onboard/control-01/control.jsonl` 中仍在预热，且最新的 `control_sent` 记录为 `ready_for_manual_offboard=true` 后，再人工切换 Offboard。用 PX4 listener 或 ULog 确认 PX4 进入 Offboard 并采用板载设定值。

- 板载 `control` 只通过 PTY/MAVLink 与 PX4 交互，模拟测角设备通过 hezi v1 UDP 交互，默认 `127.0.0.1:12345`，端口由视觉 JSON 的 `port` 指定；ROS `guidance_node`/`los_estimator` 不启动，PX4 设定值只有板载一个来源。
- `TruthSnapshot.header.stamp` 仍是 Gazebo 仿真时间。新增的 `capture_monotonic_ns` 来自同一个 Gazebo 采样点，直接写入 v1 采集时间。结果时间取测角计算结束时的主机 `CLOCK_MONOTONIC`，两者单位均为 ns。重复、乱序或时间无效的快照会跳过，采样源切换或世界重置后需重启会话。离线分析器用类型哈希或内嵌定义识别 MCAP 布局，也能在缺少版本信息时读取符合旧布局的记录。旧布局只有仿真时间，可用于离线统计。主机时间只用于录制它的会话。
- 板载 SITL 默认读取源码目录 `rk3588_onboard/config/` 下的 `flight-control.json` 和 `flight-vision.json`。修改后重启仿真，在 `launch.resolved.json` 的 `onboard_effective` 核对源路径，在 `onboard/control-01/control.resolved.json` 核对生效值。采样以仿真时间每 20 ms 为计划周期，板载 UDP 接收频率以主机单调时间统计。
- 正常失视时，最多续发旧姿态推力 150 ms，然后切回 Offboard 位置等待。定位重置后旧保持点失效。连续无有效设定值达到 150 ms 时请求 Position，以飞控心跳和 ULog 核对实际行为。
- `[READY]` 只代表 ROS 侧数据流；板载是否就绪要看 `onboard/control-01/control.jsonl` 的 `control_ready`、TIMESYNC、ODOMETRY 和视觉帧。
- 板载 SITL 会话的 `px4-control-mode.jsonl` 记录 DDS 收到的第一条 PX4 控制模式及解锁、实际 Offboard 状态变化。用 `received_monotonic_ns` 与同一会话板载 `control.jsonl` 的 `flight_mode.received_ns` 和 `control_cycle.now_ns` 对齐，可区分 DDS 到达、心跳到达和板载控制周期。PX4 的 DDS 消息时间字段原样记为 `message_timestamp_us`。此记录只用于诊断。
- SITL 板载桥默认给 **ODOMETRY**（MAVLink 331）增加 10 ms 传输缓冲，以覆盖短时仿真时钟映射偏差。对照试验可用 `onboard_odometry_delay_ms:=0` 关闭缓冲。如果 PX4 采样时间经映射后晚于板载当前时间，日志会记录 `future_sample`。
- SITL 板载桥启用小幅超前帧跳过。同步有效、时间段连续且上一帧仍新鲜时，超前不超过 2 ms 的样本会被丢弃，板载日志标记 `transient_future_skipped=true`。旧状态仍按原采样时刻计龄，超过 100 ms 或超前超限仍会触发停发锁存。
- `onboard/bridge.jsonl` 中的 `px4_timing_rx` 记录仿真桥收到 MAVLink 331/111 的主机单调时间和帧序号。用附近时间及序号匹配 `onboard/control-01/control.jsonl`，ODOMETRY 还可核对原始 `sample_us_px4`。即使样本被拒收，板载也会保留 `mapped_candidate_ns`、`sync_offset_ns` 和有符号的 `candidate_age_ns`。TIMESYNC 记录保留原始 `ts1_ns`、`tc1_ns` 及响应接收时刻。桥的接收时刻是 PX4 发包后的首个本项目观测点。
- 带发送诊断的 PX4 SITL 构建会在板载会话生成 `px4-odometry-tx.csv`。其中 `send_us_px4` 和 `send_monotonic_ns` 是调用 UDP `sendto` 前分别读取的 PX4 仿真时钟和主机单调时钟。用帧序号和 `sample_us_px4` 将发送、桥接接收和板载接收对齐。`udp_bytes` 为本次发送的返回值，负值表示发送调用失败。
- SITL 中 PX4 未解锁且处于非 Offboard 时，单独的时间同步失效会暂停设定值发送。同步恢复、里程计重新通过时效检查后自动开始预热。
- `control.jsonl` 出现 `latched=true`/`fault_latched` 后，可恢复故障会在输入连续健康后解除锁存。核对 `control_recovered`、`control_offboard_exit_confirmed` 事件。
- 静态工况使用 `motion.mode: hover`。板载 LOS 估计需要避开近垂直视线，请配置带水平偏移的目标点位。
- 结束时在 launch 终端按 Ctrl+C；板载 orchestrator 会先停 control、继续 PTY↔UDP 转发直到消息间隔恢复，再写 `px4_release` 释放 PX4。已用 PTY/控制终端验证：Ctrl+C 后 `launch_rc=0`、约 0.3 s 退出、`cleanup_complete=true`、`control_stop.result=0`、`px4_release` 写出。不要用 detached `timeout`/`kill -9` 代替；`session-status.json` 只有 `cleanup_complete=true` 才算清理完成。

### 板载 SITL 验收报告

正式复验启动时加 `record_data:=true`。按上面的流程人工接管，完成后 Ctrl+C，等会话退出。把会话目录作为输入，在仓库根目录的已 source 终端运行以下命令，`SESSION` 指向刚结束的会话，`REPORT` 使用一个尚不存在的路径。

```bash
SESSION="$PWD/data/sessions/实际会话目录名"
REPORT="$SESSION.sitl-report.json"
/usr/bin/python3 bearing_only_guidance_sim/scripts/analyze_performance_trial.py \
  "$SESSION" --onboard-session --output "$REPORT"
```

报告用有效观测的 `observation_stamp` 对照 MCAP 采集时刻，再用 `tx_id`、TIMESYNC 和 ULog 核对非预热设定值。`observation_match.phase=udp_receive` 只描述包刚到时的插值区间，等待后续 ODOMETRY 的观测仍可能被估计器使用。仅在 PX4 已解锁 Offboard 且时间和设定值数值相符时计入采用证据。匹配窗口为 ±100 ms，用于离线核对。

报告单独给出首次连续 Offboard 窗口内的最近距离、失视和恢复、推力指令触限次数，以及最大指令倾角。旧会话仍可按存档阈值统计指令倾角次数。真值采样频率使用仿真时间，视觉接收频率使用主机单调时间。证据不足时报告仍会写出，命令返回 1。硬件验收见 [RK3588 台架报告](../rk3588_onboard/docs/README.md#status-2026-11-20)。

2026-11-23 复验中，开启相机时复现 `camera ros_gz_bridge` 退出 SIGSEGV。即使板载程序完成间隔恢复并正常退出，该会话仍记为 `cleanup_complete=false`，报告会保留相机桥的退出码。

## PlotJuggler 与话题

PJ 连接步骤、分类变量的意义、源头与流向，统一维护在 [PlotJuggler 字段词典](../docs/operations/plotjuggler_field_dictionary.md)。

注意：`/sim/imu/acceleration` 是比力，`/sim/guidance/acceleration_setpoint` 是指令预览；实际运动加速度见 `/sim/truth/custom_drone_0/acceleration_{ned,frd}`，不能用这两者替代。

### 最近距离读数

PlotJuggler 图像上的 `Min center distance` 由 [camera_fov_overlay.py](scripts/camera_fov_overlay.py) 写入 `/sim/camera/up/image_fov` 和启用 YOLO 时的 `/sim/camera/up/image_seeker`。它显示 Gazebo 世界 NED 系中本机 `base_link` 质心到目标模型原点的三维距离（m），仅用于显示。每次已解锁进入 Offboard 时重置，失视时继续使用有效真值，退出后保留最近距离并加 `(last)` 后缀。

Gazebo 以仿真时间 20 ms 为计划周期发布同步真值。叠字对同一时段内相邻有效样本的相对位置做线性插值，求三维线段到原点的最近点。跨无效样本、仿真重置或超过 30 ms 的间隔时只计入有效采样点。图像刷新率只影响数字在屏幕上的刷新速度。模型轮廓重叠时，两个参考点之间仍可能有实际间距。重新构建并启动新会话后生效。

退出 Offboard 或结束仍在 Offboard 的会话后，在会话目录运行 `rg 'Closest center distance' launch.log`。`sampled_min_m` 是只计采样点的最短距离，`min_m` 是叠字采用的最短距离，`correction_m` 是两者的差值。`sim_time_ns` 是最近点的仿真时间，`skipped_gaps` 统计超过 30 ms 而跳过插值的间隔，`target_minus_vehicle_ned_m` 依次为目标相对本机质心的北、东、下偏差（m）。

## 会话数据与完整录制

所有新会话的配置快照、运行日志和默认标定路径的 PX4 ULog 存在
源码项目的 `data/sessions/<会话名>/`（通过构建 provenance 定位源码项目）。
`data_dir:=/绝对路径` 可覆盖根目录；目录随会话唯一创建，不覆盖历史数据。
ROS launch 初始化时创建的旧日志路径保留为符号链接，实际文件存放在项目内。
子节点文本日志放在会话的 `node_logs/`。该目录已被 Git 忽略。

初始 ROS 日志目录（启动前的 `ROS_LOG_DIR`，未设置时通常为 `~/.ros/log`）
必须与 `data_dir` 位于同一文件系统。迁移使用重命名，以保留已打开日志句柄；
跨文件系统会在启动子进程前明确失败，不复制或删除原日志，也不创建目标会话或符号链接。
原始日志和 `startup-error.log` 保留在错误消息指出的源会话目录。
遇到此错误，将初始日志目录设在归档根目录所在文件系统，再重新启动，例如：

```bash
mkdir -p /mnt/sim-data/ros-log /mnt/sim-data/sessions
ROS_LOG_DIR=/mnt/sim-data/ros-log ros2 launch bearing_only_guidance_sim sitl.launch.py \
  data_dir:=/mnt/sim-data/sessions
```

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py record_data:=true
```

`record_data` 默认 `false`：保留原有配置/文本/PX4 日志，不创建 ROS bag。
设为 `true` 时，从启动阶段开始录制当前 ROS 域中全部可发现的话题（包括隐藏话题、
同步真值、PX4 输入输出、LOS 和完整约束诊断），但按消息类型排除
`sensor_msgs/msg/Image` 和 `sensor_msgs/msg/CompressedImage`（包含原始／叠加／深度图像），保存为会话下的 `rosbag/` MCAP。
无需另开记录终端，也不会自动解锁、起飞或切模式。跨进程发现之前的样本不能追溯；
“全部话题”不代表零丢样，也不录 Gazebo 内部未桥接数据或 ROS 服务调用。
图像仍可实时显示，但不会写入此录包；CameraInfo等标定消息继续保留。
对照实验保持录制开关一致；该排除规则从新启动的会话生效，已有录包不变。
录制进程意外退出会结束该 SITL 会话，避免把缺失数据当成完整实验。

正常降落上锁后在启动终端 Ctrl+C，等待所有进程退出（录制器有 30 秒退出宽限），
然后检查 `ros2 bag info /绝对路径/会话/rosbag` 的话题、数量和持续时间。
`recording.json` 仅记载录制请求，不是完整性验收证明。原始数据可离线生成分析摘要；
这里不并行启动另一套 JSONL 记录器。启动终端 `[SESSION DATA]` 显示真实保存位置。

## 日志与常见问题

### 启动终端输出说明

| 阶段 | 终端上看到的内容 |
|---|---|
| 框架与会话准备 | ROS launch 日志路径、`[SESSION DATA]`、两行 `[CONFIG]`、`[STARTING]` 和 ROS 2 字样 |
| 进程拉起 | launch 的进程名与 PID、QGC 进程启动时的字样、相机静态变换 |
| PX4 与 Gazebo 引导 | PX4 原版 ASCII 标志、Gazebo 世界启动时的字样、模型启动及 PX4 预检告警 |
| 数据流就绪 | 世界系统与目标状态、`[WORLD AVAILABLE]`、`[PX4 PARAMS]`、`[READY]` |
| 运行 | PX4 状态变化、故障告警和最近距离事件 |
| 关停 | `[SHUTDOWN]`、进程退出与异常 |

制导后端进程启动时会显示 `[BACKEND] ROS 2 Offboard` 或 `[BACKEND] Onboard` 及各自的 ASCII 字样。设置 `enable_guidance:=false` 时省略后端标识。

并行进程的消息可能交错。更详细的时间线、原始日志位置及已知相机桥关停问题见[启动终端输出详解](../docs/operations/startup_console.md)。

终端的 `[SESSION DATA]` 给出会话目录。完整解析配置可查 `camera.resolved.json`、`guidance.resolved.yaml` 及启用核心时的 `core.resolved.json`。PX4 PTY 的全量字节保存在 `px4_console.log`。

| 文件 | 用途 |
|---|---|
| `launch.log` | 进程输出、READY 与运行故障原因 |
| `px4_console.log` | 过滤前的 PX4 及其 PTY 中继的 Gazebo 输出 |
| `preflight.json` / `preflight.log` / `startup-error.log` | 启动预检和启动异常 |
| `targets.resolved.yaml` / `launch.resolved.json` | 实际目标配置、启动参数与 PX4 环境覆盖 |
| `guidance.resolved.yaml` / `core.resolved.json` / `los_estimator.resolved.yaml` | 最终跟踪控制配置，以及启用时的核心输入和 LOS 滤波配置 |
| `vehicle_performance.resolved.json` | 性能/自定义机体派生参数，加载性能配置时生成 |
| `px4_parameters.requested.json` / `px4_parameters.actual.tsv` / `px4_hte.actual.txt` | 标定会话的 PX4 请求、启动读回及 HTE 状态 |
| `px4_parameters.after_joystick.json` | joystick 输入后的映射复核和运行中增益调整记录 |
| `environment.json` / `px4_parameters/` | 环境清单和启动前已有 PX4 参数文件副本 |
| `camera.resolved.json` / `camera.resolved.yaml` / `camera_bridge.yaml` / `models/custom_drone/` | 相机解析配置、桥接配置和会话模型。JSON 含质心到光学原点的 FRD 杆臂。关闭相机时模型不含相机 |
| `session-status.json` | status、首个运行故障 first_failure、所有组件退出 component_exits、关闭异常 shutdown_errors、关闭是否干净 clean_shutdown、各组件状态 component_states、未终止组件 pending_components、是否全部退出 shutdown_complete、清理是否完整 cleanup_complete |
| `onboard/control-01/control.jsonl` / `control.resolved.json` | 板载模式的逐周期/视觉/匹配/发送/故障记录和解析配置 |
| `onboard/control-01.exit` / `onboard/bridge.jsonl` / `onboard/px4_release` | 板载子进程退出码、PTY↔UDP 桥事件和 PX4 关停释放标记。等待 PX4 首包时主动取消会记 `startup_aborted_before_px4`，此时 `.exit` 中的 `1` 表示板载子进程未启动 |

落地验收、关闭完成/归档、环境清单与离线评估以本次会话的 `environment.json`、`session-status.json` 和离线分析输出为准；历史验证报告已清理。

| 现象 | 处理方法或原因 |
|---|---|
| `No module named 'bearing_only_guidance_msgs'` | 先构建，再在当前终端 source ROS 与 workspace |
| 布局提示 target_distance 找不到旧 relative_position | 使用更新后的布局和 sim_truth，重启会话后重新连接；选择 `/sim/evaluation/target/relative_position`，不要继续使用旧布局副本 |
| 开了测角输入，但没有跟踪控制状态或轨迹 | 还需 enable_guidance；实际发送要求有效输入且已解锁进入 Offboard；接管前核对 ready |
| 没有图像，或图像接收率偏低 | 查看 launch.log、图像话题与相机 DDS 配置 |
| 暂停后真值不更新 | 正常；恢复后有 2 秒宽限。运行时 clock 或真值时间戳超过 2 秒不推进会结束会话，重复时间戳不刷新健康 |
| 删除目标、时钟回退或 epoch 改变后会话退出 | 选中目标/主机失效和模拟重置属于关键故障，需重新启动整组会话 |
| Ctrl+C 后 status=stopped，但有 bridge -11 | stopped 只表示已请求关闭；shutdown_complete=true 才表示全部受管进程已退出。clean_shutdown=false 和 shutdown_errors 保留关闭异常，二者与完成标志独立；日志同时显示 SHUTDOWN ERROR。ros_gz_bridge 关闭崩溃仍是独立遗留问题 |

已有同名目标不会被复用，创建冲突会结束会话。运行中不要使用 model-only 重置；当前 PX4 lockstep 会话不支持自动恢复模拟时间重置。会话 READY 还要求所需的绘图采样流、IMU、世界统计、主机/选中目标真值、唯一 clock，以及已启用的图像和 Bridge 链路正常。

## 依赖准备与构建

需要本机 ROS 2 Lyrical、可用的外部 PX4 SITL、MicroXRCEAgent；默认桌面启动还需要 QGC AppImage、Foxglove Bridge 和相机依赖。精确路径和环境要求见[环境复现](../docs/operations/environment_reproduction.md)。

如果尚未安装本项目的 Foxglove Bridge，从**仓库根目录**执行一次：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
source /opt/ros/lyrical/setup.bash
./bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh
```

安装器在项目内保存官方 deb、版本与校验信息。然后从**工作空间根目录**构建；修改 launch、源码配置或消息定义后也使用此命令：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

构建结束后，在实际运行 launch 的终端重新执行 `source install/setup.bash`。另一个终端中的 source 不会更新当前终端。

修改源码后按上面的命令重新构建。各项配置的加载位置和生效方式见[参数生效复核](#参数生效复核)。

### 构建主机版板载程序

使用板载后端时，完成上面的 ROS 2 工作空间构建，再执行以下命令。首次使用板载后端或更新其源码后都需要构建主机版。

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
cmake -S src/bearing_only_guidance/rk3588_onboard \
  -B src/bearing_only_guidance/rk3588_onboard/artifacts/build/runtime \
  -DCMAKE_BUILD_TYPE=Debug \
  -DMAVLINK_HEADERS="${MAVLINK_HEADERS:-/home/lazzzy/Projects/mavlink/out}"
cmake --build src/bearing_only_guidance/rk3588_onboard/artifacts/build/runtime \
  --target onboard_runtime -j 4
```

默认从构建 provenance 记录的源码根定位 host binary 和共享视觉配置；可用 `onboard_runtime:=`、`onboard_vision_config:=` 覆盖。

## 启动参数说明

布尔值使用 `true` / `false`。以下是常用参数，完整列表可从当前安装版本查询。

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py --show-args
```

### 世界与目标

| 参数 | 默认值 | 含义与可选值 |
|---|---|---|
| `world` | `baylands` | PX4 `Tools/simulation/gz/worlds/` 中的世界名称，例如 `default` |
| `camera_config` | 安装目录 `config/camera_up.yaml` | 视频与测角设备几何 |
| `target_config` | 安装目录 `config/targets.yaml` | 单一目标的运动模式和参数 |
| `target_release_gate` | `false` | 等待 `/sim/target/release` 后从初始位姿开始运动 |

每次会话将实际使用的配置写入 `targets.resolved.yaml`。旧启动参数 `target`、`target_path`、`target_speed`、`target_route_offset` 已退役。迁移规则见 [目标运动配置](config/README.md#目标运动配置)。

### 界面、相机与连接

| 参数 | 默认值 | 含义 |
|---|---|---|
| `enable_gui` | `true` | 显示 Gazebo 窗口；关闭后仿真服务仍运行 |
| `trace_gazebo_timing` | `false` | 记录前 150,000 个仿真步的时间和 ROS 发布耗时，正常退出后保存为会话目录中的 `gazebo-step-timing.csv` |
| `enable_qgc` | `true` | 启动 QGroundControl |
| `enable_bridge` | `true` | 启动 Foxglove Bridge，供 PlotJuggler/Foxglove 连接 |
| `enable_camera` | `true` | 启动机载相机图像、ROS 图像桥接、静态 TF 与图像健康检查；与理想测角独立 |
| `foxglove_port` | `8765` | Foxglove WebSocket 端口，默认地址 `ws://localhost:8765` |
| `camera_follow` | `true` | Gazebo GUI 启动后自动跟随机体 `custom_drone_0`，平滑跟随，偏移与 Entity Tree 右键 Follow 相同；需要 GUI，跟随失败仅报告降级；设为 `false` 使用固定视角 |
| `qgc_display_backend` | `auto` | QGC 显示后端：`auto`、`wayland`、`xcb` |
| `joystick_mapping` | 内置 TX16S SDL 映射 | 显式覆盖手柄映射字符串，一般保持默认 |

`enable_bridge` 控制 Foxglove Bridge；相机使用的 `ros_gz_bridge` 由 `enable_camera` 控制。

### 跟踪控制后端与板载

| 参数 | 默认值 | 含义 |
|---|---|---|
| `enable_guidance` | `true` | 跟踪控制总开关 |
| `enable_los_estimator` | `true` | 启动 ROS 估计器。ROS 跟踪控制使用 LOS 时会自动启用 |
| `enable_seeker` | `true` | 启动模拟测角。ROS 估计器需要测角输入 |
| `guidance_config` / `los_estimator_config` | 安装目录的对应 YAML | 跟踪控制及估计器参数 |
| `vehicle_performance_config` | 安装目录 `config/custom_drone.yaml` | 自定义机体配置 |
| `guidance_backend` | `ros` | `ros` 启动 ROS `core_nodes`；`onboard` 启动板载 `control`，不启动 ROS guidance/estimator |
| `onboard_runtime` | 源码根下 `rk3588_onboard/artifacts/build/runtime/onboard_runtime` | 主机版板载程序；ARM 二进制会因架构不符在启动检查中报错 |
| `onboard_vision_config` | 源码根下 `rk3588_onboard/config/flight-vision.json` | 测角编码和板载解码共用的 v1 映射，`port` 缺省 12345 |
| `onboard_baud` | `460800` | 板载 control 的串口/PTY 波特率，可选 57600/115200/460800/921600 |
| `onboard_seconds` | `3600` | 板载 control 会话上限；超长会话需重新启动 |
| `onboard_odometry_delay_ms` | `10` | SITL 板载桥的 MAVLink ODOMETRY（331）附加传输延迟，范围 0–100 ms |

`guidance_backend:=onboard` 时 `enable_guidance` 仍是总开关；板载模式强制启动模拟测角设备，并要求 `enable_seeker` 未被显式关闭。`enable_los_estimator` 的 ROS 估计器在板载模式不启动。

### 外部程序路径与超时

| 参数 | 默认值 | 含义 |
|---|---|---|
| `px4_dir` | `/home/lazzzy/Projects/PX4-Autopilot` | PX4 源码目录，须已准备好 SITL 构建和对应世界 |
| `qgc_appimage` | `/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage` | QGC 可执行 AppImage 路径 |
| `world_timeout` | `600` s | 等待 Gazebo 世界服务出现的墙钟上限 |
| `init_timeout` | `30` s | 世界服务出现后，等待基础数据流就绪的墙钟上限 |
| `imu_timeout` | `2` s | 运行时 PX4 IMU 时间戳不推进的墙钟超时；暂停豁免，恢复后给予同长度宽限 |

三个超时均须为有限正数。clock、真值和相机的运行停更检查另有固定 2 秒门槛，`imu_timeout` 不改变它们。

### PX4 空中接管补丁

空中 Offboard 接管的倾角限幅初始化由独立补丁 `environment/patches/px4-airborne-handover.patch` 提供；它不并入已应用的 `px4.patch`。在外部 PX4 目录执行：

```bash
git -C /home/lazzzy/Projects/PX4-Autopilot apply --check \
  /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/environment/patches/px4-airborne-handover.patch
git -C /home/lazzzy/Projects/PX4-Autopilot apply \
  /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/environment/patches/px4-airborne-handover.patch
cmake --build /home/lazzzy/Projects/PX4-Autopilot/build/px4_sitl_default --target px4 -j"$(nproc)"
g++ -std=c++17 -Wall -Wextra \
  -I /home/lazzzy/Projects/PX4-Autopilot/src/modules/mc_pos_control \
  /home/lazzzy/Projects/PX4-Autopilot/src/modules/mc_pos_control/test/TiltLimitHandoverTest.cpp \
  -o /tmp/tilt_limit_handover_test && /tmp/tilt_limit_handover_test
```

启动后从 `environment.json` 核对 `px4_head`/`px4_diff`，从 ULog `takeoff_status` 核对首次空中接管的 `tilt_limit` 对应 PX4 控制台 `param show MPC_TILTMAX_AIR` 的有效值；地面接管/起飞仍按原 LND→AIR 坡道。需要完整对照时使用 `record_data:=true`，见下方 ROS 记录说明。

## 默认机体与性能配置

默认加载安装目录的 `custom_drone.yaml`，顶层保存性能与控制参数，`airframe` 保存质量、几何、惯量和外观。可用 `vehicle_performance_config:=/绝对路径/配置.yaml` 选择其他完整配置。
项目 launch 仅运行 custom_drone。原生 X500 在外部 PX4 目录执行 `make px4_sitl gz_x500`。
独立 airframe 安装和统一机型配置见[操作指南](../docs/operations/custom_drone_configuration.md)。

该配置设置整机质量 1.2309012 kg、CAD 质心和机身中心惯量近似、234 mm 对角轴距、
距测角设备顶点 269.5 mm 的桨平面、四电机旋向和相应 PX4 控制分配。
总质量扣除了独立转子质量，并反算机身局部质心，保持整机汇总质量和质心正确。
6:1 静推力重新计算为约 72.4261 N，二次阻力初值为 0.0231378448。
三个角速度 K 从旧模型候选 0.28 启动；这只是待复核初值，不代表新机体已经调好。

外观使用 `models/custom_drone/meshes/demo_drone_mesh.stl`，按网格 X 前、Y 上、Z 右转换，
以网格中的测角设备顶点 `(0,162,0) mm` 对齐物理模型原点。旧外观和重复转子外观已隐藏，
整机 STL 内的桨叶暂不旋转，四个转子另保留临时旋转桨叶，机身保持深红色。碰撞使用半径 35 mm、长度 344.5 mm 的近似圆柱；
长度对齐网格尾端，半径仍为占位近似，不是完整 CAD 碰撞模型。旋翼质量/惯量和电机响应为已冻结的 X500 来源近似，显式配置在 airframe 中，运行不读取上游模型。反扭矩/推力比由顶层 `moment_constant` 配置（m，四电机共用），生成模型和 PX4 分配参数同步采用该值；当前值为 0.01。修改后构建、source 并重启会话。
按用户允许的近似，把 CAD 整机中心惯量用于机身，因此加入旋翼后实际汇总惯量会更大；
最终数值均写入会话 `vehicle_performance.resolved.json`。传感器暂共点放在机身质心，
安装外参待后续完善；当前真值仍按物理 base_link 质心采样，与整机汇总质心有约 4.55 mm
的竖直偏差，不能把这两个参考点混为一谈。

构建、启动和参数读回以本次会话的解析文件和 PX4 读回为准。

网格接入、Gazebo 渲染预览与质心对齐已按上述 STL 转换检查。

当前默认参数已验证配置加载、参数读回和有限工况的小幅偏航响应；降落阶段滚转、期望姿态输出、相机桥退出、极速和跟踪控制精度仍未完成验收。不能将理论 6:1 / 200 km/h 目标作为实测能力。

## 测试与进一步阅读

快速回归从**工作空间根目录**运行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon test --packages-select bearing_only_guidance_core bearing_only_guidance_sim
colcon test-result --verbose
```

日常回归包含 C++ 核心的状态机和回放，以及安装版 `core_nodes` 的 ROS 消息测试。后者用模拟时钟验证消息转换、失视切换、恢复和里程计重置。

默认跳过会启动仿真的重型验收。显式执行时，在已 source 的终端从**仓库根目录**运行，并让同一 ROS domain 的重型验收串行执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

前者检查三种目标轨迹，后者验证单目标话题、暂停恢复、正常关闭和删除目标后的失败清理。用 `-k guidance_session` 可单独运行未解锁的跟踪控制会话，覆盖三种目标运动模式。

- [接口约定](../docs/design/simulation_interfaces.md)与[坐标定义](../docs/design/coordinate_frames.md)：消息、有效性和坐标变换。
- [文档索引](../docs/README.md)：操作、设计与近期验收。

`test/manual_los_flight.py --test-loss-cycle` 是独立的自动化失视试验入口，会在 SITL 中自动解锁、起飞和切换模式，与上面的 QGC 人工流程分开使用。试验输出以各自会话的解析配置和 ULog 为准。原理见 [C++ 核心与 ROS 接口](../docs/design/independent_guidance_core.md)。
