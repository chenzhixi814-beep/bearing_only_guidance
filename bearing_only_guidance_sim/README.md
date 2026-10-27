# PX4 / Gazebo 仿真使用指南

## 编译

在工作区根目录执行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

修改源码目录中的 `config/guidance.yaml`（例如 `accel_max`）后，重新执行上述命令并重启仿真，默认启动才会读取更新后的安装配置。若通过 `guidance_config:=/绝对路径/guidance.yaml` 直接指定配置文件，修改该文件后只需重启仿真。

本包启动 PX4 SITL、Gazebo 和一个选中目标，可选相机、理想导引头与制导。**默认是靶机运动 + 人工飞行，制导关闭。** PlotJuggler 需要手动启动。

- [日常启动与关闭](#日常启动与关闭)
- [按场景选择启动命令](#按场景选择启动命令)
- [启动参数说明](#启动参数说明)
- [测角与制导如何工作](#测角与制导如何工作)
- [目标与相机配置](#目标与相机配置)
- [PlotJuggler 与话题](#plotjuggler-与话题)
- [首次准备与重新构建](#首次准备与重新构建)
- [日志与常见问题](#日志与常见问题)
- [测试与进一步阅读](#测试与进一步阅读)

## 日常启动与关闭

已经构建好的工作空间，在**每个实际启动的终端**执行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

不加参数时使用以下配置：

| 项目 | 当前默认行为 |
|---|---|
| 世界 | `baylands`，首次可能下载资源 |
| 目标 | 仅生成 `target_drone`，10 m/s、直线、向北偏移 0 m |
| 主机 | X500 在 ENU 原点附近地面出生，机头向东，需人工起飞 |
| 靶机 | 从东侧 5500 m、高度 50 m 向西运动 |
| 桌面与图像 | 启用 Gazebo GUI、QGC、Foxglove Bridge 和相机 |
| 导引头与制导 | 均关闭；不会生成本项目的 Offboard 心跳和轨迹指令 |

看到 `[STARTED]` 表示进程已启动；看到 `[READY] Complete session` 表示会话基础数据流已就绪。制导另有自己的 ready 状态，见[接管步骤](#测角与制导如何工作)。

结束时在 launch 终端按 **Ctrl+C**，终端设置会立即恢复，等清理完成后再启动下一次；重复 Ctrl+C 会加快 PX4 进程组回收。切换目标、路径、制导方式或安装配置都需要重启会话。

## 按场景选择启动命令

以下命令均在完成上述 `source` 后执行。参数格式是 `参数名:=值`，未写出的参数沿用默认值；多行命令中的 `\` 表示续行。

### 1. 人工飞行，观察运动靶机

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone \
  target_speed:=10 target_path:=straight target_route_offset:=0
```

改成 **20 m/s、正弦路径、航路向北偏移 400 m**：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone \
  target_speed:=20 target_path:=sine target_route_offset:=400
```

### 2. 人工飞行，同时观察模拟导引头角度

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_seeker:=true
```

只增加测角输出，不发送控制指令。观察静止红球时把 `target` 改为 `target_point`。

### 3. 静止红球，人工飞行

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py target:=target_point
```

### 4. 静止红球，沿视线方向定速追踪

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_point enable_guidance:=true \
  guidance_method:=velocity_los
```

### 5. 静止红球，真值比例导航 PN

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_point enable_guidance:=true \
  guidance_method:=pn_truth
```

**两种目标均支持四种制导方式，可独立选择。** 所有节点读取同一份 `targets.resolved.yaml`，目标在启动时确定，切换需重启。`enable_guidance` 是总开关，`guidance_method` 只负责选算法。

靶机也可使用同一制导链路，例如：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=straight enable_guidance:=true guidance_method:=velocity_los
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=sine enable_guidance:=true guidance_method:=pn_truth
```

### 6. 简化运行：使用 default 世界，关闭 QGC 与 Gazebo 窗口

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  world:=default enable_qgc:=false enable_gui:=false
```

相机和 Foxglove Bridge 仍开启。需要关闭时分别追加 `enable_camera:=false`、`enable_bridge:=false`。关闭 Gazebo GUI 后，相机仍需渲染环境；本项目尚未验收无 DISPLAY 的 EGL 部署。

## 启动参数说明

以下列出全部公开 launch 参数。布尔值使用 `true` / `false`。查看当前安装版本的参数列表：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py --show-args
```

### 世界与目标

| 参数 | 默认值 | 含义与可选值 |
|---|---|---|
| `world` | `baylands` | PX4 `Tools/simulation/gz/worlds/` 中的世界名称，例如 `default` |
| `target` | 空，使用 YAML | `target_drone` 运动靶机；`target_point` 静止红球。每次仅生成一个；当前 YAML 默认选靶机 |
| `target_speed` | 空，使用 YAML 的 `10` | 靶机名义速度覆盖，只接受 `10` 或 `20`，单位 m/s；与主机制导速度无关 |
| `target_path` | 空，使用 YAML 的 `straight` | 靶机路径覆盖：`straight` 向西直线；`sine` 向西正弦曲线 |
| `target_route_offset` | 空，使用 YAML 的 `0` | 航路中心线相对固定地面起飞点向北偏移，只接受 `0` 或 `400`，单位 m；用于 straight/sine |
| `target_config` | 安装目录 `config/targets.yaml` | 目标 YAML 路径，提供位置、运动及默认目标；可传自定义文件的绝对路径 |

**覆盖优先级：命令行非空目标参数 → 指定 YAML → YAML 缺失 `motion.scenario` 时补入兼容默认值。** 选择红球时，忽略 `target_speed`、`target_path`、`target_route_offset` 并提示；旧 hover/line/circle 模式忽略不适用的 route_offset 覆盖。实际使用的配置保存为会话日志中的 `targets.resolved.yaml`。

### 导引头与制导

| 参数 | 默认值 | 含义与生效条件 |
|---|---|---|
| `enable_seeker` | `false` | 启动理想导引头，输出视线角度；可用于任一目标。开启制导时自动启用 |
| `enable_guidance` | `false` | 启动制导节点，使用选中目标；开启后仍需人工解锁、起飞和切入 Offboard |
| `guidance_config` | 包内 `config/guidance.yaml` | 所有制导数值和各方法约束模式的唯一配置入口；启动解析、打印并保存到会话目录 |
| `guidance_method` | YAML 的 `default_method`（`pn_truth`） | 可选算法选择：`velocity_los` / `pursuit_truth` / `pn_truth` / `parallel_truth` |

旧数值参数 `guidance_speed`、`pn_gain`、`pn_forward_accel`、`pn_accel_max` 和 `constraint_mode` 一旦传入即报错，错误给出对应 YAML 字段。复制 YAML 后通过 `guidance_config:=/绝对路径/guidance.yaml` 选择实验配置；修改需重启。全局 `enable_fov_constraints: false` 默认关闭 PN、纯追踪和平行接近的视场与能力筛选；设为 `true` 后三者统一启用 `static_filter`。速度基线不使用此开关。启动日志打印并在会话 `guidance.resolved.yaml` 保存最终值。当前 PN 使用旧版固定前向 5 m/s²、PN 专用上限 10 m/s²、增益 3；新版接近速度反馈参数保留但不参与当前指令。公共 `accel_max` 以当前 YAML 为准。纯追踪的 `speed` 与平行接近的 `closing_speed` 分别为 1 m/s，速度误差增益分别为 1。纯追踪速率低于目标速率时不保证追上目标。

### 界面、相机与连接

| 参数 | 默认值 | 含义 |
|---|---|---|
| `enable_gui` | `true` | 显示 Gazebo 窗口；关闭后仿真服务仍运行 |
| `enable_qgc` | `true` | 启动 QGroundControl |
| `enable_bridge` | `true` | 启动 Foxglove Bridge，供 PlotJuggler/Foxglove 连接 |
| `enable_camera` | `true` | 启动机载相机图像、ROS 图像桥接、静态 TF 与图像健康检查；与理想测角独立 |
| `foxglove_port` | `8765` | Foxglove WebSocket 端口，默认地址 `ws://localhost:8765` |
| `camera_follow` | `false` | 启用 Gazebo GUI 相机跟随；需要 GUI，跟随失败仅报告降级 |
| `qgc_display_backend` | `auto` | QGC 显示后端：`auto`、`wayland`、`xcb` |
| `joystick_mapping` | 内置 TX16S SDL 映射 | 显式覆盖手柄映射字符串，一般保持默认 |

`enable_bridge` 控制 Foxglove Bridge；相机使用的 `ros_gz_bridge` 由 `enable_camera` 控制。

### 外部程序路径与超时

| 参数 | 默认值 | 含义 |
|---|---|---|
| `px4_dir` | `/home/lazzzy/Projects/PX4-Autopilot` | PX4 源码目录，须已准备好 SITL 构建和对应世界 |
| `qgc_appimage` | `/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage` | QGC 可执行 AppImage 路径 |
| `world_timeout` | `600` s | 等待 Gazebo 世界服务出现的墙钟上限 |
| `init_timeout` | `30` s | 世界服务出现后，等待基础数据流就绪的墙钟上限 |
| `imu_timeout` | `2` s | 运行时 PX4 IMU 时间戳不推进的墙钟超时；暂停豁免，恢复后给予同长度宽限 |

三个超时均须为有限正数。clock、真值和相机的运行停更检查另有固定 2 秒门槛，`imu_timeout` 不改变它们。

## 测角与制导如何工作

`enable_seeker` 模拟导引头输出：从主机/目标真值计算 C 系视线角 `q_beta`、`q_alpha`（rad），发布 `/seeker/observation`。当前为无噪声、无延迟、零杆臂的有限矩形视场模型：目标中心在相机后方或画面外时无效；处于每侧 5% 的边缘裕量区时测角仍有效，但 reason 为 MARGIN_VIOLATION。不模拟遮挡或图像识别。输出还包括有效标志、采样时间和无效原因。

| 开关与飞机状态 | 制导程序的行为 |
|---|---|
| `enable_guidance:=false` | 不启动制导节点，不发布本项目的 Offboard 心跳、轨迹指令或 `/sim/guidance/*` 预览；单独开启 seeker 仍可测角 |
| `enable_guidance:=true`，保持手动模式 | 自动开启 seeker；输入有效时发送 Offboard 心跳和诊断/预览，连续有效心跳超过 1 秒后制导 ready |
| `enable_guidance:=true`，已解锁且进入 Offboard | 输入有效、ready、未故障锁定时，向 PX4 发送所选模式的速度或加速度轨迹指令 |

遥控器拨杆只请求切换 PX4 模式，不会启动 ROS 节点。关闭制导且没有其他外部控制源时，PX4 缺少有效 Offboard 信号，不能正常进入或维持 Offboard。

四种接口选项（其中三类名义加速度制导）的输入和输出：

| 方式 | 控制输入 | 发给 PX4 的指令 |
|---|---|---|
| `velocity_los` | 理想测角 + 观测时刻的 PX4 估计姿态 | 沿视线方向、模长为 methods.velocity_los.speed 的速度 |
| `pursuit_truth` | 同步真值 LOS 与本机速度 | v_des = speed × LOS，a = velocity_gain × (v_des − v_own) |
| `pn_truth` | 同一真值快照的相对位置和速度 | 保留 PN 横向项 + 沿 LOS 加速 |
| `parallel_truth` | 同步真值 LOS、本机与目标速度 | v_des = v_target + closing_speed × LOS，再由速度误差生成加速度 |

当前 PN 已切回旧版固定前向：`gain*max(Vc,0)*u_dot + legacy_forward_accel*u`，合成后按 `legacy_accel_max` 整体缩放。在线和离线名义计算均调用 `acceleration_legacy()`；[新版侧向优先分配](../docs/design/pn_allocation.md)函数保留供公式研究。新版固定点试飞的近圆绕行证据见[采样记录](../docs/verification/artifacts/2026-10-26-pn-fixedpoint-new-live/README.md)。

诊断 `/sim/guidance/constraints` 保留 `unsaturated`、`nominal`、`selected`、`executed`；当前 PN 的 `pn_allocation.formula=legacy_fixed_forward`，顶层 `saturation_ratio` 表示合成后的整体缩放比例。发布确认中的 float32 数组逐项转换为 Python float；轨迹数据与门控语义不变。

PN 使用同一真值快照中选中目标减主机的位置与完整速度（包含运动目标速度），不使用 seeker 测角作为控制输入。速度模式的目标真值仅用于诊断，不参与速度控制。选中目标无效时不回退到另一目标；未选目标无效不阻塞制导。

`/sim/guidance/los_rate_ned` 也是基于真值的角速率参考，当前没有从导引头角度估计角速率的链路。

**人工接管步骤：**

1. 选择目标并使用 `enable_guidance:=true` 启动，等待会话 `[READY]`。
2. 初始化期间保持机体静止；待真值参考原点建立后，人工解锁、起飞。
3. 等待制导日志 `ready: switch to Offboard using the mode switch`，或确认 `/sim/guidance/status.ready=true`。
4. 用已配置的遥控器拨杆切入 Offboard。切回手动后立即停止发轨迹指令，输入有效时继续心跳。

节点不自动解锁、起飞、切模式或降落，也没有到达自动停止/减速逻辑。接管中输入故障会停止指令并锁定，需人工切出 Offboard 后再重新准备。`/sim/guidance/*_setpoint` 是监视预览；实际是否向 PX4 发出轨迹指令看 `status.setpoint_published`。

启动统一设置 `MC_AIRMODE=2`（Roll/Pitch/Yaw），使 Acro 零油门时仍可通过提高部分电机推力控制三个轴，更接近穿越机的 Acro + Airmode。使用独立解锁/上锁按钮或开关，不使用油门加偏航摇杆组合解锁；Airmode 不提供自动回正或保高。覆盖值记录在 `launch.resolved.json`，加速度会话还会只读核对运行实值。

## 目标与相机配置

源码配置为 [config/targets.yaml](config/targets.yaml) 和 [config/camera_up.yaml](config/camera_up.yaml)。修改源码配置后需[重新构建](#首次准备与重新构建)并重启；已经运行的会话使用自己的解析副本。自定义目标文件可直接指定 `target_config:=/绝对路径/targets.yaml`。

- **红球**：默认 ENU 位置 `(0, 0, 20)` m，静止。
- **靶机**：默认 ENU 出生点 `(200, 0, 50)` m。straight 从正 X 向西出发，在 `[-start_distance, +start_distance]` 之间匀速往返，Y 和高度不变，周期为 `4 * start_distance / speed`；到达端点立即反向，机头同步转向，不模拟真实转弯加速度。例如出生点 `(500, 0, 50)`、速度 10 m/s 时，100 s 到达 X=-500，200 s 回到 X=500 并重复。sine 默认振幅 50 m、波长 200 m（沿 X 推进 200 m 完成一次完整摆动），在相同的正负 X 边界沿原曲线往返，端点立即反向；使用弧长查表近似保持沿曲线的名义速度，机头沿速度方向。完整往返周期为两倍单程曲线弧长除以速度，不再等于直线模式的周期。0/400 m 偏移始终相对固定地面起飞点，主机移动不会改变航路。
- **自定义运动**：straight/sine 的出生 x/y 来自 `motion.scenario.start_distance/route_offset`，高度来自 `position.z`。旧 hover/line 使用 `position.x/y`；circle 从红球配置中心西侧半径处开始，即使没有生成红球也可使用。旧 YAML 可省略 scenario，缺省值为 5500、0、50、1000。默认八组合采用 1 cm 位置 / 0.1% 速度误差回归门槛；任意自定义曲线只采用近似名义速度。
- **图像相机**：当前 `tilt_deg: 45.0`，正上视向机头偏转 45°；0° 正上视、90° 正前视。640×480 RGB8、50 Hz、90° 水平视场、0.1–1000 m 成像范围。靶机初始水平距离约 200 m，是否出现在图像中取决于主机位置和相机朝向。

相机光心、TF 平移和真值观测原点均为机体原点，height_m 只接受 0。width/height、水平完整视场 horizontal_fov（rad）、安装 tilt_deg 和每侧裕量 margin_x/margin_y 唯一来源为 camera_up.yaml。采用正方形像素针孔，f = width / (2 tan(horizontal_fov/2))，垂直视场由宽高比推导；相机内参监控也随配置变化。安装角同时供相机、测角和制导使用；关闭图像相机不会取消该角度配置。靶机是无碰撞、无独立飞控的可视模型，由唯一的 C++ 世界系统驱动运动。

## PlotJuggler 与话题

1. 手动启动 PlotJuggler，在 Sources 中连接 Foxglove Bridge：`ws://localhost:8765`。
2. 选择需要的话题，启用 **Use the timestamp in the message (if present)**。
3. 加载仓库中的 [plotjuggler/IMU_Data_camera_up.pj4.xml](../plotjuggler/IMU_Data_camera_up.pj4.xml)，可查看图像、电机与制导页面；不需要这些页面时也可使用[原布局](../plotjuggler/IMU_Data.pj4.xml)。

布局只保存绑定，不会自动建立数据源；空会话直接载入布局出现 `No data is loaded` 时，先连接并选择话题。切换时间源后清空旧缓存。图像大数组策略设为 Skip、阈值 500，避免把像素展开为曲线；图像布局建议实时跟随、缓存 5 秒。

| 话题 | 内容与出现条件 |
|---|---|
| `/sim/truth/snapshot` | 世界 NED 同步真值；未选目标 valid=false，数值为 NaN |
| `/sim/truth/x500_0/state` | 主机真值；位置相对 EKF 参考建立时刻的 Gazebo 真值原点 |
| `/sim/truth/target/state` | 当前选中目标的状态，红球/靶机共用；位置相对 Gazebo 世界原点 |
| `/sim/estimate/x500_0/{position,velocity,attitude}` | 带采样时间戳的 PX4 估计数据 |
| `/sim/imu/{gyro,acceleration}` | 带采样时间戳的 IMU 数据 |
| `/sim/camera/up/{image_raw,camera_info}` | 相机图像与内参，需 enable_camera |
| `/seeker/observation` | 理想测角，需 seeker 或 guidance |
| `/sim/guidance/status` | 制导 ready、接管、心跳和实际轨迹发布状态，需 guidance |
| `/sim/guidance/los_rate_ned` | 真值 LOS 角与角速率参考，需 guidance |
| `/sim/guidance/velocity_setpoint` | 速度模式预览；PN 使用 acceleration_setpoint |
| `/sim/evaluation/target/relative_position` | 当前目标减主机的世界 NED 相对位置，红球/靶机共用 |
| `/sim/motors/speed_command` | 四电机转速指令，单位 rad/s，作为监视值 |

两个布局均使用公共目标接口；`target_pos&vel` 显示选中目标的位置/速度，`guidance_target` 显示目标相对位置及距离。切换红球/靶机时保持同一布局。目标状态与评估只发布公共 `target` 话题，不再发布 `target_point` / `target_drone` 的旧状态或红球评估别名。快照内部仍保留原消息字段，不代表生成了多个目标。

`guidance_seeker` 直接绘制 `q_beta`、`q_alpha`，单位 **rad**；不再创建依赖可选 seeker 的 rad→deg 布局变换。seeker 或 guidance 未启用时，对应原始曲线可以留空，基础页面仍可加载。姿态角页保持 deg。连接数据源时至少选择以下四路；否则其姿态/距离变换仍会因缺输入而失败：

```text
/sim/estimate/x500_0/attitude
/sim/truth/x500_0/state
/sim/truth/target/state
/sim/evaluation/target/relative_position
```

修改前已经启动的 sim_truth 不会自动采用新接口，需重启会话。PJ 中先停止旧数据源并清空旧数据集，再重新连接、载入仓库中的新布局；仅重载布局不会清除旧话题缓存。

真值速度为 NED，姿态为 FRD 到世界 NED 的四元数；角速度和加速度未提供时为 NaN。原始 `/fmu/...` 数据保留。Bridge 向客户端开放 `/fmu/...`、`/sim/...`、`/seeker/...`，`/clock` 用于 ROS 内部仿真时间。墙钟话题频率随仿真速度变化，不能直接等同于仿真采样率。

## 首次准备与重新构建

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

## 日志与常见问题

每次启动的 ROS 会话日志目录会显示在终端输出中，包含：

| 文件 | 用途 |
|---|---|
| `launch.log` | 进程输出、READY 与运行故障原因 |
| `preflight.json` / `preflight.log` / `startup-error.log` | 启动预检和启动异常 |
| `targets.resolved.yaml` / `launch.resolved.json` | 实际目标配置、启动参数与 PX4 环境覆盖 |
| `environment.json` / `px4_parameters/` | 环境清单和启动前已有 PX4 参数文件副本 |
| `camera.resolved.json` / `camera_bridge.yaml` / `camera_models/` | 相机解析配置和模型覆盖层，启用相机时生成 |
| `session-status.json` | status、首个运行故障 first_failure、所有组件退出 component_exits、关闭异常 shutdown_errors、关闭是否干净 clean_shutdown |

| 现象 | 处理方法或原因 |
|---|---|
| `No module named 'bearing_only_guidance_msgs'` | 先构建，再在当前终端 source ROS 与 workspace |
| 布局提示 target_distance 找不到红球 relative_position | 使用更新后的布局和 sim_truth，重启会话后重新连接；选择 `/sim/evaluation/target/relative_position`，不要继续使用旧布局副本 |
| 开了 seeker，但没有制导状态或轨迹 | 还需 enable_guidance；实际轨迹还要求 ready、armed、Offboard 等条件 |
| 没有图像，或图像接收率偏低 | 查看 launch.log、图像话题与相机 DDS 配置，见[相机诊断](../docs/operations/sitl_runtime_details.md#机体上视-rgb-相机) |
| 暂停后真值不更新 | 正常；恢复后有 2 秒宽限。运行时 clock 或真值时间戳超过 2 秒不推进会结束会话，重复时间戳不刷新健康 |
| 删除目标、时钟回退或 epoch 改变后会话退出 | 选中目标/主机失效和模拟重置属于关键故障，需重新启动整组会话 |
| Ctrl+C 后 status=stopped，但有 bridge -11 | stopped 只表示已请求关闭；clean_shutdown=false 和 shutdown_errors 保留异常，日志同时显示 SHUTDOWN ERROR。ros_gz_bridge 关闭崩溃仍是独立遗留问题 |

已有同名目标不会被复用，创建冲突会结束会话。运行中不要使用 model-only 重置；当前 PX4 lockstep 会话不支持自动恢复模拟时间重置。会话 READY 还要求五路绘图采样流、IMU、世界统计、主机/选中目标真值、唯一 clock，以及已启用的图像和 Bridge 链路正常。

## 测试与进一步阅读

快速回归从**工作空间根目录**运行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
```

默认跳过会启动仿真的重型验收。显式执行时，在已 source 的终端从**仓库根目录**运行，并让同一 ROS domain 的重型验收串行执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

前者检查 13 个轨迹用例及错误起点负向用例；后者分别启动红球与靶机，验证 READY、单目标话题、暂停恢复、正常关闭和删除目标后的失败清理。另有六组制导会话：红球、straight 靶机、sine 靶机各运行两种算法，验证会话/制导 ready、有限预览、心跳、无轨迹发布及进程清理。可用 `-k guidance_session` 单独运行。这些会话不解锁、不起飞、不切模式；实际轨迹门控与故障锁定由自动计算测试覆盖。完整 SITL 测试启用相机/测角，关闭 GUI、QGC 和 Foxglove。

- [运行细节与诊断](../docs/operations/sitl_runtime_details.md)：采样时间轴、PN 公式、速度上限、相机/DDS、探针、电机与推力参数。
- [接口约定](../docs/design/simulation_interfaces.md)与[坐标定义](../docs/design/coordinate_frames.md)：消息、有效性和坐标变换。
- [单目标验证记录](../docs/verification/2026-10-23-single-target.md)：实测结果、退出异常和验收边界。
- [文档索引](../docs/README.md)：其他操作、设计、算法参考和历史记录。

关闭流程、PTY 回归和依赖崩溃证据见 [2026-10-24 退出验证](../docs/verification/2026-10-24-shutdown.md)。


## 即时视场筛选与对照实验

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=sine target_speed:=20 \
  enable_guidance:=true guidance_method:=parallel_truth \
  guidance_config:=/绝对路径/guidance.yaml
```

三类加速度模式在跟踪时只启用 acceleration 心跳，position/velocity/jerk 设 NaN，航向朝向目标水平投影，竖直视线保持航向。参数与能力上限见 [config/guidance.yaml](config/guidance.yaml)：速度误差增益、合加速度、速度、倾角、归一化推力、jerk、航向变化及求解预算。当前 PN 使用 `legacy_accel_max` 整体限幅；纯追踪、平行接近使用公共 `accel_max`。平行接近依赖目标真值速度，本轮不能视为纯方位可实现方案。

关闭 `enable_fov_constraints` 时，链路为同步真值 → 名义加速度/航向 → `accel_max` 合模长限幅 → 人工 Offboard 门控。目标出画面、深度非正或速度超筛选包络均不触发保持，不调用选择器、约束复核或优化器；实际视场仅作诊断，不清空发布历史。保留 NED 公式、航向计算与已标定推力映射，加速度不额外叠加重力。

开启时链路为同步状态 → 名义加速度/航向 → 即时筛选 → 人工 Offboard 门控。检查目标正深度、带裕量矩形视场、加速度/倾角/推力、当前速度及指令变化。可行名义指令原样通过；否则以三轴加速度和 yaw 为四维变量执行 SLSQP，目标仅为偏离名义指令与上一指令的代价，没有居中代价。上一指令只在 PX4 轨迹发布成功后记录；预览与位置保持不进入加速度历史，保持时清空该历史；首次恢复无变化约束。速度已越限则本周期无解；到达边界时禁止继续向外加速，同时检查 v+a×dt 的速度包络；这不保证整个未来轨迹可行。

启用加速度实验时，先从实际 X500 与相机覆盖 SDF 的质量、四个相同电机常数和最大转速计算悬停推力（当前为 0.296013），模型不满足四旋翼标定假设则拒绝启动。设置 THR_MDL_FAC=1、SIM_GZ_EC_MIN1…4=0，SIM_GZ_EC_MAX1…4 保持模型值 1000，使稳态推力与指令线性对应。再固定 PX4 的 MPC_ACC_DECOUPLE、MPC_THR_HOVER、MPC_THR_MIN/MAX、MPC_TILTMAX_AIR；会话脚本在完成这组标定后于 rcS 后停止本机 PX4 的 mc_hover_thrust_estimator，以保持固定映射。加速度实验直接运行已经构建的 PX4 二进制；人工飞行和 velocity_los 保留原 make 入口与 HTE。这会改变加速度实验中 Acro 的油门曲线；普通手动会话不应用这组推力曲线改动。MC_AIRMODE=2 与 MAN_ARM_GESTURE=0 配套使用，请设置独立解锁/上锁按钮。接收到有效 joystick 输入后，独立只读监视器每 2 秒读取实际映射参数，保存 px4_parameters.after_joystick.json；失配使会话失败，不静默改回。未接入 joystick 时不会生成此文件。源 PX4 文件不修改；加速度实验复制已有标定到会话 px4_rootfs，参数写入留在会话内。

开启筛选时，求解结果须独立复核；18 ms 预算超时或无解时，仅能沿用当前状态复核通过的上一指令，否则在 Offboard 内捕获并持续发布固定 PX4 局部位置与航向保持，心跳切换到 position，继续计算和重试；不锁存。**即时可行只表示候选期望姿态在当前几何下可行，不保证姿态过渡持续可见。** 接管仍须手工完成；评估终止不向飞控发送停止/降落指令。

`/sim/guidance/constraints` 是 JSON String 诊断，含真值来源/采样时间、名义/选用/诊断候选指令、修正及失败原因、各约束余量、当前速度、实际和期望姿态的像素裕量/失视、期望倾角/推力、名义加速度饱和标志、选择器和整个计算周期耗时。使用以下只读记录器，在人工进入 Offboard 后以 10 m 或 120 s 结束评估窗口（仍须人工退出控制）：

```bash
python3 install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/scripts/record_guidance_comparison.py --output /tmp/trial.jsonl
```

从工作区根目录执行。三方法 × enable_fov_constraints=false/true × 静止点、straight/sine（10/20 m/s）须保持同一初态、各方法的 YAML 速率与能力限制；每次试验重启会话。距离只用于真值几何和评估，不进入速度追踪/平行接近的名义指令。

静态扫描和理想加速度模型对照可直接复现：

```bash
python3 install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/scripts/analyze_static_guidance.py --output /tmp/static-guidance
```

开关验证见 [本轮验证报告](../docs/verification/2026-10-26-fov-switch.md)。设计见 [即时约束设计](../docs/design/static_fov_guidance.md)，既有离线数据与验证边界见 [本轮验证报告](../docs/verification/2026-10-25-static-guidance.md)。

真值加速度方法在手动阶段持续计算且不发布 PX4 轨迹；armed+Offboard 后直接接入当周期指令，不增加等待、低速、倾角、持续可见或起步斜坡条件。开启筛选时还要求实际目标可见且候选可用；实际失视（包括尚未首次可见）时进入固定位置保持。保持目标只在进入时捕获，要求 PX4 局部位置 xy_valid/z_valid、位置与航向有限且年龄≤100 ms；不使用世界真值位置。开启筛选时，重新可见且指令可用就直接恢复；两种设置下退出/解除 armed 均清除执行历史，无效或过期真值及现有输入故障处理均继续生效。不会自动搜索目标。保持是减速后定点，不是瞬停。

变化限制只参考实际发布的加速度及实际时间间隔；首次/恢复首条允许阶跃。重复时间不推进轨迹，发布间隔>100 ms 或加速度真值年龄>100 ms 按输入故障处理。位置保持与加速度轨迹的其他控制向量均为 NaN，心跳标志随接口切换。状态为 preview/tracking/holding/fault，原因区分等待首次可见、实际失视、筛选无候选。诊断含未限幅公式输出 `unsaturated`、限幅后指令 `nominal`、实际发布 `executed`、名义航向及源/控制时间。旁路时 `constraints_checked=false`、三项可行性为 null、余量为空、选择器耗时为零，避免将未检查误记为约束可行；序列化失败只跳过诊断。

启动只读核验值保存在会话 px4_parameters.actual.tsv 与 px4_hte.actual.txt，请求值另存 px4_parameters.requested.json。不能按参数元数据推断速度 30 被裁剪为 20/8/4。详见 [控制与保持设计](../docs/design/static_fov_guidance.md)。


空中接口验收先于制导闭环验收。设置 `enable_guidance:=true guidance_interface_test:=true`，启动器将制导节点替换为独立阶跃工具，沿用同一标定与 PX4 实验配置，确保只有一个轨迹发布者。该开关默认为 false，且要求选用加速度方法。工具等待操作者发送零指令或单轴 ±1、±2 m/s²：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_guidance:=true guidance_interface_test:=true
# 另一终端，先选零指令并等待有效心跳，再由操作者切入 Offboard
ros2 topic pub --once /sim/interface_test/command geometry_msgs/msg/Vector3 '{x: 0.0, y: 0.0, z: 0.0}'
# 操作者逐次改变各轴指令，NED 中 z<0 为向上
ros2 topic pub --once /sim/interface_test/command geometry_msgs/msg/Vector3 '{x: 1.0, y: 0.0, z: 0.0}'
```

操作者自行解锁、起飞与切换模式；工具不发送这些命令。会话目录的 `interface-test.jsonl` 记录命令、真值速度差分得到的运动加速度、速度、倾角与 Offboard 状态。原始数据不自动宣告通过，须选取低速、姿态稳定且阶跃已稳定的窗口，排除切换瞬态、人工飞行与退出样本。零指令垂直偏差目标 <0.3 m/s²，各轴 ±1、±2 m/s² 阶跃平均误差目标 <0.5 m/s²。未完成这些测试，只能报告数学、参数读回与未解锁状态机验证，不能称接口响应或飞行闭环通过。详细结果与待执行项见 [执行链路验证记录](../docs/verification/2026-10-25-execution-chain.md)。
