# PX4 / Gazebo 仿真使用指南

本包将 PX4 SITL、Gazebo、单个目标及 ROS 2 数据链路组成一个会话。**默认使用自定义机体和移动参考机，测角设备、LOS 估计器与跟踪控制均开启，跟踪控制方法为 `pn`；当前源码配置为 `methods.pn.truth: false`（模拟测角设备 LOS）。** PlotJuggler 手动启动；跟踪控制接管仍需人工解锁、起飞和切入 Offboard。自动试验工具同样按当前飞机状态接管，不要求固定位置、速度或航向。

首次使用先完成[依赖准备与构建](#依赖准备与构建)，已有安装可直接看[日常启动与关闭](#日常启动与关闭)。以下默认值以当前源码配置为准；安装副本只有重新构建后才更新。

- [依赖准备与构建](#依赖准备与构建)
- [日常启动与关闭](#日常启动与关闭)
- [按场景选择启动命令](#按场景选择启动命令)
- [启动参数说明](#启动参数说明)
- [默认机体与性能配置](#默认机体与性能配置)
- [目标与相机配置](#目标与相机配置)
- [PlotJuggler 与话题](#plotjuggler-与话题)
- [日志与常见问题](#日志与常见问题)
- [测试与进一步阅读](#测试与进一步阅读)

## PN 姿态跟踪控制与三模式

跟踪控制仅向 PX4 发送姿态与推力；失锁 holding 仍发送位置保持。修改 [guidance.yaml](config/guidance.yaml) 后重新构建、source 并重启：

```yaml
attitude_guidance:
  mode: pn          # pn / center / blend
  blend_weight: 0.5 # 无量纲 [0,1]，越大越偏向居中
```

PN 公式和输入来源保持独立：`methods.pn.truth: true` 使用同步真值，false 使用模拟测角设备经 LOS 估计后的数据；当前源码配置为 false。两种目标共用 PN；`guidance_method`、`guidance_speed`、`guidance_interface_test` 已删除，传入会报退役错误。节点旧 `--method/--speed` 由 argparse 拒绝。

| 模式 | 姿态 | 推力 |
|---|---|---|
| pn（默认） | 原 PN 加速度转换 | PN 推力 |
| center | 光轴最短旋转对准 LOS | 标定 thrust_max |
| blend | PN 与 center 最短路径插值 | PN 推力 |

center 当前约 6×悬停推力，无速度／高度闭环及角度安全门，仅作受控仿真指向实验。blend 权重为 1 时姿态与 center 相同，推力仍为 PN 推力。三模式不保证动态保视或到达。

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py target:=target_point
# 其他模式/输入源：先复制并修改 YAML，再指定完整文件
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_config:=/绝对路径/guidance.yaml
```

检查新会话 `guidance.resolved.yaml`、`guidance_interface.resolved.json`、`camera.resolved.yaml` 和 PX4 请求／读回。tracking 的 heartbeat 只选 attitude，holding 只选 position。加速度观测话题保留原名，但表示 PN 参考，不是融合后或实际实现的加速度。

旧加速度 Offboard、FOV 筛选、加速度 PI 与动态 mapping monitor 已删除。有限视场观测、图像和视场框仍保留；观测链接管后失锁持续重发最后发布的姿态与推力，重新捕获并恢复有效 LOS/角速度后自动恢复跟踪控制；接管尚无姿态指令时才位置保持，真值链不因模拟测角设备失视停止。完整数学和字段见[姿态接口与三模式](../docs/design/command_modes.md)。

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

修改源码中的 launch、脚本、模型、配置或消息定义后，重新构建并重启会话。默认读取安装目录的配置，直接编辑源码 YAML 不会更新已安装的副本。若通过 `guidance_config:=/绝对路径/guidance.yaml` 等参数指定外部文件，修改该文件后只需重启会话。

配置入口如下；最终采用值以会话中的解析文件为准：

| 源码文件 | 作用 | 选择方式 |
|---|---|---|
| [targets.yaml](config/targets.yaml) | 单目标选择、位置及运动 | `target_config`，部分字段可由目标 launch 参数覆盖 |
| [camera_up.yaml](config/camera_up.yaml) | 相机安装角、视场、成像与裕量 | 当前固定读取包内文件 |
| [guidance.yaml](config/guidance.yaml) | PN 参数、输入源、姿态模式与参考预算 | `guidance_config`；修改后构建并重启 |
| [los_estimator.yaml](config/los_estimator.yaml) | LOS α–β 滤波参数 | `los_estimator_config` |
| [custom_drone.yaml](config/custom_drone.yaml) | 顶层性能、控制初值及 `airframe` 中的质量、几何、惯量和外观 | `vehicle_performance_config` |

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
| 目标 | 仅生成 `target_drone`，10 m/s、正弦路径、向北偏移 0 m |
| 主机 | 自定义机体（Gazebo 实体名为 `custom_drone_0`）在 ENU 原点附近地面出生，机头向东，需人工起飞 |
| 移动参考机 | 从东侧 200 m、高度 50 m 出发，沿正弦路径往返 |
| 桌面与图像 | 启用 Gazebo GUI、QGC、Foxglove Bridge 和相机 |
| 测角设备、LOS 估计器与跟踪控制 | 均开启，默认 `pn`（truth=true）；输入有效时发布心跳与预览，实际轨迹仍需人工进入 Offboard |

launch 的 PID 行表示进程已启动。`[READY] Complete session` 表示会话基础数据流已就绪。跟踪控制另有自己的 ready 状态，见[接管步骤](#测角与跟踪控制如何工作)。

结束时在 launch 终端按 **Ctrl+C**，终端设置会立即恢复，等清理完成后再启动下一次；重复 Ctrl+C 会加快 PX4 进程组回收。切换目标、路径、跟踪控制方式或安装配置都需要重启会话。

### 用板载程序运行同机 SITL 闭环

板载后端沿用 ROS 2 仿真的启动默认值。目标类型、速度、路径和航路偏移默认读取已安装的 [targets.yaml](config/targets.yaml)，临时覆盖某项时才传对应的启动参数。修改仓库中的 `config/targets.yaml` 后，重新构建再启动。也可以用 `target_config:=/绝对路径/targets.yaml` 直接指定配置文件。

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py guidance_backend:=onboard
```

板载后端要求 `methods.pn.truth: false`。无可用视觉时可用有效局部位置预热，接管后锁存当前位置。在 QGroundControl 中人工起飞并让目标进入测角设备视场。确认本次会话的 `onboard/control-01/control.jsonl` 中仍在预热，且最新的 `control_sent` 记录为 `ready_for_manual_offboard=true` 后，再人工切换 Offboard。用 PX4 listener 或 ULog 确认 PX4 进入 Offboard 并采用板载设定值。

- 板载 `control` 只通过 PTY/MAVLink 与 PX4 交互，模拟测角设备通过 hezi v1 UDP 交互，默认 `127.0.0.1:12345`，端口由视觉 JSON 的 `port` 指定；ROS `guidance_node`/`los_estimator` 不启动，PX4 设定值只有板载一个来源。
- `TruthSnapshot.header.stamp` 仍是 Gazebo 仿真时间。新增的 `capture_monotonic_ns` 来自同一个 Gazebo 采样点，直接写入 v1 采集时间。结果时间取测角计算结束时的主机 `CLOCK_MONOTONIC`，两者单位均为 ns。重复、乱序或时间无效的快照会跳过，采样源切换或世界重置后需重启会话。离线分析器用类型哈希或内嵌定义识别 MCAP 布局，也能在缺少版本信息时读取符合旧布局的记录。旧布局只有仿真时间，可用于离线统计。主机时间只用于录制它的会话。
- 启动后可在 `launch.resolved.json` 的 `onboard_effective` 核对运行时 SHA-256、两端端口和视觉快照路径，在 `vision.resolved.json` 与 `onboard/control-01/control.resolved.json` 核对发送与接收映射。采样以仿真时间每 20 ms 为计划周期，板载 UDP 接收频率以主机单调时间统计。
- 失视后先出现 `holding_last_command`，超过 `target_loss_hold_timeout_s` 后转为 **msgid=84** 位置保持；PX4 是否采用看 PX4 listener/ULog，不能只看板载本地写出。
- `[READY]` 只代表 ROS 侧数据流；板载是否就绪要看 `onboard/control-01/control.jsonl` 的 `control_ready`、TIMESYNC、ODOMETRY 和视觉帧。
- 仿真桥默认给 **ODOMETRY** 增加 30 ms 传输延迟（`onboard_odometry_delay_ms`），模拟真实 UART/传输，避免 Gazebo 仿真时钟步进使 PX4 采样时间映射到板载 `now` 之后（`future_sample`）。该延迟只作用于 ODOMETRY 帧，不改数据内容；TIMESYNC/心跳不受影响。若仍出现 `future_sample`/`odometry stale`，先查 RTF/时间基，不要改板载门槛。
- `control.jsonl` 出现 `latched=true`/`fault_latched` 后，按板载流程先人工退出 Offboard，再对 launch 的 onboard_backend PID 执行 `kill -USR1`，并等待新鲜非 Offboard 心跳后再重新预热。
- 静态 `target_point` 默认位于原点正上方 200 m，视线近垂直，板载估计器不会给出角速率；手动跟踪控制/预热请使用 `target:=target_drone` 或非垂直目标。
- 结束时在 launch 终端按 Ctrl+C；板载 orchestrator 会先停 control、继续 PTY↔UDP 转发直到消息间隔恢复，再写 `px4_release` 释放 PX4。已用 PTY/控制终端验证：Ctrl+C 后 `launch_rc=0`、约 0.3 s 退出、`cleanup_complete=true`、`control_stop.result=0`、`px4_release` 写出。不要用 detached `timeout`/`kill -9` 代替；`session-status.json` 只有 `cleanup_complete=true` 才算清理完成。

#### 板载 SITL 验收报告

正式复验启动时加 `record_data:=true`。按上面的流程人工接管，完成后 Ctrl+C，等会话退出。把会话目录作为输入，在仓库根目录的已 source 终端运行以下命令，`SESSION` 指向刚结束的会话，`REPORT` 使用一个尚不存在的路径。

```bash
SESSION="$PWD/data/sessions/实际会话目录名"
REPORT="$SESSION.sitl-report.json"
/usr/bin/python3 bearing_only_guidance_sim/scripts/analyze_performance_trial.py \
  "$SESSION" --onboard-session --output "$REPORT"
```

报告用有效观测的 `observation_stamp` 对照 MCAP 采集时刻，再用 `tx_id`、TIMESYNC 和 ULog 核对非预热设定值。`observation_match.phase=udp_receive` 只描述包刚到时的插值区间，等待后续 ODOMETRY 的观测仍可能被估计器使用。仅在 PX4 已解锁 Offboard 且时间和设定值数值相符时计入采用证据。匹配窗口为 ±100 ms，用于离线核对。

报告单独给出首次连续 Offboard 窗口内的最近距离、失视和恢复、推力指令触限次数，以及指令倾角达到统计阈值的次数。阈值来源及其与板端控制的关系见[板端配置说明](../rk3588_onboard/config/README.md)。真值采样频率使用仿真时间，视觉接收频率使用主机单调时间。证据不足时报告仍会写出，命令返回 1。硬件验收见 [RK3588 台架报告](../rk3588_onboard/docs/README.md#status-2026-11-20)。

2026-11-23 复验中，开启相机时复现 `camera ros_gz_bridge` 退出 SIGSEGV。即使板载程序完成间隔恢复并正常退出，该会话仍记为 `cleanup_complete=false`，报告会保留相机桥的退出码。

## 按场景选择启动命令

以下命令均在完成上述 `source` 后执行。参数格式是 `参数名:=值`，未写出的参数沿用默认值；多行命令中的 `\` 表示续行。

### 1. 人工飞行，观察移动参考机

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_guidance:=false enable_los_estimator:=false enable_seeker:=false \
  target_speed:=10 target_path:=straight target_route_offset:=0
```

改成 **20 m/s、正弦路径、航路向北偏移 400 m**：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_guidance:=false enable_los_estimator:=false enable_seeker:=false \
  target_speed:=20 target_path:=sine target_route_offset:=400
```

### 2. 人工飞行，同时观察模拟测角设备角度

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_guidance:=false enable_los_estimator:=false enable_seeker:=true
```

只增加测角输出，不发送控制指令。观察静止红球时把 `target` 改为 `target_point`。

### 3. 静止红球，人工飞行

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py target:=target_point enable_guidance:=false enable_los_estimator:=false enable_seeker:=false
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
| `target` | 空，使用 YAML | `target_drone` 移动参考机；`target_point` 静止红球。每次仅生成一个；当前 YAML 默认选移动参考机 |
| `target_speed` | 空，使用 YAML 的 `10` | 移动参考机名义速度覆盖，只接受 `10` 或 `20`，单位 m/s；与主机跟踪控制速度无关 |
| `target_path` | 空，使用 YAML 的 `sine` | 移动参考机路径覆盖：`straight` 向西直线；`sine` 向西正弦曲线 |
| `target_route_offset` | 空，使用 YAML 的 `0` | 航路中心线相对固定地面起飞点向北偏移，只接受 `0` 或 `400`，单位 m；用于 straight/sine |
| `target_config` | 安装目录 `config/targets.yaml` | 目标 YAML 路径，提供位置、运动及默认目标；可传自定义文件的绝对路径 |

**覆盖优先级：命令行非空目标参数 → 指定 YAML → YAML 缺失 `motion.scenario` 时补入兼容默认值。** 选择红球时，忽略 `target_speed`、`target_path`、`target_route_offset` 并提示；旧 hover/line/circle 模式忽略不适用的 route_offset 覆盖。实际使用的配置保存为会话日志中的 `targets.resolved.yaml`。

### 界面、相机与连接

| 参数 | 默认值 | 含义 |
|---|---|---|
| `enable_gui` | `true` | 显示 Gazebo 窗口；关闭后仿真服务仍运行 |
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
| `guidance_backend` | `ros` | `ros` 启动 ROS `core_nodes`；`onboard` 启动板载 `control`，不启动 ROS guidance/estimator |
| `onboard_runtime` | 源码根下 `rk3588_onboard/artifacts/build/runtime/onboard_runtime` | 主机版板载程序；ARM 二进制会因架构不符在启动检查中报错 |
| `onboard_vision_config` | 源码根下 `rk3588_onboard/config/vision_hezi_v1.json` | 测角编码和板载解码共用的 v1 映射，`port` 缺省 12345 |
| `onboard_baud` | `460800` | 板载 control 的串口/PTY 波特率，可选 57600/115200/460800/921600 |
| `onboard_seconds` | `3600` | 板载 control 会话上限；超长会话需重新启动 |
| `onboard_odometry_delay_ms` | `30` | 仿真专用 ODOMETRY 传输延迟（0..100 ms），只延迟 331 帧，模拟 UART/传输并避免仿真时钟步进造成 `future_sample` |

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

启动后从 `environment.json` 核对 `px4_head`/`px4_diff`，从 ULog `takeoff_status` 核对首次空中接管的 `tilt_limit` 为 `MPC_TILTMAX_AIR`；地面接管/起飞仍按原 LND→AIR 坡道。需要完整对照时使用 `record_data:=true`，见下方 ROS 记录说明。

## 默认机体与性能配置



默认加载安装目录的 `custom_drone.yaml`，顶层保存性能与控制限制，`airframe` 保存质量、几何、惯量和外观。构建并 source 后，默认启动：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

默认测角设备与跟踪控制开启，LOS 估计器开启，不自动解锁；使用已并入候选真值参数的 `guidance.yaml`。
显式覆盖仍支持 `vehicle_performance_config:=/绝对路径/配置.yaml`。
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

## 目标与相机配置

源码配置为 [config/targets.yaml](config/targets.yaml) 和 [config/camera_up.yaml](config/camera_up.yaml)。修改源码配置后需[重新构建](#依赖准备与构建)并重启；已经运行的会话使用自己的解析副本。自定义目标文件可直接指定 `target_config:=/绝对路径/targets.yaml`。

- **红球**：默认 ENU 位置 `(0, 0, 50)` m，静止。
- **移动参考机**：默认 ENU 出生点 `(200, 0, 50)` m。straight 从正 X 向西出发，在 `[-start_distance, +start_distance]` 之间匀速往返，Y 和高度不变，周期为 `4 * start_distance / speed`；到达端点立即反向，机头同步转向，不模拟真实转弯加速度。例如出生点 `(500, 0, 50)`、速度 10 m/s 时，100 s 到达 X=-500，200 s 回到 X=500 并重复。sine 默认振幅 50 m、波长 200 m（沿 X 推进 200 m 完成一次完整摆动），在相同的正负 X 边界沿原曲线往返，端点立即反向；使用弧长查表近似保持沿曲线的名义速度，机头沿速度方向。完整往返周期为两倍单程曲线弧长除以速度，不再等于直线模式的周期。0/400 m 偏移始终相对固定地面起飞点，主机移动不会改变航路。
- **自定义运动**：straight/sine 的出生 x/y 来自 `motion.scenario.start_distance/route_offset`，高度来自 `position.z`。旧 hover/line 使用 `position.x/y`；circle 从红球配置中心西侧半径处开始，即使没有生成红球也可使用。旧 YAML 可省略 scenario，缺省值为 5500、0、50、1000。默认八组合采用 1 cm 位置 / 0.1% 速度误差回归门槛；任意自定义曲线只采用近似名义速度。
- **图像相机**：当前 `tilt_deg: 0.0`，固定正上视；0° 正上视、90° 正前视。1920×1080 RGB8、50 Hz；当前飞行预览为 90°×90° 完整视场，叠框参考为 13.2°×7.4°、0.1–1000 m 成像范围。移动参考机初始水平距离约 200 m，是否出现在图像中取决于主机位置和相机朝向。

相机光心位于 CAD 测角设备顶点，即物理模型 base_link 原点；position_flu_m: [0.0, 0.0, 0.0] 为相对 base_link 的前、左、上位置（m），TF 使用同一平移。旧 height_m 字段会报错，需迁移为 position_flu_m。启动时从最终 SDF 读取机身质心，记录 body_com_flu_m 到会话 camera.resolved.yaml/json；该值是生成结果，不是第二套安装配置。width/height、video_fov（视频流水平/垂直完整视场）、seeker_fov（测角设备水平/垂直完整视场）、安装 tilt_deg 和每侧裕量 margin_x/margin_y 唯一来源为 camera_up.yaml。两组视场均以 deg 配置并分别换算 fx/fy；Gazebo、CameraInfo 和图像监控使用 video_fov，测角与跟踪控制视场检查使用 seeker_fov。安装角和光心共用；关闭图像相机不改变测角设备几何。移动参考机是无碰撞、无独立飞控的可视模型，由唯一的 C++ 世界系统驱动运动。

## PlotJuggler 与话题

PJ 连接步骤、分类变量的意义、源头与流向，统一维护在 [PlotJuggler 字段词典](../docs/operations/plotjuggler_field_dictionary.md)。

注意：`/sim/imu/acceleration` 是比力，`/sim/guidance/acceleration_setpoint` 是指令预览；实际运动加速度见 `/sim/truth/custom_drone_0/acceleration_{ned,frd}`，不能用这两者替代。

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
| 布局提示 target_distance 找不到红球 relative_position | 使用更新后的布局和 sim_truth，重启会话后重新连接；选择 `/sim/evaluation/target/relative_position`，不要继续使用旧布局副本 |
| 开了测角输入，但没有跟踪控制状态或轨迹 | 还需 enable_guidance；实际轨迹还要求 ready、armed、Offboard 等条件 |
| 没有图像，或图像接收率偏低 | 查看 launch.log、图像话题与相机 DDS 配置 |
| 暂停后真值不更新 | 正常；恢复后有 2 秒宽限。运行时 clock 或真值时间戳超过 2 秒不推进会结束会话，重复时间戳不刷新健康 |
| 删除目标、时钟回退或 epoch 改变后会话退出 | 选中目标/主机失效和模拟重置属于关键故障，需重新启动整组会话 |
| Ctrl+C 后 status=stopped，但有 bridge -11 | stopped 只表示已请求关闭；shutdown_complete=true 才表示全部受管进程已退出。clean_shutdown=false 和 shutdown_errors 保留关闭异常，二者与完成标志独立；日志同时显示 SHUTDOWN ERROR。ros_gz_bridge 关闭崩溃仍是独立遗留问题 |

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

以下命令是回归入口，不表示当前全部测试已通过；以本次运行结果为准。

默认跳过会启动仿真的重型验收。显式执行时，在已 source 的终端从**仓库根目录**运行，并让同一 ROS domain 的重型验收串行执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

前者检查目标轨迹和错误起点负向用例；后者分别启动红球与移动参考机，验证 READY、单目标话题、暂停恢复、正常关闭和删除目标后的失败清理。跟踪控制会话覆盖红球、straight 移动参考机、sine 移动参考机 × 五种输入/执行组合（3 个方法名） × 筛选开关，共 30 组，验证会话/跟踪控制 ready、有限预览、心跳、无轨迹发布及进程清理。可用 `-k guidance_session` 单独运行。这些会话不解锁、不起飞、不切模式；实际轨迹门控与故障锁定由自动计算测试覆盖。完整 SITL 测试启用相机/测角，关闭 GUI、QGC 和 Foxglove。

- [接口约定](../docs/design/simulation_interfaces.md)与[坐标定义](../docs/design/coordinate_frames.md)：消息、有效性和坐标变换。
- [文档索引](../docs/README.md)：操作、设计与近期验收。

### 参数生效复核

修改源码配置后重新构建、source 并重启；运行中的会话不热加载。机体参数唯一入口为 `custom_drone.yaml`，跟踪控制参数唯一入口为 `guidance.yaml`。旧安装目录如残留已删除的三个预设，不再被引用。

`airframe` 改变会话 SDF 的质量、质心、惯量、旋翼几何和外观；顶层推重比改变电机推力常数，阻力系数进入阻力插件，旋翼位置进入 PX4 控制分配。`level_speed_m_s` 仅为理论计算参考，不自动反算阻力。CAD 惯量作为机身惯量的既有近似保留，最终整机还会叠加旋翼贡献。

核对会话 `guidance.resolved.yaml`、`vehicle_performance.resolved.json`、最终模型 SDF 和 `px4_parameters.actual.tsv`。参数加载正确不等于飞行性能通过验收。


相机光心与机身质心分开处理：真值主机位置仍是机身质心，轨迹、距离评估与名义 PN 公式不变；测角和 LOS 估计来自光心。机身质心到光心的杆臂为 position_flu_m − body_com_flu_m（FLU），转成 FRD 后按机体姿态旋转到世界系。测角和真值跟踪控制的实际/候选视场检查从目标相对位置减去此杆臂。纯 LOS 方向无距离，不能平移补偿；LOS 跟踪控制仍采用本机速度近似，未补偿 ω×r，近距离、快速转动时可能产生误差。

顶盖位置近似为镜头光心位于顶点，尚未完成真实镜头安装标定。保持 STL 外观和碰撞体，不添加相机盒子、相机质量、云台或遮挡检测。修改安装位置只编辑 camera_up.yaml，重新构建、source 并重启会话；历史验证记录已清理。

相机标称物理焦距为 25 mm，仅凭该值无法计算像素焦距，还需要有效传感器尺寸或像元间距。目前分辨率与双向视场已确定 fx/fy，因此不另加冗余焦距参数。按当前视场反推，25 mm 对应有效成像尺寸约 5.79×3.23 mm；这是规格核对值，并非实测标定。

相机标称物理焦距与两组视场的关系不变：目前直接用视场角确定针孔内参，未新增独立焦距参数。

### 视频流视场与测角设备视场

camera_up.yaml 中两组参数都是完整视场角，单位 deg：

    video_fov:
      horizontal_fov_deg: 90
      vertical_fov_deg: 90
    seeker_fov:
      horizontal_fov_deg: 13.2
      vertical_fov_deg: 7.4

- video_fov：Gazebo 完整图像、CameraInfo 内参和 PJ 视频显示范围，用于手动飞行观察。
- seeker_fov：模拟测角设备测角有效性、边缘裕量、真值/LOS 跟踪控制的实际及候选视场检查，以及离线导引分析。测角设备之外的目标即使在完整图像中可见，也会产生无效测角；LOS 估计器按既有目标丢失契约处理。LOS 角度还原和滤波仍共用安装旋转，视场不参与角度缩放。
- PJ 叠框：/sim/camera/up/image_fov 的黄色矩形直接取 seeker_fov；Gazebo 原图在叠加进程内消费，不发布 ROS 原图。两组视场共光心、共朝向、共主点。seeker_fov 不得超出 video_fov，以完整展示测角设备范围。

框宽 = width × tan(seeker_hfov/2) / tan(video_hfov/2)，框高同理，进入三角函数前转 rad。当前 1920×1080、90°×90° 视频中的 13.2°×7.4° 框约为 222×70 px。框内细节仍是大视场视频分辨率，不模拟真实长焦图像放大。跟踪控制诊断中的像素/裕量使用测角设备的虚拟针孔平面，不是大视场 PJ 像素。

原顶层 horizontal_fov_deg/vertical_fov_deg 以及独立 fov_overlay 已移除，旧配置会明确提示迁移；不自动猜测两组视场含义。修改后重新构建、source 并重启。PJ 图像面板选择 /sim/camera/up/image_fov；布局 XML 未保存图像面板话题，需要切换一次。

### 测试与评价的配置约定

用户配置检查当前值是否正确生效；算法回归使用 `test/fixtures/algorithm/` 中的固定输入，不跟随日常调参。飞行记录必须提供实际会话目录 `--session-dir`，保存解析配置及校验摘要。详见[配置测试与评价说明](../docs/operations/configuration_testing.md)。

### SITL 接触支撑与落地验收（2026-10-29）

飞行 runner 和释放检查可传 `--vehicle-config PATH`；串行 runner 同时接受
`--vehicle-config PATH --camera-config PATH`。普通默认使用同一机体配置。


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

PlotJuggler 图像上的 `Min center distance` 由 [camera_fov_overlay.py](scripts/camera_fov_overlay.py) 写入 `/sim/camera/up/image_fov`。它显示 Gazebo 世界 NED 系中本机 `base_link` 质心到目标模型原点的三维距离（m），仅用于显示。每次已解锁进入 Offboard 时重置，失视时继续使用有效真值，退出后保留 `Last min center distance`。

Gazebo 以仿真时间 20 ms 为计划周期发布同步真值。叠字对同一时段内相邻有效样本的相对位置做线性插值，求三维线段到原点的最近点。跨无效样本、仿真重置或超过 30 ms 的间隔时只计入有效采样点。图像刷新率只影响数字在屏幕上的刷新速度。模型轮廓重叠时，两个参考点之间仍可能有实际间距。重新构建并启动新会话后生效。

退出 Offboard 或结束仍在 Offboard 的会话后，在会话目录运行 `rg 'Closest center distance' launch.log`。`sampled_min_m` 是只计采样点的最短距离，`min_m` 是叠字采用的最短距离，`correction_m` 是两者的差值。`sim_time_ns` 是最近点的仿真时间，`skipped_gaps` 统计超过 30 ms 而跳过插值的间隔，`target_minus_vehicle_ned_m` 依次为目标相对本机质心的北、东、下偏差（m）。

### Independent C++ guidance

The standard launch now runs native `guidance_node` and `los_estimator` through
`lib/bearing_only_guidance_sim/core_nodes`. There is no implementation selector.
Python node sources remain the test reference and are excluded from installation.
A new session exports `core.resolved.json` from the same validated objects as the
resolved YAML files. Rebuild from `/home/lazzzy/Projects/ros2_ws` after editing source
configuration, then start a fresh session to apply it.

`target_loss_hold_timeout_s` in `config/guidance.yaml` is measured from the last valid
LOS sample. The default 3 s grace repeats the last published attitude and thrust;
the first later control cycle switches to latched NED position/yaw hold. Valid LOS,
angular rate and required telemetry automatically restore tracking. Communication
faults and resets still fault immediately. No tilt limit was added.

See [the core build/replay instructions](../bearing_only_guidance_core/README.md)
and [interfaces and equations](../docs/design/independent_guidance_core.md).
`test/manual_los_flight.py --test-loss-cycle` is an explicit armed SITL test; it enables
only the test observation gate and records the position/attitude interface checks.
