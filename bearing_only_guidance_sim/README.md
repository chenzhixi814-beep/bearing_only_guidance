> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PX4 / Gazebo 仿真使用指南

本包将 PX4 SITL、Gazebo、单个目标及 ROS 2 数据链路组成一个会话。**默认使用自定义机体和运动靶机，导引头、LOS 估计器与制导均开启，制导方法为 `pn`（`methods.pn.truth: true`）。** PlotJuggler 手动启动；制导接管仍需人工解锁、起飞和切入 Offboard。

首次使用先完成[依赖准备与构建](#依赖准备与构建)，已有安装可直接看[日常启动与关闭](#日常启动与关闭)。以下默认值以当前源码配置为准；安装副本只有重新构建后才更新。

- [依赖准备与构建](#依赖准备与构建)
- [日常启动与关闭](#日常启动与关闭)
- [按场景选择启动命令](#按场景选择启动命令)
- [启动参数说明](#启动参数说明)
- [默认机体与性能配置](#默认机体与性能配置)
- [测角与制导如何工作](#测角与制导如何工作)
- [目标与相机配置](#目标与相机配置)
- [LOS 估计与执行契约](#los-估计与执行契约)
- [即时视场筛选与对照实验](#即时视场筛选与对照实验)
- [PlotJuggler 与话题](#plotjuggler-与话题)
- [对照试验与记录](#对照试验与记录)
- [日志与常见问题](#日志与常见问题)
- [测试与进一步阅读](#测试与进一步阅读)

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
| [guidance.yaml](config/guidance.yaml) | 3 个方法名（5 种输入/执行组合）参数、公共能力与筛选开关 | `guidance_config`；`guidance_method` 可覆盖方法选择 |
| [los_estimator.yaml](config/los_estimator.yaml) | LOS α–β 滤波参数 | `los_estimator_config` |
| [custom_drone.yaml](config/custom_drone.yaml) | 顶层性能、控制初值及 `airframe` 中的质量、几何、惯量和外观 | `vehicle_performance_config` |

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
| 靶机 | 从东侧 200 m、高度 50 m 出发，沿正弦路径往返 |
| 桌面与图像 | 启用 Gazebo GUI、QGC、Foxglove Bridge 和相机 |
| 导引头、LOS 估计器与制导 | 均开启，默认 `pn`（truth=true）；输入有效时发布心跳与预览，实际轨迹仍需人工进入 Offboard |

看到 `[STARTED]` 表示进程已启动；看到 `[READY] Complete session` 表示会话基础数据流已就绪。制导另有自己的 ready 状态，见[接管步骤](#测角与制导如何工作)。

结束时在 launch 终端按 **Ctrl+C**，终端设置会立即恢复，等清理完成后再启动下一次；重复 Ctrl+C 会加快 PX4 进程组回收。切换目标、路径、制导方式或安装配置都需要重启会话。

## 按场景选择启动命令

以下命令均在完成上述 `source` 后执行。参数格式是 `参数名:=值`，未写出的参数沿用默认值；多行命令中的 `\` 表示续行。

### 1. 人工飞行，观察运动靶机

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

### 2. 人工飞行，同时观察模拟导引头角度

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone enable_guidance:=false enable_los_estimator:=false enable_seeker:=true
```

只增加测角输出，不发送控制指令。观察静止红球时把 `target` 改为 `target_point`。

### 3. 静止红球，人工飞行

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py target:=target_point enable_guidance:=false enable_los_estimator:=false enable_seeker:=false
```

### 4. 静止红球，基于估计视线的加速度追踪

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_point enable_guidance:=true \
  guidance_method:=pursuit
```

### 5. 静止红球，真值比例导航 PN

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_point enable_guidance:=true \
  guidance_method:=pn
```

**两种目标均支持 3 个方法名（共 5 种输入/执行组合），可独立选择。** 5 种组合是 `pn` 的 truth=true/false、`pursuit` 的 truth=true/false 与 `parallel_truth`。目标生成、真值、测角与真值制导共用同一份 `targets.resolved.yaml`；LOS 控制只使用估计数据，目标在启动时确定，切换需重启。`enable_guidance` 是总开关，`guidance_method` 只负责选算法。

靶机也可使用同一制导链路，例如：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=straight enable_guidance:=true guidance_method:=pursuit
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=sine enable_guidance:=true guidance_method:=pn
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
| `target_path` | 空，使用 YAML 的 `sine` | 靶机路径覆盖：`straight` 向西直线；`sine` 向西正弦曲线 |
| `target_route_offset` | 空，使用 YAML 的 `0` | 航路中心线相对固定地面起飞点向北偏移，只接受 `0` 或 `400`，单位 m；用于 straight/sine |
| `target_config` | 安装目录 `config/targets.yaml` | 目标 YAML 路径，提供位置、运动及默认目标；可传自定义文件的绝对路径 |

**覆盖优先级：命令行非空目标参数 → 指定 YAML → YAML 缺失 `motion.scenario` 时补入兼容默认值。** 选择红球时，忽略 `target_speed`、`target_path`、`target_route_offset` 并提示；旧 hover/line/circle 模式忽略不适用的 route_offset 覆盖。实际使用的配置保存为会话日志中的 `targets.resolved.yaml`。

### 导引头与制导

| 参数 | 默认值 | 含义与生效条件 |
|---|---|---|
| `enable_los_estimator` | `true` | 默认运行并发布 `/sim/guidance/los_estimate`；在 `pn` 的 truth=true 下仅作观测，不参与控制。LOS 方法强制开启，并自动开启 seeker |
| `los_estimator_config` | 包内 `config/los_estimator.yaml` | 独立 α–β 滤波配置，仅接受 alpha/beta |
| `enable_seeker` | `true` | 启动理想导引头，输出视线角度；可用于任一目标。开启 LOS 方法或 LOS 估计器时自动启用 |
| `guidance_interface_test` | `false` | 将制导节点替换为独立加速度阶跃工具；配合 `enable_guidance:=true` 使用，见[接口验收](#空中加速度接口验收) |
| `enable_guidance` | `true` | 启动制导节点，使用选中目标；开启后仍需人工解锁、起飞和切入 Offboard；真值方法不会自动开启 seeker |
| `guidance_config` | 包内 `config/guidance.yaml` | 方法与筛选配置；公共机体映射可由性能配置覆盖，最终值保存到会话目录 |
| `vehicle_performance_config` | 包内 `config/custom_drone.yaml` | 自定义机体及性能初值；可指定其他 YAML，空值恢复原 X500 |
| `guidance_method` | YAML 的 `default_method`（`pn`） | 可选算法选择：`pursuit` / `pn` / `parallel_truth` |

旧数值参数 `guidance_speed`、`pn_gain`、`pn_forward_accel`、`pn_accel_max` 和 `constraint_mode` 一旦传入即报错，错误给出对应 YAML 字段。复制 YAML 后通过 `guidance_config:=/绝对路径/guidance.yaml` 选择实验配置；修改需重启。全局 `enable_fov_constraints: false` 默认关闭 PN、纯追踪和平行接近的视场与能力筛选；设为 `true` 后三者统一启用 `static_filter`。启动日志打印并在会话 `guidance.resolved.yaml` 保存最终值。PN 统一使用侧向优先分配，真值或观测输入由 `methods.pn.truth` 选择，参数只有一份。

### 当前方法参数与最终公共限制

以下数值来自基础 `guidance.yaml`；选择其他 YAML 时随之改变。单位分别为 m/s、s⁻¹ 和 m/s²。

各方法的速度、增益和 PN 起步预留以 [guidance.yaml](config/guidance.yaml) 为唯一数值来源。PN 的 `gain`、`closing_speed`、`closing_speed_gain`、`forward_accel_min` 和 `startup_speed` 均参与当前唯一制导律。制导配置仅保存公共指令预算 `accel_max` 和算法/筛选参数。速度、倾角、推力上下限统一来自 `custom_drone.yaml`：`speed_max=60`、`speed_max_up/down=40` m/s、`tilt_max_deg=82`、`thrust_min/max=0.03/1`。悬停推力由最终 SDF 标定，当前约为 1/6。真值与 LOS PN 合成上限均使用公共 `accel_max`。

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

启动后从 `environment.json` 核对 `px4_head`/`px4_diff`，从 ULog `takeoff_status` 核对首次空中接管的 `tilt_limit` 为 `MPC_TILTMAX_AIR`；地面接管/起飞仍按原 LND→AIR 坡道。需要完整对照时使用 `record_data:=true`，见下方 ROS 记录说明。实现与验证边界见 [2026-11-04 接管修复报告](../docs/verification/vehicle-control/2026-11-04-offboard-handover-fix/README.md)。

## 默认机体与性能配置



默认加载安装目录的 `custom_drone.yaml`，顶层保存性能及控制初值，`airframe` 保存质量、几何、惯量和外观。构建并 source 后，默认启动：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

默认导引头与制导开启，LOS 估计器开启，不自动解锁；使用已并入候选真值参数的 `guidance.yaml`。
显式覆盖仍支持 `vehicle_performance_config:=/绝对路径/配置.yaml`。
恢复原 X500 基线可传带引号的空字符串（Lyrical CLI 不接受裸 `参数:=`，需保留内层单引号）：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py vehicle_performance_config:="''"
```

旧 X500 等效性能预设已删除，候选真值参数已并入默认 `guidance.yaml`。

该配置设置整机质量 1.2309012 kg、CAD 质心和机身中心惯量近似、234 mm 对角轴距、
距导引头顶点 269.5 mm 的桨平面、四电机旋向和相应 PX4 控制分配。
总质量扣除了独立转子质量，并反算机身局部质心，保持整机汇总质量和质心正确。
6:1 静推力重新计算为约 72.4261 N，二次阻力初值为 0.0231378448。
三个角速度 K 从旧模型候选 0.28 启动；这只是待复核初值，不代表新机体已经调好。

外观使用 `models/custom_drone/meshes/demo_drone_mesh.stl`，按网格 X 前、Y 上、Z 右转换，
以网格中的导引头顶点 `(0,162,0) mm` 对齐物理模型原点。旧外观和重复转子外观已隐藏，
整机 STL 内的桨叶暂不旋转，四个转子另保留临时旋转桨叶，机身保持深红色。碰撞使用半径 35 mm、长度 344.5 mm 的近似圆柱；
长度对齐网格尾端，半径仍为占位近似，不是完整 CAD 碰撞模型。旋翼质量/惯量和电机响应继承 X500。反扭矩/推力比由顶层 `moment_constant` 配置（m，四电机共用），生成模型和 PX4 分配参数同步采用该值；省略时继承 X500。修改后构建、source 并重启会话。
按用户允许的近似，把 CAD 整机中心惯量用于机身，因此加入旋翼后实际汇总惯量会更大；
最终数值均写入会话 `vehicle_performance.resolved.json`。传感器暂共点放在机身质心，
安装外参待后续完善；当前真值仍按物理 base_link 质心采样，与整机汇总质心有约 4.55 mm
的竖直偏差，不能把这两个参考点混为一谈。

构建、启动和参数读回记录见
[自定义机体接入验证](../docs/verification/vehicle-control/2026-10-27-custom-airframe.md)。

自定义机体偏航分配已修复：四个 `CA_ROTOR*_CT` 使用共同尺度 6.5，
KM 随 `moment_constant` 同步为 ±0.020（0/1 正，2/3 负），避免本地 PX4 的弱效能阈值将偏航控制轴清零。
更新后须重建并重启；详见[偏航失效诊断](../docs/verification/vehicle-control/2026-10-27-yaw-allocation.md)。
响应工具支持 `--performance-config <配置路径> --axis yaw`，用于独立的 ±10° 偏航试验；
该工具会解锁、起飞、请求降落，原始日志永久保存在指定的 `--root` 目录。

网格接入、实际 Gazebo 渲染预览与质心对齐检查见[网格验证报告](../docs/verification/vehicle-control/2026-10-27-mesh.md)。

当前默认参数与独立复核、无解锁验证见[默认机体复核报告](../docs/verification/vehicle-control/2026-10-27-default-airframe.md)。已验证配置加载、参数读回和有限工况的小幅偏航响应；降落阶段滚转故障、期望姿态 ROS 输出缺流、相机桥退出异常仍有记录，极速与制导精度尚未完成验收。具体范围见各报告，不能将理论 6:1 / 200 km/h 目标作为实测能力。

## 测角与制导如何工作

`enable_seeker` 模拟导引头输出：从主机/目标真值计算 C 系视线角 `q_beta`、`q_alpha`（rad），发布 `/seeker/observation`。当前为无噪声、无延迟、零杆臂的有限矩形视场模型：目标中心在相机后方或画面外时无效；处于每侧 5% 的边缘裕量区时测角仍有效，但 reason 为 MARGIN_VIOLATION。不模拟遮挡或图像识别。输出还包括有效标志、采样时间和无效原因。

| 开关与飞机状态 | 制导程序的行为 |
|---|---|
| `enable_guidance:=false` | 不启动制导节点，不发布本项目的 Offboard 心跳、轨迹指令或制导预览；单独开启 seeker 仍可测角，独立 LOS 估计器仍可发布估计结果 |
| `enable_guidance:=true`，保持手动模式 | LOS 方法自动开启 seeker 和 los_estimator；输入有效时发送 Offboard 心跳和诊断/预览，连续有效心跳超过 1 秒后制导 ready |
| `enable_guidance:=true`，已解锁且进入 Offboard | 输入有效、ready、未故障锁定时，向 PX4 发送所选方法的加速度轨迹指令 |

遥控器拨杆只请求切换 PX4 模式，不会启动 ROS 节点。关闭制导且没有其他外部控制源时，PX4 缺少有效 Offboard 信号，不能正常进入或维持 Offboard。

五种输入/执行组合（3 个方法名）的输入和输出：

| 方式 | 控制输入 | 发给 PX4 的指令 |
|---|---|---|
| `pn`，truth=false | 滤波视线及导数、观测时刻自身速度 | 侧向优先 PN，闭合速度使用自身速度沿 LOS 的代理 |
| `pursuit` | truth=true：同步真值；false：滤波 LOS 与当前 PX4 速度 | v_des = speed × LOS，a = velocity_gain × (v_des − v_own) |
| `pn`，truth=true | 同步真值相对位置和速度 | 侧向优先 PN，使用真实闭合速度 |
| `parallel_truth` | 同步真值 LOS、本机与目标速度 | v_des = v_target + closing_speed × LOS，再由速度误差生成加速度 |

PN 统一使用 [侧向优先分配](../docs/design/pn_allocation.md)。legacy 固定前向公式及其回放工具已删除；历史配置不能直接用于当前节点。

诊断 `/sim/guidance/constraints` 保留 `unsaturated`、`nominal`、`selected`、`executed`；PN 的 `pn_allocation.formula` 为 `priority_allocation`，顶层 `saturation_ratio` 为 null。发布确认中的 float32 数组逐项转换为 Python float；轨迹数据与门控语义不变。

`pn` 的 `truth=true` 使用同一真值快照中选中目标减主机的位置与完整速度（包含运动目标速度），不使用 seeker 测角作为控制输入。LOS 方法不订阅真值；观测仍由 SITL 真值系统模拟，/clock 也继续由真值系统生成。选中目标无效时不回退到另一目标；未选目标无效不阻塞制导。

`/sim/guidance/los_rate_ned` 也是基于真值的角速率参考，LOS 估计结果位于 `/sim/guidance/los_estimate`，坐标系为 local_ned。未完成显式旋转与时间标定前，不直接相减这两个坐标系的角速率。

**人工接管步骤：**

1. 选择目标并使用 `enable_guidance:=true` 启动，等待会话 `[READY]`。
2. 初始化期间保持机体静止；待真值参考原点建立后，人工解锁、起飞。
3. 等待制导日志 `ready: switch to Offboard using the mode switch`，或确认 `/sim/guidance/status.ready=true`。
4. 用已配置的遥控器拨杆切入 Offboard。切回手动后立即停止发轨迹指令，输入有效时继续心跳。

节点不自动解锁、起飞、切模式或降落，也没有到达自动停止/减速逻辑。接管中输入故障会停止指令并锁定，需人工切出 Offboard 后再重新准备。`/sim/guidance/*_setpoint` 是监视预览；实际是否向 PX4 发出轨迹指令看 `status.setpoint_published`。

启动统一设置 `MC_AIRMODE=2`（Roll/Pitch/Yaw），使 Acro 零油门时仍可通过提高部分电机推力控制三个轴，更接近穿越机的 Acro + Airmode。使用独立解锁/上锁按钮或开关，不使用油门加偏航摇杆组合解锁；Airmode 不提供自动回正或保高。覆盖值记录在 `launch.resolved.json`，加速度会话还会只读核对运行实值。

## 目标与相机配置

源码配置为 [config/targets.yaml](config/targets.yaml) 和 [config/camera_up.yaml](config/camera_up.yaml)。修改源码配置后需[重新构建](#依赖准备与构建)并重启；已经运行的会话使用自己的解析副本。自定义目标文件可直接指定 `target_config:=/绝对路径/targets.yaml`。

- **红球**：默认 ENU 位置 `(0, 0, 50)` m，静止。
- **靶机**：默认 ENU 出生点 `(200, 0, 50)` m。straight 从正 X 向西出发，在 `[-start_distance, +start_distance]` 之间匀速往返，Y 和高度不变，周期为 `4 * start_distance / speed`；到达端点立即反向，机头同步转向，不模拟真实转弯加速度。例如出生点 `(500, 0, 50)`、速度 10 m/s 时，100 s 到达 X=-500，200 s 回到 X=500 并重复。sine 默认振幅 50 m、波长 200 m（沿 X 推进 200 m 完成一次完整摆动），在相同的正负 X 边界沿原曲线往返，端点立即反向；使用弧长查表近似保持沿曲线的名义速度，机头沿速度方向。完整往返周期为两倍单程曲线弧长除以速度，不再等于直线模式的周期。0/400 m 偏移始终相对固定地面起飞点，主机移动不会改变航路。
- **自定义运动**：straight/sine 的出生 x/y 来自 `motion.scenario.start_distance/route_offset`，高度来自 `position.z`。旧 hover/line 使用 `position.x/y`；circle 从红球配置中心西侧半径处开始，即使没有生成红球也可使用。旧 YAML 可省略 scenario，缺省值为 5500、0、50、1000。默认八组合采用 1 cm 位置 / 0.1% 速度误差回归门槛；任意自定义曲线只采用近似名义速度。
- **图像相机**：当前 `tilt_deg: 0.0`，固定正上视；0° 正上视、90° 正前视。1920×1080 RGB8、50 Hz；当前飞行预览为 90°×90° 完整视场，叠框参考为 13.2°×7.4°、0.1–1000 m 成像范围。靶机初始水平距离约 200 m，是否出现在图像中取决于主机位置和相机朝向。

相机光心位于 CAD 导引头顶点，即物理模型 base_link 原点；position_flu_m: [0.0, 0.0, 0.0] 为相对 base_link 的前、左、上位置（m），TF 使用同一平移。旧 height_m 字段会报错，需迁移为 position_flu_m。启动时从最终 SDF 读取机身质心，记录 body_com_flu_m 到会话 camera.resolved.yaml/json；该值是生成结果，不是第二套安装配置。width/height、video_fov（视频流水平/垂直完整视场）、seeker_fov（导引头水平/垂直完整视场）、安装 tilt_deg 和每侧裕量 margin_x/margin_y 唯一来源为 camera_up.yaml。两组视场均以 deg 配置并分别换算 fx/fy；Gazebo、CameraInfo 和图像监控使用 video_fov，测角与制导视场检查使用 seeker_fov。安装角和光心共用；关闭图像相机不改变导引头几何。靶机是无碰撞、无独立飞控的可视模型，由唯一的 C++ 世界系统驱动运动。

## LOS 估计与执行契约

`pursuit` 使用自身参数；`pn` 的两种输入源共享参数。两者均使用加速度实验的推力标定和 PX4 参数覆盖。`velocity_los` 已移除；`pursuit` 是加速度律，不能按旧速度接口解释。

估计器以仿真 50 Hz 发布，但仅对新且成功匹配的观测更新滤波。header 是观测采样时间，publish_stamp 是本次处理时间；两种新鲜度均限制为 100 ms。姿态仅在不超过 100 ms 的两侧样本间 SLERP，不外推；速度选择不晚于观测且年龄不超过 100 ms 的最近样本。未来样本等到仿真时钟到达，重复观测只处理第一次。

NED 方位角为 atan2(u_E,u_N)，高低角为 atan2(-u_D,hypot(u_N,u_E))。第一帧初始化角度，第二帧用实际间隔初始化角速率；之后 alpha=0.85、beta≈0.182144335206（50 Hz 连续有效观测下，角速率相对真实连续导数的 −3 dB 带宽约 2 Hz），速率修正为 beta×残差/dt。方位角环绕 ±π，高低角不环绕。间隔超过 100 ms 重新初始化。水平分量≤1e-3 时仅保留解耦视线，速率无效；离开后重新初始化。无效浮点字段为 NaN，JSON 记录为 null；必须检查 los_valid、rate_valid、velocity_valid。

目标失视、等待姿态、PN 初始化或近竖直时保持位置，不锁定；有效输入恢复后自动继续。真值方法短暂缺快照时，最多以最后有效快照起算 0.5 秒使用当前 PX4 位置保持，恢复后直接继续；超过该窗口、估计器发布超时、时间回退、段变化或 PX4 reset counter 改变属于故障，已接管时锁定，需人工退出 Offboard 后重新进入。PX4 failsafe 临时切出 Offboard 不视为人工退出，锁定依据 `nav_state_user_intention`。位置保持也要求当前 PX4 位置/航向有效且年龄≤100 ms。控制模式年龄上限为 1.2 秒，轨迹发布间隔上限为 100 ms。启动缺输入时等待，不锁定。

LOS 方法的处理节点退出会使会话失败；单独 `enable_los_estimator:=true` 配合真值方法时退出报告降级。`los_estimator.resolved.yaml` 与方法配置一同归档。PlotJuggler 两个布局均增加 `los_estimator` 页；真值曲线仅作观察，不给出未标定的定量精度结论。首版不保证对真实测角噪声或异常值的鲁棒性。

记录器 `record_guidance_comparison.py` 在原约束记录旁输出 `.los.jsonl`，包含有效标志和 null 无效字段；LOS 约束记录的距离为 null，并保留实际方法及公共参数。

### 用真值 PN 检查 LOS 估计

先保持 `pn` 的 `truth: true` 控制，同时运行估计器；改为 `truth: false` 才将估计量接入 PN：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  enable_guidance:=true guidance_method:=pn enable_los_estimator:=true
```

收到数据后重新加载 `plotjuggler/IMU_Data_camera_up.pj4.xml`，最后的 `los_estimator` 页分别叠加方位角、高低角及两种角速率。蓝色为 `/sim/guidance/los_estimate` 的估计值（local_ned），红色为 `/sim/guidance/los_rate_ned` 的真值（gazebo_world_ned），角度 rad、速率 rad/s。此阶段估计值不参与控制。两种坐标系尚未显式标定，叠图仅作趋势观察，不能直接把偏差当作估计误差；近竖直时角速率无效也会断线。

检查后重启会话，将方法改为 `guidance_method:=pn`，由估计视线及其导数参与 PN 控制。

## 即时视场筛选与对照实验

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  target:=target_drone target_path:=sine target_speed:=20 \
  enable_guidance:=true guidance_method:=parallel_truth \
  guidance_config:=/绝对路径/guidance.yaml
```

五种输入/执行组合在跟踪时只启用 acceleration 心跳，position/velocity/jerk 设 NaN。`guidance.yaml` 的 `align_yaw_to_target: true`（默认）使航向朝向目标水平投影，竖直视线保持上一航向；设为 `false` 时，首次进入 armed Offboard 制导时锁存 PX4 局部 NED 航向，在跟踪、位置保持及恢复跟踪期间保持这一目标航向，退出本次接管后清除。FOV 筛选始终只优化三轴加速度，本周期航向固定；本阶段不施加 jerk 或航向变化率限制。配置只在启动时读取：修改包内 YAML 后重建、source 并重启；通过 `guidance_config:=/绝对路径/guidance.yaml` 使用外部文件时只需重启。对比两种模式时仅改变这一布尔值，并记录会话 `guidance.resolved.yaml`。参数与能力上限见 [config/guidance.yaml](config/guidance.yaml)：速度误差增益、合加速度、速度、倾角、归一化推力、jerk、航向变化及求解预算。所有方法统一使用公共 `accel_max`，PN 使用起步预留、侧向优先和前向余量分配。平行接近依赖目标真值速度，不能视为仅使用方位观测即可实现的方案。

关闭 `enable_fov_constraints` 时直接绕过 FOV 筛选，保留名义律的公共加速度分配与 PI 自身限幅；不施加额外 jerk／航向变化限幅。开启时只筛选正深度和四条带裕量 FOV 边界，航向固定。真值出视场仍执行完整筛选，无候选、超时或 PI 后最终复核失败时位置保持，无移除 FOV 重试。模拟 seeker 失锁始终保持，恢复有效后恢复制导。详见 [仅 FOV 筛选](../docs/design/static_fov_guidance.md)。

LOS 方法即使关闭筛选也会在失视/等待必需字段时保持。

开启时链路为同步状态 → 名义加速度/航向 → 即时筛选 → 人工 Offboard 门控。检查目标正深度、带裕量矩形视场、加速度/倾角/推力、当前速度及指令变化。可行名义指令原样通过；否则以三轴加速度和 yaw 为四维变量执行 SLSQP，目标仅为偏离名义指令与上一指令的代价，没有居中代价。上一指令只在 PX4 轨迹发布成功后记录；预览与位置保持不进入加速度历史，保持时清空该历史；首次恢复无变化约束。速度已越限则本周期无解；到达边界时禁止继续向外加速，同时检查 v+a×dt 的速度包络；这不保证整个未来轨迹可行。

加载性能配置（包括默认自定义机体）或启用制导时，先从最终 SDF 的质量、四个相同电机常数和最大转速计算悬停推力（默认为 1/6；未加载性能配置的原 X500 约为 0.296013），模型不满足四旋翼标定假设则拒绝启动。设置 THR_MDL_FAC=1、SIM_GZ_EC_MIN1…4=0，SIM_GZ_EC_MAX1…4 保持模型值 1000，使稳态推力与指令线性对应。MPC_ACC_DECOUPLE 按实际模式管理（Land/Return/精确降落=1，其余飞行模式=0；启动前暂为1）；其余 MPC_THR_HOVER、MPC_THR_MIN/MAX、MPC_TILTMAX_AIR 保持固定；会话脚本在完成这组标定后于 rcS 后停止本机 PX4 的 mc_hover_thrust_estimator，以保持固定映射。这类会话直接运行已经构建的 PX4 二进制，人工飞行同样采用标定后的 Acro 油门曲线；仅显式传空性能配置且关闭制导时保留原 make 入口与 HTE。MC_AIRMODE=2 与 MAN_ARM_GESTURE=0 配套使用，请设置独立解锁/上锁按钮。接收到有效 joystick 输入后，独立只读监视器每 2 秒读取实际映射参数，保存 px4_parameters.after_joystick.json；固定映射失配使会话失败，不静默改回。三轴 `MC_*RATE_K` 为可调控制器初值，允许通过 PX4 控制台或 QGC 在运行中修改，实际值及与启动值的差异记录到该 JSON 的 `actual` / `tuning_changes`；不会因此关闭会话。重启仍采用性能配置中的 `rate_gain_initial`，需要长期保留时应写回该配置。未接入 joystick 时不会生成此文件。源 PX4 文件不修改；标定会话复制已有配置到会话 px4_rootfs，参数写入留在会话内。

开启筛选时，求解结果须独立复核；18 ms 预算超时或无解时，仅能沿用当前状态复核通过的上一指令，否则在 Offboard 内捕获并持续发布固定 PX4 局部位置与航向保持，心跳切换到 position，继续计算和重试；不锁存。**即时可行只表示候选期望姿态在当前几何下可行，不保证姿态过渡持续可见。** 接管仍须手工完成；评估终止不向飞控发送停止/降落指令。

`/sim/guidance/constraints` 是 JSON String 诊断，含真值来源/采样时间、名义/选用/诊断候选指令、修正及失败原因、各约束余量、当前速度、实际和期望姿态的像素裕量/失视、期望倾角/推力、名义加速度饱和标志、选择器和整个计算周期耗时。使用以下只读记录器，在人工进入 Offboard 后以 10 m 或 120 s 结束评估窗口（仍须人工退出控制）：

```bash
/usr/bin/python3 install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/scripts/record_guidance_comparison.py --session-dir /absolute/session/log/directory --output /tmp/trial.jsonl
```

从工作区根目录执行。三方法 × enable_fov_constraints=false/true × 静止点、straight/sine（10/20 m/s）须保持同一初态、各方法的 YAML 速率与能力限制；每次试验重启会话。距离只用于真值几何和评估，不进入速度追踪/平行接近的名义指令。

静态扫描和理想加速度模型对照可直接复现：

```bash
/usr/bin/python3 install/bearing_only_guidance_sim/share/bearing_only_guidance_sim/scripts/analyze_static_guidance.py --output /tmp/static-guidance
```

开关验证见 [2026-10-26 开关验证](../docs/verification/camera-fov/2026-10-26-fov-switch.md)。设计见 [即时约束设计](../docs/design/static_fov_guidance.md)，既有离线数据与验证边界见 [2026-10-25 静态验证](../docs/verification/guidance/2026-10-25-static-guidance.md)。

真值加速度方法在手动阶段持续计算且不发布 PX4 轨迹；armed+Offboard 后直接接入当周期指令，不增加等待、低速、倾角、持续可见或起步斜坡条件。开启筛选时还要求实际目标可见且候选可用；实际失视（包括尚未首次可见）时进入固定位置保持。保持目标只在进入时捕获，要求 PX4 局部位置 xy_valid/z_valid、位置与航向有限且年龄≤100 ms；不使用世界真值位置。开启筛选时，重新可见且指令可用就直接恢复；两种设置下退出/解除 armed 均清除执行历史，无效或过期真值及现有输入故障处理均继续生效。不会自动搜索目标。保持是减速后定点，不是瞬停。

变化限制只参考实际发布的加速度及实际时间间隔；首次/恢复首条允许阶跃。`yaw_rate_max` 限的是相邻航向**指令**变化，不是 PX4 机体角速度上限。重复时间不推进轨迹；发布间隔>100 ms 按故障处理。真值年龄>100 ms 时不再计算 PN，先用当前 PX4 局部位置保持，超过最后有效快照0.5秒仍未恢复则锁定。位置保持与加速度轨迹的其他控制向量均为 NaN，心跳标志随接口切换。状态为 preview/tracking/holding/fault，原因区分等待首次可见、实际失视、筛选无候选。诊断含未限幅公式输出 `unsaturated`、名义分配 `nominal`、最终 float32 候选 `selected`、实际发布 `executed`、`guidance_reference`（PJ 蓝线，筛选后/PI 前）及源/控制时间。最终执行门对 tracking/preview 候选始终生效：可行时只做 float32 归一，不可行时沿 hover→request 射线径向缩放，不重新分配侧向/前向；`execution` 记录 input/output、projected、float32_adjusted、scale、limit_reasons、fallback。holding/mapping_wait 不走加速度执行门，`execution_constraints_checked=false`、`execution_validation=null`。旁路时 `constraints_checked=false`、三项静态可行性为 null、余量为空、选择器耗时为零；`reason` 会标记指令变化限制，避免将未检查的视场/速度/推力约束误记为可行。序列化失败只跳过诊断。

启动只读核验值保存在会话 px4_parameters.actual.tsv 与 px4_hte.actual.txt，请求值另存 px4_parameters.requested.json。不能按参数元数据推断速度 30 被裁剪为 20/8/4。详见 [控制与保持设计](../docs/design/static_fov_guidance.md)。


### 空中加速度接口验收

空中接口验收先于制导闭环验收。设置 `enable_guidance:=true guidance_interface_test:=true`，启动器将制导节点替换为独立阶跃工具，沿用同一标定与 PX4 实验配置，确保只有一个轨迹发布者。该开关默认为 false，且要求选用加速度方法。工具等待操作者发送零指令或单轴 ±1、±2 m/s²：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_guidance:=true guidance_interface_test:=true
# 另一终端，先选零指令并等待有效心跳，再由操作者切入 Offboard
ros2 topic pub --once /sim/interface_test/command geometry_msgs/msg/Vector3 '{x: 0.0, y: 0.0, z: 0.0}'
# 操作者逐次改变各轴指令，NED 中 z<0 为向上
ros2 topic pub --once /sim/interface_test/command geometry_msgs/msg/Vector3 '{x: 1.0, y: 0.0, z: 0.0}'
```

操作者自行解锁、起飞与切换模式；工具不发送这些命令。会话目录的 `interface-test.jsonl` 记录命令、真值速度差分得到的运动加速度、速度、倾角与 Offboard 状态。原始数据不自动宣告通过，须选取低速、姿态稳定且阶跃已稳定的窗口，排除切换瞬态、人工飞行与退出样本。零指令垂直偏差目标 <0.3 m/s²，各轴 ±1、±2 m/s² 阶跃平均误差目标 <0.5 m/s²。未完成这些测试，只能报告数学、参数读回与未解锁状态机验证，不能称接口响应或飞行闭环通过。详细结果与待执行项见 [执行链路验证记录](../docs/verification/vehicle-control/2026-10-25-execution-chain.md)。

## PlotJuggler 与话题

PJ 连接步骤、分类变量的意义、源头与流向，统一维护在 [PlotJuggler 字段词典](../docs/operations/plotjuggler_field_dictionary.md)。

注意：`/sim/imu/acceleration` 是比力，`/sim/guidance/acceleration_setpoint` 是指令预览；实际运动加速度见 `/sim/truth/custom_drone_0/acceleration_{ned,frd}`，不能用这两者替代。

## 对照试验与记录

### 基础响应与飞行记录工具

以下命令从**仓库根目录**、已 source ROS 与工作区的终端执行。独立基础响应工具默认选择当前自定义机体配置，**会自动解锁专用 SITL、起飞并请求降落**，不启用制导：

```bash
/usr/bin/python3 bearing_only_guidance_sim/scripts/measure_performance_response.py
```

测试当前自定义机体时，须显式指定性能文件，例如小幅偏航响应：

```bash
/usr/bin/python3 bearing_only_guidance_sim/scripts/measure_performance_response.py \
  --performance-config bearing_only_guidance_sim/config/custom_drone.yaml \
  --axis yaw
```

制导记录器默认以 10 m 距离结束评估；首次接近比较使用：

```bash
/usr/bin/python3 bearing_only_guidance_sim/scripts/record_guidance_comparison.py \
  --session-dir /absolute/session/log/directory \
  --output /absolute/new_trial/diagnostics.jsonl --stop-mode first-approach \
  --target target_point --post-approach-seconds 2
```

新模式只用同步真值判定首次接近速度从正变为非正，之后继续至少 2 秒；
失去门控、超时、段切换和人工中止仍保存已有数据。采样最小距离与相邻同步
相对位置弦线插值分别报告，不把后续追逐的历史最小值算作首次脱靶。

`archive_performance_trial.py --campaign <name> --trial <method_scene_r01>
--session-dir <ROS会话目录> --launch-command '<完整启动命令>' --target target_point`
会创建时间戳独占目录，启动 MCAP 和 JSONL 记录；必须在解锁前启动并检查
`bag.log`。原始数据默认永久保存在工作区 `experiment_data/performance_6to1_200kph/`，
不放入 Git，不默认录相机。记录器关闭后等待最多 120 秒，直到 `session-status.json` 的 `shutdown_complete=true`；只有全部受管进程退出后才复制。超时或旧格式缺完成字段时仍复制，但明确写入 `session_shutdown_complete`（false/null）并把归档标记为不完整，需在关闭后重新复制最终会话至该试验的独立补充目录。
离线执行 `analyze_performance_trial.py <trial目录> --target target_point` 读取所有
MCAP 消息、解析 ULog，导出 CSV、曲线、结果及 SHA-256 清单；响应试验加
`--response`，首次接近起点可用 `--active-start-ns` 指定或从记录器汇总自动读取。
原始数据可读不等于飞行通过；工具不会自动标记性能或精度验收通过。

### 调参 campaign（工具就绪，未执行飞行）

PN 与加速度反馈的调参协议见 [PN 调参协议](../docs/design/pn_tuning_protocol.md)，冻结的工况/网格/门限见
campaign.json（`../docs/verification/2026-10-29-pn-tuning/campaign.json`；原始产物已清理，仅保留报告）。`manual_los_flight.py`
新增移动目标与固定接管参数：`--target target_drone --target-path straight|sine --target-speed 10|20
--target-start-distance 200 --target-amplitude 50 --target-wavelength 200 --target-route-offset 0
--release-gate --takeover-*`；`--release-gate` 需要 `target_release_gate:=true`，目标在
`/sim/target/release` 前保持 phase 0。`--camera-config` 选择相机 YAML，默认使用 `config/camera_up.yaml`；视场验证应采用实际安装方向。

损失为 `0.7*(脱靶量/d_ref)+0.3*(接近时间/t_ref)`，尺度在律 A/B 后由 3 次直线 baseline 中位数冻结；
无 crossing 标记 invalid。`vehicle_bounds.py` 从质量/惯量/推力/阻力生成物理边界；`analyze_tuning_campaign.py`
读取 manifest、拒绝哈希不一致/配对不足/无 crossing 的 trial，并输出 70/30 汇总与判决。原始 trial
放在 `experiment_data/`，不提交。**当前只完成工具与协议，尚未执行调参飞行。**

## 日志与常见问题

每次启动的 ROS 会话日志目录会显示在终端输出中，包含：

| 文件 | 用途 |
|---|---|
| `launch.log` | 进程输出、READY 与运行故障原因 |
| `preflight.json` / `preflight.log` / `startup-error.log` | 启动预检和启动异常 |
| `targets.resolved.yaml` / `launch.resolved.json` | 实际目标配置、启动参数与 PX4 环境覆盖 |
| `guidance.resolved.yaml` / `los_estimator.resolved.yaml` | 最终制导配置，以及启用时的 LOS 滤波配置 |
| `vehicle_performance.resolved.json` | 性能/自定义机体派生参数，加载性能配置时生成 |
| `px4_parameters.requested.json` / `px4_parameters.actual.tsv` / `px4_hte.actual.txt` | 标定会话的 PX4 请求、启动读回及 HTE 状态 |
| `px4_parameters.after_joystick.json` | joystick 输入后的映射复核和运行中增益调整记录 |
| `environment.json` / `px4_parameters/` | 环境清单和启动前已有 PX4 参数文件副本 |
| `camera.resolved.yaml` / `camera_bridge.yaml` / `camera_models/` | 相机解析配置和模型覆盖层，启用相机时生成 |
| `session-status.json` | status、首个运行故障 first_failure、所有组件退出 component_exits、关闭异常 shutdown_errors、关闭是否干净 clean_shutdown、各组件状态 component_states、未终止组件 pending_components、是否全部退出 shutdown_complete |

落地验收、关闭完成/归档、环境清单与离线评估的复现和验证记录见 [2026-11-04 工具复核报告](../docs/verification/configuration-testing/2026-11-04-tooling-review-fixes.md)。

| 现象 | 处理方法或原因 |
|---|---|
| `No module named 'bearing_only_guidance_msgs'` | 先构建，再在当前终端 source ROS 与 workspace |
| 布局提示 target_distance 找不到红球 relative_position | 使用更新后的布局和 sim_truth，重启会话后重新连接；选择 `/sim/evaluation/target/relative_position`，不要继续使用旧布局副本 |
| 开了 seeker，但没有制导状态或轨迹 | 还需 enable_guidance；实际轨迹还要求 ready、armed、Offboard 等条件 |
| 没有图像，或图像接收率偏低 | 查看 launch.log、图像话题与相机 DDS 配置，见[相机诊断](../docs/history/sitl_runtime_details.md#机体上视-rgb-相机) |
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

以下命令是回归入口，不表示当前全部测试已通过。[最近一次默认机体复核](../docs/verification/vehicle-control/2026-10-27-default-airframe.md#构建与测试)记录 566 tests、57 skipped、9 failures（六个失败断言及三个失败套件），涉及约束默认参数、LOS 参数和相机布局；本次文档整理未重新运行仿真或处置这些测试。

默认跳过会启动仿真的重型验收。显式执行时，在已 source 的终端从**仓库根目录**运行，并让同一 ROS domain 的重型验收串行执行：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

前者检查目标轨迹和错误起点负向用例；后者分别启动红球与靶机，验证 READY、单目标话题、暂停恢复、正常关闭和删除目标后的失败清理。制导会话覆盖红球、straight 靶机、sine 靶机 × 五种输入/执行组合（3 个方法名） × 筛选开关，共 30 组，验证会话/制导 ready、有限预览、心跳、无轨迹发布及进程清理。可用 `-k guidance_session` 单独运行。这些会话不解锁、不起飞、不切模式；实际轨迹门控与故障锁定由自动计算测试覆盖。完整 SITL 测试启用相机/测角，关闭 GUI、QGC 和 Foxglove。

- [运行细节与诊断](../docs/history/sitl_runtime_details.md)：采样时间轴、PN 公式、速度上限、相机/DDS、探针、电机与推力参数。
- [接口约定](../docs/design/simulation_interfaces.md)与[坐标定义](../docs/design/coordinate_frames.md)：消息、有效性和坐标变换。
- [单目标验证记录](../docs/verification/simulation-runtime/2026-10-23-single-target.md)：实测结果、退出异常和验收边界。
- [文档索引](../docs/README.md)：其他操作、设计、算法参考和历史记录。

关闭流程、PTY 回归和依赖崩溃证据见 [2026-10-24 退出验证](../docs/verification/simulation-runtime/2026-10-24-shutdown.md)。

### 参数生效复核

修改源码配置后重新构建、source 并重启；运行中的会话不热加载。机体参数唯一入口为 `custom_drone.yaml`，制导参数唯一入口为 `guidance.yaml`。旧安装目录如残留已删除的三个预设，不再被引用。

`airframe` 改变会话 SDF 的质量、质心、惯量、旋翼几何和外观；顶层推重比改变电机推力常数，阻力系数进入阻力插件，旋翼位置进入 PX4 控制分配。`level_speed_m_s` 仅为理论计算参考，不自动反算阻力。CAD 惯量作为机身惯量的既有近似保留，最终整机还会叠加旋翼贡献。

核对会话 `guidance.resolved.yaml`、`vehicle_performance.resolved.json`、最终模型 SDF 和 `px4_parameters.actual.tsv`。参数加载正确不等于飞行性能通过验收。


相机光心与机身质心分开处理：真值主机位置仍是机身质心，轨迹、距离评估与名义 PN 公式不变；测角和 LOS 估计来自光心。机身质心到光心的杆臂为 position_flu_m − body_com_flu_m（FLU），转成 FRD 后按机体姿态旋转到世界系。测角和真值制导的实际/候选视场检查从目标相对位置减去此杆臂。纯 LOS 方向无距离，不能平移补偿；LOS 制导仍采用本机速度近似，未补偿 ω×r，近距离、快速转动时可能产生误差。

顶盖位置近似为镜头光心位于顶点，尚未完成真实镜头安装标定。保持 STL 外观和碰撞体，不添加相机盒子、相机质量、云台或遮挡检测。修改安装位置只编辑 camera_up.yaml，重新构建、source 并重启会话。验证记录见 [光心统一验证](../docs/verification/camera-fov/camera_optical_origin.md)。

相机标称物理焦距为 25 mm，仅凭该值无法计算像素焦距，还需要有效传感器尺寸或像元间距。目前分辨率与双向视场已确定 fx/fy，因此不另加冗余焦距参数。按当前视场反推，25 mm 对应有效成像尺寸约 5.79×3.23 mm；这是规格核对值，并非实测标定。

相机标称物理焦距与两组视场的关系不变：目前直接用视场角确定针孔内参，未新增独立焦距参数。

### 视频流视场与导引头视场

camera_up.yaml 中两组参数都是完整视场角，单位 deg：

    video_fov:
      horizontal_fov_deg: 90
      vertical_fov_deg: 90
    seeker_fov:
      horizontal_fov_deg: 13.2
      vertical_fov_deg: 7.4

- video_fov：Gazebo 完整图像、CameraInfo 内参和 PJ 视频显示范围，用于手动飞行观察。
- seeker_fov：模拟导引头测角有效性、边缘裕量、真值/LOS 制导的实际及候选视场检查，以及离线导引分析。导引头之外的目标即使在完整图像中可见，也会产生无效测角；LOS 估计器按既有目标丢失契约处理。LOS 角度还原和滤波仍共用安装旋转，视场不参与角度缩放。
- PJ 叠框：/sim/camera/up/image_fov 的黄色矩形直接取 seeker_fov；Gazebo 原图在叠加进程内消费，不发布 ROS 原图。两组视场共光心、共朝向、共主点。seeker_fov 不得超出 video_fov，以完整展示导引头范围。

框宽 = width × tan(seeker_hfov/2) / tan(video_hfov/2)，框高同理，进入三角函数前转 rad。当前 1920×1080、90°×90° 视频中的 13.2°×7.4° 框约为 222×70 px。框内细节仍是大视场视频分辨率，不模拟真实长焦图像放大。制导诊断中的像素/裕量使用导引头的虚拟针孔平面，不是大视场 PJ 像素。

原顶层 horizontal_fov_deg/vertical_fov_deg 以及独立 fov_overlay 已移除，旧配置会明确提示迁移；不自动猜测两组视场含义。修改后重新构建、source 并重启。PJ 图像面板选择 /sim/camera/up/image_fov；布局 XML 未保存图像面板话题，需要切换一次。

### 测试与评价的配置约定

用户配置检查当前值是否正确生效；算法回归使用 `test/fixtures/algorithm/` 中的固定输入，不跟随日常调参。飞行记录必须提供实际会话目录 `--session-dir`，保存解析配置及校验摘要。详见[配置测试与评价说明](../docs/operations/configuration_testing.md)。

求解预算使用 `solver_budget_ratio`（无单位，范围 `(0, 1]`），乘以代码中的名义制导周期 `GUIDANCE_PERIOD_S`。当前 50 Hz、周期 20 ms，默认比例 0.9 对应 18 ms 墙钟接受预算；不随实际发布延迟增长，也不保证硬实时返回。该预算仅在开启约束筛选时使用。旧 `solver_budget_ms` 配置需改成比例；源码修改后重建并重启。`solver_maxiter` 仍独立限制最多迭代次数。详见[验证说明](../docs/verification/guidance/2026-10-28-solver-budget.md)。

### 加速度反馈跟踪

新会话默认启用 `config/guidance.yaml` 的 `acceleration_tracking`。构建后按原命令启动；确认 `/sim/guidance/status` 的 ready 及 `/sim/guidance/acceleration_feedback_ned`，未接管时 `acceleration_command_ned` 为开环预览，与导引参考重合；接管后成功发布轨迹才监视实际指令，holding/fault 不生成新样本。旁路比较只将 `acceleration_tracking.enabled` 改为 false 后启动新会话；已有进程不热更新。

PI 前的导引期望仍受 `accel_max` 限制，发送指令同样使用公共 `accel_max`，并复核机体限制及启用的视场约束。反馈故障阻止接管或锁定退出；初始增益尚待飞行标定。参数语义、时间同步、监视话题与验证边界见 [设计文档](../docs/design/acceleration_tracking.md)。

PJ 在未接管和接管后均使用两份完整布局，见 [布局加载说明](../plotjuggler/README.md)。通过 JSON `command_source` 区分预览与执行；代码修改需构建后重启新会话生效。

本轮门控、反馈时间配对及单变量调参结果见 [Offboard 反馈复查](../docs/verification/vehicle-control/2026-10-29-offboard-feedback.md)。其中提供前向加速度 10 m/s² 的独立试验配置与启动命令；项目默认 20 m/s² 基线保留。

### Frozen PN campaigns

See [the tuning protocol](../docs/design/pn_tuning_protocol.md). The checked-in campaign is a template, not executable evidence. `test/check_target_release.py <output>` is an unarmed release check. The flight runner accepts `--comparison-id`, `--repeat`, `--side`, and `--attempt`; output directories must not already exist. Ordinary runs preserve the guidance YAML FOV switch.

`scripts/run_tuning_campaign.py --campaign <frozen.json> --root <archive>` prints the serial queue; add `--execute` only after the release and three health checks pass. Formal campaigns require configuration and tool hashes; sampled miss distances cannot replace interpolation in formal scoring.

### SITL 接触支撑与落地验收（2026-10-29）

普通默认 `config/custom_drone.yaml` 已包含 0.24×0.24×0.01 m 接触支撑盒，
底面与主体圆柱齐平。它是仿真接触近似，不代表真实起落架，不增加质量或惯量。
`acceleration_decoupled` 保持false用于Offboard制导计算。参数监视器在 Land/Return/精确降落模式设 `MPC_ACC_DECOUPLE=1`，其他实际飞行模式设0；因此人工起飞期间已为 Offboard 预热。若从降落/返航直接切回 Offboard，仍会等控制器参数更新，期间只发中立悬停指令。详见 [模式切换流程](../docs/design/offboard_acceleration_mapping.md)。QGC原生按钮实操仍需单独验收。
参数对制导执行的影响见 [加速度解耦说明](../docs/history/px4_acceleration_decoupling.md)。
详见 [落地证据](../docs/verification/guidance/2026-10-29-pn-tuning/default-landing-status.md)、[模式切换复查](../docs/verification/guidance/2026-10-29-pn-tuning/offboard-continuity-review.md)和 [EKF航向重置与指令变化验证](../docs/verification/guidance/2026-10-29-pn-tuning/offboard-ekf-reset-review.md)。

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


## PN 单一配置（当前接口）

完整字段及当前数值见 [guidance.yaml](config/guidance.yaml) 的 `methods.pn`。

`guidance_method:=pn` 选择 PN，
truth 只能在 YAML 中配置，启动时冻结，运行中不热切换。false 强制启用 seeker/LOS估计器，
并且制导节点不订阅真值；true 的制导输入来自同步真值。
旧方法名 pn_truth/pn_los、law、legacy_forward_accel 均不再接受。
与旧固定20 m/s²前向项相比，新律按闭合速度误差计算非负前向需求，侧向优先使用额度；
不提供到点停车或任务完成逻辑。原飞行证据只属于旧配置，不代表新律已经验收。
改源码 YAML 后在工作区根目录构建、source、重启，检查 guidance.resolved.yaml。
历史 campaign/manifests 及日志不重写；新实验必须使用新结构，重新冻结配置和哈希。

### 统一速度追踪 pursuit

使用 `guidance_method:=pursuit`，在 `config/guidance.yaml` 的唯一参数组 `methods.pursuit` 设置 `truth: true/false`、`speed: 20.0`、`velocity_gain: 3.0`。旧方法名 pursuit_los、pursuit_truth 及双份配置均拒绝解析，不作兼容转换。PN 的 truth 开关独立。

| 参数 | 类别 / 单位 | 坐标与参考 | 配置来源与生效 |
|---|---|---|---|
| truth | 观测 / 布尔 | true：同步 Gazebo 真值；false：滤波 LOS 与当前 PX4 自身速度 | methods.pursuit.truth；构建后重启会话 |
| speed | 控制 / m/s | NED，沿自身指向目标的单位 LOS | methods.pursuit.speed；构建后重启会话 |
| velocity_gain | 控制 / 1/s | NED 速度误差增益 | methods.pursuit.velocity_gain；构建后重启会话 |

两种输入源共用 `v_des = speed × LOS`、`a_nom = velocity_gain × (v_des − v_own)`，随后执行公共加速度限幅、FOV 筛选、PI 和航向链路。truth=false 不依赖 LOS 变化率或观测时刻速度，但保留观测与当前自身速度的新鲜度要求。LOS 追踪默认值由历史的 1 m/s、1/s 改为 20 m/s、3/s，飞行行为会改变；启动与单元测试不能替代飞行效果验收。默认方法仍为 pn，parallel_truth 不变。

图像角度标注、真值匹配和新会话检查见 [image_fov 运行说明](../docs/verification/camera-fov/image_fov_annotations.md)。

失锁、真值输入与 FOV 指令约束的独立语义、诊断及新会话核对方法见
[失锁与 FOV 约束](../docs/operations/loss_and_fov.md)。

### 机体接口更名

默认性能配置导出会话内 `custom_drone` 模型，不修改 PX4 源码。

| 旧名 | 当前名称 | 类型 / 生效 |
|---|---|---|
| `x500_0` | `custom_drone_0` | Gazebo 标识；重启仿真 |
| `/sim/truth/x500_0/*` | `/sim/truth/custom_drone_0/*` | 观测；重启发布和订阅节点 |
| `/sim/estimate/x500_0/*` | `/sim/estimate/custom_drone_0/*` | 观测；重启发布和订阅节点 |
| `/x500_0/command/motor_speed` | `/custom_drone_0/command/motor_speed` | 控制接口；命令值不变 |
| `TruthSnapshot.x500` / `x500_valid` | `custom_drone` / `custom_drone_valid` | 消息；重建消息包和使用方并重启 |

唯一模型标识来源为 `scripts/vehicle_identity.py`，启动流程传递实体名给真值插件、跟随相机及电机监视。单位、NED/FRD、世界原点与质心定义、动力学和频率不变。没有旧话题别名；旧录包不迁移，也不保证消息直接兼容。显式 `vehicle_performance_config:=\"\"` 恢复 `x500_0` 实体和原电机话题，公共观测话题及快照字段仍使用新名。

公共 `accel_max` 用于名义、FOV 求解及 PI 指令限幅，不受 PI/FOV 开关影响。旧 `methods.pn.forward_accel_max` 和 `acceleration_tracking.command_accel_max` 必须删除。包内 YAML 修改后重建、source 并重启；外部 `guidance_config` 修改后重启。核对新会话 `guidance.resolved.yaml` ；发送前不以 float32 预算舍入误差触发保持；指令预算不等于机体可实现能力。计算顺序、边界及验证说明见 [统一加速度预算](../docs/design/unified_acceleration_budget.md)。

### 制导指令接口选择

`config/guidance.yaml` 的 `command_mode: acceleration` 保持原接口；改为 `attitude` 后须关闭 FOV 和加速度 PI，再构建并重启会话。姿态模式可产生超过 90°的目标姿态，并将 FD_FAIL_R/P 有效请求设为 0；holding 仍走位置控制。运行、参数来源、公式及验收见[模式说明](../docs/design/command_modes.md)。
