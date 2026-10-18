> 历史记录：以下为同步采样改造前的本机操作与数据流记录，不作为当前接口或本次验收依据。当前文档见[接口约定](../design/simulation_interfaces.md)。

# PX4 Gazebo X500 + QGroundControl + Foxglove Bridge

启动器同时管理 MicroXRCEAgent（UDP 8888）、PX4–Gazebo、QGroundControl 和 Foxglove Bridge（WebSocket 8765），并在 Gazebo 世界就绪后自动生成固定目标 `target_point` 和可运动的可视模型 `target_drone`。PlotJuggler 4 按需手动打开；MicroXRCEAgent 使用 `PATH` 中的可执行文件。

Foxglove Bridge 和 `rosx_introspection` 的 Lyrical 官方包放在本项目的 `third_party/foxglove_bridge_lyrical/`。当前机器已经准备好；新机器或清理该目录后，在项目源码目录运行一次：

```bash
source /opt/ros/lyrical/setup.bash
./bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh
```

安装脚本从 ROS 官方 apt 仓库下载 deb 并解压到项目目录，不需要 sudo。`px4_msgs` 已包含在本仓库中；首次构建时，在 ROS 2 工作区根目录使用 `--packages-up-to` 连同该依赖一起构建，然后启动：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

若在已有工作区中把 `px4_msgs` 从原位置移入本仓库，旧 `build/px4_msgs` 缓存可能仍指向原源码目录，报 `source ... does not match ... used to generate cache`。此时将上面的构建命令加上 `--cmake-clean-cache` 重跑一次即可；新工作区不需要该选项。

默认使用本机 PX4 源码和 QGC AppImage，并加载 PX4 开源的 Baylands 公园和水域世界。首次运行 Baylands 时，Gazebo 会从 Fuel 下载场景资源。其他安装位置可传入 `px4_dir:=/path/to/PX4-Autopilot` 和 `qgc_appimage:=/path/to/QGroundControl.AppImage`。首次启动 PX4 可能需要编译，耗时较长。

若终端出现 `Failed to load system plugin [libGstCameraSystem.so]`，这是 PX4 的 Gazebo 配置尝试加载相机视频流插件，但该插件未构建。当前普通 X500 的 IMU、ROS 话题和飞行仿真仍可运行。本机已安装 `libgstreamer1.0-dev` 和 `libgstreamer-plugins-base1.0-dev`，并构建出 PX4 的 `build/px4_sitl_default/src/modules/simulation/gz_plugins/libGstCameraSystem.so`。新机器需要这两个开发包。若重建 PX4 时遇到本机 `/usr/local/include/spdlog` 的旧头文件与 fmt 不兼容，可在 PX4 源码目录执行：

```bash
cmake -S . -B build/px4_sitl_default -DCMAKE_PROJECT_INCLUDE=/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/bearing_only_guidance_sim/scripts/px4_gstreamer_cmake.cmake
cmake --build build/px4_sitl_default --target GstCameraSystem -j 4
```

该 CMake 辅助文件只让相机插件使用发行版的 spdlog 头文件，不修改 `/usr/local` 安装。SDF `relative_to`、`gz_frame_id` 的提示是 Gazebo 解析模型时的警告，与该插件无关。

启动终端保留 PX4/Gazebo 原生输出，Agent、Bridge、QGC 的详细输出写入终端提示的本次 `launch.log`。进程启动后只提示“已启动”；Bridge 端口实际可连接、订阅器实际收到 `/fmu/out/sensor_combined` 消息后，分别显示就绪提示。首次编译 PX4 时可能需要等待数据提示。自定义 WebSocket 端口可用 `foxglove_port:=8765`。

### 仿真状态真值

启动器以约 50 Hz 仿真频率发布三路相同类型的状态：

| 实体 | ROS 话题 |
|---|---|
| X500 | `/sim/truth/x500_0/state` |
| 红球 | `/sim/truth/target_point/state` |
| 目标机 | `/sim/truth/target_drone/state` |

消息类型为 `simulation_interfaces/msg/EntityState`，`header.frame_id` 为 `gazebo_world_ned`，时间戳取 Gazebo 仿真时钟。三路位置和线速度统一为北、东、下（NED）：`pose.position` 单位为米，`twist.linear` 单位为米每秒。X500 的位置和线速度来自 PX4 Gazebo 桥接模块生成的 `/fmu/out/vehicle_local_position_groundtruth_v1`，已是 NED；X500 姿态取 Gazebo 位姿并转换为 FRD 机体到 NED 世界的旋转。两个目标的位置和姿态取 Gazebo 位姿并转换到同一 NED/FRD 约定，速度按配置的悬停、直线折返或圆周运动规则给出，再从 ENU 转为 NED；红球速度恒为零。暂停仿真时时钟不前进，发布节点停止发送新状态。`twist.angular` 和 `acceleration` 全部字段填入 NaN，表示当前未提供这些真值，不能将它们当作零值测量。

本机仓库外的 PX4 源码在 `src/modules/uxrce_dds_client/dds_topics.yaml` 中增加了 50 Hz 的地面真值导出；该 PX4 修改不随本仓库同步。修改后需要重建 PX4 并重启仿真，旧的 PX4 可执行文件不会有该话题。在 PX4 源码目录执行 `make px4_sitl gz_x500`，或使用本启动器让 `make` 自动增量构建。其他 PX4 安装也须应用相同的 DDS 话题配置。用 `ros2 topic hz /sim/truth/x500_0/state` 等命令分别核对三路频率。

在 PlotJuggler 4 的 **Sources → Foxglove Bridge** 连接 `ws://localhost:8765`，明确选中上表三路话题，然后分别展开 `pose.position.x/y/z` 与 `twist.linear.x/y/z` 绘制曲线。三路共用 Gazebo 世界 NED 坐标，可直接比较；`tracked_target` 仍只控制项目配置中的追踪选择，不影响三路状态发布。

若将 `/fmu/out/vehicle_local_position_v1` 的估计曲线与 `/sim/truth/x500_0/state` 叠加，先在 Foxglove Bridge 连接窗口取消 **Use the timestamp in the message (if present)**，重新连接并清除原有曲线缓存或新建绘图页。真值消息的 `header.stamp` 是 Gazebo 仿真秒数，PX4 消息的 `timestamp` 是同步后的 Unix 微秒数；启用该选项时两者落在相距很远的时间轴上，合图会显得卡住。取消后 PlotJuggler 按消息到达时间绘图，适合实时监视；精确离线误差分析应按 PX4 `timestamp_sample` 与仿真时钟建立对应关系。两路位置与线速度现已同为 NED，可直接将估计值 `x/y/z`、`vx/vy/vz` 分别与真值 `pose.position.x/y/z`、`twist.linear.x/y/z` 对应绘制。PX4 局部原点由估计器建立，与 Gazebo 世界原点可能有偏差；不要将固定位置偏差误判为换轴错误。

需要绘图时，在另一个终端运行 `plotjuggler4`；Wayland 桌面如遇 Qt 显示问题，可运行 `QT_QPA_PLATFORM=xcb plotjuggler4`。在左侧 **Sources** 选择 **Foxglove Bridge**，连接 `ws://localhost:8765`，在连接窗口的话题列表中选中 `/fmu/out/sensor_combined` 后确认，再展开该话题添加 `gyro_rad` 与 `accelerometer_m_s2`。不要让话题选择为空：当前 PlotJuggler 插件会将空选择解释为展示全部话题，本机 Bridge 广播约 70 个话题，可能先逐批处理其他话题，导致 IMU 曲线延迟约 25 秒才出现。以后需要其他曲线时，在连接窗口一并选中所需话题。已有布局可用 `plotjuggler4 --layout /path/to/layout` 手动加载。使用自定义 Bridge 端口时，相应修改连接地址。

比较姿态估计与 Gazebo 真值时，重启仿真以加载已构建的 PX4，然后在 PlotJuggler 连接窗口同时选中 `/fmu/out/vehicle_attitude` 和 `/fmu/out/vehicle_attitude_groundtruth`。两条话题的四元数均按 `(w,x,y,z)` 排列，表示 FRD 机体到 NED 世界的旋转。**不要直接用两条 `q[i]` 曲线的上下位置判断姿态误差**：`q` 与 `-q` 表示同一姿态，掉头后四个分量可能同时反号。比较时把两路四元数各自转换成滚转、俯仰、航向，或按 `timestamp_sample` 配对计算姿态夹角 `2 acos(|q_est · q_true|)`（四元数先归一化，结果单位为弧度）；若要叠加原始分量，应在点积为负时将其中一路的四个分量全部取反。真值话题由本机 PX4 `dds_topics.yaml` 额外导出，其他 PX4 安装可能没有。

PlotJuggler 4 的 **Quaternion to RPY** 插件目前只自动识别字段名 `x/y/z/w` 或 `qx/qy/qz/qw`，其 X/Y/Z/W 框不能分别手动填入 PX4 的 `q[0]`～`q[3]`。对当前 Foxglove 话题，可在 **Custom Series / Transform Editor** 的 **Single Function** 页把同一话题的四条曲线按 `q[0]`、`q[1]`、`q[2]`、`q[3]` 顺序拖进 **Input Timeseries** 表；令 `q[0]` 为主输入 `value`，其余依次为 `v1`～`v3`。例如航向角（度）的 Luau 函数体为 `local w,x,y,z=value,v1,v2,v3; return math.deg(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))`。这里必须用双参数 `math.atan2(y,x)`；Luau 的 `math.atan` 只用第一个参数，会算错象限。分别对估计话题和真值话题创建曲线。跨越 ±180° 时还需角度解缠。

自定义曲线名称可用 `/` 分级，例如 `attitude/estimate/yaw_deg` 和 `attitude/truth/yaw_deg`。本机 Transform Editor 的名称框还支持用逗号声明多个输出，如 `attitude/estimate/roll_deg,attitude/estimate/pitch_deg,attitude/estimate/yaw_deg`；函数体相应 `return roll,pitch,yaw`，一次创建三条曲线。估计值和真值仍须分别使用各自的四条输入曲线。

切换 PX4 自带世界可在启动命令末尾加 `world:=walls`（带墙体参照物）或 `world:=default`（原空白场景）。

### 空中目标

`target_point` 是直径 0.3 m 的红色球体，球心默认位于 Gazebo ENU 世界坐标 `(0, 0, 20)` m（东、北、上），即默认 X500 出生点正上方约 20 m。`target_drone` 的配置位置为 `(20, 0, 20)` m；当前默认圆周模式使用这一高度，并从红球西侧开始绕行。两个模型只有可视外观、没有碰撞体，目标机也不运行第二套 PX4 飞控。生成脚本等待所选世界的 Gazebo 服务，不阻塞 PX4 启动。目标位姿仅在 Gazebo 真值侧，不发布为机载制导位置话题。

目标统一配置在 [`config/targets.yaml`](../../bearing_only_guidance_sim/config/targets.yaml)。每次一键启动都会生成两个目标；坐标为有限的 Gazebo ENU 米数，表示模型中心。修改默认 YAML 后需重新运行上述 `colcon build`，启动器才会读到安装后的新配置。也可直接指定外部文件，无须重新构建：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py target_config:=/path/to/targets.yaml
```

配置格式如下；复制此文件后修改所需字段即可。`tracked_target` 可选 `target_point` 或 `target_drone`，`mode` 可选 `hover`、`line`、`circle`。

```yaml
tracked_target: target_point
targets:
  target_point:
    position: {x: 0, y: 0, z: 20}
  target_drone:
    position: {x: 20, y: 0, z: 20}
    motion:
      mode: circle
      speed: 2
      line:
        direction: {x: 1, y: 0}
        length: 40
      circle:
        radius: 2
```

`hover` 固定在目标机 `position`。`line` 从目标机 `position` 出发，以 `speed` 沿 `line.direction` 方向走完 `line.length` 后立即折返；默认速度 2 m/s、东向、航段 40 m。`circle` 以红球 `position.x/y` 为圆心，在目标机 `position.z` 高度逆时针运动；目标机 `position.x/y` 在圆周模式下不决定起点，起点始终为圆心西侧，默认半径 2 m、速度 2 m/s。运动时机头朝速度方向。

两种运动都会持续循环，直至仿真结束。默认直线单程需 20 仿真秒、往返一圈需 40 仿真秒；默认圆周每圈约 6.28 仿真秒。红球 `target_point` 始终固定，运动的是蓝色 `target_drone`；在远处观察 2 m 半径的圆周可能看起来变化很小。暂停 Gazebo 时目标也会停止，恢复后继续。

目标机的 Gazebo Python 系统在每个仿真步按仿真时间更新位姿，与世界的物理步长一致；当前 Baylands 世界约为 4 ms 一步。暂停仿真时轨迹时间停止。启动器在启动进程前校验 YAML 并记录 `tracked_target` 的选择。仓库当前没有导引头节点，因此此选择暂不产生视线角或向机载链路发送目标真值。所有模式都需填写完整运动参数；速度、航段长度、圆半径需为有限正数，直线方向不能为零向量。

在 QGC 的 Fly 页面启用虚拟摇杆，等待载具连接并完成初始化后进行手动飞行。按 `Ctrl+C` 结束启动命令；启动器会结束本次启动的 PX4、QGC、Agent 和 Foxglove Bridge 进程。手动关闭 PlotJuggler 不影响仿真；关闭 QGC 窗口，或者 Agent、Bridge、PX4 退出，会结束本次启动会话。再次运行同一命令可重新启动。

QGC 在仍连接载具时关闭窗口，会显示 **Active Vehicle Connections** 退出确认；这是 QGC 的安全提示，不是报错。确认要结束整场仿真时点击 **Yes**，或在启动终端按 `Ctrl+C` 让启动器清理进程。不要在载具仍需受控时忽略此提示。

在交互式终端运行时，PX4 启动完成后会显示原生 `pxh>` 提示符。可直接输入 PX4 shell 命令，例如 `commander status`、`param show SYS_AUTOSTART`；命令由运行中的 PX4 接收。如果后续启动日志盖过提示符，按回车即可重新显示。`Ctrl+C` 仍用于结束整场仿真。

Gazebo 默认使用自由视角。需要跟随 X500 时，在启动命令末尾加 `camera_follow:=true`；启动器会等待模型和 Gazebo 图形界面就绪后设置跟随，因此相机可能在启动后几秒才切换。仿真运行中也可使用下面的命令切换。自由视角中，将鼠标指针放在 **3D View** 内，按住鼠标右键上下拖动，或使用滚轮缩放。

仿真运行中也可在另一个终端切换视角，无须重启：

```bash
# 跟随 X500
gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, follow_target: {name: 'x500_0'}, follow_offset: {x: -2, y: -2, z: 2}, follow_pgain: 1, track_pgain: 1"
# 恢复自由视角
gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: NONE'
```

## RadioMaster TX16S MK3 MAX（USB）

此方案将遥控器作为电脑 USB 手柄，由 QGC 经 MAVLink 向 PX4 SITL 发送摇杆输入；不需要真实飞控或接收机。

1. 在 EdgeTX 中长按 **MDL** 打开模型列表，使用 **New Model → Blank Model** 创建 `PX4-SIM`。在新模型的 **Model Setup** 中关闭 Internal RF 和 External RF，USB Joystick 先选 **Classic**。用 Channel Monitor 确认四个摇杆方向各有输出通道变化；若空白模型没有四轴输出，需在 Mixes 中添加对应摇杆输入。
2. 遥控器开机后用可传数据的 USB 线连接电脑，选择 **USB Joystick**，不要选 USB Storage/Serial。Linux 可用 `lsusb` 和 `ls /dev/input/js*` 检查是否识别。
3. 启动本项目仿真，在 QGC 中进入 **Vehicle Setup → Joystick**，选择 `OpenTX TX16SMK3 Joystick` 和 **Mode 2**。标定第一屏将无回中油门杆手动放在行程中位，其余方向回中；随后按图示依次将油门推顶、推底，并完成偏航、横滚、俯仰标定。最后在轴监视器核对四个方向。若 Joystick 页不可用，在 PX4 参数中确认 `COM_RC_IN_MODE=1`（Joystick）。
4. 先保持机体未解锁，检查松杆中位、油门方向及各通道无漂移；随后在仿真中进行短距离起飞、平移、转向和降落。QGC 的虚拟摇杆与 USB 遥控器验收时一次只用一种输入。

**QGC 后台摇杆发送：** 当前 QGC Daily v5.2.0-dev 的 AppImage 在本机 Wayland 桌面上默认强制走 X11/XWayland。实测 Gazebo 获得焦点时，这种模式会把 `MANUAL_CONTROL` 报文积攒到约每秒一次发送，引发明显延迟和 PX4 默认 0.5 s 手动控制失联保护。启动器在 Wayland 桌面上默认让 QGC 使用其 Wayland Qt 后端；地面测试中 Gazebo 获得焦点后，报文仍约每 40 ms 均匀发出。若 QGC 的 Wayland 界面出现兼容性问题，可用 `qgc_display_backend:=xcb` 切回 AppImage 原行为，并让 QGC 保持前台；不要靠增大 PX4 失联超时掩盖发送延迟。飞行中也不要进入 QGC 的 Joystick 设置页，它会暂时停止向载具发送摇杆数据。

启动器只对 QGC 设置这台 TX16S 的 SDL 游戏手柄映射，将油门 `a2` 映射到普通摇杆纵轴。SDL 默认将它当成扳机轴，QGC 只能读到 `0…32767`，导致油门推底步骤无法通过；修改后 QGC 可读到完整的 `-32768…32767`。此设置不修改遥控器或 PX4。TX16S 的实际轴顺序仍以 QGC 校准结果为准。参考：[EdgeTX USB Joystick](https://manual.edgetx.org/color-radios/model-settings/model-setup/usb-joystick)、[QGC Joystick Setup](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/setup_view/joystick.html)。

### TX16S Classic 通道与 QGC 按钮编号

EdgeTX USB Joystick **Classic** 把 CH9–CH32 顺序输出为原始按钮 `b0`–`b23`，按钮按下条件是该通道输出大于零。本启动器在 `launch/sitl.launch.py` 中设置 `SDL_GAMECONTROLLERCONFIG`；QGC 优先按 SDL 标准游戏手柄按钮编号显示已映射按钮，因此 **QGC 编号不等于 CH 号减 9**。当前映射如下；“未映射”表示当前 SDL 映射没有给该原始按钮分配 QGC 可用的标准按钮位置。

| EdgeTX 输出 | 原始按钮 | QGC 方块编号 | SDL 名称 |
|---|---:|---:|---|
| CH9 | b0 | 0 | A |
| CH10 | b1 | 1 | B |
| CH11 | b2 | 未映射 | — |
| CH12 | b3 | 2 | X |
| CH13 | b4 | 3 | Y |
| CH14 | b5 | 未映射 | — |
| CH15 | b6 | 9 | Left Shoulder |
| CH16 | b7 | 10 | Right Shoulder |
| CH17 | b8 | 未映射 | — |
| CH18 | b9 | 未映射 | — |
| CH19 | b10 | 4 | Back |
| CH20 | b11 | 6 | Start |
| CH21 | b12 | 5 | Guide |
| CH22 | b13 | 7 | Left Stick |
| CH23 | b14 | 8 | Right Stick |
| CH24–CH32 | b15–b23 | 未映射 | — |

这张表适用于本项目的当前启动映射和当前 QGC SDL 读取方式；修改 `_TX16S_SDL_MAPPING` 或切换 EdgeTX USB 模式后要重新核对。实际操作时，先在遥控器 **Channel Monitor** 确认具体 CH，再在 QGC **Vehicle Setup → Joystick → Buttons** 拨动开关，看亮起的方块编号。已验证 CH20→6、CH21→5、CH22→7。若某通道在遥控器有输出而 QGC 方块不变，先查表确认它是否为未映射按钮。
