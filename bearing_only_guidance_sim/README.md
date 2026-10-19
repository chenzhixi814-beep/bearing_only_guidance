# PX4 Gazebo 仿真：快速启动

从工作区根目录构建，沿用 ROS Lyrical/ament 的系统 Python 工具链：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

新增消息包或重新构建后，**必须在实际执行 launch 的终端重新运行 `source install/setup.bash`**。其他终端中的 source 不会更新当前终端。若出现 `No module named 'bearing_only_guidance_msgs'`，先执行：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

启动前会用同一个 Python 解释器检查 ROS/Gazebo 导入、消息 CDR 类型支持和采样插件文件，最多等待 15 秒。失败会在启动 Agent/PX4/QGC/Bridge 前停止，并给出恢复命令。不会自动修改 Python 路径或用户 shell 配置。

默认启动 Agent、PX4/Gazebo GUI、QGC、Foxglove Bridge、两个目标和三路绘图真值。PlotJuggler 手动启动。首次安装 Bridge：

```bash
source /opt/ros/lyrical/setup.bash
./bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh
```

脚本在项目内安装官方 deb，保存实际版本、SHA256 和原始包；完成后重新构建。详见[环境复现](../docs/operations/environment_reproduction.md)。

| 参数 | 默认值 | 用途 |
|---|---|---|
| `px4_dir` | `/home/lazzzy/Projects/PX4-Autopilot` | PX4 源码 |
| `qgc_appimage` | `/home/lazzzy/Projects/QGC/QGroundControl-x86_64.AppImage` | QGC |
| `world` | `baylands` | PX4 worlds 中的世界，首次可能下载资源 |
| `target_config` | 安装目录 `config/targets.yaml` | 两个目标及 `tracked_target` |
| `enable_qgc` / `enable_bridge` / `enable_gui` | `true` | 各自独立关闭 |
| `enable_seeker` | `false` | 启用始终无效的接口骨架 |
| `world_timeout` | `600` | 世界服务等待上限，墙钟秒 |
| `init_timeout` | `30` | 世界出现后功能就绪等待上限，墙钟秒 |
| `imu_timeout` | `2` | PX4 IMU 时间戳不前进的墙钟超时；暂停时豁免，恢复后有一个超时周期的宽限 |
| `foxglove_port` | `8765` | Foxglove WebSocket 端口 |
| `camera_follow` | `false` | GUI 相机跟随；失败仅降级 |
| `qgc_display_backend` | `auto` | `auto`、`wayland`、`xcb` |
| `joystick_mapping` | 原 TX16S SDL 映射 | 显式覆盖手柄映射字符串 |

自动化精简运行示例（保留 Bridge）：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py world:=default enable_qgc:=false enable_gui:=false
```

启动日志区分 `[STARTED]` 与 `[READY]`。完整就绪要求 PX4 IMU、目标运动/采样插件、完整同步快照、唯一 `/clock` 和已启用的 Bridge WebSocket 握手全部通过。创建目标失败、同名冲突、关键进程退出或初始化超时会结束会话。已有目标不会被复用或删除。暂停不产生新真值；运行时真值中断会报告原因。SITL 运行时若 Gazebo 仿真时间回退或真值时间段变化，监视器会立即报告重置并结束会话；当前 PX4 lockstep 配置不支持自动恢复，需重新启动整组 SITL。model-only 重置没有可供监视器可靠识别的事件，运行期间不要使用。

预检诊断保存在 `preflight.json` / `preflight.log`；启动前异常另存 `startup-error.log`。关键 Python 进程的完整输出同时显示在终端并写入 `launch.log`。`session-status.json` 保留首个非预期组件退出原因；Ctrl+C 为正常停止，后续信号退出不覆盖首个原因。

每次启动的 ROS 日志目录保存 `targets.resolved.yaml`、`launch.resolved.json`、`environment.json` 和 PX4 已有参数文件副本。所有组件使用同一解析配置；运行期间修改源码 YAML 不改变该次会话。按 Ctrl+C 关闭，PX4 进程组有有界 TERM/KILL 清理。

## PlotJuggler / Foxglove 兼容

三个实体各保留一个 `state` 话题。Bridge 默认仍在 `ws://localhost:8765`。PX4 原始 DDS 数据流不经真值采样插件，不被更名、限流或重写。

Bridge 仅向客户端开放 `/fmu/...`、`/sim/...`、`/seeker/...` 三类话题，并关闭 Bridge 自带的 sysinfo 通道；其他 ROS 话题继续在内部正常通信。`seeker` 已在允许范围内，但只有对应节点实际创建话题后才会出现在列表中；默认关闭的接口骨架可通过 `enable_seeker:=true` 启用，其观测目前始终无效。修改过滤配置后需重建并重启 Bridge，再在 PJ 中重新连接。

| 话题 | 类型 | 位置原点 |
|---|---|---|
| `/sim/truth/x500_0/state` | `simulation_interfaces/msg/EntityState` | EKF 参考建立时刻的 X500 真值位置 |
| `/sim/truth/target_point/state` | 同上 | Gazebo 世界原点 |
| `/sim/truth/target_drone/state` | 同上 | Gazebo 世界原点 |

三路消息来自同一快照；时间戳为实际 Gazebo 采样时刻，每仿真 20 ms 一条（物理步长兼容时）。三个实体的 `twist.linear` 均为 NED；两个目标的位置使用世界 NED 原点，X500 位置使用下述初始化参考原点。姿态为 FRD 到世界 NED 的 xyzw 四元数。角速度和加速度仍为 NaN。故障时停止发布有效样本，避免旧数据看起来还在更新。

PlotJuggler 先在 Sources 中连接 Foxglove Bridge、选中原话题，再载入 `plotjuggler/IMU_Data.pj4.xml`。当前布局保存的是曲线绑定，直接在没有数据源的空会话中使用 `--layout` 会提示 `No data is loaded`；这不代表 ROS 数据流中断。

X500 位置对比直接使用 `/sim/truth/x500_0/state`，原点是 EKF 建立局部参考时对应的 X500 真值位置（`gazebo_ekf_initial_ned`），不再取模型刚生成的首帧；原点数值只取 Gazebo 真值。节点等待有效 `ref_timestamp`，从有界真值历史中取样或插值后固定平移，不补偿 PX4 初始化误差。初始化期间保持静止；看到日志 `X500 comparison origin from Gazebo truth` 后补偿话题开始输出。真值历史不足或参考发生变化时停发并报告原因。已删除临时 `state_spawn_relative` 话题；PJ 的位置和速度都使用 `state`，姿态对比来源不变。原始世界位置仍在 `/sim/truth/snapshot.x500` 中。重建并重启会话后生效。

PlotJuggler 同屏监视 PX4 与 Gazebo 时，保留原操作：Foxglove 连接设置取消 **Use the timestamp in the message (if present)**，按到达时间绘图。不要把到达时间用于精确误差评估；PX4 DDS 时间到 Gazebo 时间的映射仍未实现。`ros2 topic hz` 测的是墙钟接收频率，2× 仿真时约 100 Hz 是正常现象。

目标配置仍支持 `hover`、`line`、`circle`。直线到端点即采用返回速度；圆周从固定目标西侧开始。两个目标仅有可视模型，无碰撞或第二套飞控。运动由同一个 C++ Gazebo System 逐仿真步更新。

详见[接口约定](../docs/design/simulation_interfaces.md)、[数据流](../docs/operations/lyrical_plotting_and_simulation_dataflow.md)、[坐标定义](../docs/design/coordinate_frames.md)。既有手柄校准、桌面兼容和绘图经验保存在[历史本机操作记录](../docs/history/local_simulation_notes.md)，不作为本次验收结论。

抓流验收从项目源码目录运行（需先 source 工作区）：

```bash
/usr/bin/python3 bearing_only_guidance_sim/test/probe_plotting_streams.py
# 仅当 launch 显式 enable_seeker:=true 时：
/usr/bin/python3 bearing_only_guidance_sim/test/probe_plotting_streams.py --expect-seeker
```

默认检查三路原真值与 PX4 IMU，不要求默认关闭的 seeker。支持 `--host localhost --port 8765 --duration 12`；输出消息计数、共同真值时间戳及错误原因，失败返回非零。暂停测试应单独执行，避免把预期停止采样判为抓流失败。抓流通过不等同于已人工检查 PlotJuggler 桌面曲线。

### PlotJuggler 采样时间轴（本地 SITL）

启动器固定传入 `PX4_PARAM_UXRCE_DDS_SYNCT=0`，在
`launch.resolved.json` 记录该设置。Gazebo lockstep 的 PX4 微秒时间不再经
DDS 转为主机时间。此参数可能保存到 SITL 的本机参数文件；退出本启动器后，
在 PX4 shell 执行 `param set UXRCE_DDS_SYNCT 1`、`param save` 并重启可恢复。
下次使用本启动器仍会设置为 0。此方案仅用于当前本地 SITL，真实飞控需单独设计时钟同步。

`plot_samples.py` 保留原 `/fmu` 数据，发布以下带 `header.stamp` 的数据：

| 话题 | 类型 | 采样时间（微秒） |
|---|---|---|
| `/sim/estimate/x500_0/position` | PointStamped | LocalPosition.timestamp_sample |
| `/sim/estimate/x500_0/velocity` | Vector3Stamped | LocalPosition.timestamp_sample |
| `/sim/estimate/x500_0/attitude` | QuaternionStamped | VehicleAttitude.timestamp_sample |
| `/sim/imu/gyro` | Vector3Stamped | SensorCombined.timestamp |
| `/sim/imu/acceleration` | Vector3Stamped | timestamp + accelerometer_timestamp_relative |

使用整数拆分秒和纳秒，不使用接收时间；原值不变，四元数仅从 wxyz 排列到 xyzw。
位置和速度必须各自三个轴均有效；非有限数、无效加速度相对时间、零或负采样时间不输出。
就绪检查等待全部五路输出。位置真值继续仅减去参考建立时刻的 Gazebo 真值位置，
初始化期间保持机体静止，估计误差保留。

加载仓库 `plotjuggler/IMU_Data.pj4.xml`。在 Foxglove Bridge 数据源中启用
消息时间戳（`use_timestamp=true`），停止旧流并清空旧缓存后重新连接；
不能混用之前的主机时间数据。横轴为从仿真零点起的秒数。
全部八个页面保留，姿态真值和角度公式现在使用同一个
`/sim/truth/x500_0/state.pose.orientation` 与其 Header 时间。
页面范围初始为 0–5 秒，开始流后使用跟随/自动缩放查看当前数据。

手动验收（先构建、source ROS 和工作空间）：
`python3 bearing_only_guidance_sim/test/manual_plot_sample_time.py`
检查当前静止 SITL 的 0.5×/1×/2× 和暂停恢复；退出时恢复 1×。
`python3 bearing_only_guidance_sim/test/manual_plot_sample_delay.py`
在隔离的 ROS domain 185 中延迟 250 ms 发送原始消息，确认输出采样时间不变。
