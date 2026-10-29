# PlotJuggler 布局加载

启动仿真并连接 Foxglove Bridge，等有效输入到达后加载 `IMU_Data.pj4.xml` 或 `IMU_Data_camera_up.pj4.xml`。两份完整布局均保留六张三线对照图：蓝色导引期望、绿色 command、红色 Gazebo 实际加速度。

非 armed + Offboard 时，绿色 command 是筛选后的开环预览，应与蓝线重合；它不是 PX4 执行记录。armed + Offboard 正常 tracking 且轨迹成功发布后，绿色曲线才代表实际发送指令。holding、fault 或输入无效时不发布新的 command 样本；PJ 可能仍保留旧点，请结合状态和时间戳阅读。

`/sim/guidance/constraints` 的 `command_source` 区分 `open_loop_preview`、`closed_loop_execution`、关闭 PI 时的 `open_loop_execution` 和 `unavailable`；`executed` 仅记录本周期成功发送的轨迹。缺曲线时检查 Bridge 话题选择、输入健康与连接状态，不需要为加载布局解锁或切模式。

配置或代码修改后需构建并启动新会话；单纯加载布局不需要重启。详细原理见 [加速度跟踪设计](../docs/design/acceleration_tracking.md)。
