> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# Gazebo GUI 帧率隔离检查（2026-10-30）

## 结论

Gazebo Sim 10.5.0 的 `CameraFps` 插件在当前 2560×1440、119.95 Hz、NVIDIA RTX 5090 D、GNOME Wayland/Xwayland 环境下显示约 9–10 FPS。抗锯齿 8→2、空世界、去掉 PX4/相机/ROS 桥接、改用 Qt `basic` 渲染循环、禁用 NVIDIA 垂直同步均没有明显改善。不能把低帧率归因于机载相机采样率、Baylands 几何复杂度、显示器刷新率或显卡总算力不足。根因尚未定位；下一层嫌疑是 Gazebo 3D 渲染线程与 Qt/Xwayland/OpenGL 的纹理同步路径。

`CameraFps` 统计 Gazebo GUI 相机的 `Render` 事件，而非机载相机图像、仿真步进或屏幕合成帧率。XDamage 对 Gazebo 窗口计得约 120 次更新/秒；这只说明整个 Qt 窗口在刷新，不说明 3D 内容每次都产生新帧。

## 参数语义与实验控制

| 参数 | 类别 | 单位、作用点 | 唯一配置来源 | 生效步骤 |
| --- | --- | --- | --- | --- |
| `MinimalScene/<anti_aliasing>` | GUI 渲染 | MSAA 采样数，GUI 3D 相机；8 与 2 | `~/.gz/sim/10/gui.config`，原配置未写时默认 8 | 重启 Gazebo GUI |
| `QSG_RENDER_LOOP=basic` | GUI 显示链路 | Qt 场景图循环模式，无单位 | 启动 GUI 的环境变量 | 重启 Gazebo GUI |
| `__GL_SYNC_TO_VBLANK=0` | GUI 显示链路 | NVIDIA OpenGL 同步开关，无单位 | 启动 GUI 的环境变量 | 重启 Gazebo GUI |
| `camera_up.yaml` 的 `rate` | 传感器观测 | 仿真时间 Hz，机载相机 | 项目相机配置 | 本次未改 |

## 对照结果

| 工况 | GUI 设置 | Camera FPS 读数 | 说明 |
| --- | --- | --- | --- |
| 完整 Baylands 仿真，QGC 关闭，其余默认 | MSAA 8 | 约 8–10 | 仿真 `real_time_factor` 约 1.0；截图 `aa8-direct-fps.png` |
| 同一运行中的服务器、同一 GUI 尺寸 | MSAA 2 | 约 9–10 | 截图 `aa2-fps.png`；视角移至高空仍约 9–10，见 `aa2-sky-fps.png` |
| 只启动 Baylands 世界，不运行 PX4/机载相机/ROS 桥接 | MSAA 8 | 约 9 | 截图 `baylands-only-fps.png` |
| Gazebo 自带 `empty.sdf` | MSAA 8 | 约 9–10 | 截图 `empty-fps.png` |
| 同一空世界，GUI 单独重启 | `QSG_RENDER_LOOP=basic` | 约 9–10 | 截图 `empty-basic-fps.png` |
| 同一空世界，GUI 单独重启 | `__GL_SYNC_TO_VBLANK=0` | 约 9–10 | 截图 `empty-no-vblank-fps.png` |
| 同一空世界，按 Gazebo 官方建议移除 `WAYLAND_DISPLAY`，保留 xcb | MSAA 8 | 约 9–10 | 截图 `empty-no-wayland-display-fps.png` |
| 同一空世界，仅 GUI 改用 Ogre 1 | MSAA 8 | 约 9–10 | 截图 `empty-ogre-gui-fps.png`；`~/.gz/rendering/ogre.log` 确认 NVIDIA OpenGL |

Camera FPS 插件的文字布局有重叠，截图首位难读，所以数值只取约数；结论基于多组对照的量级和无明显变化，不是精确基准测试。Qt/Xwayland 窗口 XDamage 计数为 `1200 updates / 10.000 s`，不应与 3D 相机 FPS 混为一谈。Ogre2 日志确认使用 RTX 5090 D；测试时 GPU 整体占用约 12%。`Texture memory budget exceeded` 仅见于 Baylands 初始化，不能据此认定持续瓶颈。

## 产物与状态

基线配置、临时配置、截图和启动日志在 `/tmp/gazebo-gui-fps-2026-10-30/`，其中截图和日志只用于复查本次实验。`~/.gz/sim/10/gui.config` 已与实验前的 `gui.original.config` 逐字节比对一致；测试产生的 Gazebo/PX4/桥接进程均已关闭。仓库项目配置与源码未因本实验修改。没有飞行闭环验收，本次只验证 GUI 显示链路。

## 联网核对

- [Gazebo Jetty 故障排查](https://gazebosim.org/docs/latest/troubleshooting/)建议 Wayland 环境用 `QT_QPA_PLATFORM=xcb` 或移除 `WAYLAND_DISPLAY`，并列出 Ogre 1 作为替代渲染引擎。本机已分别验证，低 FPS 未改善。文档同时说明初始化时的 `libEGL ... failed to create dri2 screen` 告警可忽略，不能单凭它判定软件渲染。
- [Gazebo Jetty 支持平台](https://gazebosim.org/docs/latest/install/)列有 Ubuntu Resolute 26.04 amd64；当前组合并非未支持的平台。
- [Gazebo/XWayland 约 10 FPS 的报告](https://github.com/osrf/docker_images/issues/755)来自 WSL2/Docker，那里 Gazebo 没进入 `nvidia-smi`，与本机已确认使用 RTX 5090 D 的情况不同，不能直接套用其 GPU 传递方案。
- [NVIDIA 关于 XWayland/VSync 帧节奏的讨论](https://forums.developer.nvidia.com/t/vulkan-app-with-vk-present-mode-fifo-khr-vsync-causes-desktop-stuttering-across-entire-system-when-moving-or-resizing-any-window-linux-x11/185015)说明该图形链路可能出现类似症状，但未给出针对 Gazebo Sim 10、Ubuntu 26.04 的已验证修复；本机单独关闭 `__GL_SYNC_TO_VBLANK` 无效。
- [Ubuntu 26.04/GNOME 50 的 X11 说明](https://discourse.ubuntu.com/t/intermittent-desktop-rendering-conky-glava-bibisco-x11-login-loop-after-upgrading-24-04-to-26-04/85801/4)指出 Ubuntu 仍支持 Xorg，但 GNOME 桌面已无 X11 会话；本机 `/usr/share/xsessions` 为空。因此不能直接让用户在当前 GNOME 登录界面选“Ubuntu on Xorg”。
