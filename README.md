# 纯方位制导仿真

本仓库是 PX4/Gazebo 纯方位制导仿真的 ROS 2 工作区源码，包含仿真包、设计文档、绘图布局与 `px4_msgs` 消息定义。构建、启动和运行说明见 [bearing_only_guidance_sim/README.md](bearing_only_guidance_sim/README.md)。

`px4_msgs/` 作为普通目录纳入本仓库，来源为 [PX4/px4_msgs](https://github.com/PX4/px4_msgs) 的 `64775a2815731ce13e20c47eddbc5569f5df9d9b` 版本，不是 Git 子模块。更新消息定义时，需确认它与实际使用的 PX4 固件版本匹配。

PX4-Autopilot 源码位于本仓库之外，继续独立管理；本仓库不会保存本机 PX4 源码中的修改。

`build/`、`install/`、`log/`、Python 缓存、本机 VS Code 设置，以及下载的 Foxglove Bridge 二进制文件均不纳入版本管理。后者可按仿真包 README 的步骤重新安装。
