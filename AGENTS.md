# Repository Guidelines

## Project Structure & Module Organization

`bearing_only_guidance_sim/` is the ROS 2 `ament_cmake` package. Its `launch/sitl.launch.py` starts PX4 SITL, Gazebo, QGroundControl, and Foxglove Bridge; PlotJuggler is started manually. `scripts/` contains the local bridge installer. `third_party/foxglove_bridge_lyrical/` holds downloaded ROS packages, so avoid editing those files as project source. `px4_msgs/` is a vendored ROS interface package in this repository, with message definitions under `msg/` and `srv/`; it is not a nested Git repository. PX4-Autopilot source is outside this repository. Design notes and frame conventions live in `docs/`. Focused tests live in `bearing_only_guidance_sim/test/`.

## Build, Test, and Development Commands

All `colcon` commands, including `build`, `test`, and `test-result`, MUST run with working directory `/home/lazzzy/Projects/ros2_ws`. This repository (`/home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance`) is a source checkout, not the build workspace. Never run `colcon` from this repository or its package subdirectories; never create `build/`, `install/`, or `log/` here. Set the command tool's `workdir` explicitly to the workspace root, and verify `pwd` before running colcon rather than relying on an inherited shell directory.

Run these from the workspace root after sourcing ROS 2 Lyrical:

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

The build installs the launch files; the launch command starts the full local simulation. See `bearing_only_guidance_sim/README.md` for PX4 and QGroundControl prerequisites, launch arguments, and the one-time Foxglove Bridge setup. Run `colcon test --packages-select bearing_only_guidance_sim` and `colcon test-result --verbose` when adding tests.

## Coding Style & Naming Conventions

Follow the existing Python launch file's four-space indentation and `snake_case` names for variables, functions, and launch arguments. Keep ROS package names lowercase with underscores. Make launch defaults and environment overrides explicit, and document new user-facing arguments in the package README. Keep CMake and XML changes consistent with the small existing package files. C/C++ formatting rules are defined once in the repository-root `.clang-format`; do not duplicate them in subdirectories or editor settings. No repository-wide Python formatter or linter is configured for this package.

## Testing Guidelines

There is no coverage threshold. For launch changes, build the package, start `sitl.launch.py`, confirm the required processes and ROS topics appear, and stop the session cleanly with `Ctrl+C`. Keep focused `ament` tests in `bearing_only_guidance_sim/test/`; name Python tests `test_*.py`.

## Commit & Pull Request Guidelines

Use short, imperative commit subjects that identify the changed area, such as `sim: document world argument`. In pull requests, describe the behavior changed, list the build or simulation checks run, link any related issue, and include screenshots or logs when changing Gazebo, QGroundControl, or PlotJuggler behavior.

## RK3588 Connection Preference

- 用户于2026-11-15明确要求：后续登录RK3588和传输文件默认使用IPv4，首选命令为 `ssh root@192.168.1.164`。
- 默认使用SSH已有认证配置，不必强制添加 `-i`；确需指定密钥时，已验证可用的路径为 `~/.ssh/id_ed25519_jetson_codex`。
- IPv6链路本地地址仅作为IPv4不可达时的备用，见 `rk3588_onboard/docs/hardware_and_access.md`。IPv4不可达时先核对链路与板卡当前地址，不擅自修改网络配置；192.168.1.164已实测可用，但尚未确认静态固定。

## RK3588 Integration Memory (2026-11-16)

- 持续项目记忆见 [rk3588_onboard/docs/project_memory.md](rk3588_onboard/docs/project_memory.md)，本轮证据入口见 [测试汇总](rk3588_onboard/docs/test_summary_2026-11-16.md)；后续板端任务先读相关部分，避免沿用旧版“hezi仍占串口/无视觉接口”的结论。
- 用户要求固定部署入口 `/root/hezi` 和 `/root/rk3588_onboard/bin/onboard_runtime_aarch64`，保留回退，不另设并行运行文件名，不自动启动程序。
- 用户确认视觉X水平向右正、Y垂直向上正、单位度；核心alpha=Y×π/180、beta=−X×π/180。hezi固定60ms按暂行约定处理；室内不要求锁定，只验数据流，不擅自放宽有效位或时效约束。
- hezi v002释放ttyS9、待机UDP约50Hz、飞控ODOMETRY约100Hz及动态时间同步已完成本轮检查；不等于有效目标或飞行闭环验收。每次仍检查串口/UDP占用，不自动停止hezi或用户会话。
