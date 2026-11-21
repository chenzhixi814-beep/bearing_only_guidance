# 2026-11-20 板载 control 同机 SITL 启动回归

本报告记录 `guidance_backend:=onboard` 的 launch 接线、构建、自动测试和无 GUI/QGC/相机的启动回归。**本轮没有进行手动解锁、起飞、Offboard、失视保持或降落；这些仍是待验收项。** 报告是当日快照，不覆盖历史记录。

## 环境与范围

- 同机：PX4 SITL + Gazebo、板载 host binary、ROS 真值/测角设备/绘图。
- 启动参数：`enable_gui:=false enable_qgc:=false enable_camera:=false enable_bridge:=false world:=default target:=target_drone`。
- 板载程序：`rk3588_onboard/artifacts/build/runtime/onboard_runtime`（host，非 ARM）。
- PX4：本地 `PX4-Autopilot`，HEAD `605e82136daa`；`MAV_FWDEXTSP` 请求/读回均为 1。
- 未接真实 hezi、真实 UART、RK3588 或实飞。

## 代码与测试

- `sitl.launch.py`：`guidance_backend:=ros|onboard`、`resolve_backends`、构建 provenance 源码根默认路径、`probe_runtime --help`、`MAV_FWDEXTSP=1`、14580/14540/12345 端口预检、onboard 生命周期注册、PX4 shutdown-wait 环境、`onboard_odometry_delay_ms`。
- 新增：`vision_v1.py`、`backend_selection.py`、`onboard_backend.py`；修改：`sim_seeker.py`、`px4_terminal.py`、`session_lifecycle.py`、README、CMake。
- 直接 pytest（新测试 + 受影响现有测试）：**111 passed**。
- `colcon test`（targeted）后 `colcon test-result --verbose`：**1099 tests, 0 errors, 0 failures, 52 skipped**。

## 启动回归结果

### 1. 板载链路与视觉

- `/tmp/onboard-startup.log` / `onboard-startup2.log` 对应会话：
  - `2026-11-20-20-47-52-928985-lazzy-1024956`（`target_point`）
  - `2026-11-20-20-54-37-913929-lazzy-1030048`（`target_drone`）
- 桥：bootstrap → PX4 首包 → 启动板载 `control`；`px4_seen=true`。
- 板载 `control_ready` 出现；TIMESYNC 有效；ODOMETRY `frame=1`/`velocity_frame=1`，`odometry_reason=ready`。
- 视觉 UDP v1：约 50 Hz，`protocol_valid`/`accepted` 帧连续；`capture_age_ms` 约 10 ms。
- 板载 `control_stop` 存在；`control-01.exit=0`；`px4_release` 由 orchestrator 写入；PTY 链接与端口释放（本次检查无残留进程/监听端口）。

### 2. `target_point` 的几何限制

`target_point` 默认为 `(0, 0, 200)`，位于机体正上方。板载估计器对近垂直视线重新初始化角速率，`control.jsonl` 持续 `waiting_rate`，不会进入 priming。这不是链路故障；**手动跟踪控制应使用 `target_drone` 或非垂直目标**。

### 3. 时间基与 ODOMETRY 延迟

`target_drone` 无延迟会话（`2026-11-20-20-54-37...`）在 `los_valid=true`、`rate_valid=true` 后写出 42 帧 `priming_only`，随后出现 `future_sample`/`odometry stale` 并锁存（`latched=true`）。原因是 Gazebo 仿真时钟按步长推进，而 PTY 传输延迟为零；板载把 PX4 采样时间映射到 `now` 之后即判 `future_sample`。

仿真桥新增 **仅 ODOMETRY（MAVLink 331）** 的传输延迟 `onboard_odometry_delay_ms=30`，数据内容不变，TIMESYNC/心跳不延迟。延迟会话：

- `2026-11-20-21-04-21-790704-lazzy-1040690`
- `control_ready` 出现；priming **50 帧**；`los_valid=true`、`rate_valid=true`、`sync_valid=true`、`odometry_reason=ready`、`odometry_age_ns` 约 34 ms。
- `control_fault` 仅 3 条：启动期 `heartbeat stale`、启动期 `sync invalid`、关停 `runtime stopping`；**没有 `future_sample`/`odometry stale`**。
- `latched=true` 只出现在关停的 `runtime stopping`；飞行阶段最后周期 `latched=false`。
- priming 停止的原因是移动参考机离开测角设备视场（`target_lost`），不是故障锁存；持续超过 1 s 的 `ready_for_manual_offboard` 需要操作者保持目标可见。
- `control_stop`：`priming_total=50`、`sent_total=50`、`serial_total=50`、`encoded_total=50`、`result=0`；桥 `delayed_frames=6951`，`drops=0`。

### 4. 真实终端 Ctrl+C

用 PTY 作为 `ros2 launch` 的控制终端，在 `[READY]` 且板载 `control_ready` 后写入 Ctrl+C（`0x03`）：

- 会话：`/tmp/onboard-terminal-20261120-210812/data/2026-11-20-21-08-12-842600-lazzy-1044862`（隔离测试目录）。
- `launch_rc=0`，关停耗时 **0.3 s**。
- `session-status.json`：`status=stopped`、`shutdown_complete=true`、`clean_shutdown=true`、`cleanup_complete=true`、`pending_components=[]`、`shutdown_errors=[]`。
- `onboard_backend` 退出 0（during_shutdown），PX4 0，sim 节点 0；MicroXRCEAgent -2（SIGINT）。
- `control_stop.result=0`；`onboard/control-01.exit=0`；`onboard/px4_release` 存在。

### 5. 外部 timeout 的边界

三次外部 `timeout` 启动回归的板载 orchestrator 都写出了 `control-01.exit=0`、`control_stop.result=0`、`px4_release`；但 launch 的 `session-status.json` 在这些 detached/进程组信号下仍为 `running`/`cleanup_complete=false`，随后被 SIGKILL。**这些会话不能作为“清理完成”证据。** 正常手动退出应使用 launch 终端的 Ctrl+C；上面的真实终端回归已验证该路径。

## 待验收

1. 手动起飞/飞行；目标可见；确认 `display_reason="priming"`、最近的 `priming_only=true` 持续超过 1 s。
2. 人工切 Offboard；确认 PX4 `offboard_control_mode`/`vehicle_status` 及实际设定值采用。
3. 持续失视 → `holding_last_command` → msgid 84 位置保持；恢复重捕获。
4. 切回手动、降落、上锁；终端 Ctrl+C；`session-status.json` 的 `cleanup_complete=true`；消息间隔恢复、PTY/端口释放。终端 Ctrl+C 本身已在未接管的启动会话验证（0.3 s、`cleanup_complete=true`）；仍需在完整手动流程中复验。
5. 记录 requested（`launch.resolved.json`）/effective（`session-status.json`）/readback（`px4_parameters.actual.tsv`、PX4 listener/ULog）三套事实。

## 限制

- PTY 不是真实 UART；30 ms ODOMETRY 延迟是仿真时间基缓解，不是实机结论。
- 未跑 RK3588/ARM、真实 hezi、真实飞控或实飞。
- `future_sample`/`odometry stale` 的根因是仿真时钟与主机单调时钟的映射；本轮通过 ODOMETRY 传输延迟消除，未修改板载门槛。
