> 当前 PN 接口已统一：方法名 `pn`，单一参数 `methods.pn`，`truth` 布尔值选择真值/LOS。legacy 固定前向跟踪控制律及双律回放工具已删除。以包 README 的“PN 单一配置”和源码为准；历史实验不迁移。

# CLAUDE.md

This file provides instructions to Claude Code (claude.ai/code) when working with code in this repository.

## Repository shape

- `bearing_only_guidance_core/` — independent C++ algorithms, JSON replay/runtime adapter and CTest suites.

- `bearing_only_guidance_msgs/` — ROS 2 interface package for project messages (`TruthSnapshot`, `BearingObservation`, `GuidanceStatus`, `LosRateNed`, `LosEstimate`). The `.msg` list in `CMakeLists.txt` is explicit; adding a file is not enough.
- `bearing_only_guidance_sim/` — `ament_cmake` package containing the launch file, C++ Gazebo truth plugin, C++ ROS adapters, Python support nodes, configs, and pytest suites. `scripts/` support tools are installed except the frozen `guidance_node.py` and `los_estimator.py` entrypoints; there is no `ament_python` entry-point mechanism.
- `docs/` — design, operations, references, and dated verification reports. Verification reports are historical snapshots; add a new dated report rather than rewriting old ones.
- `plotjuggler/` — manually loaded layouts, not installed package assets; layout contracts are asserted by tests.
- `px4_msgs/` and `third_party/` — vendored sources. Avoid editing them as project code.
- PX4-Autopilot and QGroundControl live outside this repository. Default paths are in `bearing_only_guidance_sim/README.md`. `environment/patches/px4-airborne-handover.patch` is a separate `mc_pos_control` patch for airborne Offboard tilt-limit initialization; apply it independently of the already-applied `px4.patch`.

`AGENTS.md` has the short repository policy; this file adds the architecture and command details needed to work safely.

## Commands

Run from the workspace root (`/home/lazzzy/Projects/ros2_ws`):

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

Full test run:

```bash
colcon test --packages-select bearing_only_guidance_core bearing_only_guidance_sim
colcon test-result --verbose
```

Focused pytest (the package's tests insert `scripts/` into `sys.path`, so they can run directly):

```bash
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_execution_mapping.py
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_pn_guidance.py
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_los_guidance.py
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test
```

Opt-in integration suites self-skip unless enabled:

```bash
GUIDANCE_GZ_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

Start the simulation:

```bash
# PN input selection follows tracking YAML; LOS tracking requires the estimator.
ros2 launch bearing_only_guidance_sim sitl.launch.py
# Manual flight without tracking control.
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_guidance:=false
```

No repository-wide formatter or linter is configured.

## Runtime architecture

The system is a PX4 SITL + Gazebo + ROS 2 Lyrical stack. The Gazebo world plugin `src/truth_system.cpp` is the single source of simulation time and synchronized truth:

```text
Gazebo physics
  -> truth_system.cpp (PostUpdate, 20 ms simulated deadlines)
       -> /clock
       -> /sim/truth/snapshot  (TruthSnapshot, gazebo_world_ned)
  -> sim_seeker.py            -> /seeker/observation (BearingObservation, body_guidance_c)
  -> core_nodes estimator         -> /sim/guidance/los_estimate (LosEstimate, local_ned)
  -> core_nodes guidance         -> /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint
                              -> /sim/guidance/{status,los_ned,los_rate_ned,acceleration_*,
                                               constraints}
  -> sim_truth.py             -> plotting/evaluation truth topics
  -> session_monitor.py       -> readiness and runtime health
  -> plot_samples.py / motor_monitor.py -> PlotJuggler-facing topics
```

`core_nodes guidance` owns ROS transport and scheduling; the independent C++ core owns the PN state machine and math. Tracking publishes attitude/thrust, holding publishes position. Runtime never arms or switches modes. Python algorithm files are frozen regression references, not runtime entrypoints. PN is the only nominal law; truth selection and gains come from tracking YAML, resolved once per session.

## Frames and time

- Gazebo world `G` is ENU; PX4 local navigation `N` is NED; PX4 body `B` is FRD. The body tracking frame `C` rotates with the camera tilt, and `+X_C` is the optical axis. Truth topics use `gazebo_world_ned`; LOS estimate/outputs use `local_ned`. Truth-method tracking commands are computed in `gazebo_world_ned` and currently assume the configured world shares PX4 local-NED yaw; this is valid for the configured ENU Baylands world but is not a general calibration. See `docs/design/coordinate_frames.md`.
- Sensor angles are `q_beta = atan2(-z_C, x_C)` and `q_alpha = atan2(y_C, hypot(x_C, z_C))` in `body_guidance_c`. `guidance_math.los_ned(alpha, beta, q, tilt)` reconstructs the NED unit LOS; note the argument order differs from `bearing()`'s return order.
- All live control arithmetic uses integer simulation nanoseconds. ROS headers are converted with `stamp_ns()`; PX4 `timestamp`/`timestamp_sample` fields are microseconds and are multiplied by 1000. Control and estimation nodes set `use_sim_time=True`; plotting/overlay/recording tools may intentionally use message timestamps or wall time.
- The launch sets `PX4_PARAM_UXRCE_DDS_SYNCT=0` so PX4 sample time and Gazebo time share an epoch under lockstep. This is a SITL-specific assumption, not a general PX4-to-Gazebo mapping; `docs/design/aligned_evaluator.md` documents the explicit calibration needed for offline evaluation.
- `AttitudeBuffer` interpolates only between bracketing samples whose interval is ≤100 ms and returns `None` for queries after the newest sample. Callers wait for the right bracket rather than extrapolating.

## Safety and failure semantics

- Tracking-control nodes do not send `VehicleCommand`; arming, takeoff, and mode switches are manual. Manual/tuning tools (`manual_los_flight.py`, `measure_performance_response.py`) do send arm/takeoff/land commands in isolated sessions.
- A fault while active or while PX4 reports Offboard latches `locked`; it is cleared only when PX4 reports Offboard disabled. Tests pin this behavior in `test_pn_guidance.py`, `test_los_guidance.py`, `test_execution_mapping.py`, and `test_guidance_targets.py`.
- With `enable_fov_constraints=true`, target loss or selector infeasibility enters `holding`, publishes a fixed PX4 local position and heading, and retries automatically. A missing/stale local position while holding is a fault.
- Launch tracks every child process through `SessionLifecycle` and `process_handlers`; a component exit not explicitly marked degraded/one-shot fails the session. New long-running nodes must be registered there.

## Testing and extension gotchas

- Pure unit tests import the scripts directly; ROS message-level tests use `rclpy.serialization.serialize_message`. Full SITL sessions are opt-in and expensive.
- Adding a custom message requires: the `.msg` file, the explicit list in `bearing_only_guidance_msgs/CMakeLists.txt`, and usually `runtime_preflight.py` plus `test_startup.py`'s expected serialized-message set. Current known gap: `GuidanceStatus` is not yet in that set.
- Adding a node requires an installed C++ executable or Python script, an `ExecuteProcess` in `sitl.launch.py`, and an `OnProcessExit` handler in `process_handlers`. Use `parameter_overrides=[Parameter('use_sim_time', value=True)]` and a single-threaded executor to match the existing nodes.
- Adding a topic to PlotJuggler requires editing the layout XML and the layout-contract tests. Foxglove Bridge only exposes topics matching `^/(fmu|sim|seeker)/.*$`; a new diagnostic topic outside those prefixes needs a launch whitelist change.
- `sim_seeker.py` synthesizes observations from `/sim/truth/snapshot`; truth must not be used as a control input for bearing-only methods, only as the simulated sensor and for isolated evaluation.
- Test registration is explicit in `bearing_only_guidance_sim/CMakeLists.txt`; new pytest files need an `ament_add_pytest_test` entry with an appropriate timeout.

## Where to read next

- `docs/design/independent_guidance_core.md` — C++ runtime architecture and reference boundary.
- `docs/design/px4_navigation_frames.md` — PX4 navigation frame conventions.

- `bearing_only_guidance_sim/README.md` — launch arguments, prerequisites, operational workflow (current entry point).
- `docs/design/simulation_interfaces.md` — topic/message/frame registry and timing rules.
- `docs/design/coordinate_frames.md` — G/N/B/C/F/O definitions and LOS angle conventions.
- `docs/design/static_fov_guidance.md` — selector, hold, and fault behavior.
- `docs/design/offboard_acceleration_mapping.md` — mode-dependent `MPC_ACC_DECOUPLE`, mapping_wait, and handover semantics.
- `docs/design/pn_allocation.md` — `priority_allocation` law and PN diagnostics.
- `docs/design/guidance_methods_comparison.md` — pursuit/PN/parallel-approach math and information requirements.
- `docs/operations/plotjuggler_field_dictionary.md` — PlotJuggler/JSON field semantics.
- `docs/verification/camera-fov/2026-10-31-fov-constraint-validation/README.md` — current FOV validation baseline and pre-registered criteria.
- `docs/history/sitl_runtime_details.md` — observed PX4 rates and historical diagnostics; some sections describe removed velocity/camera behavior.

当前运行算法位于 bearing_only_guidance_core，ROS 适配位于 src/core_nodes.cpp；Python 算法仅作为冻结测试参考。新增运行节点按实际实现选择 C++ target 或 Python 脚本，并登记安装与生命周期。LosEstimate.receive_stamp 是估计器收到观测的仿真时刻，与 header.stamp（采样）和 publish_stamp（处理）不同。
