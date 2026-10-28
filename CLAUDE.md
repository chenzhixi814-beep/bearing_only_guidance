# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Repository shape

- `bearing_only_guidance_msgs/` — ROS 2 interface package for project messages (`TruthSnapshot`, `BearingObservation`, `GuidanceStatus`, `LosRateNed`). The `.msg` list in `CMakeLists.txt` is explicit; adding a file is not enough.
- `bearing_only_guidance_sim/` — `ament_cmake` package containing the launch file, C++ Gazebo truth plugin, Python nodes, configs, and pytest suites. `scripts/` is installed wholesale; there is no `ament_python` entry-point mechanism.
- `docs/` — design, operations, references, and dated verification reports. Verification reports are historical snapshots; add a new dated report rather than rewriting old ones.
- `plotjuggler/` — manually loaded layouts, not installed package assets; layout contracts are asserted by tests.
- `px4_msgs/` and `third_party/` — vendored sources. Avoid editing them as project code.
- PX4-Autopilot and QGroundControl live outside this repository. Default paths are in `bearing_only_guidance_sim/README.md`.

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
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
```

Focused pytest (the package's tests insert `scripts/` into `sys.path`, so they can run directly):

```bash
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_velocity_guidance.py
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_velocity_guidance.py::test_fault_clears_and_requires_manual_exit
python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test
```

Opt-in integration suites self-skip unless enabled:

```bash
GUIDANCE_GZ_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_gazebo_integration.py
GUIDANCE_SITL_TEST=1 python3 -m pytest -q src/bearing_only_guidance/bearing_only_guidance_sim/test/test_sitl_acceptance.py
```

Start the simulation:

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
# Guidance is opt-in:
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_guidance:=true guidance_method:=pn_truth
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
  -> velocity_guidance.py     -> /fmu/in/offboard_control_mode, /fmu/in/trajectory_setpoint
                              -> /sim/guidance/{status,los_ned,velocity_setpoint,
                                               acceleration_setpoint,constraints,los_rate_ned}
  -> sim_truth.py             -> plotting/evaluation truth topics
  -> session_monitor.py       -> readiness and runtime health
  -> plot_samples.py / motor_monitor.py -> PlotJuggler-facing topics
```

`velocity_guidance.py` contains both the ROS transport (`VelocityGuidance`) and the `Guidance` state machine. It runs at 50 Hz simulation time on a single-threaded executor, never arms, takes off, or switches PX4 modes. It publishes heartbeat and setpoints only after manual Offboard entry; details vary by method (velocity mode also requires `ready`, acceleration modes do not). `enable_fov_constraints` activates the `static_filter` selector for the truth acceleration methods, including fixed-position holding when the target is not visible or no candidate is feasible.

Guidance methods and interfaces:

| Method | Input | PX4 command |
|---|---|---|
| `velocity_los` | seeker angles + PX4 attitude interpolated at observation time | velocity = `speed * LOS_NED` |
| `pursuit_truth` | synchronized truth LOS + own velocity | acceleration = `velocity_gain * (speed*u - v_own)` |
| `parallel_truth` | truth LOS, own and target velocity | acceleration from `v_des = v_target + closing_speed*u` |
| `pn_truth` | truth relative position/velocity | legacy PN: `gain*max(Vc,0)*u_dot + legacy_forward_accel*u`, overall scaled |

Pure math and configuration live outside the node:

- `scripts/guidance_math.py` — C-frame bearing ↔ NED LOS, quaternion rotation, `AttitudeBuffer` (2 s cache, SLERP only when the bracket is ≤100 ms, no extrapolation).
- `scripts/pn_math.py` — truth geometry (`u`, `u_dot`, `Vc`, NED angle rates) and the active legacy PN formula. The newer allocation in `acceleration()` is retained for comparison but not used online.
- `scripts/static_constraints.py` — strict YAML loading, nominal pursuit/parallel formulas, PX4 acceleration-to-attitude/thrust mapping, FOV/capability filtering with SLSQP fallback.
- `scripts/camera_up.py` — camera model and finite-FOV projection.

`config/guidance.yaml` is the single source of method gains, limits, and `enable_fov_constraints`; `config/camera_up.yaml` supplies the camera tilt and FOV. The launch file resolves both into the session log directory and passes the resolved paths to the nodes. `load_limits()` rejects unknown methods/top-level fields, so config schema changes must update both the loader and tests.

## Frames and time

- Gazebo world `G` is ENU; PX4 local navigation `N` is NED; PX4 body `B` is FRD. The body guidance frame `C` rotates with the camera tilt, and `+X_C` is the optical axis. Truth topics use `gazebo_world_ned`; velocity-mode/LOS outputs use `local_ned`. The two NED labels share axes but not necessarily the same origin or yaw alignment; see `docs/design/coordinate_frames.md`.
- Seeker angles are `q_beta = atan2(-z_C, x_C)` and `q_alpha = atan2(y_C, hypot(x_C, z_C))` in `body_guidance_c`. `guidance_math.los_ned(alpha, beta, q, tilt)` reconstructs the NED unit LOS; note the argument order differs from `bearing()`'s return order.
- All live control arithmetic uses integer simulation nanoseconds. ROS headers are converted with `stamp_ns()`; PX4 `timestamp`/`timestamp_sample` fields are microseconds and are multiplied by 1000. Nodes set `use_sim_time=True`.
- The launch sets `PX4_PARAM_UXRCE_DDS_SYNCT=0` so PX4 sample time and Gazebo time share an epoch under lockstep. This is a SITL-specific assumption, not a general PX4-to-Gazebo mapping; `docs/design/aligned_evaluator.md` documents the explicit calibration needed for offline evaluation.
- `AttitudeBuffer` interpolates only between bracketing samples whose interval is ≤100 ms and returns `None` for queries after the newest sample. Callers wait for the right bracket rather than extrapolating.

## Safety and failure semantics

- No code sends `VehicleCommand`; arming, takeoff, and mode switches are manual.
- A fault while active or while PX4 reports Offboard latches `locked`; it is cleared only when PX4 reports Offboard disabled. Tests pin this behavior in `test_velocity_guidance.py` and `test_guidance_targets.py`.
- With `enable_fov_constraints=true`, target loss or selector infeasibility enters `holding`, publishes a fixed PX4 local position and heading, and retries automatically. A missing/stale local position while holding is a fault.
- Launch tracks every child process through `SessionLifecycle` and `process_handlers`; a component exit not explicitly marked degraded/one-shot fails the session. New long-running nodes must be registered there.

## Testing and extension gotchas

- Pure unit tests import the scripts directly; ROS message-level tests use `rclpy.serialization.serialize_message`. Full SITL sessions are opt-in and expensive.
- Adding a custom message requires: the `.msg` file, the explicit list in `bearing_only_guidance_msgs/CMakeLists.txt`, and usually `runtime_preflight.py` plus `test_startup.py`'s expected serialized-message set.
- Adding a node requires a script under `scripts/`, an `ExecuteProcess` in `sitl.launch.py`, and an `OnProcessExit` handler in `process_handlers`. Use `parameter_overrides=[Parameter('use_sim_time', value=True)]` and a single-threaded executor to match the existing nodes.
- Adding a topic to PlotJuggler requires editing the layout XML and the layout-contract tests. Foxglove Bridge only exposes topics matching `^/(fmu|sim|seeker)/.*$`; a new diagnostic topic outside those prefixes needs a launch whitelist change.
- `sim_seeker.py` synthesizes observations from `/sim/truth/snapshot`; truth must not be used as a control input for bearing-only methods, only as the simulated sensor and for isolated evaluation.
- Test registration is explicit in `bearing_only_guidance_sim/CMakeLists.txt`; new pytest files need an `ament_add_pytest_test` entry with an appropriate timeout.

## Where to read next

- `bearing_only_guidance_sim/README.md` — launch arguments, prerequisites, operational workflow.
- `docs/design/simulation_interfaces.md` — topic/message/frame registry and timing rules.
- `docs/design/coordinate_frames.md` — G/N/B/C/F/O definitions and LOS angle conventions.
- `docs/design/static_fov_guidance.md` — selector, hold, and fault behavior.
- `docs/design/guidance_methods_comparison.md` — pursuit/PN/parallel-approach math and information requirements.
- `docs/operations/sitl_runtime_details.md` — observed PX4 rates, timing, and runtime behavior.
