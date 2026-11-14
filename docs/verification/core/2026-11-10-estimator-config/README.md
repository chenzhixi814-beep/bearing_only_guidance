# Optional estimator configuration regression

Guidance reads only its own configuration. Replay constructs an estimator only when its configuration is present; estimator events without it fail with an event index. No defaults or control parameters changed.

From `/home/lazzzy/Projects/ros2_ws`, source ROS and the rebuilt install, then run:

```bash
colcon test --packages-select bearing_only_guidance_core bearing_only_guidance_sim
colcon test-result --verbose
```

The runtime contract exercises truth and direct-estimate LOS guidance without the estimator configuration, and rejects estimator events without configuration and invalid estimator gains. The exporter tests launch the installed `core_nodes guidance` for both truth settings using real exported JSON without the estimator key, observe initialization, and request SIGINT shutdown in an isolated ROS domain. These verify configuration, replay and unarmed ROS initialization, not SITL or flight performance.

Logs in this directory are verification artifacts. Source edits are in runtime parsing/replay, exporter tests, and contributor/field documentation. No commit or push was performed. Misplaced build artifacts from an initial wrong-directory command were moved intact to `/tmp/bog-round2-misplaced`; they are not project sources.
