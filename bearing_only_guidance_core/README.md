# Independent guidance core

中文接口、数据来源、调用顺序及 PX4 部署边界见 [核心库使用指南](USAGE.md)。

C++17 + Eigen3; algorithms have no ROS, ament, Gazebo, JSON, Python, or clock dependency.
`bog_replay` additionally uses nlohmann JSON. The frozen Python oracle is checked by a
stdlib-only Python script; generating a new oracle requires the established ROS Python environment.

```bash
cmake -S bearing_only_guidance_core -B /tmp/bog-core/build -DCMAKE_INSTALL_PREFIX=/tmp/bog-core/install
cmake --build /tmp/bog-core/build -j2
ctest --test-dir /tmp/bog-core/build --output-on-failure
cmake --install /tmp/bog-core/build
/tmp/bog-core/install/bin/bog_replay bearing_only_guidance_core/test/fixtures/resolved.json \
  < bearing_only_guidance_core/test/fixtures/guidance.events.jsonl
```

For old-behavior equivalence use `fixtures/reference.json --test-reference`. Production
configuration rejects a null loss timeout. Each JSONL line is an event; each output line
contains its one-based event index, type and result. All timestamps are integer ns;
event arrival order is preserved, including future samples. `tick` generates a command;
only a subsequent matching `published` event acknowledges successful transport.
Omitting acknowledgement models failed publication. Unknown events/config versions,
missing fields and invalid configuration terminate with a nonzero exit code and reason.

External consumers use:

```cmake
find_package(bearing_only_guidance_core 1 REQUIRED)
target_link_libraries(my_program PRIVATE bearing_only_guidance_core::core)
```

See [architecture and event contract](../docs/design/independent_guidance_core.md)
and [verification](../docs/verification/core/2026-11-08-core-migration.md).

跟踪与位置保持现已使用独立状态入口，旧 `LocalState` 入口继续兼容；字段、有效性、回放事件及失视回退见[接口说明](../docs/design/guidance_telemetry_profile.md)。
