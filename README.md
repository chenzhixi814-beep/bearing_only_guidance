# Bearing-Only Guidance for PX4

Simulation, estimation, and control software for bearing-only relative navigation and approach with multirotor vehicles.

This repository contains ROS 2 workspace packages for bearing-only guidance simulation with PX4 SITL and Gazebo, a shared C++ guidance core, and a separate runtime for the RK3588 companion computer.

## Getting started

- [Simulation setup and launch](bearing_only_guidance_sim/README.md)
- [Core library and offline replay](bearing_only_guidance_core/README.md)
- [RK3588 build and deployment](rk3588_onboard/docs/development_and_deployment.md)
- [RK3588 test commands and log review](rk3588_onboard/TEST_COMMANDS.md)
- [Documentation index](docs/README.md)

The linked guides include Chinese-language documentation.

## Repository layout

| Directory | Contents |
| --- | --- |
| `bearing_only_guidance_sim/` | ROS 2 simulation package with configurations, models, scripts, and tests |
| `bearing_only_guidance_core/` | Shared C++17 library and offline replay tools |
| `bearing_only_guidance_msgs/` | Project-specific ROS 2 message definitions |
| `rk3588_onboard/` | Standalone C/C++ runtime, diagnostics, and bench validation tools |
| `px4_msgs/` | Vendored PX4 message definitions |
| `docs/` | Current design notes, operating procedures, and recent verification records |
| `environment/` | Environment patches |
| `plotjuggler/` | PlotJuggler layouts |
| `structure/` | Structural design files |

Recent verification records are under [docs/verification](docs/verification/README.md); only the latest rolling 24 hours are kept. Raw simulation outputs are stored in the ignored `data/` directory. The [November 20, 2026 bench report](rk3588_onboard/docs/testing/board_test_run_2026-11-20.md) records local serial writes on the RK3588. PX4 receipt, use of setpoints, and flight behavior require separate verification.

## Dependencies and development

- [PX4/px4_msgs](https://github.com/PX4/px4_msgs) is vendored at commit `64775a2815731ce13e20c47eddbc5569f5df9d9b`. The directory is tracked directly. When updating the message definitions, check their compatibility with the PX4 firmware in use.
- PX4-Autopilot is managed separately. Simulation patches are stored in `environment/patches/`. See the [environment reproduction guide](docs/operations/environment_reproduction.md).
- Build output, Python caches, local VS Code settings, and downloaded Foxglove Bridge binaries are excluded from version control. The [simulation guide](bearing_only_guidance_sim/README.md) covers Foxglove Bridge installation.
- The root [.clang-format](.clang-format) defines the C and C++ formatting rules. In VS Code, set `C_Cpp.clang_format_style` to `"file"` to use those rules.
