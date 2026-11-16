# 纯方位制导仿真

本仓库是 PX4/Gazebo 纯方位制导仿真的 ROS 2 工作区源码，包含仿真包、设计文档、绘图布局与 `px4_msgs` 消息定义。构建、启动和运行说明见 [bearing_only_guidance_sim/README.md](bearing_only_guidance_sim/README.md)。

设计与接口、运行环境、验收记录和参考资料见[文档索引](docs/README.md)。

目录说明：`bearing_only_guidance_sim/` 为仿真包（含配置、模型、脚本与测试），`bearing_only_guidance_msgs/` 为项目自定义消息，`px4_msgs/` 为 PX4 消息定义，`docs/` 按设计、运行、验证和参考资料分类，`environment/` 保存环境补丁，`plotjuggler/` 保存绘图布局，`structure/` 保存结构设计文件。验证报告统一位于 `docs/verification/`，运行原始产物放在忽略的 `data/` 目录；历史原始证据已清理，仅保留报告。

`px4_msgs/` 作为普通目录纳入本仓库，来源为 [PX4/px4_msgs](https://github.com/PX4/px4_msgs) 的 `64775a2815731ce13e20c47eddbc5569f5df9d9b` 版本，不是 Git 子模块。更新消息定义时，需确认它与实际使用的 PX4 固件版本匹配。

PX4-Autopilot 源码位于本仓库之外，继续独立管理；必要的仿真修改以 environment/patches 下的补丁保存，详见 [环境复现](docs/operations/environment_reproduction.md)。

`build/`、`install/`、`log/`、Python 缓存、本机 VS Code 设置，以及下载的 Foxglove Bridge 二进制文件均不纳入版本管理。后者可按仿真包 README 的步骤重新安装。

C/C++ 格式规则统一放在仓库根目录的 [.clang-format](.clang-format)，子目录自动向上查找，无需复制配置。VS Code 的 C/C++ 扩展使用 `C_Cpp.clang_format_style: "file"`；本机 `.vscode/settings.json` 只选择格式化工具，不重复维护规则。打开 ROS 工作区或单独打开本仓库，均以源文件所在路径查找同一份规则。Python 格式工具保持原状。
