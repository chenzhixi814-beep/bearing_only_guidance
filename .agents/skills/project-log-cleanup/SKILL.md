---
name: project-log-cleanup
description: 预览或按用户明确授权清理本机 bearing_only_guidance 项目的 SITL 会话、PX4 未受 Git 跟踪的飞行日志，以及 RK3588 本机构建和验证产物。用于这个项目的日志和产物清理请求。
---

# 项目日志清理

在项目根目录运行 `uv run --no-project python .agents/skills/project-log-cleanup/scripts/cleanup.py`。默认预览按位置列出候选项，目录项涵盖其全部内容。

| 位置 | 清理范围 |
| --- | --- |
| `data/` | 清空 `sessions/`。在其余目录中清理同时具有 `launch.resolved.json` 和 `session-status.json` 的 SITL 会话、散落的 `.log`、`.ulg`、`.px4log`、`.mcap` 和已识别的启动审计报告。保留 `baselines/`、`airframe-install-backups/` 和独立辅助脚本。 |
| `/home/lazzzy/Projects/PX4-Autopilot` | 清理未受 Git 跟踪的 `.ulg` 和 `.px4log`，保留日志目录、Git 跟踪的样例和子模块。 |
| `rk3588_onboard/artifacts/` | 清空 `build/`、`logs/`、`verification/`，包括本机和 ARM64 构建、原始验证记录。保留这三个目录。 |

先向用户报告预览范围。用户明确授权实际清理后，在同一命令末尾加 `--apply`。执行时重新扫描范围并检查占用。遇到 Git 跟踪冲突或本机进程占用时，报告路径和进程信息，由用户结束相关任务。检查依据是本机 Linux 当前用户可读取的进程信息，执行清理期间须保持相关任务停止。脚本只操作两个本机仓库，目录中的符号链接按链接项处理，链接目标受保护。

报告实际删除的顶层条目数及失败项，再运行预览确认是否有剩余候选项。
