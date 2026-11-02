> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 启动报错修复验收记录

## 原因与修复

用户终端首个故障为 sim_truth 导入新增 bearing_only_guidance_msgs 失败。安装包及类型支持可用；重新 source 工作区后，导入和 CDR 序列化成功。其后的 PX4 启动错误、KeyboardInterrupt 和信号退出为连带关闭结果。

已加入 15 秒上限的真实 Python 子进程预检，覆盖 ROS/Gazebo 导入、五种消息序列化和采样插件文件存在性。失败发生在任何仿真组件启动前；保留异常类型、原始 traceback、解释器、选定安装前缀及恢复命令。没有硬编码 site-packages，也没有自动 source 或修改 shell。

预检记录 preflight.json / preflight.log；启动前其他异常记录 startup-error.log；关键 Python 进程 stdout/stderr 同时显示和写入 launch.log。session-status.json 保留第一个非预期关键组件退出，不被关闭过程覆盖。目标脚本正常 Ctrl+C 不打印 KeyboardInterrupt traceback。

环境清单增加运行解释器、版本、选定包前缀、模块来源，以及限定的 AMENT/COLCON/PYTHON/LD 搜索路径。工作区 setup 链含 openvins_ws，此项仅记录，未自动移除。

抓流工具默认只要求三路原真值及 PX4 IMU；--expect-seeker 单独验证启用的骨架。支持 --host / --port / --duration，并为握手、读取、关闭和无数据情况设置有界失败；支持分片 HTTP 与 WebSocket 消息。就绪监视器也不再假设一次 recv 能收到完整握手。

## 本轮实际验证

- 工作区构建通过；6 组 CTest，49 个 pytest 用例全部通过（colcon 汇总 55 项，包括 6 个 CTest 外层结果），无错误/失败/跳过。
- 新增 15 个回归用例：真实消息序列化、旧终端环境、缺失 native typesupport 的临时副本、临时前缀缺插件、预检超时、首个失败保留、正常停止、真实启动器拒绝旧环境且不启动组件、traceback 屏幕与日志双输出、默认/可选 seeker、分片协议、无响应/断连截止时间。
- 原有 5 个真实 Gazebo 集成场景全部通过：hover、line、circle；0.5×/1×/2×、非零姿态及质心偏移、暂停/恢复、重置时间段，耗时约 39 秒。
- 无 GUI default 世界、Bridge 开启、seeker 关闭：READY；12 秒实际 CDR 抓流三路真值各 599 条、IMU 2997 条，共同真值时间戳 599 个。
- 用户默认命令（Baylands + QGC + Gazebo GUI + Bridge，seeker 关闭）：READY；12 秒三路真值各 600 条、IMU 2998 条，共同时间戳 600 个。
- 默认会话暂停：排空在途数据后样本数保持 54；恢复后增加至 85。监视器未将暂停误判为故障。
- QGC SIGTERM 在本机未令其及时退出；随后用 SIGKILL 明确模拟崩溃。首个失败正确记录 QGC/-9，其余组件退出未覆盖原因；进程与端口释放。此项不等于人工关闭 QGC 窗口验收。
- 自定义端口 8766、显式 seeker：READY；12 秒三路真值各 599 条、IMU 2394 条、骨架 600 条，骨架持续无效/NOT_IMPLEMENTED/NaN。
- 两次 Ctrl+C 停止及重新启动成功；启动间未清理或重建工作区。真实 UDP 8888 与 TCP 监听占用均在启动前拒绝，未启动仿真进程或终止占用者。
- PlotJuggler 布局文件无修改；原话题、消息类型、字段、QoS 与默认 Bridge 行为未变。

## PlotJuggler 桌面检查的实际边界

以 xcb 启动 PlotJuggler 并使用原布局进行 CLI restore 检查。Foxglove Bridge、ROS CDR Parser 和布局所需工具插件均加载成功。由于该布局仅保存曲线绑定，没有预先打开数据源，直接 --layout 的空会话返回 layout-apply-no-data / No data is loaded。

因此未把桌面实际曲线标记为通过，也未修改布局来回避它。正确人工顺序：启动仿真 → PlotJuggler Sources 连接 ws://localhost:8765 → 选中原话题并按原习惯关闭消息内时间戳选项 → 载入既有布局 → 观察更新、暂停与恢复。

手柄飞行、人工关闭 QGC 窗口和长期运行仍需人工验收。本轮没有安装/升级 Bridge，也没有修改外部 PX4 源码或实现测角/控制。所有代码留在当前 checkout，未提交 Git。

## 重启命令

必须在用户实际启动的终端执行，agent 的 shell 环境不会更新用户的终端：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

## 证据位置

抓流、暂停、端口与用例统计见同目录 `artifacts/2026-10-16-startup-*.json`。

实际 ROS 日志目录：

- headless: `/home/lazzzy/.ros/log/2026-10-16-22-44-51-086195-lazzy-1520486`
- desktop: `/home/lazzzy/.ros/log/2026-10-16-22-45-52-171501-lazzy-1523919`
- seeker: `/home/lazzzy/.ros/log/2026-10-16-22-47-09-011649-lazzy-1526932`

构建/测试原日志在 /tmp/guidance-repair-*.log；PlotJuggler 原诊断在 /tmp/guidance-repair-plotjuggler-diagnostics.json。
