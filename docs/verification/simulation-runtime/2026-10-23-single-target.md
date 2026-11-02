> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 单目标与精灵3场景验证（2026-10-23）

在当前 checkout 的既有未提交改动上继续修复；本轮未提交、未推送，也未创建 worktree。

## 构建和测试

在 `/home/lazzzy/Projects/ros2_ws` 使用 ROS 2 Lyrical 的既有系统工具链：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select bearing_only_guidance_sim --return-code-on-test-failure
colcon test-result --verbose
```

本轮审查修复使用同一 checkout，保留此前未提交改动。监视分别检查 clock/真值时间戳推进；关闭期间保留组件退出码和崩溃；旧 YAML 补 scenario 默认值；靶机生成直接读取解析 YAML。

真实轨迹验收已删除“由实际位置反推开始时间”的方法。测试在 SDF 中预先挂载同一个 C++ 世界系统，完成订阅发现后暂停生成目标，独立读取 scene/info 检查出生位置，再执行受控首步，以该步真值时间戳确定运动起点。动态挂载服务由完整 SITL 验收单独覆盖，生产代码保持单次 30 秒请求、不重试。

默认八组合继续要求至少 1000 仿真秒、位置误差 ≤1 cm、有限差分速度相对误差 ≤0.1%，并检查方向、无折返、暂停恢复、reset 和删除；五个旧模式保留。负向用例实际生成 5400 m 起点，要求 5500 m 起点检查拒绝。每个用例使用独立 Gazebo partition。任意自定义曲线只承诺近似名义速度。

旧版 测试数据（`artifacts/2026-10-23-single-target-gazebo.json`；原始产物已清理，仅保留报告） 属于上一轮结果，其起始时间由位置反推，不再作为本轮起点验收证据。

完整 SITL 的可重复入口为 `test/test_sitl_acceptance.py`，显式设置 `GUIDANCE_SITL_TEST=1`；两种目标各运行正常 Ctrl+C 和删除目标的独立会话，检查实际模型、独立真值/评估话题、READY、暂停恢复和进程清理。默认启用相机/测角，关闭 GUI、QGC 和 Foxglove。`session-status.json` 的 stopped 不表示无退出异常，须同时查看 shutdown_errors。

## 审查后最终验收（10 月 23–24 日）

- 构建成功；最终 ament 汇总 230 项、0 错误、0 失败，其中 18 项重型测试按默认配置跳过（212 项执行通过）。
- 单次全量 Gazebo 验收：14 项通过、0 失败，耗时 215.91 s；包含全部 13 个轨迹用例和 5400 m 错误起点负向用例。默认八组合最大位置误差 7.403e-12 m，最大有限差分速度相对误差 9.428e-7（约 0.0000943%）。完整指标（`artifacts/2026-10-24-single-target-review-gazebo.json`；原始产物已清理，仅保留报告）。
- 完整 PX4 SITL：四项全部通过，耗时 89.36 s。两种目标均达到 READY、模型列表只含选中目标、独立真值发布器数量正确、红球评估话题仅在红球模式出现；暂停 3 秒以上不误报，恢复后继续采样。
- 正常 Ctrl+C 两个会话记录 stopped，first_failure=null；删除选中目标的两个会话记录 failed，首个故障始终为 session_monitor（退出码 1），日志明确指出选中目标真值失效。
- 四个会话关闭时均复现 camera ros_gz_bridge 退出码 -11，全部保存在 component_exits 和 shutdown_errors 中；其他正常信号退出没有误报。运行验收通过不代表 bridge 正常退出，本轮没有修复这一依赖缺陷。
- 四个会话的 Gazebo world 服务均消失；逐进程检查相应 GZ_PARTITION 环境，未发现残留进程。最终检查也未发现 PX4 / Gazebo / MicroXRCEAgent 残留。完整退出记录（`artifacts/2026-10-24-single-target-review-sitl.json`；原始产物已清理，仅保留报告）。

复现命令（先按上文构建并 source，从仓库根目录执行；同一 ROS domain 的重型验收应串行运行）：

```bash
GUIDANCE_GZ_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_gazebo_integration.py -o junit_family=xunit1 --junitxml=/tmp/review-gazebo.xml
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -q bearing_only_guidance_sim/test/test_sitl_acceptance.py --junitxml=/tmp/review-sitl.xml
```

边界：本轮完整 SITL 使用 default 世界、相机和测角，未启用 GUI/QGC/Foxglove；不宣称验证了这些桌面组件。合成世界中动态挂载曾出现“系统已安装但回复超时”，生产路径仍坚持单次 30 秒请求、不重试；四个完整 SITL 会话的动态挂载均成功。已有 ros_gz_bridge 退出崩溃的依赖分析见 [既有分析](2026-10-22-bridge-shutdown-analysis.md)，本轮没有修改该依赖。

## 外观

桌面截图接口拒绝窗口截取，因此以下是使用相同 SDF 在独立 Gazebo 世界中获得的传感器近景渲染，非桌面 GUI 截图。渲染检查确认四旋翼机身、四臂、四旋翼、起落架和朝向标识；红球外观保持不变。场景主相机参数没有修改。

靶机近景（`artifacts/2026-10-23-target-drone.png`；原始产物已清理，仅保留报告）

红球近景（`artifacts/2026-10-23-target-point.png`；原始产物已清理，仅保留报告）
