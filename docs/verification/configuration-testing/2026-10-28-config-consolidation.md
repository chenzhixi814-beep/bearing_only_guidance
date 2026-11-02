> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 配置合并与加载验证（2026-10-28）

默认物理入口改为 `config/custom_drone.yaml`，顶层性能和 PX4 限制，`airframe` 为原 CAD 参数。删除三个重复预设：`performance_custom_drone.yaml`、`performance_6to1_200kph.yaml`、`guidance_6to1_truth.yaml`；后者完整参数并入默认 `guidance.yaml`。响应工具同步使用新默认，历史报告保留当时文件名。

构建成功，安装 YAML 与源码逐字一致。聚焦测试 124 passed，包含修改质量、质心、惯量、轴距、推重比与阻力后独立检查模型生成结果，以及制导/保持/LOS 状态机。旧算法测试中写死的早期默认值改为显式试验参数或对应实际配置；LOS 与真值参数独立，不再要求两者相同。

独立 ROS domain 186 和 Gazebo partition，无解锁启动 `world:=default`，关闭 GUI、QGC、Bridge 和图像，保留默认 seeker、LOS 与制导，达到 Complete session READY。会话 methods 与源码完全一致；总质量 1.2309012 kg、悬停比例 1/6。PX4 实际读回水平速度 60、上下速度 40、倾角 82°、故障角 85°、推力 0.03–1、悬停 0.1667、三轴 K=0.28、四电机 CT=6.5 及 KM=±0.016，符合配置。

本机原始证据：`/tmp/merged-config-check/console.log` 和 `/tmp/merged-config-check/ros/`。这些临时证据不作永久归档。退出时 LOS 估计器和映射监视器记录 -2，不能宣称干净关闭。未进行解锁、飞行、极速或精度试验。参数正确接入不代表候选制导参数已完成飞行验收。

修改源码配置后：从工作区根目录 colcon build，重新 source install/setup.bash，重启会话。level_speed_m_s 只用于理论参考，不自动反算阻力；机体中心惯量作为机身近似的既有假设仍保留。最终参数见 guidance.resolved.yaml、vehicle_performance.resolved.json、最终 SDF 和 px4_parameters.actual.tsv。

补充回归：PN 相关 83 项通过。全套运行后，调整因公共上限改为 40 而过时的两处 PN 非法边界测试，并重跑相关套件；仍保留既有 test_camera_up 的 PlotJuggler 布局元素断言失败，不修改布局迁就测试。全套及重测日志在本机 /tmp/merged-colcon-tests.log、/tmp/merged-final-results.txt。
