> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 相机安装角验证（2026-10-22）

> 历史记录中的 `enable_velocity_guidance` 已更名为 `enable_guidance`；重跑命令时请使用新名称。

配置入口为 camera_up.yaml 的 tilt_deg，默认 0.0。光学右轴采用 +Z_C；原计划的 −Z_C 会构成左手系，不能用四元数表达，并破坏 0° 图像方向兼容性。

自动测试覆盖 0°、30°、90°、−35°、125°：检查实际生成的 SDF pitch、光学 TF 三轴、多个机体姿态和多条视线下的 bearing/los_ned 往返；拒绝 NaN、正负无穷及非数字配置。14 项相机测试通过（排除既有布局测试）。

工作区根目录 colcon build --packages-up-to bearing_only_guidance_sim 成功。全包 colcon test 中，其余九个测试套件通过；相机套件的既有 test_camera_layout_preserves_existing_pages 因任务开始前已有的 PlotJuggler 曲线绑定修改失败，未修改用户布局或放宽断言。

尝试以 enable_gui:=false、enable_qgc:=false、enable_bridge:=false、enable_velocity_guidance:=true、world:=default 启动 0° 仿真，启动预检查因 UDP 8888 已占用而退出。未终止已有会话；0°/30° 实际渲染朝向、ROS 话题及真实运行中的 NED 还原验收未完成。上述轴向及往返结论来自自动几何测试，不是图像验收结果。
