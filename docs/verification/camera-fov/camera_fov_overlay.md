> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 大视场图像中的窄视场参考框（2026-10-28）

当前标注与传输实现见 [image_fov 真值标注](image_fov_annotations.md)。

后续设计已更新：导引头视场现已独立配置并参与计算，当前行为见 [视场分离验证](camera_split_fov.md)。下文保留早先显示参考框阶段的记录。

保留用户当前 1920×1080、90°×90° 图像配置，增加 fov_overlay（13.2°×7.4°），自动随 enable_camera 启动 camera_fov_overlay 节点。输入 /sim/camera/up/image_raw，输出 /sim/camera/up/image_fov，RGB8、尺寸、行步长、帧名与时间戳均保持不变。原始图像不写入框线。

框为同光心、同朝向、同主点的无畸变针孔视场角边界，宽高按 tan(参考半视场)/tan(图像半视场) 分别计算，当前约 222×70 px。黄色框配黑色外描边。两个参考角必须有效且落在图像视场内。移除 fov_overlay 块停用。

这只是显示参考，不影响 seeker / LOS / 制导视场，不模拟真实长焦相机细节。使用者需在 PJ 的图像面板选择 /sim/camera/up/image_fov；仓库 PJ XML 未保存图像面板话题，因此本次未修改布局文件。

验证：
- 工作区 colcon build --packages-up-to bearing_only_guidance_sim 成功，使用仓库约定的 Python CMake 参数。
- test_camera_fov_overlay.py、test_camera_up.py、test_static_constraints.py 合计 121 passed / 6 skipped。6 个跳过项为 opt-in Gazebo 渲染测试，本次没有重跑。
- 新增 10 项覆盖框角度与原相机投影一致、居中、行填充、原始缓冲不变、中心内容不变、边缘等视场、无效配置。
- 实际 ROS_DOMAIN_ID=221 独立子进程收发完整 1920×1080 RGB8 图像，验证叠框结果与纯函数一致、头字段和布局保留；SIGINT 后返回码 0。沿用图像大帧 Fast DDS 配置。
- 源码 git diff --check 通过。没有启动/停止用户 SITL 或操作用户 PJ 窗口；尚未在用户实际 PJ 图像面板中目视验收。

证据见 artifacts（`artifacts/2026-10-28-fov-overlay/`；原始产物已清理，仅保留报告）。
