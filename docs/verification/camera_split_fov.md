# 视频流与导引头视场分离验证（2026-10-28）

本记录取代早先显示框仅作参考、不影响导引头计算的设计。camera_up.yaml 改为必填 video_fov / seeker_fov，两者各含 horizontal_fov_deg 和 vertical_fov_deg，均为完整视场角，单位 deg。当前视频流为 90°×90°，导引头为 13.2°×7.4°。旧顶层视场字段和 fov_overlay 会明确提示迁移；两组视场不再推导或共用数值。视频流需覆盖导引头以显示完整视场框。

模型使用：
- Gazebo 相机 SDF、视频内参 K/P、图像监控及 PJ 显示：video_fov。
- 模拟测角有效性、边缘裕量、真值制导实际/候选/名义视场、LOS 制导候选视场和离线分析：seeker_fov。
- LOS 估计继续用共享的安装旋转还原、滤波角度，并沿用模拟导引头无效观测的目标丢失处理；不随视频视场缩放角度。
- 叠框从 seeker_fov 投影到 video_fov 图像，不保留第二份框参数。诊断像素/裕量使用导引头的虚拟像平面，与 PJ 大画面像素不同。

验证结果：
- 工作区构建成功，安装配置已核对为 video_fov=90°×90° / seeker_fov=13.2°×7.4°，不含旧 fov_overlay。
- 显式开启实际 Gazebo 图像的专项：137 passed。6 个独立渲染工况覆盖宽视频+窄导引头以及相同窄视场两种组合，均验证图像标记像素；同时验证标记中心是否落在导引头框内与模拟测角有效性一致。最大中心误差 0.1217 px。
- 新增分离测试验证：只改变视频视场，导引头观测、真值/LOS 候选约束不变；改变导引头视场，测角门限和叠框变化，但视频内参不变；SDF 和 CameraInfo 使用视频内参；旧配置报迁移错误。
- 实际 ROS 独立域下验证带框话题的完整 1920×1080 RGB8 数据收发、元数据保留和正常退出。
- colcon test --packages-select bearing_only_guidance_sim 与 colcon test-result --verbose：610 tests / 0 errors / 0 failures / 63 skipped。统计含 CTest 套件汇总；opt-in 测试的跳过不代表运行验收。两个原场景测试改为显式安装角/宽视场夹具，避免目标是否可见随用户配置改变。
- git diff --check 通过。

当前用户 SITL 占用 UDP 8888（MicroXRCEAgent），且有运行中的 PX4。本次没有停止或重启用户会话，也没有启动第二个争用端口的完整 SITL。完整新会话及用户实际 PJ 面板尚待用户下次重启后验收；独立 Gazebo 与 ROS 专项未使用该运行会话。

证据：[日志](artifacts/2026-10-28-split-fov/)。
