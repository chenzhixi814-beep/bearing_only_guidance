> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# image_fov 真值标注与单路 ROS 视频

启动方法保持为工作空间 source install/setup.bash 后执行 `ros2 launch bearing_only_guidance_sim sitl.launch.py`。现有会话必须重启才会使用新配置；没有停止现有会话或执行飞行。

PJ 使用 `plotjuggler/IMU_Data_camera_up.pj4.xml`，图像话题为 `/sim/camera/up/image_fov`。黄色框内左/右为正/负方位半角，上/下为正/负高低半角（deg），唯一来源为相机 YAML 的 `seeker_fov`。当前 30×30 deg 应显示 ±15 deg；90×90 deg 应显示 ±45 deg。视频尺寸、采样频率和控制参数未改变。

红十字表示选中目标的几何真值投影，Az/El 使用项目 C 系 `bearing()`，保留一位小数。它不代表视觉检测或遮挡检测成功，也不反馈给制导。目标在 video_fov 内但在黄色框外仍显示十字；目标在视频外时在对应画面边缘内侧显示 Az/El，不画十字。缺少匹配真值或几何无效时隐藏目标标注。前方目标使用投影方向与画面边缘的交点；后方目标使用按 video_fov 半角归一化的 (-Az, -El) 方向定位，避免后方投影镜像；正后方按 bearing() 的 ±180 deg 符号落在左/右侧。所有文字放大至原来的约 1.5 倍（1920 宽字体 scale=1.0），两行作为整体保持在画面内。

入口为 [camera_fov_overlay.py](../../../bearing_only_guidance_sim/scripts/camera_fov_overlay.py)：同一快照计算目标减载机位置，经 `relative_from_com` 扣除旋转后的光心偏移，再用 video 相机投影和 `bearing()` 测角。相机安装角、位置、video_fov 均来自同一相机配置。框宽高为 `2*f*tan(seeker_half_angle)`；边中点角度不等于角点的高低角。

节点直接订阅配置的 Gazebo 图像（其 Gazebo 名称仍可含 image_raw），只接受 RGB_INT8 且尺寸/stride 合法的输入。复制像素后用 OpenCV 绘制，保留行填充、采样时间戳和配置的相机帧。ROS 桥接仅保留 camera_info，不再发布 ROS image_raw；减少一份 ROS 全帧传输，不改变 Gazebo 渲染负载。依赖为系统 ROS 工具链中的 python3-opencv。

真值最多缓存 128 个，待处理图像最多 2 张，过载丢弃较旧图像。最近真值须相差不超过 20 ms；到达未来侧真值后选择最近样本，否则最多等待 100 ms 墙钟时间。5 ms 定时器调度输出，忙时实际输出可晚于截止时刻。超时不沿用旧目标。run_id/epoch 变化或输入时间回退清空缓存。会话监视使用 image_fov，并缓存 camera_info 时间戳以适应叠加等待。

验证产物在 artifacts/2026-10-31-image-fov（`artifacts/2026-10-31-image-fov/`；原始产物已清理，仅保留报告）：构建与 colcon 测试日志、合成示例图。示例仅用于检查布局，不是飞行截图。历史验证文档中的 ROS image_raw 是旧实现记录。

新会话检查：`ros2 topic info /sim/camera/up/image_fov --verbose` 应有叠加节点发布；`ros2 topic list` 不应有 ROS image_raw；会话 camera_bridge.yaml 仅包含 camera_info。PJ 查看黄色角度、红十字及 Az/El。采样频率、ROS 接收频率、PJ 刷新频率应分别判断。本次验证不等同于渲染/飞行闭环或 PJ 人工验收。

最终验证：完整包测试首轮汇总 715 tests、0 errors、0 failures、64 skipped；最后修改后重跑 camera_fov_overlay/camera_up/startup，colcon 汇总 683 tests、0 errors、0 failures、64 skipped（汇总包含已有包结果，专项重新生成结果计数会变化）。隔离测试使用 Gazebo 图像 + ROS TruthSnapshot，确认完整 RGB 输出与真值绘图一致、时间戳保持、没有 ROS image_raw 话题，SIGINT 返回 0。安装包的启动目标传参、监视话题、重新生成的单项 camera_info 桥接已核对，见 installed-config.log。示例图已目视检查边缘文字完整且两行不重叠。未启动完整 SITL，未进行飞行闭环或用户 PJ 验收。

边缘显示更新验证：新增左、右、上、下及后半球五种目标方向检查，验证角度文字完整位于边缘内侧、两行不重叠且不绘制十字。重新构建并执行 camera_fov_overlay/camera_up 的 colcon 测试通过，结果汇总 687 tests、0 errors、0 failures、64 skipped（含已有包结果）。安装后的叠加脚本与源码一致。日志为 edge-build.log、edge-test.log、edge-results.log；视场外示例（`artifacts/2026-10-31-image-fov/outside-right.png`；原始产物已清理，仅保留报告） 已目视检查。需要重启会话，尚未在真实 PJ 会话验收。
