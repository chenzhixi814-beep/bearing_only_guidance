# 失锁、视场显示与姿态居中

有限视场观测和视频显示继续工作，旧静态 FOV 控制筛选已删除。camera_up.yaml 的 seeker_fov 控制观测有效性和参考框，video_fov 控制视频内参；安装角和位置由同一相机配置维护，修改后构建并重启。

| 输入 | 目标不可见／输入等待 | 恢复 |
|---|---|---|
| 模拟导引头 LOS 估计 | 位置 holding，不发姿态或 center 满推力 | 新鲜有效 LOS 与实际姿态到达后恢复 |
| 同步真值 | 不受模拟导引头失视影响；短快照空窗先 holding | 新鲜快照恢复；超时按故障锁存 |

估计器 RESET/INPUT_TIMEOUT/INVALID_INPUT、时间回退、接管中发布空窗等沿用故障锁存；人工切出 Offboard 后才能重入。holding 需要新鲜有效局部位置。实际状态和原因查看 GuidanceStatus；LOS 是否有效查看 LosEstimate，图像框颜色不表示滤波器已恢复。

center 是目标姿态光轴对准 LOS；blend 是 PN 与居中的软折中。两者没有动态保视保证，实际姿态响应有延迟。图像、测角采样、DDS 接收、界面刷新频率分别统计。诊断光轴误差是目标姿态的几何误差，不是实际飞机图像误差。

运行方式、满推力风险和非零杆臂限制见[模式说明](../design/command_modes.md)，当前验收见[本轮报告](../verification/guidance/2026-11-08-pn-attitude.md)。
