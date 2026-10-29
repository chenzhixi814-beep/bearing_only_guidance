# PlotJuggler 布局加载

先启动仿真并连接 Foxglove Bridge，等期望值、真值和反馈数据出现后，再加载布局。

| 阶段 | 普通布局 | 相机布局 |
|---|---|---|
| 未接管 / 启动监视 | `IMU_Data_startup.pj4.xml` | `IMU_Data_camera_up_startup.pj4.xml` |
| 已有实际发送指令数据 / 飞行记录回放 | `IMU_Data.pj4.xml` | `IMU_Data_camera_up.pj4.xml` |

启动布局保留同一页六张轴向图及反馈诊断页，叠加蓝色导引期望与红色 Gazebo 实际值；完整布局另加绿色发送指令。两类布局只是显示选择，不改变 ROS 配置或控制行为。

`acceleration_command_ned` 和 `acceleration_command_frd` 只在 armed + Offboard、tracking 且轨迹成功发布后输出。未接管时无样本是正常状态。当前 PJ 交互加载完整布局时会提示六条 Missing curves，并提供 Remove from plots / Cancel；此时选择 Cancel，然后加载启动布局即可。不要为消除弹窗而解锁、切模式或发布假指令。

按原飞行流程接管并获得有效指令数据后，可换回对应完整布局。若已接管仍缺曲线，检查 Foxglove 连接的话题选择是否包含这两个新增话题；确认有数据后再加载完整布局。仅在连接话题选择确需更新时重连 PJ，不必重启仿真。启动布局不自动补入绿色曲线。
