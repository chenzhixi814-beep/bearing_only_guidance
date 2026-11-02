> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-28 加速度监视

新增 FRD 预期量及 NED/FRD 实际运动加速度，沿用已有 NED 预期预览。实际量来自 Gazebo 物理同一步，在 link 原点加速度上加 α×r 与 ω×(ω×r)，参考点统一到 base_link 惯性质心；不使用 IMU 比力或控制指令替代。缺失加速度时不发布独立监视话题，快照保留 NaN。主机有效性仍针对既有位置/速度契约，不能单凭 x500_valid 推断加速度存在。

两份 PJ 布局新增 acceleration_comparison 页，每页四图、十二条三轴曲线。原 NED 控制计算和人工接管门控保持原样。预期 FRD 的真值方法采用输入姿态，LOS 方法采用不晚于控制时刻且年龄≤100 ms 的估计姿态；不可用时停发。

验证：

- colcon build --packages-up-to bearing_only_guidance_sim 成功，安装脚本与源码逐字节相同。
- test_sim_truth、test_velocity_guidance、test_los_guidance、test_pn_guidance：87 passed。
- 独立 ROS_DOMAIN_ID/GZ_PARTITION 下运行 Gazebo 实际物理集成测试：无重力静止、自由落体两例通过。主机含非零惯性杆臂和非零初始姿态；前者 NED 加速度零，后者 NED 加速度 (0,0,9.8) m/s²。同时检查暂停、恢复、重置和实体删除。
- 真值 NED→FRD 数值测试验证绕下轴 90° 后 (1,2,3)→(2,-1,3)，时间戳保留，NaN 不输出。
- 两份 XML 可解析，新增页各四图十二条曲线。

证据：日志目录（`artifacts/2026-10-28-acceleration/`；原始产物已清理，仅保留报告）。这次验证到数学、消息构造及 Gazebo 物理采样；未进行人工解锁飞行闭环或 PJ GUI 目视验收，也未以启动/测试替代飞行效果验收。新会话需重新 source 安装环境并重启，PJ 清空旧缓存、订阅新增话题后重载布局。
