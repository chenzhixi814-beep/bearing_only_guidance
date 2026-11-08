# 当前仿真机动能力参数地图

核对2026-11-06源码配置；不是正在运行会话的参数快照。本轮未修改参数。物理值详细来源见[三轴报告](../verification/vehicle-control/2026-11-06-physical-parameters/README.md)。

| 类别 | 参数 | 单位、坐标/参考点 | 唯一配置/派生来源与生效 |
|---|---|---|---|
| 物理对象 | mass_kg、com_cad_m、inertia_cad_kg_m2 | kg/m/kg·m²，CAD右后下，中心张量；生成时转FLU | custom_drone.yaml airframe → 安装 → 重启生成 |
| 物理对象 | opposite_rotor_distance_m、rotor_plane_cad_z_m | m，CAD原点为导引头尖端 | 同上，custom_airframe.py派生质心相对电机位置 |
| 物理对象 | thrust_to_weight | 无量纲，6 | custom_drone.yaml → vehicle_performance.py重算motorConstant |
| 物理对象 | moment_constant | m，单桨轴向反扭矩/推力大小，旋向决定符号；当前0.020 | custom_drone.yaml顶层 → 四电机momentConstant → CA_ROTOR*_KM；构建安装后重启；省略则继承 |
| 物理对象 | maxRotVelocity、timeConstantUp/Down | rad/s、s | PX4 X500电机SDF继承；会话生成SDF核实 |
| 物理对象 | drag_coefficient | N/(m/s)²，世界平动速度二次阻力 | custom_drone.yaml → QuadraticDrag插件；不是角阻尼 |
| 控制 | CA_ROTOR位置/轴/CT/KM | FRD，位置相对整机质心；KM为m | custom_airframe.py由物理模型派生；启动读回核对 |
| 控制 | rate_gain_initial | 无量纲，三轴K=0.28 | custom_drone.yaml，启动覆盖三轴角速率K |
| 控制 | MC_*RATE_P/I/D/FF、MC_ROLL/PITCH/YAW_P、MC_YAW_WEIGHT | 角速率反馈rad/s，姿态误差rad；增益按PX4实现 | PX4默认/持久化/会话修改；对应ULog参数为准 |
| 控制 | MC_YAW_TQ_CUTOFF、IMU_GYRO_CUTOFF | Hz | PX4参数，分别是yaw力矩输出和陀螺反馈滤波 |
| 控制 | MC_*RATE_MAX、MC_ACRO_*_MAX | deg/s | PX4参数；前者姿态环角速率上限，后者ACRO摇杆映射 |
| 控制限制 | thrust_min/max、tilt_max_deg | 无量纲、deg，相对NED下轴 | custom_drone.yaml，由启动器和指令路径使用 |
| 控制限制 | speed_max/up/down | m/s，水平/上升/下降 | custom_drone.yaml → PX4速度控制限制；姿态接口不自动受速度环约束 |
| 控制/保护 | MC_AIRMODE、failure_angle_deg | 模式、deg | 启动器固定AIRMODE=2；attitude模式覆盖FD_FAIL_R/P=0，配置85°不生效 |
| 制导 | command_mode、accel_max、align_yaw_to_target | 接口、m/s²（NED净加速度，不含重力）、布尔 | guidance.yaml → 会话resolved；当前attitude、60、true |
| 制导 | PN gain、closing_speed/gain、forward_accel_min/startup_speed | 无量纲、m/s、1/s、m/s²、m/s | guidance.yaml methods.pn；决定指令需求，不增加物理能力 |
| 制导 | FOV、acceleration_tracking | 约束与加速度PI | guidance.yaml；当前均关闭 |
| 兼容字段 | jerk_max、yaw_rate_max | m/s³、rad/s | 当前指令路径不执行，不能用它们调响应 |
| 参考字段 | level_speed_m_s | m/s | 理论参考，不自动重算阻力，不是实际限速 |
| 显示 | visual_mesh/scale/pose | m、rad，FLU | 只影响外观，不增强动力 |

当前attitude路径由净加速度减重力得到比力，推力归一化量为hover_thrust*|a-g|/g，再限幅；姿态全空间转换不施加82°倾角限制。不能把PX4位置控制器的MPC_TILTMAX_AIR或速度限制视为所有模式统一物理上限。ACRO绕过姿态环；姿态Offboard绕过位置/速度/加速度控制环，但保留PX4姿态环、角速率环及分配。

验证部署时从工作空间根目录构建并重启；对照新会话vehicle_performance.resolved.json、camera_models/custom_drone*/model.sdf、guidance.resolved.yaml、command_mode.resolved.json、px4_parameters.requested.json/actual.tsv。actual.tsv仅含受监视的参数，不保证完整PID；完整实际参数取飞行日志并核对运行中更新。按固定工况评价角速率延迟、超调、停止回摆、推力/倾角/电机饱和，以及制导首次接近最短距离、失视。启动成功和静态计算都不是飞行闭环验收。

入口：[机体配置](../../bearing_only_guidance_sim/config/custom_drone.yaml)、[制导配置](../../bearing_only_guidance_sim/config/guidance.yaml)、[启动](../../bearing_only_guidance_sim/launch/sitl.launch.py)、[姿态转换](../../bearing_only_guidance_sim/scripts/attitude_conversion.py)。
