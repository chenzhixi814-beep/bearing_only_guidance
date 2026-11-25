# PN 姿态接口与三模式

> 当前运行入口为 C++ [独立核心与 ROS 适配器](independent_guidance_core.md)；下文 Python 入口保留为算法测试参考。

2026-11-08：只有 PN 与姿态推力 tracking 接口；旧加速度执行、FOV 求解、PI、动态 mapping monitor 和其他跟踪控制律已退役。

## 配置与数据流

`guidance_core.py` 只负责配置与 20 ms 仿真周期；`pn_math.acceleration()` 是唯一 PN 公式入口。节点先计算一次 PN 参考，再调用现有 `convert_acceleration()` 和 `apply_attitude_guidance()`，预览、诊断和发布复用结果。

| 参数 | 类别/单位 | 参考与来源 |
|---|---|---|
| methods.pn | 跟踪控制；速度 m/s、加速度 m/s²、增益无量纲或 1/s | guidance.yaml；truth 决定真值或观测输入 |
| accel_max | 控制预算 m/s² | NED 净运动加速度，不含重力；只限制 PN 参考 |
| attitude_guidance.mode | 控制选择 | pn / center / blend，默认 pn |
| blend_weight | 控制权重，无量纲 [0,1] | 默认 0.5；pn/center 有效权重为 0/1 |
| tilt_deg、position_flu_m | 观测几何；度、米 | camera_up.yaml；安装角与光心位置 |
| thrust_min/max、hover_thrust | 控制标定，无量纲 | 机体配置与会话 SDF 标定 |
| speed_max、tilt_max_deg | PX4 位置控制参数 | 机体配置；不限制姿态 tracking |

修改源码 YAML 后从工作区构建、source 并启动新会话，不支持运行中切换。缺失 attitude_guidance 块采用 pn/0.5；未知字段与非法类型报错。旧 command_mode/default_method/FOV/PI/solver 等字段逐项报迁移错误。

## 数学

坐标为 FRD→NED，Hamilton 四元数 wxyz。NED 净加速度为 a，g=(0,0,9.80665)，比力 s=a−g。原转换取 b3=−s/|s|，按航向构造其余轴，归一化推力为 clip(hover_thrust·|s|/g, thrust_min, thrust_max)。转换允许超过 90°；近零比力复用上一发布姿态，首次按需回退实际姿态。

令 R_pn 为转换姿态、c_B 为 camera_axes(tilt)[0]、u 为共用单位 LOS。光轴 c_N=R_pn·c_B；最短修正轴为 c_N×u，角度 atan2(|cross|,dot)。平行时不修正；反平行依次投影上一姿态 body x、body y，最后确定性坐标轴。R_center=R_delta·R_pn，绕光轴自由度继承 PN。

pn 保持原姿态/推力；center 使用居中姿态和 thrust_max；blend 用最短路径 SLERP(R_pn,R_center,w)，推力始终沿用 PN。权重 1 仅姿态等于 center。最终四元数与上一发布姿态符号连续；这不保证方向变化率连续，也不是姿态速率限制。

center 和 PN 共用 inputs.geo[0]，本轮不增加杆臂修正：truth 为质心 LOS，估计链为光心 LOS。非零杆臂时两者有残差；truth 的视场外跟踪不代表测角设备捕获。

## 消息、状态与诊断

tracking 只发 `/fmu/in/vehicle_attitude_setpoint_v1`，q_d=wxyz，thrust_body=[0,0,−u]，OffboardControlMode 仅 attitude=true。holding 只发位置 TrajectorySetpoint，heartbeat 仅 position=true。接管前 ROS 只发布选定接口的心跳，板端 MAVLink 在授权后发送同接口预热帧。预热不提交执行历史或锁存保持点。进入 holding 后，连续 100 ms 新匹配才恢复，姿态由新鲜的实际姿态初始化。宽限内恢复沿用最后成功发布的指令作为参考。

发布顺序为心跳→控制→状态；只有成功 publish 才更新历史和 executed。ROS 发布成功不证明 PX4 接受。输入/估计器故障沿用锁存，需要人工离开 Offboard 后重入。

`/sim/guidance/constraints` 保留 PN 参考与分配诊断，新增 attitude_mode、blend_weight/effective、q_pn/q_center、optical_error_rad、centering_correction_rad、thrust_policy、desired_tilt_rad/desired_thrust。最终姿态仅在成功发布的 executed.quaternion 中，另有 thrust、limited、degenerate；center 的 limited=false 表示主动选择最大推力，并非未饱和证明。

原 acceleration_command_ned/frd、acceleration_setpoint/frd 均为 PN 参考观测，不是融合后或实际加速度。50 Hz 是仿真定时频率，不等于 DDS 接收率或界面刷新率。

## 启动与验收边界

`guidance_interface.resolved.json` 保存 interface=attitude、模式、配置/有效权重及 FD 请求。FD_FAIL_R/P 固定 0；MPC_ACC_DECOUPLE 固定启动请求 1，精确读回，无动态切换。Land/Return 独立验证，见[静态参数策略](offboard_acceleration_mapping.md)。

center 当前最大推力约 6×悬停推力，无速度/高度闭环、角度门或新增变化率限制。近 180° 修正只保证数学确定性，不保证动态安全。软融合改变推力方向，不保证 PN 加速度、保视或到达。当前验证层级以本次会话日志为准。

实现入口：[节点](../../bearing_only_guidance_sim/scripts/guidance_node.py)、[转换](../../bearing_only_guidance_sim/scripts/attitude_conversion.py)、[配置](../../bearing_only_guidance_sim/config/guidance.yaml)。
