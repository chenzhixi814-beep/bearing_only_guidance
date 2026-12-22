# PN 姿态接口与三模式

> 当前运行入口为 C++ [独立核心与 ROS 适配器](independent_guidance_core.md)。

2026-11-08：只有 PN 与姿态推力 tracking 接口；旧加速度执行、FOV 求解、PI、动态 mapping monitor 和其他跟踪控制律已退役。

## 配置与数据流

`guidance_core.py` 负责配置与 20 ms 仿真周期。PN 分配在 C++ `bog::acceleration()` 中计算。视觉 `center` 直接对准方向低通后的视线，与 PN 分配分开。

| 参数 | 类别/单位 | 参考与来源 |
|---|---|---|
| methods.pn | 跟踪控制；增益无量纲 | guidance.yaml；truth 决定真值或观测输入 |
| accel_max | 控制预算 m/s² | NED 净运动加速度，不含重力；只限制 PN 参考 |
| attitude_guidance.mode | 控制选择 | pn / center / blend，默认 pn |
| blend_weight | 控制权重，无量纲 [0,1] | 默认 0.5；pn/center 有效权重为 0/1 |
| tilt_deg、position_flu_m | 观测几何；度、米 | camera_up.yaml；安装角与光心位置 |
| center_los_cutoff_hz | 视觉 center 方向低通截止频率，Hz | 默认 5，ROS 2 从 los_estimator.yaml 读取，板端从 flight-control.json 的 los_estimator 读取 |
| thrust_min/max、hover_thrust | 控制标定，无量纲 | 机体配置与会话 SDF 标定 |
| speed_max | PX4 位置控制参数 | 机体配置 |
| MPC_TILTMAX_AIR | PX4 位置控制倾角上限（°） | PX4 管理，用于位置 holding |

修改源码 YAML 后从工作区构建、source 并启动新会话，不支持运行中切换。缺失 attitude_guidance 块采用 pn/0.5；未知字段与非法类型报错。旧 command_mode/default_method/FOV/PI/solver 等字段逐项报迁移错误。

## 数学

坐标为 FRD→NED，Hamilton 四元数 wxyz。NED 净加速度为 a，g=(0,0,9.80665)，比力 s=a−g。原转换取 b3=−s/|s|，按航向构造其余轴，归一化推力为 clip(hover_thrust·|s|/g, thrust_min, thrust_max)。转换允许超过 90°；近零比力复用上一发布姿态，首次按需回退实际姿态。

令 R_pn 为转换姿态、c_B 为 camera_axes(tilt)[0]、u 为共用单位 LOS。光轴 c_N=R_pn·c_B；最短修正轴为 c_N×u，角度 atan2(|cross|,dot)。平行时不修正；反平行依次投影上一姿态 body x、body y，最后确定性坐标轴。R_center=R_delta·R_pn，绕光轴自由度继承 PN。

pn 输出基础姿态和推力。blend 对基础姿态和上述对准姿态做 SLERP，推力沿用 PN。真值 center 使用上述对准姿态和 thrust_max。

视觉 center 用观测时刻姿态和相机安装角，将测角转换为光心到目标的 NED 单位视线。按采样间隔 Δt 以权重 1−exp(−2πf_cΔt) 更新一阶低通，再将方向归一化。用控制时刻实测姿态替代 R_pn 作为对准参考，推力取 thrust_max。两个时刻使用相同的安装角。失视、坐标重置或采样中断后从首个有效观测重新初始化。方向低通不估计角速率，输出四元数的连续符号也不构成姿态变化率限制。

## 消息、状态与诊断

tracking 只发 `/fmu/in/vehicle_attitude_setpoint_v1`，q_d=wxyz，thrust_body=[0,0,−u]，OffboardControlMode 仅 attitude=true。holding 只发位置 TrajectorySetpoint，heartbeat 仅 position=true。接管前 ROS 只发布选定接口的心跳，板端 MAVLink 在授权后发送同接口预热帧。预热不提交执行历史或锁存保持点。进入 holding 后，连续 100 ms 新匹配才恢复，姿态由新鲜的实际姿态初始化。宽限内恢复沿用最后成功发布的指令作为参考。

发布顺序为心跳→控制→状态；只有成功 publish 才更新历史和 executed。ROS 发布成功不证明 PX4 接受。输入/估计器故障沿用锁存，需要人工离开 Offboard 后重入。

`/sim/guidance/constraints` 保留 PN 参考与分配诊断。视觉 center 在同一主题记录方向来源、观测时间、姿态与推力，PN 姿态和加速度分配为空。center 的 limited=false 表示主动选择最大推力。

原 acceleration_command_ned/frd、acceleration_setpoint/frd 均为 PN 参考观测，不是融合后或实际加速度。50 Hz 是仿真定时频率，不等于 DDS 接收率或界面刷新率。

## 启动与验收边界

`guidance_interface.resolved.json` 保存 interface=attitude、模式、配置/有效权重及 FD 请求。FD_FAIL_R/P 固定 0；MPC_ACC_DECOUPLE 固定启动请求 1，精确读回，无动态切换。Land/Return 独立验证，见[静态参数策略](offboard_acceleration_mapping.md)。

center 当前最大推力约 6×悬停推力，无速度/高度闭环、角度门或新增变化率限制。近 180° 修正只保证数学确定性，不保证动态安全。软融合改变推力方向，不保证 PN 加速度、保视或到达。当前验证层级以本次会话日志为准。

实现入口：[节点](../../bearing_only_guidance_sim/src/core_nodes.cpp)、[转换](../../bearing_only_guidance_core/src/math.cpp)、[配置](../../bearing_only_guidance_sim/config/guidance.yaml)。
