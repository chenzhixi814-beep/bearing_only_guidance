# 独立 C++ 跟踪控制核心与 ROS 边界

核心入口在 [guidance.hpp](../../bearing_only_guidance_core/include/bearing_only_guidance_core/guidance.hpp)、
[estimator.hpp](../../bearing_only_guidance_core/include/bearing_only_guidance_core/estimator.hpp) 和
[math.hpp](../../bearing_only_guidance_core/include/bearing_only_guidance_core/math.hpp)。
ROS 适配在 [core_nodes.cpp](../../bearing_only_guidance_sim/src/core_nodes.cpp)。
核心不读时钟、不订阅消息、不发布、不做飞控时间同步；运行层必须把时间转换到同一时间域。

## 输入、有效条件和参考点

| 输入 | 字段、单位、坐标系 | 时间与有效条件 |
|---|---|---|
| Observation | alpha/beta（消息 q_alpha/q_beta），rad，C 系；valid/status/reason/run_id/epoch | stamp 为采样 ns；按原始到达顺序入队，未来观测等待 tick |
| 姿态 | Hamilton wxyz，FRD→NED；quat_reset_counter | PX4 timestamp_sample 的 µs 在适配器乘 1000；2 s 缓存，不外推，括区≤100 ms |
| 速度 | NED，m/s，机体本地估计参考点；valid、5 项 reset counters | 采样 ns；观测时刻选择过去≤100 ms 的最新速度 |
| LocalState | NED 位置 m、速度 m/s、航向 rad；position_valid/velocity_valid、xy/z/vxy/vz/heading reset counters | 采样 ns；位置保持必须使用当前≤100 ms 的有效位置与航向 |
| FlightMode | armed/offboard；操作者 intention 单独输入 | 消息 timestamp 转 ns；模式最大年龄 1.2 s；退出 Offboard 才解故障锁 |
| Estimate | NED 单位 LOS、导数 1/s，观测时刻速度；角度 rad、角速率 rad/s；三种有效位、状态、原因、run_id/epoch | stamp/receive_stamp/publish_stamp/velocity_stamp；旧估计重复发布不修改采样时刻 |
| 同步真值 | target−own 相对 NED 位置/速度、own 速度、FRD→NED 姿态；目标和本机均须有效 | 同一 Gazebo snapshot；几何由适配器转换到 typed GuidanceInput，核心无 Gazebo 类型 |

C 系安装轴以 camera_axes 的行向量表示在 FRD 内的分量：默认光轴向上，
正 tilt 向机头。观测只使用方向，不把相机到质心的偏置当作可恢复的目标距离。
真值路径使用 snapshot 的机体与目标参考点，和仅测角路径必须区分。

核心整数时间均为仿真 ns，计算时刻由 tick(now) 显式传入。
Observation.receive_stamp 由适配器在回调接收时以仿真时钟记录，Estimate.receive_stamp 保留该值；
旧离线事件未记录时为 0，不能补造接收时间。实际发布的墙钟/录包接收时间由日志与 rosbag 负责；Estimate.publish_stamp 是估计器
计算发布的仿真时间，不能冒充真实 transport latency。核心没有硬件同步能力。

## 配置单源

[load_limits](../../bearing_only_guidance_sim/scripts/guidance_core.py) 合并唯一机体标定并校验；
launch 把同一个 limits 对象写入 `guidance.resolved.yaml` 与 `core.resolved.json.guidance`。
相机安装角从同一个已解析 camera_config 转 rad；估计器 alpha/beta 来自同一次 YAML 解析。
[导出器](../../bearing_only_guidance_sim/scripts/resolved_core_config.py) 提供离线导出命令。
JSON schema_version=1，C++ 不合并 YAML、不补字段；校验版本、必需字段、有限数及 PN/推力约束。
核心 API 只接收 GuidanceConfig，已导出的 JSON 在无 ROS/Python 环境也能回放。

| 配置 | 类别/单位 | 来源与生效 |
|---|---|---|
| camera_tilt_rad | 观测，rad，C→FRD 安装关系 | camera YAML 的 tilt_deg，经会话导出；重建安装配置并新建会话 |
| alpha/beta | 观测，无量纲，(0,1] | los_estimator YAML；新建会话 |
| PN gain/closing_speed/closing_speed_gain/startup_speed/forward_accel_min | 控制，无量纲、m/s、1/s、m/s、m/s² | tracking YAML methods.pn；新建会话 |
| accel_max | 控制，NED 净加速度球形额度 m/s²，不含重力 | tracking YAML |
| hover/lower/upper thrust | 控制，归一化 [0,1] | 机体唯一标定；要求 0<min<hover<max≤1 |
| align_yaw_to_target、attitude mode/weight | 控制；航向 NED rad；混合权重无量纲 [0,1] | tracking YAML |
| target_loss_hold_timeout_s | 控制，s，最后有效 LOS 采样为参考 | tracking YAML；默认 3；null 只允许独立回放 --test-reference |
| speed_max | 兼容字段，m/s | 机体标定 |

## 计算与状态

测角逆转换构造 C 系方向 `(cosα cosβ, sinα, −cosα sinβ)`，经安装旋转及采样姿态
得到 NED 单位 LOS。估计器直接在这个三维方向上做 α–β 滤波。首帧输出方向，第二帧用
实际采样间隔差分并投影至切平面。随后预测方向 `p = normalize(u + dt * v)`，计算
残差 `r = observation - p`，用 `normalize(p + alpha * r)` 更新方向。速度先投影到
预测方向的切平面，加上 `beta * r / dt`，再投影到更新后方向的切平面。输出的
`los_ned` 无量纲，`los_rate_ned` 的单位为 1/s。

水平投影长度不超过 `1e-3` 时，仰角仍可显示，方位角及两项坐标角速率为 NaN
（JSON 为 null）。`rate_valid` 由三维导数决定。视觉制导选择跟随目标方位时，
在该区域沿用上一有效航向，首次使用当前机头航向。近乎反向的观测重新初始化。
失视、重置和超过 100 ms 的采样间隔也会使下一连续段从首帧开始。

PN 为 `N max(Vc,0) u_dot` 侧向优先分配；低速且接近不足时保留前向额度。
LOS 路径的 Vc 为观测时刻 own_velocity·u；同步真值为 −relative_velocity·u。
姿态将净加速度减重力得到 specific force，推力按 hover 标定裁剪，机体 down 指向反作用力。
保留自由落体、小叉积、反向光轴等退化分支；pn/center/blend 使用同一转换。
直接姿态跟踪绕过 PX4 位置控制器的倾角限制。center 始终请求 thrust_max，包括失视宽限期重发的指令。旧回放 JSON 可继续携带 `tilt_max_deg` 兼容字段。

`tick` 输出 preview/tracking/holding_last_command/holding/fault。
armed + Offboard 才生成飞控 setpoint；准备心跳连续 >1 s 才 ready。
TARGET_LOST、等待 LOS/角速率允许重复最后已成功发布的姿态与推力；
距最后有效 LOS 采样不超过 3 s 时继续姿态，超过后首周期切位置心跳，锁存当前位置和航向。
位置保持不输出姿态 setpoint；恢复有效 LOS、角速率及遥测后自动跟踪。
没有历史姿态指令时直接走等待/位置保持。通信超时、非法输入、reset、时间倒退立即故障。
本地保持位置无效也故障；故障锁需操作者退出 Offboard。
`published(output)` 只表示 ROS publish 没抛异常，不表示 PX4 接受或实现期望加速度。

## 回放事件与输出

[src/replay.cpp](../../bearing_only_guidance_core/src/replay.cpp) 实现 JSONL 运行层。
事件字段以 [固定输入](../../bearing_only_guidance_core/test/fixtures/guidance.events.jsonl) 为例：
attitude、velocity、observation、estimator_tick、estimate、local、mode、intention、truth、tick、published。
数学事件 los/interpolate/pn/convert 支持函数级对比。每行按到达顺序执行，tick 才推进计算；
published 的 stamp 必须匹配最近生成的输出。输入/发布/采样时间互不替代。
结果包含发送条件、心跳接口、状态、原因、分配、姿态/推力或保持位置。
JSON 不可表达的 NaN 诊断输出为 null；不得将其理解为有效零值。

ROS 保留原节点名、话题和 QoS，20 ms 为仿真控制周期；
仿真采样频率、DDS 接收频率、PlotJuggler 刷新频率不能互相替代。
预览、成功生成、成功发布、PX4 飞行响应分开验收。
测试专用 BOG_TEST_OBSERVATION_GATE=1 才订阅 `/sim/test/target_visible`；false 将持续到达的观测
转换为 TARGET_LOST，不停止估计器发布。正常启动不启用此入口。

## 导航参考系的精确定义与近似边界

本文的统一 NED 是跟踪控制核心的局部平面接口约定，不能理解为已将 PX4 全部输出严格转换到起飞点固定三轴。
PX4 的本地投影位置、当前位置导航系速度/姿态及当前适配器的实际转换范围，见
[PX4 导航坐标系核对](px4_navigation_frames.md)。该核对包含本地固件版本与上游实现差异。

离线导出必须用 `--vehicle-config` 显式指定机型 YAML；`--los-config` 可省略，省略时输出不含估计器段。导出器只序列化 loader 已校验的对象。运行时按角色读取配置，并共同检查 schema_version。
