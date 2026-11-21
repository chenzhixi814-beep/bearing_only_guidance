# 核心库真机部署与 PX4 接入指南

本文面向在机载计算机上部署本核心库，并通过宿主程序与 PX4 飞控交互。核心库负责视线估计、加速度分配、姿态生成和执行状态机；宿主程序负责设备通信、调度、传感器标定、时钟同步、解锁、模式切换和失效处理。本文按真实相机观测的 LOS 模式说明接入，部署配置设为 `truth=false`。

本文中的 PX4 字段依据仓库内 `px4_msgs` 定义；接入目标飞控时须核对实际固件的消息版本与通信接口。核心库本身不包含可直接运行的真机通信程序。
## 1. 文件与调用链

| 文件 | 职责 |
| --- | --- |
| `include/bearing_only_guidance_core/math.hpp` | 无状态数学接口、配置和指令类型、姿态插值缓存 |
| `include/bearing_only_guidance_core/estimator.hpp` | 观测和估计类型、`LosEstimator` 接口 |
| `include/bearing_only_guidance_core/guidance.hpp` | 飞控状态输入、`Guidance` 状态机、发布决策 |
| `src/math.cpp` | 坐标转换、PN 分配、姿态/推力与光轴修正 |
| `src/estimator.cpp` | 时间匹配、角度滤波、丢失和重置处理 |
| `src/guidance.cpp` | 输入时效、预热、接管、保持、故障锁存 |

正常链路：相机观测 + PX4 姿态/速度 → `LosEstimator` → `Estimate` → `Guidance`（另接 PX4 局部状态和模式）→ `ControlOutput` → 适配层发布心跳/设定值 → `published()`。

所有有状态对象的方法必须串行调用。多线程调度或独立接收线程必须由宿主程序互斥。核心库不提供线程安全保证，缓存使用标准容器，也不是无动态分配的硬实时实现。

## 2. 参数和数据语义

宿主程序从唯一的部署配置来源加载参数，并显式填入核心配置结构。启动时记录完整参数快照；不要在设备驱动、配置解析器和控制循环中分别维护默认值。

| 参数/数据 | 类别 | 单位、坐标与参考点 | 配置或数据来源 | 生效方式 |
| --- | --- | --- | --- | --- |
| `PnConfig` | 控制 | 速度为米/秒，加速度为米/秒²，NED 净加速度不含重力 | 部署配置中的 PN 参数 | 加载配置并构造对象 |
| `ThrustConfig` | 控制 | 无量纲归一化推力 | 真机悬停推力标定及部署推力上下限 | 核对加载值，重建对象 |
| `truth` | 观测来源 | 真机视觉接入固定为 false | 部署配置 | 构造 `Guidance` |
| `camera_tilt` | 观测/控制几何 | 弧度，机体 FRD 安装倾角 | 真实相机安装标定 | 估计器与跟踪控制必须使用同一值 |
| 滤波 `alpha/beta` | 观测 | 无量纲，均在 (0,1] | LOS 估计器配置 | 构造 `LosEstimator` |
| `attitude_mode/blend_weight` | 控制 | `pn/center/blend`；权重 [0,1] | 部署姿态策略配置 | 构造 `Guidance` |
| `align_yaw/loss_timeout` | 控制 | 偏航策略；超时为整数纳秒 | 部署偏航与丢失策略；秒须显式转换为纳秒 | 构造 `Guidance` |
| `Observation` | 观测 | 相机角，弧度；曝光/采样时刻 | 视觉或测角设备适配器 | 每帧 `observe()` |
| `LocalState` | 观测 | NED 米、米/秒、航向弧度；位置相对 PX4 局部原点 | PX4 局部位置消息 | 每条遥测 `position()` |
| `Estimate` 角度、`Allocation`、状态字符串 | 诊断 | NED 角度/导数/参考加速度；不是实测加速度 | 核心计算 | 记录日志或显示，不据此绕过 `send` 发布 |

`PnConfig` 和 `ThrustConfig` 的标量没有类内默认值，必须全部初始化。`Guidance` 构造时复制并校验配置；修改原配置不影响已构造的实例。改参时保留原部署配置与日志，一次改变一项或一组明确耦合参数。

### 坐标、角度与时间

- 导航量统一使用 NED：X 北、Y 东、Z 向下。机体系使用 FRD：X 前、Y 右、Z 下。上游若提供 ENU/FLU 数据必须先在适配层转换。
- `Quat(w,x,y,z)` 表示 Hamilton 四元数，旋转方向为 FRD → NED。Eigen 的 `coeffs()` 内部是 xyzw，不能直接复制到 PX4 的 wxyz 数组。
- 航向为弧度，0 指北，正向朝东；视线仰角向上为正。位置保持目标相对于当前 PX4 局部原点，不是经纬度或其他定位系统的原点。
- 所有 `Time` 都是同一时间域内的整数纳秒。PX4 消息时间单位为微秒，乘以 1000 只转换单位，不能自动消除时钟偏移。视觉曝光时间、PX4 采样时间和 `tick(now)` 必须同步；不要用接收时间替代曝光时间。
- 跟踪控制相机坐标由 `camera_axes(tilt)` 的三行定义：光轴、第二轴、第三轴。方向为 `c=(cos(alpha)cos(beta), sin(alpha), -cos(alpha)sin(beta))`。图像像素必须经内参/畸变和轴向标定转换到该定义，不能直接将像素偏移或任意相机 yaw/pitch 填入。
- `bearing()` 返回 **beta、alpha**，而 `los_ned()` 的参数是 **alpha、beta**。这是现有接口顺序，调用时需显式交换。

## 3. 构建与初始化

从仓库根目录进行独立构建，产物放在源码目录之外：

```bash
cmake -S bearing_only_guidance_core -B /tmp/bog-core/build \
  -DCMAKE_INSTALL_PREFIX=/tmp/bog-core/install
cmake --build /tmp/bog-core/build -j2
ctest --test-dir /tmp/bog-core/build --output-on-failure
cmake --install /tmp/bog-core/build
```

编译需要 C++17、Eigen3、nlohmann JSON；算法库本身只链接 Eigen，但当前整个 CMake 工程仍会查找 JSON。启用现有测试时还需要 Python 解释器，测试脚本仅使用标准库。

外部程序通过安装后的 CMake 包链接：

```cmake
find_package(bearing_only_guidance_core 1 REQUIRED)
target_link_libraries(my_program PRIVATE bearing_only_guidance_core::core)
```

配置时将安装前缀加入 `CMAKE_PREFIX_PATH`。公共入口包含 `bearing_only_guidance_core/guidance.hpp` 即可递归获得其他类型。算法消费者可将自己的配置解析成 `GuidanceConfig`，无需 JSON。JSON 适配头安装于 `runtime/json_runtime.hpp`，通过 `find_package(bearing_only_guidance_core REQUIRED COMPONENTS runtime)` 和 `bearing_only_guidance_core::runtime` 使用；该适配层依赖 nlohmann JSON，其版本与本包一起演进。

以下初始化示例编译成对象文件即可核对接口，不含设备通信。参数通过宿主配置传入，不复制一组飞行默认值：

```cpp
#include <bearing_only_guidance_core/guidance.hpp>

struct GuidanceRuntime {
  bog::LosEstimator estimator;
  bog::Guidance guidance;

  GuidanceRuntime(const bog::GuidanceConfig &config,
                  double filter_alpha, double filter_beta)
      : estimator(config.camera_tilt, filter_alpha, filter_beta),
        guidance(config) {}

  // 所有输入回调也必须与此函数串行执行。
  bog::ControlOutput evaluate(bog::Time now) {
    guidance.estimate(estimator.tick(now));
    return guidance.tick(now);
  }
};
```

初始化宿主配置时逐项设置 `pn.gain`、`pn.closing_speed`、`pn.closing_speed_gain`、`pn.forward_accel_min`、`pn.startup_speed`、`pn.maximum`，以及 `thrust.hover/lower/upper`。校验约束见下节；程序启动失败应报告配置错误，不能忽略异常继续执行。

## 4. 数学接口完整用法

| 接口 | 输入及来源 | 返回与注意事项 |
| --- | --- | --- |
| `unit(Vec)` | 有限非零向量 | 单位向量；模长至少 1e-12，否则异常 |
| `unit(Quat)` | 有限非零四元数 | 单位四元数；几何接口另要求模长至少 1e-12 |
| `camera_axes(tilt)` | 有限安装倾角，弧度 | FRD → 跟踪控制相机矩阵；0 光轴向上，pi/2 向前 |
| `los_ned(alpha,beta,q,tilt)` | 相机角和曝光时刻姿态 | NED 单位 LOS；先相机转机体，再机体转导航 |
| `bearing(relative,q,tilt)` | 目标减本机的 NED 相对位置 | 相机角 `(beta,alpha)`；不负责视场或遮挡判断 |
| `yaw(q)` | FRD → NED 姿态 | 航向弧度 |
| `AttitudeBuffer::add(t,q)` | 按时间非递减的姿态 | 同时刻替换，保留最近 2 秒；倒退异常 |
| `AttitudeBuffer::at(t)` | 观测时间 | 精确匹配或两端间隔 ≤100 ms 的插值；无包围样本返回空，不外推 |
| `geometry(r,v)` | 同步 `r=target_position-own_position`，`v=target_velocity-own_velocity` | `los=r/‖r‖`，`rate=(v-los*(los·v))/‖r‖`，`closing=-los·v`；距离须 >1e-6 米 |
| `PnConfig::validate()` | 已初始化全部字段 | gain、closing_speed、closing_speed_gain、startup_speed、maximum 均正有限；forward_accel_min 在 [0,maximum] |
| `ThrustConfig::validate()` | 已初始化全部字段 | `0 < lower < hover < upper <= 1`，均有限 |
| `acceleration(geo,own_velocity,pn)` | NED 几何和本机速度 | `Allocation`；LOS 模长误差 ≤1e-6，导数径向残差 ≤`1e-3*max(1,‖rate‖)` |
| `convert_acceleration(a,heading,limits,previous,actual)` | NED **净加速度**、航向、推力标定；可选上次指令/实际姿态 | `AttitudeCommand`；内部计算比力 `a-(0,0,g)`，不能预先再扣一次重力 |
| `apply_attitude_guidance(command,optical_axis,los,mode,weight,limits,previous)` | PN 指令、机体系光轴、NED LOS、策略和权重 | 光轴修正后的指令；`center` 用推力上限，`blend` 保留 PN 推力 |

数学函数输入无效时一般抛出 `std::invalid_argument`。`convert_acceleration` 在比力模长 <0.1 米/秒²时沿用历史姿态或实际姿态；偏航轴退化时也可能需要实际姿态。使用 `Guidance` 时应始终输入新鲜实际姿态，不依赖特定工况恰好不进入回退分支。

`Allocation` 的向量都是 NED 加速度：`command` 是分配后净加速度，`unsaturated` 是未分配限幅参考，`lateral_raw/lateral` 是原始/分配后横向分量。`rate_radial` 为投影残差（1/秒），`own_speed/error` 为速率/接近速度误差（米/秒），`lateral_limit/desired/reserve/available/forward` 为加速度预算（米/秒²）。低速且速度不足时预留前向加速度，横向限幅后再分配剩余前向预算；`startup/limited` 标记启动预留与预算限幅。

`AttitudeCommand.quaternion` 为最终姿态；`pn` 为修正前姿态，`center` 在 pn 模式为空；`tilt`、`optical_error`、`correction` 均为弧度。`limited` 表示推力限幅，**不表示倾角已限制**；center 模式该标志返回 false。`degenerate` 表示比力方向退化。参考加速度并非飞行器已实现的加速度。

## 5. 视线估计器接口与数据接入

| 方法 | 何时调用 | 必须传什么 |
| --- | --- | --- |
| `LosEstimator(tilt,alpha,beta)` | 启动一次 | 安装角有限；滤波增益均为 (0,1] 内有限值，与观测角同名但不同义 |
| `attitude(stamp,q,reset_counter)` | 每条 PX4 姿态 | 采样时间、FRD → NED 四元数、`quat_reset_counter` |
| `velocity(stamp,v,valid,reset_counters)` | 每条局部速度 | 采样时间、NED 速度、速度有效性、固定顺序重置计数 |
| `observe(obs)` | 每帧相机观测，包括目标丢失帧 | 原始采样时间、alpha/beta、valid、run_id、epoch、可选 status/reason、接收时间 |
| `tick(now)` | 周期调度；可从 20 ms 周期开始核对实际延迟预算 | 同时间域当前时间；返回 `Estimate`，即使没有新图像也要继续调用并转发状态 |
| `reset(reason)` | 宿主确认数据连续性失效 | 清空缓存/滤波，下一次 tick 返回一次 RESET；不等同于重新构造所有元数据 |

`observe()` 只排队；`tick()` 消费不晚于 now 的观测。姿态必须精确匹配或有左右包围样本，速度使用不晚于观测且年龄 ≤100 ms 的最近样本，不对速度插值。姿态后端样本也必须不晚于当前 now，未来数据不会提前使用。首帧无导数，第二帧在时间间隔 ≤100 ms 时差分初始化，随后 α-β 滤波。近竖直视线（水平分量 ≤1e-3）重建导数状态。

`Observation.valid=false` 时，无 status、status=3，或 reason 为 `OUTSIDE_IMAGE/BEHIND_CAMERA` 会归类为 `TARGET_LOST`；其余无效几何归类为 `INVALID_INPUT`。有效标志为真但角度非有限也归类为无效输入。同分段已缓存的时间戳会去重；分段变化或观测时间倒退触发重置。视觉运行重启、时钟复位或目标关联发生不连续变化时，适配层应更新 run_id/epoch。

| Status 值 | 含义 | 接入处理 |
| --- | --- | --- |
| `OK=0` | 视线和导数可用 | 仍须检查 velocity_valid |
| `TARGET_LOST=1` | 上游报告目标不可见 | 原样转给跟踪控制，不伪造有效帧 |
| `WAITING_ATTITUDE=2` | 缺少姿态匹配或等待输入 | 继续送姿态与周期 tick |
| `WAITING_RATE=3` | 导数初始化/近竖直 | 继续输入连续观测 |
| `INPUT_TIMEOUT=4` | 输入超龄/无法及时匹配 | 排查采样、延迟和时钟 |
| `RESET=5` | 发生重置 | 原样转发，禁止隐藏断段 |
| `INVALID_INPUT=6` | 非有限角度或上游无效几何 | 修复上游输入 |

`Estimate.stamp` 是观测时间，`publish_stamp` 是当前估计器 tick 时间，`velocity_stamp` 是匹配速度时间，`receive_stamp` 仅供延迟诊断。不能反复修改观测 stamp 将旧帧冒充新帧。角度诊断是 NED 方位/仰角，速度单位为弧度/秒；`rate` 为单位向量导数，不是机体角速度。

## 6. 跟踪控制状态机的全部接口

| 方法 | 用法与数据来源 |
| --- | --- |
| `Guidance(config)` | 校验并复制完整配置；构造失败不能继续控制 |
| `position(LocalState)` | PX4 局部位置、速度、航向、有效标志及重置计数；任何计数变化使跟踪控制失效 |
| `mode(FlightMode)` | 飞控实际报告的 `armed/offboard`；时间倒退使跟踪控制失效 |
| `attitude(stamp,q,counter)` | 实际姿态和姿态重置计数，供初始化与回退；此缓存不同于估计器的插值缓存 |
| `intention(stamp,offboard)` | 用户请求是否仍为 Offboard；故障自动退出但用户开关未退出时不解除锁存 |
| `estimate(Estimate)` | 真机 LOS 模式的输入；保持观测/发布/速度时间和有效标志；分段变化使跟踪控制失效 |
| `truth(GuidanceInput)` | 本文的真机 LOS 接入不调用此接口；保持 `truth=false` |
| `invalidate(reason)` | 宿主发现数据断段或其他不能继续的输入错误时调用；清缓存，执行期间锁存故障 |
| `tick(now)` | 每周期计算并返回 `ControlOutput`；不发送消息，不解锁，不请求模式切换 |
| `published(output)` | 仅当前输出的设定值传输发布成功后调用；要求 send、heartbeat 和有效 interface；不代表飞控接受 |
| `locked()` | 查询故障锁存；不能据此单独判断当前是否能发布 |

`LocalState` 的 position/velocity/heading 和 `FlightMode` 的标志须显式赋值。`position_valid` 来自 `xy_valid && z_valid`；`velocity_valid` 来自 `v_xy_valid && v_z_valid`。局部位置和航向必须有限且有效，以支持偏航锁存和位置保持。

`GuidanceInput` 在真机 LOS 模式由核心构造：geo 来自观测时刻估计；`heading/velocity` 来自当前局部状态；`closing` 用观测时刻本机速度与 LOS 点积近似，未估计目标速度；`attitude` 为单位占位，`distance` 为 NaN。不要把 LOS 模式的期望接近速度当作真实目标相对速度的测量。

### 每周期发布顺序

下面是传输层伪代码，`publish_*` 由宿主实现：

```text
接收各传感器/PX4 输入（逐条保留原始采样时间）
guidance.estimate(estimator.tick(now))
o = guidance.tick(now)
若 o.heartbeat：
    按 o.interface 发布 OffboardControlMode
若 o.send：
    若 interface == attitude：校验 attitude 有值，发布姿态/推力
    若 interface == position：发布位置/偏航
    仅设定值成功交给传输层后：guidance.published(o)
记录状态、原始采样/接收/控制时间、发布结果和参数快照
```

`attitude/input/allocation` 有值不等于要执行，预览也可能计算它们。`send` 决定设定值发布，`heartbeat` 决定心跳；故障时不能自行续发旧心跳或设定值。宿主发布异常应记录且不调用 `published()`；若确认无法继续，应进入自己的停止/失效处理，而不是反复确认失败发布。进程退出后的模式回退由 PX4 已配置的失效保护处理。

### 状态、时效与恢复

- `preview`：等待输入或未接管，可能只有心跳和预览指令。
- `ready` 标志：有效心跳预热严格超过 1 秒；不表示飞控已接受 Offboard。用户通过已有模式切换流程接管，核心不会主动解锁。
- `engaged`：选中的飞控报告同时 armed/offboard；即使该报告随后被判超龄，该标志也可能为真。
- `tracking`：接管后生成新的姿态/推力设定值。
- `holding_last_command`：仅 LOS 模式，在目标暂不可用、已有已发布指令且最后有效观测未超 `loss_timeout` 时重复该指令；**不是悬停指令**，原推力和姿态可能继续加速。重复发布不延长有效观测时限。
- `holding`：目标等待状态下转入位置保持，首次锁存位置和航向，后续不跟随本机更新目标。局部位置须新鲜有效。
- `fault`：控制故障；已建立执行时可锁存。手动退出 Offboard，并让实际模式和用户意图均报告退出后，补齐新鲜输入，再预热与重入。不能靠自动回退的模式报告清除用户仍要求 Offboard 的锁存。

| 检查 | 当前实现阈值或行为 |
| --- | --- |
| 公共 `age` | 100 ms：LOS 观测、估计器发布、当前局部状态、匹配速度、实际姿态等按各分支检查 |
| 姿态插值 | 两端间隔 ≤100 ms，不外推；缓存保留 2 秒 |
| 跟踪控制 tick 间隔 | >0.5 秒使跟踪控制失效；时钟倒退也失效 |
| 控制发布确认间隔 | 已有确认后超过 100 ms 视为故障 |
| 模式报告 | 超过 1.2 秒视为陈旧 |
| 目标丢失宽限 | 从最后有效 LOS 采样时刻计算，不从接收或重复发布时间计算 |

LOS 估计器的 RESET、INPUT_TIMEOUT、INVALID_INPUT 是故障路径，不属于可重复旧指令的普通丢失；TARGET_LOST、WAITING_ATTITUDE、无有效 LOS 或导数未就绪等才进入等待逻辑。即使在丢失宽限内，估计器仍须持续发布新鲜状态且当前局部状态须新鲜。调度频率、相机采样频率、遥测实收频率和界面刷新频率须分别记录。

## 7. 真机宿主与 PX4 的数据映射

宿主程序需先建立与目标 PX4 的通信链路，再将收到的字段映射为核心类型。下面按 PX4 消息类型列出输入，不绑定 ROS 主题路径；可使用目标固件支持且能传输这些字段的通信方式。若采用 ROS 2/DDS，主题版本、消息定义和 QoS 必须与目标固件兼容。不能用不含相应信息的遥测字段猜测重置计数或用户意图。

| 输入来源 | PX4 字段或设备数据 | 核心调用 |
| --- | --- | --- |
| `VehicleAttitude` | timestamp_sample、q[0..3]、quat_reset_counter | 同时送 `estimator.attitude()` 和 `guidance.attitude()` |
| `VehicleLocalPosition` | timestamp_sample、vx/vy/vz、速度有效位、重置计数 | `estimator.velocity()` |
| 同上 | x/y/z、vx/vy/vz、heading、位置和速度有效位 | `guidance.position()` |
| `VehicleControlMode` | timestamp、flag_armed、flag_control_offboard_enabled | `guidance.mode()` |
| `VehicleStatus` | timestamp、nav_state_user_intention | 与 NAVIGATION_STATE_OFFBOARD 比较后送 `guidance.intention()` |
| 相机/测角设备 | 曝光时间、标定后的 alpha/beta、目标有效性、状态原因、连续性标识 | 构造 `Observation` 后调用 `estimator.observe()` |
| 核心估计器 | `estimator.tick(now)` 的返回值 | 直接送 `guidance.estimate()`，保留全部时间和有效标志 |

局部重置计数向量固定为 `{xy_reset_counter,z_reset_counter,vxy_reset_counter,vz_reset_counter,heading_reset_counter}`。姿态、局部状态使用采样时间，模式使用报告时间；均先转换到核心时间域。`receive_stamp` 使用同一时间域的接收时间，仅用于诊断。

### 输出到 PX4

下表是宿主发送适配器应构造的消息内容。具体传输端点和消息版本由目标固件决定，不能仅因类型同名就认为其版本兼容。

| 条件 | PX4 消息 | 填充方法 |
| --- | --- | --- |
| `heartbeat=true` | `OffboardControlMode` | timestamp 转为 PX4 接口所需的微秒时间域；仅选中对应 attitude 或 position 标志，其余控制标志保持 false |
| `send && interface==attitude` | `VehicleAttitudeSetpoint` | q_d 为最终 wxyz；thrust_body 为 `(0,0,-thrust)`；yaw_sp_move_rate=0 |
| `send && interface==position` | `TrajectorySetpoint` | position 为 NED 米，yaw 为弧度；velocity/acceleration/jerk 和 yawspeed 设 NaN，表示未提供 |

消息每次全新初始化，避免残留其他 Offboard 优先级标志或设定值。推力负 Z 符号对应多旋翼 FRD 约定，归一化推力不是牛顿。发送成功后调用 `published(o)` 仅确认宿主传输发布，不代表飞控已接收、接受或实际执行；这些结果需通过飞控状态和日志独立验证。

核心不发送 `VehicleCommand`，不负责解锁、起飞或切换 Offboard。宿主需要接入既有的人工控制和模式切换流程，并在目标固件上核对心跳预热、模式接受与失效保护行为；`ready=true` 不能代替飞控反馈。

### 实机接入边界

1. 宿主选定统一时间域，建立相机曝光时钟、PX4 时钟和控制调度时钟之间的映射。对输出时间戳按所用传输接口要求转换；单纯乘除 1000 不能完成时钟同步。
2. 核心限制 PN 加速度模长和归一化推力，**没有速度或倾角上限控制接口**。不能假定 PX4 位置控制器的速度/倾角参数会限制姿态 Offboard 指令；需针对目标固件、控制路径和机型落实所需约束及保护。
3. `center` 使用配置推力上限；`blend` 旋转姿态但保留 PN 推力，因此修正后的实际加速度通常不同于 PN 参考。核心不补偿这种差异，不包含避障、地理围栏、目标距离终止或到达判定。
4. 悬停推力及上下限必须依据真实机型、电源和载荷标定。时间阈值是代码常量，设备曝光/传输延迟超过预算时需分析并验证，不能通过修改观测时间戳掩盖超时。
5. 真机部署应显式设置有限、正数的 `loss_timeout`。C++ 配置允许 nullopt 关闭此超时，宿主需在加载部署配置时拒绝这种设置，避免目标丢失后无限重复旧指令。

## 8. 启动、配置生效与实机验证

宿主启动顺序：

1. 加载唯一部署配置，校验全部参数、相机标定和机型推力标定；记录代码/固件版本及完整配置快照。
2. 构造 `LosEstimator` 和 `Guidance`，建立 PX4 与相机通信，启用时间映射和串行输入处理。
3. 接收连续的姿态、局部状态、实际模式、用户意图和图像观测；核对坐标、有效位、重置计数和数据年龄。
4. 周期运行估计器和跟踪控制，按输出发布心跳及设定值，成功发送设定值后确认。记录计算耗时、调度抖动和发送结果。
5. 通过实际飞控状态确认模式接受和执行状态；人工退出、输入故障及通信中断按既定恢复流程处理。

配置对象不热更新。改参后重新构造对象，在未执行控制的状态下重新预热；不要在飞行中随意替换对象并丢弃状态。核对部署文件、宿主打印的加载值与飞控实际参数一致，不能只检查源码或配置模板。

| 验证层级 | 应记录的证据 |
| --- | --- |
| 构建与接口 | 目标平台编译/链接结果、安装库及头文件版本、参数约束检查结果 |
| 设备数据接入 | 消息版本、通信配置、采样与接收频率、时钟偏移、曝光到控制延迟、坐标符号 |
| 未解锁联调 | 心跳和预览输出；注入目标丢失、发送失败、时间倒退、估计器重置，核对故障锁存与恢复 |
| 实机闭环 | 同工况记录首次接近最短距离、是否失视、推力和倾角是否饱和、实际模式回退与人工接管结果 |

每次调参保留可恢复的配置基线，使用一致工况和评价指标。日志应包含采样、接收、估计发布、控制和传输确认时间，以及 `state/reason`、有效标志、`Allocation` 和 `AttitudeCommand`；统一归档参数快照和飞控日志。构建通过、心跳成功或进入 Offboard 均不等同于实机闭环验收。

## 9. 无 ROS 2 宿主程序：从设备输入到控制输出

本节将前面的接口组合成一个完整运行结构。这里的“宿主”是链接本核心库的普通 C++ 程序，通常运行在机载计算机上；不要求 ROS 2。当前仿真的对应实现是
[core_nodes.cpp](../bearing_only_guidance_sim/src/core_nodes.cpp)，其中订阅回调、ROS timer 和 publisher 分别承担下面的输入适配、周期调度和输出适配工作。

以下为 **C++ 风格伪代码，不可直接编译或用于飞行**。`CameraDriver`、`Px4Link`、`ClockMapping`、配置读取和日志函数都是需要按设备实现的宿主接口，不是核心库已有的类。示例不预设通信协议；应先核对目标 PX4 固件及所选接口是否提供第 7 节所需的全部字段，并支持姿态/推力、位置保持和 Offboard 心跳语义。换用其他协议不等于可以直接照搬 ROS 消息字段；缺少采样时间、重置计数或操作者意图时，应解决接口缺口，不能填造数据。

### 9.1 程序边界框图

```mermaid
flowchart TB
    Camera[相机驱动：图像和曝光时间] --> Vision[视觉处理：目标关联、标定、C 系视线角]
    Vision --> Queue[有界输入事件队列：保留到达顺序]
    PX4[PX4 飞控] --> RX[飞控接收适配：解码状态和原始时间]
    RX --> Queue
    Clock[时钟映射：设备时间映射到宿主单调时间] --> Adapt
    Config[唯一部署配置及标定] --> Core
    Queue --> Adapt[输入适配：坐标、单位、有效位、连续性]
    subgraph Host[宿主中的单线程控制循环]
        Adapt --> Est[LosEstimator：匹配、滤波]
        Adapt --> Guide[Guidance：当前状态、模式、意图]
        Est -->|每周期转交 Estimate| Guide
        Core[启动时构造核心对象] --> Est
        Core --> Guide
        Guide --> Decision[ControlOutput：heartbeat、send、interface]
        Decision --> TX[输出适配：编码、按顺序发送]
        TX -->|本周期设定值成功交给传输层| Ack[Guidance.published]
        Decision --> Log[日志：时间、状态、指令和配置快照]
        TX --> Log
    end
    TX --> PX4
    PX4 --> Motors[电机及机体运动]
    Motors --> Camera
```

宿主不需要再复制一套 PN 或失视状态机。正常失视及位置保持由核心决定；宿主负责通信、时间映射、传输故障和进程生命周期。PX4 的实际状态反馈才能说明是否接管，`published()` 不是飞控确认。

### 9.2 配置和时间：先确定输入的含义

以下是宿主需要加载或建立的关系，不新增第二套算法默认值。

| 项目 | 类别、单位与参考点 | 唯一来源 | 生效步骤 |
| --- | --- | --- | --- |
| `GuidanceConfig` | 控制；NED/FRD、m、m/s、m/s²、rad、归一化推力 | 部署配置，字段见第 2～4 节 | 校验并构造 `Guidance`；修改后停控重建 |
| `camera_tilt/filter_alpha/filter_beta` | 观测；rad、无量纲；相机安装相对机体 FRD | 同一部署配置和相机标定 | 安装角同时用于两核心对象；滤波增益用于估计器 |
| 相机内参与轴向 | 观测；像素转换为本库 C 系 alpha/beta，参考相机光心 | 相机标定 | 视觉输入适配时转换；不把像素偏移直接当角度 |
| 时钟映射 | 观测/调度；统一整数 ns，参考宿主单调时间原点 | 设备同步及偏移/漂移估计 | 映射就绪才开始调用核心；映射不连续时退出本次运行 |
| 控制周期 | 调度；ns，宿主单调时间 | 宿主部署配置 | 建立周期任务；可从 20 ms 开始验证，不代表设备采样率 |
| 日志/UI 更新周期 | 显示；墙钟时间 | 宿主日志/界面配置 | 独立配置，不驱动核心计算 |

示例选择宿主单调时钟作为核心时间域。相机曝光时钟和 PX4 时钟分别映射到该时间域；这需要实测同步关系，而不是在每条消息上用“接收时间减采样时间”临时替换。输出时间戳再按目标通信接口要求转换。

```text
相机曝光时间 ── camera_to_host() ─┐
PX4 采样/报告时间 ─ px4_to_host() ├─ 同一单调时间域，整数 ns
控制循环 host_monotonic_ns() ────┘

receive_stamp = 宿主实际接收时刻，仅作诊断
Observation.stamp = 映射后的曝光时刻，不因处理或重发而更新
LocalState.stamp = 映射后的飞控采样时刻
FlightMode.stamp / intention 时间 = 映射后的对应报告时刻
```

### 9.3 初始化与线程组织

最小可靠结构是“接收线程只入队，一个控制线程独占核心”。如果设备 API 支持非阻塞轮询，也可以全部放在一个线程中。不要从设备回调直接并发调用核心。

```cpp
int main() {
    auto deployment = load_deployment_config("deployment.yaml");
    // 完整填写所有 PnConfig / ThrustConfig 字段；不复制另一套默认值。
    bog::GuidanceConfig cfg = make_guidance_config(deployment);
    cfg.truth = false;
    require(cfg.loss_timeout.has_value() && *cfg.loss_timeout > 0);
    cfg.validate();
    validate_camera_and_filter_config(deployment);

    CameraDriver camera(deployment.camera);
    Px4Link px4(deployment.transport);
    ClockMapping clocks(deployment.clock);
    BoundedEventQueue queue(deployment.queue_capacity);
    Logger log(deployment.log_directory);

    camera.open();
    px4.open();
    verify_required_px4_fields_and_output_capabilities(px4);
    establish_clock_mapping(camera, px4, clocks);
    log.write_versions_calibration_and_config(deployment);

    bog::LosEstimator estimator(cfg.camera_tilt,
                               deployment.filter_alpha,
                               deployment.filter_beta);
    bog::Guidance guidance(cfg);

    // 回调只记录原始数据和宿主接收时刻；push 失败须留下故障标记。
    start_receiver_threads(camera, px4, [&](RawEvent event) {
        event.receive_ns = host_monotonic_ns();
        if (!queue.try_push(event))
            queue.mark_overflow();
    });

    run_control_loop(queue, clocks, estimator, guidance, px4, log,
                     deployment.control_period_ns);
    // 包括异常路径：停止接收、通知/唤醒线程、join，然后关闭设备和日志。
    // 实际实现使用 RAII，保证构造失败和异常退出也能释放资源。
    stop_and_join_receivers();
    camera.close();
    px4.close();
    log.close();
}
```

队列应有容量限制，控制线程每周期只处理开始时已排队的一批事件，避免接收持续增长使控制周期饥饿。溢出意味着无法保证输入连续性，应进入明确故障路径；不能静默丢掉 reset、模式或意图消息。日志也应有界且不阻塞控制线程，磁盘写入可由单独线程处理。

### 9.4 输入事件如何变成核心调用

以下 `adapt_*` 函数按第 7 节映射字段；它们需要检查字段完整性、坐标、时间映射和数值。不要把无效状态强制改成有效状态。

```cpp
void consume_event(RawEvent raw) {
    switch (raw.kind) {
    case CameraObservation: {
        // 图像检测/跟踪可在视觉线程完成；此处拿到带曝光时间的结果。
        bog::Observation obs;
        obs.stamp = clocks.camera_to_host(raw.exposure_time);
        obs.receive_stamp = raw.receive_ns;
        obs.run_id = raw.vision_run_id;
        obs.epoch = raw.association_epoch;
        if (raw.target_visible) {
            auto angles = calibrated_pixels_to_core_angles(raw, calibration);
            obs.alpha = angles.alpha;  // rad，本库 C 系，不是像素或任意 yaw
            obs.beta = angles.beta;
            obs.valid = true;
            obs.status = std::nullopt;
            obs.reason = "VALID";
        } else {
            obs.alpha = obs.beta = bog::nan();
            obs.valid = false;
            obs.status = 3;  // Observation 的上游丢失编码；不是 Estimate Status
            obs.reason = "OUTSIDE_IMAGE";
        }
        // 此分支表示正常目标丢失；标定/解码错误应另报无效输入或故障。
        estimator.observe(obs);
        break;
    }
    case Px4Attitude: {
        auto t = clocks.px4_to_host(raw.timestamp_sample);
        auto q = adapt_frd_to_ned_quaternion_wxyz(raw);
        estimator.attitude(t, q, raw.quat_reset_counter);
        guidance.attitude(t, q, raw.quat_reset_counter);
        break;
    }
    case Px4LocalState: {
        bog::LocalState s = adapt_local_state(raw, clocks);
        // s 包含 stamp、position、velocity、heading 及两个 valid。
        // resets 固定为 {xy,z,vxy,vz,heading}，不填造计数。
        estimator.velocity(s.stamp, s.velocity, s.velocity_valid, s.resets);
        guidance.position(s);
        break;
    }
    case Px4ControlMode:
        guidance.mode({clocks.px4_to_host(raw.report_time),
                       raw.actual_armed, raw.actual_offboard});
        break;
    case Px4UserIntention:
        guidance.intention(clocks.px4_to_host(raw.report_time),
                           raw.user_requests_offboard);
        break;
    case Discontinuity:
        // 如视觉重启、目标关联切换：更新 run_id/epoch 后进入新分段。
        // 已确认不可继续的通信/时间错误由宿主故障路径统一处理。
        estimator.reset(raw.reason);
        guidance.invalidate(raw.reason);
        break;
    }
}
```

实际模式和用户意图来自不同含义的数据：飞控自动回退不代表操作者已退出 Offboard。不能用 `actual_offboard` 同时填两者。设备时间倒退也不能通过排序或改写时间戳掩盖；保留每个流的原始到达顺序，交给核心检查，并由宿主处理同步失效。

### 9.5 周期循环与发送顺序

每个周期先消费已到达输入，再运行估计器和跟踪控制。目标丢失、没有新图像时也继续 tick，不缓存一个“永远有效”的 Estimate。

```mermaid
flowchart TD
    Wait[等待下一个单调时钟截止时间] --> Check{通信、时钟、队列健康?}
    Check -->|否| Stop[记录故障并停止本次发送循环]
    Check -->|是| Events[消费本周期开始时已排队的事件]
    Events --> Est[estimator.tick now]
    Est --> Feed[guidance.estimate 完整估计结果]
    Feed --> Tick[guidance.tick now]
    Tick --> HB{heartbeat?}
    HB -->|是| SendHB[按 interface 发送本周期心跳]
    HB -->|否| SP
    SendHB --> HBOK{传输成功?}
    HBOK -->|否| Stop
    HBOK -->|是| SP{send?}
    SP -->|否| Log[记录结果并推进截止时间]
    SP -->|是| SendSP[发送本周期姿态或位置设定值]
    SendSP --> SPOK{传输成功?}
    SPOK -->|否| Stop
    SPOK -->|是| Ack[guidance.published 本周期输出]
    Ack --> Log
    Log --> Wait
```

```cpp
void run_control_loop(...) {
    auto deadline = host_monotonic_ns();
    while (!stop_requested()) {
        sleep_until_monotonic(deadline);
        try {
            require(clocks.ready_and_continuous());
            require(px4.transport_healthy());
            require(!queue.overflowed());
            require(within_host_scheduling_budget(deadline));

            auto batch = queue.take_current_batch();
            for (const auto& event : batch)
                consume_event(event);  // 此线程独占两个核心对象

            bog::Time now = host_monotonic_ns();
            auto estimate = estimator.tick(now);
            guidance.estimate(estimate);
            auto output = guidance.tick(now);

            // 这里使用有界、非阻塞或严格限时的传输调用。
            // 成功 = 本周期消息已交给有效传输层；不代表飞控已接受。
            if (output.heartbeat) {
                require(output.interface != bog::Interface::none);
                require(px4.send_heartbeat(
                    encode_heartbeat(output, clocks)));
            }
            if (output.send) {
                require(output.heartbeat);
                bool sent = false;
                if (output.interface == bog::Interface::attitude) {
                    require(output.attitude.has_value());
                    sent = px4.send_attitude(
                        encode_attitude(output, clocks));
                } else if (output.interface == bog::Interface::position) {
                    sent = px4.send_position(
                        encode_position(output, clocks));
                } else {
                    throw HostError("send without a valid interface");
                }
                require(sent);
                guidance.published(output);  // 只确认刚生成且成功发送的输出
            }
            log.enqueue(estimate, output, transport_result(), timing_stats());
        } catch (const std::exception& error) {
            guidance.invalidate(error.what());
            log.enqueue_fault(error.what());
            // 本例采用最简单的宿主故障策略：结束本次控制运行。
            // 不续发旧心跳/旧设定值，不伪造 published 确认。
            break;
        }
        deadline = next_future_deadline(deadline, period_ns,
                                        host_monotonic_ns());
        // 保持绝对周期；错过的周期不密集补发，并记录 missed-deadline。
    }
}
```

`require()` 在本节表示失败时抛出带原因的宿主异常；并非现有核心 API。`next_future_deadline()` 沿原周期网格前进，跳过已错过的周期。控制循环不能被视觉推理、串口阻塞写入或磁盘日志无限拖住。宿主预算需要通过目标设备测量确定；核心已有的 100 ms 输入/发布时效及 0.5 s tick 间隔检查仍保留，不能拿它们代替正常调度预算。

异步发送接口需要额外明确成功语义：仅将消息放入可能无限积压的应用队列，不足以说明传输有效。本例假定适配器有容量和延迟约束，能在当前周期给出发送结果；不要在下一周期收到旧发送完成回调后，拿旧 output 调用 `published()`。无法满足此契约时，应先设计并验证传输确认流程，再接入控制。

### 9.6 输出编码应写什么

`encode_*` 负责第 7 节所列的数据映射，以下是逻辑字段而非某个协议的通用报文。实际编码、目标系统标识、消息版本和时间戳要求由选定接口确定。

```text
encode_heartbeat(output):
    全新构造消息，转换 output.stamp 到目标接口时间域
    仅启用 output.interface 对应的 attitude 或 position
    其他控制接口标志为 false

encode_attitude(output):
    c = output.attitude
    q_d = [c.quaternion.w, c.quaternion.x,
           c.quaternion.y, c.quaternion.z]    # FRD → NED
    thrust_body = [0, 0, -c.thrust]           # 归一化，非牛顿
    yaw_sp_move_rate = 0
    使用本周期时间戳；按目标接口检查数值及控制字段

encode_position(output):
    position = output.position               # PX4 局部原点的 NED 米
    yaw = output.heading                     # rad
    velocity / acceleration / jerk / yawspeed = 未提供
    对当前 ROS/PX4 消息以 NaN 表示未提供；其他协议按其规则编码
```

不要因为 `output.attitude` 有值就发送，它也可能只是预览；发送条件只看 `send`、`heartbeat` 和 `interface`。位置保持时切换心跳接口并发送位置目标，不能同时后台续发姿态控制。正常失视宽限由核心返回 `holding_last_command`，宿主按当前输出发送；这与宿主在通信故障后自行缓存重发旧消息是两回事。

### 9.7 运行、故障和验收

宿主正常运行顺序是“连接与同步 → 核心预览及心跳预热 → 人工解锁/起飞/切 Offboard → 实际模式反馈 → 跟踪”。本示例不发送解锁或切模式命令。`ready` 只表示本地预热达标，不能让宿主自行假定接管成功。

普通目标丢失时继续送无效观测和新鲜遥测，由核心执行宽限或位置保持。核心报告 fault 时照其发布决策执行，不在外层补发消息；操作者退出 Offboard、实际模式和意图均退出且输入恢复后，按第 6 节重新预热。宿主级传输失败、时钟映射不连续、队列溢出或异常则结束本例运行，停止心跳和设定值，依赖已经配置并验证的 PX4 失效保护处理通信退出。不能把停止发送理解为飞机立即悬停。重新启动前应确认飞机实际模式和操作者状态，再重新同步，不能通过重建核心绕过故障锁存继续接管。

实现完成后的最小核对清单：

| 层级 | 检查内容与证据 |
| --- | --- |
| 离线输入适配 | 用已知姿态和视线方向核对符号、角度顺序、wxyz；核对单位和字段完整性 |
| 时间与频率 | 分别记录曝光、遥测采样、实收、估计/控制调度、发送和 UI 频率；检查同步误差与延迟预算 |
| 未解锁联调 | 记录完整加载配置及标定、输入有效位、预热状态和编码输出；测试失视、断流、reset、发送失败 |
| 飞控接管 | 用实际 armed/offboard 和飞控日志确认接口接受；宿主发送成功不等于接管成功 |
| 飞行闭环 | 同工况记录首次接近最短距离、失视、推力限幅、实际倾角及模式回退；注明仿真或真机、算法版本与参数快照 |

本节提供宿主结构和调用契约，没有新增设备驱动、通信后端或可执行真机程序。当前仿真中需要阅读的具体对应点是：`EstimatorNode` 的输入回调与 `cycle()`、`GuidanceNode` 的输入回调与 `cycle()`；它们分别演示了本节的观测适配、周期计算和 PX4 输出映射。
