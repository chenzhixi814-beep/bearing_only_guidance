# Gazebo 与 PX4 坐标关系：逐条源码复核

复核日期：2026-10-18。本文对应用户提出的第 1～6 条理解，讨论当前 X500、Gazebo 与 PX4 EKF2 链路。依据是本机源码、模型和仓库保存的 PJ 布局；没有启动仿真，也没有修改仿真或 EKF 代码。

本机 PX4 HEAD 为 `605e82136daa6d30acc89af8f6f36e29c93037f3`。桥接文件存在本地修改，本文按实际工作区文件核对，不能仅凭该提交号复现全部行为。Gazebo 传感器实现补充参考官方 `gz-sim10` / `gz-sensors10` 分支；这些上游资料用于解释标准实现，不视为本机已安装二进制的逐字验证。

本文先固定符号，避免把两种 NED 混在一起：

| 符号 | 含义 |
|---|---|
| `G` | Gazebo 固定世界系，当前 world 使用 ENU：东、北、上 |
| `W` | 与 `G` 同原点、由固定换轴得到的世界 NED：北、东、下，即 `gazebo_world_ned` |
| `L` | X500 模型 / base_link 的 FLU 轴：前、左、上 |
| `B` | 对应的 FRD 机体轴：前、右、下 |
| `N` | PX4 EKF 的导航 NED；位置另使用 EKF 建立的局部投影原点 |

`R_AB` 把 B 系分量变到 A 系，即 `v_A = R_AB v_B`。在当前小范围场景，`N` 与 `W` 的北、东、地方铅垂方向可按局部近似对照；第 6 节说明该近似不能无条件推广到远程导航。

## 1. Gazebo 原始解算采用什么机体系和世界系？

**对于当前 X500 和当前 world，你的理解基本成立；需要限定“机体系约定”和“质心参考点”。**

Gazebo 的物理引擎处理由模型定义的刚体、link 坐标和惯性参数，并不要求所有模型都只能采用 FLU。当前 X500 的模型轴与 `base_link` 轴取前、左、上；当前世界轴采用东、北、上。因此读取模型世界姿态时，得到的是 `L/FLU → G/ENU` 的旋转：

```text
v_G = R_GL v_L
```

模型位姿通常是模型原点的世界位姿，不能把任意 Gazebo pose 都自动解释为整机质心位姿。当前项目的位置/速度真值发布器专门读取 `base_link`：

1. `link.WorldPose()` 读取物理 link 世界位姿。
2. 从 `Inertial` 读取该 link 的质心偏移。
3. 位置加上旋转后的偏移，速度使用该偏移点的物理速度。

所以 `/sim/truth/x500_0/state` 的位置、速度对应 **base_link 惯性参数指定的质心**。当前该偏移为零，模型与 base_link 之间也没有额外固定旋转；但这不等于显式求出了包含旋翼等所有刚体的整机总质心。

依据：[X500 模型](/home/lazzzy/Projects/PX4-Autopilot/Tools/simulation/gz/models/x500/model.sdf)、[base_link 与惯性定义](/home/lazzzy/Projects/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf)、[项目真值采样](../../bearing_only_guidance_sim/src/truth_system.cpp)。本文 PX4 文件链接指向仓库外的本机源码绝对路径。

## 2. 两种姿态真值是否在定义上相同？

**是，在当前模型轴对齐条件下，两者均表示 `B/FRD → W/世界 NED`。**

PX4 的 `GZBridge::poseInfoCallback()` 读取模型世界姿态，调用 `rotateQuaternion()`：

```text
R_WB = R_WG · R_GL · R_LB
```

其中 `R_WG` 执行 ENU → NED，`R_LB` 执行 FRD → FLU。结果发布到 `/fmu/out/vehicle_attitude_groundtruth`。

项目 `truth_system.cpp::Convert()` 对 link 世界姿态执行等价换轴，发布到 `/sim/truth/x500_0/state.pose.orientation`。

| 输出 | 姿态定义 | 分量排列 | 姿态来源 |
|---|---|---|---|
| `vehicle_attitude_groundtruth.q` | FRD → 世界 NED | `w,x,y,z` | PX4 桥接读取模型世界 pose |
| `/sim/truth/x500_0/state.pose.orientation` | FRD → 世界 NED | 具名字段 `x,y,z,w` | 项目插件读取物理 link 世界 pose |
| `vehicle_attitude.q` | FRD → EKF 导航 NED 的估计 | `w,x,y,z` | EKF 输出预测器 |

前两路定义等价不意味着消息逐样本完全相同：它们读取的对象、回调时机、时间戳生成方式及换轴常数数值精度存在区别。当前模型与 link 没有固定姿态差，所以不应人为添加安装角来对齐它们。

仓库保存的 PJ 布局使用前表第一路作为姿态真值，并从它和 `vehicle_attitude.q` 分别计算姿态角。

依据：[PJ 绑定](../../plotjuggler/IMU_Data.pj4.xml)、[PX4 poseInfoCallback / rotateQuaternion](/home/lazzzy/Projects/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp)、[项目 Convert](../../bearing_only_guidance_sim/src/truth_system.cpp)。

## 3. 姿态与速度是否与坐标原点无关？

**在两个参考系相对静止、只存在固定平移，且比较同一物理点的条件下，成立。**

一般写成：

```text
p_N = R_NW · (p_W - o_W)
```

若 `R_NW` 与原点偏移 `o_W` 都不随时间变化，则：

```text
v_N = R_NW · v_W
```

原点平移不影响姿态旋转，速度也不受固定平移影响；位置需要扣除原点偏移。如果两边轴完全同向，`R_NW = I`，速度分量就可以直接对应。

这里需要保留两个条件：

- 如果一个参考系的原点移动或坐标轴转动，位置求导还会出现原点速度和坐标轴旋转项；第 6 节的移动地方 NED 属于需要进一步处理的情况。
- 如果比较的是不同物理点，例如 IMU 与质心，即使都用同一 NED 表达，也会出现杆臂速度 `ω × r`。

当前 EKF 输出定义是机体原点的位置、速度；输出预测器会修正 `EKF2_IMU_POS_X/Y/Z` 指定的 IMU 杆臂。项目真值使用 base_link 惯性质心。当前模型惯性偏移为零、IMU 传感器无额外 pose、上述参数默认均为零，因此默认配置下参考点对应。实际会话如果改过参数，应再检查该次参数。

依据：[EKF2::PublishLocalPosition](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF2.cpp)、[输出预测器参考点修正](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/output_predictor/output_predictor.h)、[IMU 杆臂参数](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/module.yaml)。

## 4. Gazebo 换轴后的 FRD 是否与 PX4 的 FRD 一致？

**当前标准模型与默认传感器安装配置下，一致；源码给出了明确的换轴依据。**

X500 的 `imu_sensor` 位于 `base_link`，没有额外安装旋转。`GZBridge::imuCallback()` 对角速度和加速度执行 FLU → FRD：

```text
[x, y, z]_FRD = [x, -y, -z]_FLU
```

模拟磁力计也按这个方向换轴，并把 Tesla 换算成 Gauss。桥接再将数据交给 PX4 加速度计、陀螺仪及磁力计发布接口。

因此，“喂给 PX4 的模拟惯组数据采用正确的 FRD 轴”这个判断成立。但 IMU 数据决定的是输入量的机体表达轴，**不能单凭这一点确定导航系航向已与 Gazebo 世界北向对准**。后者还依赖姿态初始化和航向观测。

如果修改了传感器 pose、板级安装旋转 `SENS_BOARD_ROT` 或安装角参数，需要重新检查传感器系 → PX4 机体系的完整转换。

依据：[GZBridge::imuCallback / magnetometerCallback](/home/lazzzy/Projects/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp)、[X500 传感器安装](/home/lazzzy/Projects/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf)、[PX4 板级旋转读取](/home/lazzzy/Projects/PX4-Autopilot/src/lib/sensor_calibration/Utilities.cpp)。

## 5. 两侧 NED 是否一致，是否由 PX4 初始化决定？

**初始化很重要，但需要分别讨论位置原点、地方方向基准与估计误差；还要考虑后续观测和重置。**

当前链路没有把 Gazebo 的世界坐标和真值四元数直接复制到 EKF 初始状态。实际路径是：

```text
Gazebo 物理状态
    ├─ 模拟 IMU ── 换轴 ── 初始倾斜对准、惯性递推
    ├─ 模拟磁力计 ── 换轴 ── 航向对准 / 磁场融合
    └─ 模拟 NavSat ── GNSS 噪声模型 ── 位置、速度和全局参考建立

Gazebo 模型 pose ── 换轴 ── vehicle_attitude_groundtruth
                                      └─ 独立的真值输出
```

桥接的 IMU 回调没有使用 IMU 消息中的 orientation 来初始化 EKF。姿态真值输出也没有在上述常规 EKF 初始化路径中作为输入。

### 5.1 位置：初始世界坐标是否直接交给 PX4？初始化为零是否有问题？

**当前交给 PX4 的是模拟经纬高及速度观测，而不是 Gazebo 原始 ENU/NED 世界位置三元组。局部位置初始化接近零，本身是正常的坐标原点选择。**

具体过程为：

1. world 配置 `EARTH_WGS84`、世界原点经纬高和 ENU 方向。
2. Gazebo NavSat 系统将传感器世界位置转换为经纬高，并提供 ENU 速度。[官方 NavSat 实现](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/navsat/NavSat.cc)。
3. `GZBridge::navSatCallback()` 读取经纬高及速度，加入 GNSS 噪声，发布 `sensor_gps`。速度由北、东、上改为北、东、下。
4. EKF 使用合格观测初始化或修正全局位置；内部建立局部投影原点和高度参考。
5. `getPosition()` 用当前估计经纬高相对 EKF 参考原点计算 `x/y/z`。

`navSatCallback()` 中还有一个桥接自用的 `_pos_ref`，来自首次 NavSat 消息；它不等于 EKF 内部的局部原点。`vehicle_local_position_groundtruth` 填出的参考字段也不能用来证明 EKF 原点一致。

EKF 原点实际可由 `VehicleLocalPosition.ref_lat/ref_lon/ref_alt` 查看。其水平和高度参考分别建立，相关逻辑还受高度观测源、已建立的导航状态和重置影响。不能把消息注释中的“EKF 启动时位置”当成精确的逐时刻初始化实现。

例如，只作说明：机体初始参考点在世界 NED 中是 `(0,0,-0.24) m`，EKF 若以该点为原点，局部输出接近 `(0,0,0)` 完全合理。直接相减会留下约 `0.24 m` 的垂直基准差；这不是位置算法必然出错。这里的 `0.24 m` 是示例，不代表本轮落地后的实测高度。

如果希望与世界坐标直接相减，可以在评估端将估计位置转换到世界原点，或者把真值变到 EKF 局部原点。需要保存变换依据及初始化不确定性；不必为了绘图强行改变 EKF 的标准初始化流程。

你的假设“用同一物理参考点的正确初始世界坐标，并保持同一导航轴和后续状态定义，两路位置可采用同一原点”在数学上成立。但当前实现走的是传感器观测初始化路径，并未实施这种直接真值初始化。

依据：[world 地理参考](/home/lazzzy/Projects/PX4-Autopilot/Tools/simulation/gz/worlds/baylands.sdf)、[NavSat 桥接与噪声](/home/lazzzy/Projects/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp)、[GNSS 状态重置](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/aid_sources/gnss/gps_control.cpp)、[EKF 原点建立](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/ekf_helper.cpp)、[局部位置计算](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/estimator_interface.cpp)。

### 5.2 姿态：是否用 Gazebo 初始真值四元数初始化？

**当前没有这样做。EKF 从加速度完成初始倾斜对准，再由可用航向观测完成航向对准。**

`Ekf::initialiseFilter()` 调用 `initialiseTilt()`。它检查加速度模长和角速度，在近似静止条件下，用加速度低通值与导航系向上方向的对应关系建立初始倾斜姿态。重力观测不能提供绝对航向。

磁力计路径的 `resetMagHeading()` 使用倾斜补偿后的磁场水平分量与磁偏角求航向。当前桥接没有提供双天线 GNSS 航向：`sensor_gps.heading` 填 NaN。EKF 也有利用 GNSS 速度等进行航向估计/恢复的分支，但本次未读取正在运行的会话参数与状态，不能断言某次启动最终启用了哪一个分支。

所以应这样理解：

- `W` 的北向由 world 的地理方向与固定 ENU → NED 换轴确定。
- EKF 的目标导航方向也是地理北、东、下；它通过重力、磁场、GNSS 等观测实现对准和持续修正。
- 初始化误差、观测噪声、磁偏角或磁场配置不一致，会造成航向偏差；这些偏差不能统一当成“坐标系本来就存在一个固定安装角”。

当前 world 的磁场是一个固定 ENU 向量，例如 Baylands 的 `[6e-6, 2.3e-5, -4.2e-5] T`；EKF 可依据位置查询世界磁模型的磁偏角。这两套磁场/磁偏角定义是否在该次参数下匹配，需要另行核实，不能仅凭 IMU 轴正确便证明航向严格一致。

你的假设“若按同一约定用真值初始四元数初始化，则初始姿态可完全对齐”成立，但它只保证初始时刻；后续递推、观测、重置和模型误差仍会影响结果。若研究目标是评价 EKF 自身，常规传感器初始化产生的对准误差也是结果的一部分；直接注入真值会改变所评价的问题。

依据：[initialiseFilter / initialiseTilt](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/ekf.cpp)、[resetMagHeading / getMagDeclination](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/aid_sources/magnetometer/mag_control.cpp)、[NavSat 航向字段](/home/lazzzy/Projects/PX4-Autopilot/src/modules/simulation/gz_bridge/GZBridge.cpp)。

## 6. 当前是否考虑地球自转、曲率和移动地方 NED？

**需要分层回答：Gazebo 地理坐标转换有地球模型，当前物理/IMU 链路主要是固定笛卡尔世界，PX4 EKF 的预测则显式包含若干地球项。不能笼统地说整个仿真“都考虑了”或“都没考虑”。**

### 6.1 Gazebo 当前世界与传感器

当前 world 定义固定重力向量，例如 `default` 中为 `[0,0,-9.8] m/s²`；位置、姿态和物理速度在固定世界坐标中计算。没有在当前配置中找到使整个场景随地球自转、或使重力随飞行位置旋转的项目机制。

NavSat 使用 WGS84 地理参考将世界位置转为经纬高，所以“存在经纬高和曲率相关坐标转换”成立；这本身不表示物理引擎已经按完整旋转地球导航模型求解。

标准 Gazebo IMU 系统把物理角速度和加速度交给传感器模型，传感器再处理重力与噪声。核对的标准链路没有在静止机体陀螺中额外加入地球自转角速度。本机 `GZBridge::imuCallback()` 也只换轴并发布，没有加入地球自转项。依据：[官方 Imu 系统](https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/imu/Imu.cc)、[官方 ImuSensor](https://github.com/gazebosim/gz-sensors/blob/gz-sensors10/src/ImuSensor.cc)。

### 6.2 PX4 当前 EKF

本机 `Ekf::predictState()` 明确包含：

| 项目 | 源码行为 |
|---|---|
| 地球自转 | 根据纬度生成 `earth_rate_NED`，姿态预测的角增量中扣除其机体系投影 |
| 重力模型 | 根据纬度调用 `LatLonAlt::Wgs84::gravity()` |
| 科里奥利加速度 | 速度预测包含 `-2 × earth_rate_NED × velocity` |
| 运输角速度相关项 | 速度预测包含由 `computeAngularRateNavFrame()` 得到的项 |
| 曲率 | `LatLonAlt` 用 WGS84 曲率半径进行位移与经纬度换算 |
| 局部位置输出 | 将全局估计位置投影到固定 EKF 参考经纬度，垂向按参考高度作差 |

这说明“PX4 当前惯导解算完全忽略地球项”不成立。但这里也没有据此断言它实现了与你熟悉的某套远程导航算法逐项完全相同的机制；例如姿态预测和输出预测器的具体实现仍应分别以源码为准。

依据：[EKF 状态预测](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/ekf.cpp)、[地球自转计算](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/ekf_helper.cpp)、[曲率与运输角速度](/home/lazzzy/Projects/PX4-Autopilot/src/lib/lat_lon_alt/lat_lon_alt.cpp)、[输出预测器](/home/lazzzy/Projects/PX4-Autopilot/src/modules/ekf2/EKF/output_predictor/output_predictor.cpp)、[局部投影](/home/lazzzy/Projects/PX4-Autopilot/src/lib/geo/geo.cpp)。

### 6.3 对当前对比意味着什么？

你的远程导航理解正确：不同地理位置的地方 NED 方向不同。还需要区分三件事：固定世界 NED、沿轨迹变化的地方水平 NED，以及相对固定参考点的地图投影坐标。PX4 的局部位置输出不是把当前质心直接当原点；原点仍通过参考经纬高保存。

小范围时，地方方向变化的几何量级可用 `L/R_earth` 估计。例如 `L=100 m` 时约为 `1.6e-5 rad`，即 `0.0009°`；这只是局部水平变化的量级，不等于当前姿态估计误差。地球自转本身不随场地缩小而消失，不能仅凭飞行范围小就把它与曲率影响混为一谈。

当前可以继续用局部平面近似分析这组 PJ 曲线，优先核对位置原点、采样时间与实际航向对准。但应记录：Gazebo 模拟传感器和 EKF 所用地球项存在建模差异的可能。它对误差的实际贡献尚未测量；不能将所有残差都解释为 EKF 本身的误差，也不能声称当前链路已严格完成地球模型一致性验证。

若暂时不研究这些地球项，可在本阶段分析边界中明确采用小范围近似，保留现有 PX4 算法。本文不建议仅为了让曲线重合而直接删改 EKF 地球项。

## 本次结论与仍需实测的内容

| 用户条目 | 复核结果 |
|---|---|
| 1 | 对当前模型/world 基本成立；FLU 是模型约定，质心应精确到 base_link 惯性参考点 |
| 2 | 成立；两种姿态真值均为 FRD → 世界 NED，字段排列和采样链路不同 |
| 3 | 对固定平移、相对静止坐标系和同一物理点成立；移动/旋转坐标系或杆臂需另算 |
| 4 | 默认安装与桥接换轴支持两边 FRD 轴一致；不能由此推出绝对航向已对准 |
| 5.1 | 当前由模拟 GNSS 等观测建立 EKF 参考，不直接复制世界位置；局部零起点正常，但叠图需要统一原点 |
| 5.2 | 当前由加速度、磁力计等进行对准，没有直接真值四元数初始化；对准偏差不能随意拟合掉 |
| 6 | Gazebo 地理转换有地球模型、物理/IMU 主要为局部世界；PX4 EKF 含地球项，整条链路并非已验证一致 |

本次通过源码已能回答初始化机制，无需补充输入。仍未由本次静态检查确定的是：你实际会话的 world、传感器安装参数、航向/高度融合状态、EKF 参考原点数值，以及地球模型差异造成的误差量级。这些需要读取该次会话记录或做受控测试。
