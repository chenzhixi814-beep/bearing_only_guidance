# PX4 导航坐标系与跟踪控制核心的局部平面近似

核对日期：2026-11-09。本说明只解释接口及现有近似，不修改控制器、参数或 PX4。

## 适用版本与证据边界

本地 PX4：`/home/lazzzy/Projects/PX4-Autopilot`，HEAD 为
`605e82136daa6d30acc89af8f6f36e29c93037f3`。该 checkout 有用户改动，但本文核对的
EKF、输出预测器、经纬高和投影文件未列为修改；不能把上游 main 的实现替代本地版本。
当前实际硬件使用什么固件，还需以硬件的固件版本/构建记录确定。

“惯性导航”是估计方法的名称，不意味着 PX4 的对外导航坐标系是惯性坐标系。
NED 随地球转动，并可能随飞行器地理位置改变方向，是非惯性导航系。
不能从 local position 原点固定，推出 velocity 和 attitude 都表达在该原点的固定三轴中。

## 符号及必须区分的三种表示

- B：机体 FRD，前、右、下。
- n(t)：当前位置的当地导航 NED；北沿当地子午线、东沿纬线方向、下沿椭球法线向内。
  这是理想几何定义；实际估计受航向基准、模型近似及估计误差限制。
- n0：选定参考点（未必是起飞点）的固定方向 NED，固定于地球，而非惯性空间。
- e：ECEF，地心地固。
- p_map：PX4 相对参考经纬高输出的投影坐标，不等同于严格的 ECEF 差向量旋转到 n0。

姿态旋转矩阵 R^A_B 将 B 中分量转换为 A 中分量；其四元数对应同一方向。
本文中的“当前位置 NED 速度”是相对地球的运动速度表达在当地 NED 中，不是相对
随飞行器平移的坐标原点的相对速度（后者会造成把本机速度误认为零的歧义）。

## 1. EKF 内部和控制用输出的定义

官方说明明确：位置采用经纬高估计，导航积分采用 WGS84 椭球模型；位置误差使用
当前位置的局部 NED；对外 local position 是对全局位置的投影。
见 [官方 EKF2 位置输出说明](https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf#precisions-about-the-position-output)。

| 量 | 本地实现与定义 | 不能混淆的概念 |
|---|---|---|
| 内部位置 | `_gpos`，经纬高；`LatLonAlt` 用当前位置、曲率半径和 NED 位移推进 | 不是简单累加起飞点固定坐标 x/y/z |
| 内部速度 | `_state.vel`，IMU 处对地 NED 速度；用当前位置的曲率计算 transport rate | 不是空速，也不能仅凭 local position 的原点把它定义成 n0 分量 |
| 内部姿态 | `_state.quat_nominal`；代码用其旋转矩阵把机体系增量速度转到导航系，方向 B→N | 四元数的旋转方向应依代码及消息定义确认，不能只凭变量名 |
| 控制用姿态 | `getQuaternion()` → output predictor → `VehicleAttitude.q`，Hamilton wxyz，FRD→导航 NED | 不是直接发布融合延迟时域中的 `_state.quat_nominal` |
| 控制用速度 | `getVelocity()` → output predictor，并扣除 IMU 相对 body origin 的旋转运动速度 | 输出参考点是配置意义上的 body origin，不自动保证等于实际质心 |
| 全局位置 | `getLatLonAlt()`，output predictor 的位置经过 IMU/body origin 杆臂修正 | 发布 `VehicleGlobalPosition.alt` 使用 AMSL 高度，椭球高另有字段 |
| 本地位置 | `getPosition()`：参考点 MapProjection 得到 x/y；`z=−(alt−ref_alt)` | 不是严格的三维 ECEF 切平面坐标；也不保证 v 等于投影坐标对时间的逐分量导数 |
| 航向 | `heading = Eulerf(getQuaternion()).psi()` | 是同一估计姿态的 yaw，不是独立的起飞点方位转换结果 |

EKF 在延迟的融合时域估计状态；输出预测器使用 IMU 向当前输出时刻传播，并用延迟
EKF 结果纠正自身。因此“最原始 EKF 状态”和“跟踪控制订阅到的状态”是两层不同对象。
这种前推不等于没有延迟误差，也不等于读取时刻就是采样时刻。

### 本地源码入口

以下路径相对于本地 PX4 checkout：

| 源码 | 可核对的事实 |
|---|---|
| `src/modules/ekf2/EKF/ekf.cpp`，`predictState()` | 姿态、速度、经纬高传播及地球补偿 |
| `src/lib/lat_lon_alt/lat_lon_alt.cpp` | WGS84 曲率半径、NED 位移到经纬高、导航系 transport rate |
| `src/modules/ekf2/EKF/estimator_interface.h`，约 256 行 | getQuaternion/getVelocity 返回输出预测器结果 |
| `src/modules/ekf2/EKF/estimator_interface.cpp`，约 613 行 | getPosition 的投影及高度差定义 |
| `src/modules/ekf2/EKF/output_predictor/output_predictor.h`，约 104/114 行 | 输出 body origin 速度与位置的杆臂修正 |
| `src/modules/ekf2/EKF2.cpp`，PublishAttitude/PublishLocalPosition/PublishGlobalPosition | 消息字段具体来源 |
| `src/lib/geo/geo.cpp`，MapProjection::project | 使用常数地球半径的球面方位等距投影公式 |

`x/y` 的投影中心固定，并不意味着每个地理位置的当地北、东方向都与投影轴处处平行。
`z` 是高度差的负值：同一 AMSL 高度、不同地理位置可以有相同 z；严格固定切平面的
Down 坐标一般还包含地球曲率产生的几何差异。

### 不能把本地版本称为“完整精确球形/椭球惯导”

本地 `ekf.cpp` 的速度传播包含：

```
−2 * earth_rate_NED × velocity
−computeAngularRateNavFrame(velocity) × velocity
```

分别对应科里奥利项和导航系 transport rate 项；位置推进使用当前位置的曲率。
但该版本姿态传播显式扣除的是 earth_rate_NED，没有同时显式扣除 transport rate。
输出预测器的高频传播主要是偏置修正、姿态积分、重力及与延迟 EKF 的跟踪纠正，
也不能等同于每个高频步独立重做全部地球补偿。

核对时的上游 main 已在姿态传播中同时扣除 earth rate 和 transport rate，
见 [上游 predictState](https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/ekf2/EKF/ekf.cpp)。
本地版本对照见 [固定提交](https://github.com/PX4/PX4-Autopilot/blob/605e82136daa6d30acc89af8f6f36e29c93037f3/src/modules/ekf2/EKF/ekf.cpp)。
因此应表述为：速度/姿态接口的设计语义是导航 NED，位置有地理模型及投影；
这个版本仍有工程近似，不能宣称其所有输出构成完全精确、自洽的全球运动学表示。

## 2. 当前跟踪控制程序实际做了什么

[ROS 适配器](../../bearing_only_guidance_sim/src/core_nodes.cpp) 只做字段映射、单位时间转换、
有效性及重置计数传递，没有读取本机/参考点经纬度进行导航基底旋转。

| 路径 | 当前处理 | 几何近似/影响 |
|---|---|---|
| VehicleLocalPosition → LocalState | x/y/z、vx/vy/vz、heading 原样复制 | 没有投影雅可比转换，也没有 n(t)→n0 旋转 |
| VehicleAttitude → 两个核心 | q 的 wxyz 原样复制；按观测时间插值 | 没有 R^n0_n(t) 左乘；不区分不同时刻的导航基底 |
| 测角 → LOS | `u = R(q) R_BC u_C` | 同一时刻的 LOS 是以输入姿态所用导航系表达；代码未把它转换到独立 n0 |
| LOS 滤波与求导 | 对连续采样的导航系方位/高低角作滤波和时间导数 | 把连续样本基底看作不转，未补导航系 transport rate |
| 闭合速度替代量 | 观测时刻 `own_velocity · LOS` | 若二者确在同一时刻同一导航系，点积不需 n0 转换；它仍只是目标未知速度下的闭合速度替代量 |
| 当前速度 | 用速度模长判断 startup reserve | 模长对正交基底旋转不变，不因没有 n0 转换就自动算错 |
| PN/姿态映射 | 三维欧氏向量计算；恒定 `(0,0,9.80665)` 重力，牛顿局部运动关系 | 未建立球面/椭球导航动力学，未补科里奥利和 transport 加速度 |
| 姿态指令 → PX4 | 生成 q 直接写入 q_d | 无 n0→n(t) 输出转换；它依赖输入/输出导航系在局部时间空间范围内一致的近似 |
| 位置保持 | 在 PX4 的 x/y/z、heading 接口中锁存并原样发回 | 这是同一飞控接口的数值保持，不是在核心中重建 ECEF 目标点 |

目前代码没有保存“起飞点经纬度+固定基底旋转矩阵”的对象。
所以准确说法是：**它没有真正实现固定起飞点 NED 的严格转换，而是把收到的导航分量统一
放进一个近似不随位置/时间变化的局部 N 坐标系。**
用户提出的两个例子，在“没有额外基底转换、后续跨时刻按公共局部系处理”的意义上都成立；
但不是每个瞬时向量运算都必须转换到起飞点才正确。特别是同系点积、模长，以及同一时刻
用姿态旋转测角，不能笼统判定为错误。

仿真真值路径在 Gazebo 的固定欧氏世界内，本来就使用固定世界 NED；这种仿真通过，
不能验证沿真实曲面运动时的基底变化处理。

## 3. 如何写出严格的转换与导数

令 R^n_e(φ,λ) 为当前位置 ECEF→NED 旋转，参考点的旋转为 R^n0_e。
则 R^n0_n = R^n0_e (R^n_e)^T。

若明确选用固定参考 n0：

- 速度：v^n0 = R^n0_n v^n。
- 姿态：R^n0_B = R^n0_n R^n_B。
- 严格三维位置：p^n0 = R^n0_e (r^e − r0^e)。
- 发回导航 NED 的姿态：R^n_B,cmd = (R^n0_n)^T R^n0_B,cmd。

计算 ECEF 位置需要一致的大地基准与椭球高，不能直接把 AMSL 高度当成椭球高。
PX4 的地图投影坐标也不能直接替代上式的三维 p^n0。

同一对地向量 u 表达在 n(t) 中，其分量导数满足：

```
(d u / dt)_earth expressed in n
    = d(u^n)/dt + omega_en^n × u^n
```

其中 omega_en 是当地导航系相对地固系的转动，不是机体角速度。
因此固定地固 n0 中的 LOS 导数为：

```
d(u^n0)/dt = R^n0_n [d(u^n)/dt + omega_en^n × u^n]
```

这里讨论的是相对地球的导数；若选择惯性空间导数，还涉及地球自转，不能混用。
当前 LOS 估计器没有此补偿，也没有先把历史 LOS 都旋转到统一 n0 再滤波。

不能只增加速度旋转：姿态、LOS 历史、LOS 导数、加速度语义和输出姿态都要一致。
若继续在当前位置 NED 中做跟踪控制，也可以不引入 n0，但必须明确移动导航系导数、
滤波历史基底变换及相应动力学/控制补偿；这是一条不同的实现路线。

## 4. 对当前使用的结论

- 当前实现是局部欧氏跟踪控制；短时、小范围条件下使用平面近似，而不是严格全球跟踪控制。
- 曲率量级可用 s/R 观察；以 R≈6371 km 为球面量级，1/10/100 km 对应约
  0.009/0.09/0.9° 的局部竖直方向变化。不是高纬地区全部轴转动的通用误差上界。
- 等高度曲面与固定切平面的几何高度差约 s²/(2R)，1/10/100 km 量级为
  0.078/7.8/785 m。这不是 PX4 定位误差，也不是当前算法自动产生的实际误差。
- 允许近似到什么距离，需要依据任务的角度、加速度与位置误差预算评估；现有 SITL
  验收没有提供全球曲率误差上界。
- 本轮仅完成源码/接口语义核对和文档记录，没有修改核心、PX4 或参数，没有运行飞行验证。
