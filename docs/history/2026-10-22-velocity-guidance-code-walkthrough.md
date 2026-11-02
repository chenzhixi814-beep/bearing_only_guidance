> 历史文档：用于追溯旧实现，当前运行与配置请从[总入口](../README.md)查阅。

# 速度制导节点配置与算法逐步讲解

> 2026-10-31 注：`velocity_los`/`velocity_guidance.py` 已移除；本文仅作为旧实现的历史参考。当前入口为 `guidance_node.py`，方法为五种加速度制导。

日期：2026-10-22。本文以 `class VelocityGuidance(Node)` 为入口，解释当时实现、Python 语法、输入检查、坐标变换和人工 Offboard 接管流程。本文是源码阅读材料，不代表新增算法或飞行验收。

源码入口：

- velocity_guidance.py（历史引用 `../../bearing_only_guidance_sim/scripts/velocity_guidance.py`：当前仓库不存在）：ROS 节点、输入缓存、制导计算与接管条件。
- [guidance_math.py](../../bearing_only_guidance_sim/scripts/guidance_math.py)：视线几何、四元数旋转与姿态插值。
- [sitl.launch.py](../../bearing_only_guidance_sim/launch/sitl.launch.py)：启动开关和速率参数传入。
- [坐标系约定](../design/coordinate_frames.md)：项目坐标与角度定义。

## 1. 整体结构与制导律

代码分为三个部分：

```text
VelocityGuidance：ROS 节点，负责接收、定时、发布
        ↓
Guidance：缓存输入、检查条件、计算制导指令
        ↓
guidance_math：视线坐标转换、四元数旋转、姿态插值
```

当前制导律是：将目标视线转换到 NED 坐标系，再乘以指定速率，作为 PX4 的期望速度。

$$
\mathbf v_{\mathrm{cmd}}^{N}=V_{\mathrm{guidance}}\mathbf l^{N}
$$

其中 $\mathbf l^N$ 是指向目标的单位向量。节点还包含输入有效性检查和人工 Offboard 接管逻辑。

## 2. 从 `class VelocityGuidance(Node)` 开始

```python
class VelocityGuidance(Node):
```

- `class`：定义 Python 类。
- `VelocityGuidance`：类名。
- `(Node)`：继承 ROS 2 的 `Node` 类。
- `:`：后面的缩进内容属于这个类。

继承后可以使用父类提供的方法：

```python
self.create_publisher(...)
self.create_subscription(...)
self.create_timer(...)
self.get_clock()
self.get_logger()
```

三个名称需要区分：

| 名称 | 含义 |
|---|---|
| `VelocityGuidance` | Python 类名 |
| `velocity_guidance` | ROS 图中的节点名 |
| `Guidance` | 普通 Python 算法类，不是 ROS 节点 |

构造函数：

```python
def __init__(self, speed):
```

执行 `node = VelocityGuidance(5.0)` 时，Python 创建对象，并调用其初始化方法。

- `def`：定义函数。
- `__init__`：对象初始化时自动调用的方法。
- `self`：当前对象本身。
- `speed`：外部传入的期望速率，单位 m/s。

例如 `self.guidance = Guidance(speed)`，表示给当前节点对象创建一个成员 `guidance`，保存算法对象。

## 3. 初始化 ROS 节点和仿真时钟

```python
super().__init__(
    'velocity_guidance',
    parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)
    ]
)
```

`super()` 用于访问父类实现，这里调用父类 `Node` 的初始化方法。字符串 `'velocity_guidance'` 是节点名，可以通过以下命令查看：

```bash
ros2 node info /velocity_guidance
```

`rclpy.parameter.Parameter('use_sim_time', value=True)` 构造一个名称为 `use_sim_time`、值为 `True` 的参数。外层方括号构造列表，因为 `parameter_overrides` 接收一组参数覆盖值。

当前代码把 `use_sim_time` 的初始化覆盖值设为 `True`，因此节点使用 `/clock` 的仿真时间。这影响：

1. `self.get_clock().now()` 读取仿真时间。
2. 默认使用该节点时钟的定时器也按仿真时间运行。

因此，50 Hz 是每仿真秒约执行 50 次。仿真暂停时，定时器不会继续按墙钟时间正常推进。

## 4. 创建算法对象及速度配置

```python
self.guidance = Guidance(speed)
```

算法对象负责保存测角、姿态、速度有效性和模式，检查数据时间，计算视线，并判断是否生成心跳和轨迹。速度保存在 `self.guidance.speed`。

启动示例：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  enable_guidance:=true \
  guidance_speed:=5.0
```

启动文件将 `guidance_speed` 作为脚本的 `--speed` 参数传入，最终进入 `VelocityGuidance(speed)` 和 `Guidance(speed)`。

当前速度不是通过 `declare_parameter()` 声明的 ROS 动态参数，不能直接通过 `ros2 param set ... speed ...` 修改。

## 5. 创建发布器

```python
self.outputs = [
    self.create_publisher(kind, topic, 10)
    for kind, topic in (
        (GuidanceStatus, '/sim/guidance/status'),
        (OffboardControlMode, '/fmu/in/offboard_control_mode'),
        (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
        (Vector3Stamped, '/sim/guidance/los_ned')
    )
]
```

这是列表推导式，等价于：

```python
self.outputs = []
for kind, topic in (
    (GuidanceStatus, '/sim/guidance/status'),
    (OffboardControlMode, '/fmu/in/offboard_control_mode'),
    (TrajectorySetpoint, '/fmu/in/trajectory_setpoint'),
    (Vector3Stamped, '/sim/guidance/los_ned')
):
    publisher = self.create_publisher(kind, topic, 10)
    self.outputs.append(publisher)
```

`for kind, topic in ...` 将每个二元组解包为消息类型和话题名称。`create_publisher()` 的三个参数分别是消息类型、话题、QoS 历史深度。这里的 `10` 不是发布频率。

| 顺序 | 话题 | 内容 |
|---|---|---|
| 0 | `/sim/guidance/status` | 就绪、接管、输入年龄及原因 |
| 1 | `/fmu/in/offboard_control_mode` | Offboard 心跳和控制类型 |
| 2 | `/fmu/in/trajectory_setpoint` | 实际发给 PX4 的轨迹指令 |
| 3 | `/sim/guidance/los_ned` | NED 视线单位向量 |

顺序必须与 `tick()` 返回消息的顺序一致，后面通过 `zip()` 一一配对。

另一个发布器：

```python
self.velocity_output = self.create_publisher(
    Vector3Stamped, '/sim/guidance/velocity_setpoint', 10
)
```

它发布速度监视数据。两个速度话题的区别：

| 话题 | 用途 |
|---|---|
| `/sim/guidance/velocity_setpoint` | 绘图预览，手动阶段也可能有数据 |
| `/fmu/in/trajectory_setpoint` | 实际发送给 PX4，必须满足接管条件 |

在 PlotJuggler 中看到期望速度，不表示 PX4 已经接管。

## 6. 创建四路订阅

```python
for kind, topic, callback in (
    (BearingObservation, '/seeker/observation', self.guidance.observe),
    (VehicleAttitude, '/fmu/out/vehicle_attitude', self.guidance.attitude),
    (VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.guidance.position),
    (VehicleControlMode, '/fmu/out/vehicle_control_mode', self.guidance.control_mode)
):
    self.create_subscription(kind, topic, callback, qos_profile_sensor_data)
```

每次解包三个值：消息类型、话题、回调方法。

| 输入话题 | 接收函数 | 用途 |
|---|---|---|
| `/seeker/observation` | `observe()` | 测角和有效性 |
| `/fmu/out/vehicle_attitude` | `attitude()` | 估计姿态 |
| `/fmu/out/vehicle_local_position_v1` | `position()` | 速度估计有效性 |
| `/fmu/out/vehicle_control_mode` | `control_mode()` | Offboard 和 armed 状态 |

`self.guidance.observe` 没有括号，表示把方法交给 ROS，等待收到消息后调用。如果写成 `self.guidance.observe(...)`，则表示立即调用。

收到测角后，ROS 的调用相当于 `self.guidance.observe(msg)`。

`qos_profile_sensor_data` 是传感器 QoS 配置，采用 best effort 等设置，用于匹配输入数据的通信方式。

## 7. 创建周期定时器

```python
self.last_reason = None
self.create_timer(.02, self.cycle)
```

`last_reason` 保存上次打印的状态原因，初始没有，所以为 `None`。

`.02` 等价于 `0.02`，周期为 0.02 仿真秒：

$$
f=\frac{1}{0.02}=50\ \mathrm{Hz}
$$

`self.cycle` 没有括号，表示向定时器注册方法，而不是立即调用。

初始化过程：创建节点 → 设置仿真时间 → 创建算法对象 → 创建五个发布器 → 创建四个订阅 → 创建 50 Hz 定时器。

## 8. `Guidance` 保存的状态

```python
def __init__(self, speed=1.):
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('guidance speed must be finite and positive')
```

`speed=1.` 表示默认 `1.0`。`math.isfinite()` 排除 NaN 和正负无穷；`not` 取反，`or` 表示任一条件成立，`raise` 抛出异常，拒绝无效配置。

| 成员 | 含义 |
|---|---|
| `speed` | 指定速率 |
| `attitudes` | 姿态历史及插值工具 |
| `observation` | 最近接收的有效观测 |
| `local` | 最近接收的有效局部速度消息 |
| `mode` | 最近接收的模式消息 |
| `pending` | 最多 100 条观测历史 |
| `local_history` | 最多 100 条局部速度历史 |
| `mode_history` | 最多 10 条模式历史 |
| `segment` | 观测的 `(run_id, epoch)` |
| `last_now` | 上次计算周期时间 |
| `since` | 连续有效心跳准备期起点 |
| `locked` | 故障后的重入锁定 |
| `active` | 本计算器是否已进入实际指令输出阶段 |
| `heading` | 本次接管锁存的航向 |
| `fault` | 保存的故障或等待原因 |

```python
self.observation = self.local = self.mode = None
```

是链式赋值，三个成员均设为 `None`。

`deque(maxlen=100)` 是容量有限的双端队列，加入第 101 条消息时自动淘汰最旧消息。

## 9. 四个输入回调

### 9.1 `attitude()`：估计姿态

```python
try:
    if self.attitudes.samples and msg.quat_reset_counter != self.reset_counter:
        raise ValueError('attitude estimator reset')
    self.attitudes.add(msg.timestamp_sample * 1000, msg.q)
    self.reset_counter = msg.quat_reset_counter
except ValueError as exc:
    self.invalidate(str(exc))
```

步骤：

1. 已有姿态时检查估计器重置计数。
2. 计数变化视为估计器重置。
3. 将采样时间从微秒转换为纳秒，$1\ \mu s=1000\ ns$。
4. 将姿态存入历史，并保存最新计数。
5. 捕获 `ValueError` 后，调用 `invalidate()`。

`except ValueError as exc` 表示捕获异常并将其对象命名为 `exc`；`str(exc)` 得到异常说明。

第一次接收时姿态队列为空，`and` 短路，不会读取尚未创建的 `self.reset_counter`。

这里使用姿态采样时间，不是接收时间。

### 9.2 `observe()`：导引头测角

```python
segment = (msg.run_id, msg.epoch)
```

这是标识运行及时间段的二元组。若与此前不同，或观测时间倒退，就先清缓存。

随后验证：

```python
if not msg.valid or msg.status != BearingObservation.VALID or not all(
    math.isfinite(a) for a in (msg.q_alpha, msg.q_beta)
):
    self.invalidate('invalid observation: ' + msg.reason)
    return
```

必须同时满足：`valid=True`、`status=VALID`、两个角均有限。

`all(生成器表达式)` 要求每项检查都成立。`return` 立即结束回调。

通过后：

```python
self.observation = msg
self.pending.append(msg)
```

保存最新观测并加入历史。时间段变化或时间回退后，如果当前消息自身有效，仍会作为新缓存起点保存。

### 9.3 `position()`：速度估计有效性

虽然函数叫 `position()`，实际检查的是 `v_xy_valid`、`v_z_valid` 以及 `vx/vy/vz` 的有限性。

它不使用载机位置或估计速度数值计算视线方向，只将有效速度估计作为接管前提。通过后保存消息和历史；时间回退时先清缓存，再保存当前有效消息。

### 9.4 `control_mode()`：模式和解锁状态

保存 `self.mode` 和 `mode_history`。主要使用：

```python
msg.flag_control_offboard_enabled
msg.flag_armed
```

分别表示 Offboard 控制已启用、已解锁。模式消息时间回退也会清缓存。

## 10. 周期入口 `cycle()`

```python
now = self.get_clock().now().nanoseconds
messages = self.guidance.tick(now)
```

逐层理解：`get_clock()` 获取节点时钟，`now()` 读取当前时间，`.nanoseconds` 取得整数纳秒。

`tick(now)` 返回四元组：

```python
(status, heartbeat, setpoint, sight)
```

下面先进入 `tick()`，再回到发布过程。

## 11. 检查计算时间连续性

```python
if self.last_now is not None and now < self.last_now:
    self.invalidate('simulation time moved backward')
elif self.last_now is not None and now-self.last_now > 500_000_000:
    self.invalidate('control cycle gap exceeded 0.5 s')
self.last_now = now
```

检查时间回退，以及两次计算之间跨过超过 0.5 仿真秒。这里不是墙钟超时，仿真暂停期间时间不推进，不能理解为电脑暂停 0.5 秒就故障。

## 12. 选择不晚于当前时刻的输入

```python
observation = next(
    (m for m in reversed(self.pending)
     if stamp_ns(m.header.stamp) <= now),
    None
)
```

等价于：

```python
observation = None
for m in reversed(self.pending):
    if stamp_ns(m.header.stamp) <= now:
        observation = m
        break
```

- `reversed()`：从最新到最旧遍历。
- 过滤条件：只接受时间不晚于当前仿真时间的样本。
- `next(iterator, None)`：取第一个满足条件的对象，否则返回 `None`。

DDS 消息可能先到、`/clock` 后到，所以暂时属于“未来”的样本留待后续周期，而非立即使用或判为时间回退。

速度、模式和姿态时间使用相同思路。`for t, _ in ...` 中 `_` 是按惯例表示“不使用这个值”的普通变量。

## 13. 人工切出 Offboard 的处理

```python
if mode and not mode.flag_control_offboard_enabled:
    self.locked = False
if mode and not (mode.flag_control_offboard_enabled and mode.flag_armed):
    self.active = False
    self.heading = None
```

非 Offboard 状态解除 `locked`；不满足“Offboard 且 armed”时清除 `active` 和锁存航向，下次接管重新锁存。

因此，非 Offboard 才能解除锁定；非 Offboard 或未 armed 都会结束实际输出阶段。

## 14. 构造状态消息

```python
status = GuidanceStatus()
status.header.stamp.sec, status.header.stamp.nanosec = divmod(now, 1_000_000_000)
status.header.frame_id = 'local_ned'
```

`divmod(a, b)` 返回 `(a // b, a % b)`，即整数商与余数。例如 3,250,000,000 ns 拆为 3 秒和 250,000,000 纳秒。

```python
status.observation_age = math.nan if observation is None else (
    now-stamp_ns(observation.header.stamp)
)/1e9
```

这是条件表达式：`成立时的值 if 条件 else 不成立时的值`。没有观测时为 NaN，否则纳秒差除以 $10^9$ 得到秒。

```python
status.offboard_active = bool(
    mode and mode.flag_control_offboard_enabled and mode.flag_armed
)
heartbeat = setpoint = sight = None
```

`bool()` 转为布尔值。默认本周期不生成心跳、轨迹和视线，后面条件通过才赋值。

## 15. 输入齐全与新鲜度

```python
if observation and local and mode and attitude_time is not None:
```

四路输入均存在，才继续检查。

| 输入 | 最大年龄 |
|---|---:|
| 测角 | 0.5 s |
| 速度估计 | 0.5 s |
| 控制模式 | 0.6 s |
| 姿态 | 0.5 s |

模式放宽是因为本机 PX4 稳态约每 504 ms 更新模式状态。

```python
any(now-t > limit for t, limit in zip(stamps, limits))
```

`zip()` 配对时间戳和上限，`any()` 只要有一项超时即返回 `True`。超时调用 `invalidate()`，不生成本周期心跳与轨迹。

原因字符串使用 `', '.join(...)` 将所有超时输入名称连接起来，方便定位问题。

## 16. 匹配测角采样时刻的姿态

```python
matched = next(
    ((obs, self.attitudes.at(stamp_ns(obs.header.stamp)))
     for obs in reversed(self.pending)
     if 0 <= now-stamp_ns(obs.header.stamp) <= 500_000_000
     and self.attitudes.at(stamp_ns(obs.header.stamp)) is not None),
    None
)
```

从最新观测向前寻找：年龄在 0～0.5 s，且能取得采样时刻姿态的第一条观测。

`0 <= age <= limit` 是链式比较，等价于 `0 <= age and age <= limit`。

成功时 `matched` 是 `(obs, q)`，所以：

```python
q = matched[1] if matched else None
obs = matched[0]
```

索引 0 取观测，索引 1 取姿态。当前实现条件和结果各调用一次 `at()`，属于重复查询，不改变算法含义。

最新观测缺右侧姿态时，可以退回到较旧但仍新鲜、能匹配姿态的观测。若没有匹配，等待姿态；若 `locked=True`，则等待人工切出 Offboard。

## 17. 姿态缓存与 SLERP

`AttitudeBuffer` 保存 `(timestamp_ns, quaternion)`。

`add()`：

1. 归一化四元数。
2. 拒绝时间回退。
3. 同一时间戳替换旧值。
4. 加入新样本。
5. 删除比最新样本早超过 2 s 的历史。

`self.samples[-1][0]` 表示最新样本的时间；`popleft()` 删除最旧样本。

`at(stamp)`：精确命中则返回；缺左括点、晚于最新样本或括区大于 100 ms，则返回 `None`；其余情况插值，不做外推。

例如姿态在 10.00 s 和 10.02 s 采样，观测在 10.01 s，就在两姿态间插值。

```python
f = (stamp-before)/(time-before)
dot = sum(a*b for a, b in zip(p, q))
```

$$
f=\frac{t-t_0}{t_1-t_0},\qquad d=p\cdot q
$$

`sum()` 对四个分量乘积求和。由于 $q$ 与 $-q$ 代表同一姿态：

```python
if dot < 0:
    q, dot = tuple(-a for a in q), -dot
```

翻转符号选最短旋转路径。`min(1., dot)` 防止浮点误差使 `acos()` 越界。

点积大于 0.9995 时使用归一化线性插值，避免除以极小的正弦值：

$$
q(t)=\operatorname{normalize}((1-f)p+fq)
$$

其余使用 SLERP：

$$
q(t)=\frac{\sin((1-f)\theta)}{\sin\theta}p+
\frac{\sin(f\theta)}{\sin\theta}q,
\qquad\theta=\arccos(p\cdot q)
$$

$\theta$ 是四元数球面夹角，对应物理旋转角的一半。

这里使用测角采样时刻姿态，避免用现在的机体朝向转换过去测得的方向。

## 18. 测角转换为 NED 视线

```python
sight = vector(
    stamp_ns(obs.header.stamp),
    los_ned(obs.q_alpha, obs.q_beta, q)
)
```

参数：`alpha=q_alpha`，`beta=q_beta`，单位 rad；`q` 为对应采样时刻估计姿态，采用 wxyz 顺序，表示机体 B 到 NED 的旋转。

`los_ned()` 先检查角度有限，再构造 C 系单位视线：

```python
cx = math.cos(alpha)*math.cos(beta)
cy = math.sin(alpha)
cz = -math.cos(alpha)*math.sin(beta)
```

$$
\mathbf l^C=\begin{bmatrix}
\cos\alpha\cos\beta\\
\sin\alpha\\
-\cos\alpha\sin\beta
\end{bmatrix}
$$

它是项目测角定义的逆变换：

$$
\beta=\operatorname{atan2}(-z_C,x_C),\qquad
\alpha=\operatorname{atan2}(y_C,\sqrt{x_C^2+z_C^2})
$$

C 系到机体 FRD：

$$
\mathbf l^B=\begin{bmatrix}-y_C\\z_C\\-x_C\end{bmatrix}
$$

对应代码 `(-cy, cz, -cx)`。然后：

```python
return unit(rotate(q, (-cy, cz, -cx)))
```

即：

$$
\mathbf l^N=R_{NB}(q)\mathbf l^B,\qquad\|\mathbf l^N\|=1
$$

最后归一化消除浮点误差。

当前 C 系角度零方向不是机头前方：`alpha=beta=0` 时，C 系视线为 `(1,0,0)`，B 系为 `(0,0,-1)`，即机体上方。

辅助函数 `bearing(relative_ned, q)` 用共轭姿态将 NED 方向转回 B 系，再转 C 系生成理想测角。它用于观测几何，制导还原使用 `los_ned()`。特别注意 `bearing()` 返回 `(beta, alpha)`，而 `los_ned()` 入参为 `(alpha, beta, q)`。

## 19. 四元数旋转与归一化的语法和公式

```python
w, x, y, z = unit(q)
a, b, c = v
```

这是序列解包。旋转为：

$$
(0,\mathbf v')=q(0,\mathbf v)q^*
$$

代码采用叉积形式：

$$
\mathbf t=2\mathbf q_{xyz}\times\mathbf v,\qquad
\mathbf v'=\mathbf v+w\mathbf t+\mathbf q_{xyz}\times\mathbf t
$$

```python
tx, ty, tz = 2*(y*c-z*b), 2*(z*a-x*c), 2*(x*b-y*a)
return (a+w*tx+y*tz-z*ty,
        b+w*ty+z*tx-x*tz,
        c+w*tz+x*ty-y*tx)
```

`unit()` 检查所有分量有限，计算模长，拒绝模长小于 `1e-12` 的近零输入，然后除以模长。

```python
norm = math.hypot(*values)
return tuple(float(v) / norm for v in values)
```

`*values` 把序列展开成位置参数，例如 `math.hypot(*(3,4,0))` 等价于 `math.hypot(3,4,0)`，结果为 5。`tuple(...)` 将逐元素结果收集成元组。

`rotate()` 仅归一化四元数，不改变输入向量的模长。

## 20. 心跳和 ready

```python
if self.since is None:
    self.since = now
heartbeat = OffboardControlMode()
heartbeat.timestamp = now // 1000
heartbeat.velocity = True
status.heartbeat_published = True
status.ready = now-self.since > 1_000_000_000
```

首次有效时记录准备起点。`//` 是整数除法，将纳秒转成 PX4 微秒。`velocity=True` 声明速度控制层级。

连续有效时间严格超过 1 s 才 ready。ready 不会自动切换模式；手动阶段输入有效且未锁定时也可持续发送心跳，供人工切入 Offboard。

## 21. 实际速度指令与航向锁存

```python
if status.offboard_active and status.ready:
```

要求 PX4 报告 Offboard、armed，并且准备完成。

```python
if self.heading is None:
    self.heading = yaw(next(
        q for t, q in reversed(self.attitudes.samples) if t <= now
    ))
```

首次接管锁存当前时刻之前最新姿态的航向。视线转换使用观测采样时刻姿态；航向锁存使用接管时最新可用姿态，两者用途不同。

$$
\psi=\operatorname{atan2}(2(wz+xy),1-2(y^2+z^2))
$$

构造轨迹：

```python
setpoint = TrajectorySetpoint()
setpoint.timestamp = now // 1000
setpoint.position = setpoint.acceleration = setpoint.jerk = [math.nan]*3
```

`[math.nan]*3` 创建三个 NaN。NaN 表示不提供该控制目标，不能替换为零；零会表达有效的数值目标。

```python
setpoint.velocity = [
    self.speed*v
    for v in (sight.vector.x, sight.vector.y, sight.vector.z)
]
```

等价于三个方向分量分别乘速率。

例如单位视线 `(0.6,0.8,0)`、速率 5 m/s，得到 `(3,4,0)` m/s，模长为 5。NED 分量分别表示北、东、下方向速度。

```python
setpoint.yaw, setpoint.yawspeed = self.heading, 0.
self.active = status.setpoint_published = True
```

保持接管时航向，偏航角速度设零。机体可以侧向追踪，不要求机头朝目标。

这里的 `setpoint_published` 是软件生成并准备发布消息的标志，不是 PX4 对执行结果的确认。

## 22. 输入失效、停发与锁定

```python
if heartbeat is None:
    self.since = None
    if self.active:
        self.invalidate(reason)
```

未生成心跳就清零连续准备期；接管中还需失效处理。

`invalidate()` 中：

```python
self.locked |= self.active or bool(
    self.mode and self.mode.flag_control_offboard_enabled
)
```

`|=` 是原地或运算；对这里的布尔值，可以理解为将旧锁定值与新锁定条件进行“或”。已锁定不会因为下一次输入恢复就自动解除。

随后清空姿态、观测、速度、模式历史，以及准备计时和航向，设置 `active=False` 并保存原因。

```text
接管中输入失效
  → 停止心跳和轨迹
  → 锁定
  → 操作者切出 Offboard
  → 收到非 Offboard 状态后解锁
  → 输入重新有效
  → 重新准备超过 1 s
  → 操作者再次切入 Offboard
```

停发后的车辆动作由 PX4 的 Offboard 丢失处置决定，本节点不发送自动降落命令。

## 23. 返回消息并发布

```python
return status, heartbeat, setpoint, sight
```

Python 将四个值打包为元组。`cycle()` 中：

```python
for output, msg in zip(self.outputs, messages):
    if msg is not None:
        output.publish(msg)
```

按顺序配对状态、心跳、轨迹和视线发布器，跳过 `None`。

代码调用顺序为先心跳、再轨迹；这只是本进程发布调用顺序，不是跨话题到达顺序的严格保证。

速度预览：

```python
if messages[3] is not None:
    sight = messages[3].vector
    self.velocity_output.publish(vector(
        now, [self.guidance.speed*v for v in (sight.x, sight.y, sight.z)]
    ))
```

同样计算速率乘视线，但发布为监视消息。时间戳区别：

| 消息 | 时间戳 |
|---|---|
| NED 视线 | 所选观测采样时间 |
| 速度预览 | 当前计算周期时间 |
| PX4 轨迹 | 当前计算周期时间，微秒 |
| 制导状态 | 当前计算周期时间 |

辅助函数 `vector()` 使用 `Vector3Stamped`、`frame_id='local_ned'`，通过 `divmod()` 拆时间；`map(float, values)` 把三个分量转为浮点数再解包赋值。`stamp_ns()` 则通过 `sec*1_000_000_000+nanosec` 合成纳秒。

日志：

```python
if messages[0].reason != self.last_reason:
    self.get_logger().info(messages[0].reason)
    self.last_reason = messages[0].reason
```

仅原因变化才打印，避免每秒重复输出 50 条相同信息。

## 24. 程序启动和退出

```python
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--speed', type=float, default=1.)
args = parser.parse_args()
rclpy.init()
node = VelocityGuidance(args.speed)
```

`argparse` 解析命令行，`__doc__` 是模块顶部说明。`--speed` 转为浮点数，默认 1.0；随后初始化 ROS 上下文并创建节点。

```python
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
```

`spin()` 等待并调度订阅回调、定时回调等事件，不是只循环调用 `cycle()`。`KeyboardInterrupt` 对应 Ctrl+C，`pass` 表示不额外操作。`finally` 在离开 `try` 时执行清理，销毁节点并关闭仍有效的 ROS 上下文。

```python
if __name__ == '__main__':
    main()
```

直接运行文件时调用入口；被其他文件 `import` 时不自动启动。

## 25. 一次完整运行

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  enable_guidance:=true \
  guidance_speed:=5.0
```

```text
main()
  → VelocityGuidance(5.0)
  → Guidance(5.0)
  → 四路订阅、五路发布
  → 仿真 50 Hz 定时器

输入回调
  → observe() 保存测角
  → attitude() 保存姿态
  → position() 检查速度估计
  → control_mode() 保存模式

cycle()
  → 读取仿真时间
  → tick(now)
      → 检查时间连续性
      → 选择不晚于当前时刻的样本
      → 检查输入完整性与新鲜度
      → 匹配测角采样时刻姿态
      → 测角转换为 NED 单位视线
      → 生成速度控制心跳
      → 连续有效超过 1 s，报告 ready
      → armed 且 Offboard 后生成轨迹速度
  → 发布状态、心跳、轨迹和视线
  → 发布绘图速度预览
```

## 26. 当前算法边界

本节点输出速度目标，PX4 将速度目标转换为实际控制动作。当前实现没有目标速度预测、视线角速率反馈、距离估计、到达判定或随距离减速；每周期按有效视线更新方向，并保持指定期望速率。

理想观测生成侧可以使用真值构造测角，但本制导节点不订阅目标真值位置。它用观测角度和 PX4 估计姿态还原方向；估计误差并不会自动消失。

阅读时最需要区分的是：速度预览与实际轨迹、准备完成与实际接管、观测采样时间与当前计算时间，以及算法生成消息与 PX4 实际执行结果。
