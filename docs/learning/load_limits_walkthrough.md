# load_limits：从配置设计到 Python 语法的逐段解读

本文对应 `bearing_only_guidance_sim/scripts/static_constraints.py` 第 27–127 行。只解释现有实现，不修改算法。后续源码变动时以函数名和实际代码为准。

## 1. 它在制导链路中的职责

```text
guidance.yaml ────────────┐
                         ├─ load_limits ─ 参数 dict ─ 制导律、姿态映射、筛选器、PI
机体配置或会话标定参数 ────┘
```

函数执行三个步骤：读取 YAML → 合并机体字段 → 校验结构、类型和参数关系。成功返回 Python 字典；失败抛出异常，中止这次调用，而不是返回一组勉强可用的参数。

它不是优化器：没有目标函数、SLSQP 求解、实时 LOS 输入，也不计算某条加速度是否会使目标离开视场。导入了 SciPy 的整个模块不意味着每个函数都在求解优化问题。

这里的“校验”是配置校验，例如检查 `thrust_max=1.0` 是否合理。运行时约束是另一个问题，例如计算某条指令需要 `thrust=1.59`，是否拒绝或修改它。配置包含一个上限，不等于所有控制模块都会执行这个上限。当前 StaticSelector 的 FOV 不等式没有推力/倾角能力边界，这正是此前问题的一部分。

## 2. 签名和文档字符串（27–56 行）

```python
def load_limits(path=None, vehicle=None):
    """读取并校验制导能力限制，返回参数字典。
    ...
    """
```

- `def` 定义函数；`load_limits` 是函数名。执行定义语句时创建函数对象，调用时才执行函数体。
- 圆括号里是形参。`path=None` 和 `vehicle=None` 提供默认值，因此可以不传实参。
- `None` 是 Python 的特殊单例对象，表示未指定。不是字符串 `'None'`，也不是 `False`。
- 冒号开始代码块，缩进决定哪些语句属于函数体。空行不结束函数，缩进退回才结束。
- 函数没有类型标注，因此 Python 不会自动限制输入类型。实际类型限制由函数体中的检查决定。
- 三引号字符串位于函数体第一条语句，是 docstring，可通过 `load_limits.__doc__` 或 `help(load_limits)` 查看。它不是会执行的校验代码。
- 默认值在函数定义时求值；这里使用不可变的 `None`，不会产生 `def f(config={})` 那类共享可变默认对象问题。

调用例子：

```python
load_limits()                             # 默认制导配置；按需读取默认机体
load_limits('/tmp/guidance.yaml')          # 指定配置路径
load_limits(path='/tmp/guidance.yaml')     # 与上一句同义，使用关键字实参
load_limits(vehicle=performance)          # 明确使用给定机体，覆盖机体字段
load_limits(vehicle=False)                # 明确使用原 X500 基线字段
```

文档中 `velocity_gain` 指的是方法子配置中的增益，例如 `config['methods']['pursuit']['velocity_gain']`，不是返回字典中合法的顶层键。把它放在顶层会被 allowed 检查拒绝。

## 3. 配置中参数的物理含义

| 字段 | 层级、类别 | 单位与含义 | 来源/使用位置 |
|---|---|---|---|
| accel_max | 顶层，控制 | m/s²，名义加速度向量模长额度，不是每轴额度 | guidance.yaml，名义制导分配；FOV 修改后不保证仍在此球内 |
| speed_max | 顶层，机体能力 | m/s，机体速度配置 | 机体配置；不是 FOV 速度约束 |
| tilt_max_deg | 顶层，机体能力 | deg，机体下轴与 NED 下轴的最大夹角 | 机体配置；不是相机 tilt_deg |
| hover_thrust | 顶层，标定 | 无量纲，归一化悬停推力 | 机体推重比初算、启动时模型标定或 resolved 配置 |
| thrust_min/max | 顶层，机体能力 | 无量纲，归一化总推力上下限 | 机体配置；不是 N，也不是电机转速 |
| acceleration_decoupled | 顶层，控制映射 | bool，是否将竖直加速度从 body-z 方向构造中解耦 | guidance.yaml；影响加速度→姿态映射 |
| enable_fov_constraints | 顶层，控制 | bool，是否启用 FOV 筛选 | guidance.yaml |
| align_yaw_to_target | 顶层，控制 | bool，航向是否对准 LOS 水平投影 | guidance.yaml；缺省 True |
| jerk_max | 顶层，兼容字段 | m/s³ | guidance.yaml；当前 FOV 指令路径不用 |
| yaw_rate_max | 顶层，兼容字段 | rad/s | guidance.yaml；当前 FOV 指令路径不用 |
| solver_budget_ratio | 顶层，求解 | 无量纲，墙钟预算/名义制导周期 | guidance.yaml；不是仿真速度比 |
| solver_maxiter | 顶层，求解 | 正整数，最大迭代次数 | guidance.yaml；不是时限保证 |
| methods.*.velocity_gain | 方法内部，控制 | 1/s，速度误差转加速度的增益 | guidance.yaml |
| methods.pn.gain | PN 内部，控制 | 无量纲，PN 导航系数 | guidance.yaml |
| methods.pn.closing_speed | PN 内部，控制 | m/s，期望接近速度 | guidance.yaml |

制导向量使用项目现有 NED 定义；本函数处理标量和配置结构，不做坐标变换，也没有位置参考点输入。相机安装角、视频 FOV、seeker FOV 来自 camera_up.yaml，不由这个函数加载。

## 4. 选路径、读 YAML（57–58 行）

```python
path = path or Path(__file__).resolve().parents[1]/'config/guidance.yaml'
config = yaml.safe_load(Path(path).read_text())
```

第一句的 `or` 不一定返回 bool：它返回左侧真值为真的对象，否则求值并返回右侧对象。这也叫短路求值。

```python
'/tmp/a.yaml' or default_path  # 返回 '/tmp/a.yaml'
None or default_path           # 返回 default_path
'' or default_path             # 也返回 default_path
```

因此实际行为是“path 为假值时使用默认路径”，比注释的“None 时使用默认路径”略宽。不是对字符串内容做判断：字符串 `'None'` 为真，会被当作文件名。

路径表达式分解：

```python
Path(__file__)                  # 当前 Python 文件路径
Path(__file__).resolve()        # 转为绝对路径并解析符号链接等
Path(__file__).resolve().parents[0]  # scripts 目录
Path(__file__).resolve().parents[1]  # bearing_only_guidance_sim 包目录
```

这里的 `/` 是 Path 类型重载的路径拼接运算，不是除法。最终得到“这个模块所在包目录/config/guidance.yaml”，不依赖终端当前工作目录。运行安装副本时通常默认定位安装包配置；若是 symlink 安装，resolve 后可能回到源码，须看实际文件路径。用户显式传入相对路径时，则按进程当前工作目录解释。

第二句由内向外执行：把 path 变成 Path → read_text 读成字符串 → safe_load 解析 YAML → 结果赋给 config。

```yaml
accel_max: 100.0
enable_fov_constraints: false
```

通常解析成：

```python
{'accel_max': 100.0, 'enable_fov_constraints': False}
```

`safe_load` 限制任意 Python 对象构造，不代表已经完成业务校验。空 YAML 可得到 None，列表 YAML 可得到 list，所以后面仍检查 dict。文件不存在、权限错误、YAML 语法错误会直接传播；这里没有 try/except。

## 5. 定义正数清单、检查顶层结构（59–64 行）

```python
positive = ('accel_max', 'speed_max', 'tilt_max_deg', 'hover_thrust',
            'thrust_min', 'thrust_max', 'jerk_max', 'yaw_rate_max',
            'solver_budget_ratio')
if not isinstance(config, dict):
    raise ValueError('guidance configuration must be a mapping')
if 'solver_budget_ms' in config:
    raise ValueError('solver_budget_ms was removed; use solver_budget_ratio ...')
```

`positive` 是字符串组成的 tuple（元组），本身不是一组数值；稍后按这些名字去 config 查值。元组支持遍历，但不能给其中某个位置重新赋值。

`isinstance(config, dict)` 检查 config 是否是字典或字典子类实例。这里不是接受所有抽象 Mapping 类型。`not` 对判断取反。`if` 后面条件为真才执行缩进块。

`raise ValueError(...)` 创建并抛出异常，本函数立即停止，除非更外层捕获异常。不会继续下一项，也不是打印警告。

对字典使用 `'solver_budget_ms' in config` 检查键是否存在，不检查值是多少。旧字段即使是 0 或 None，也会被拒绝。这是明确的配置迁移检查：旧毫秒预算已换成周期比例，不能默默混用。

## 6. 合并机体字段：None、False 和字典有不同含义（65–78 行）

```python
vehicle_keys = ('speed_max', 'tilt_max_deg', 'thrust_min', 'thrust_max', 'hover_thrust')
if vehicle is not None or any(key not in config for key in vehicle_keys):
    if vehicle is None:
        from vehicle_performance import load_performance
        vehicle = load_performance(default_vehicle_path)
    if vehicle is False:
        values = dict(speed_max=40., tilt_max_deg=82.,
                      thrust_min=.03, thrust_max=1., hover_thrust=1/6)
    else:
        values = {key: vehicle[key] for key in vehicle_keys if key != 'hover_thrust'}
        values['hover_thrust'] = 1/vehicle['thrust_to_weight']
    config.update(values)
```

入口分支：

| vehicle 实参 | guidance 中五个机体字段是否齐全 | 行为 |
|---|---|---|
| None | 齐全 | 不合并，保留文件值；典型情况是 resolved 文件 |
| None | 缺任意一个 | 加载默认 custom_drone.yaml，覆盖整组五个字段 |
| False | 任意 | 使用代码中的 X500 基线值，覆盖整组字段 |
| 机体 dict | 任意 | 使用给定机体，覆盖整组字段 |

注意：不是“只补缺的那一个键”。例如 config 已有 speed_max=10，只缺 hover_thrust，默认机体 speed_max=60；合并后 speed_max 也会变成 60。设计意图是让这组机体参数来自同一个来源，而不是混成多组配置。

`is`/`is not` 判断对象身份。`vehicle is False` 仅匹配布尔 False，不把 0、空字典或空列表当作这个模式。用身份测试可以明确区分“未指定 None”和“显式原机体 False”。不要替换为 `if not vehicle`，否则这些语义会混在一起。

`any(key not in config for key in vehicle_keys)` 包含生成器表达式。它逐个产生“这个键是否缺失”的布尔值，any 只要遇到一个 True 就停止并返回 True；全部 False 才返回 False。等价展开为循环：

```python
missing = False
for key in vehicle_keys:
    if key not in config:
        missing = True
        break
```

外层 `or` 也短路：明确传了 vehicle，就不需要再检查缺键，直接进入合并。注意 `False is not None` 为 True，所以 False 分支能够进入。

函数内部 import 是延迟导入：只有要读取默认机体时才调用到它，导入名称在当前函数局部作用域使用。它不会新建 Python 虚拟环境，也不安装包。

`dict(speed_max=40., ...)` 是字典构造的关键字写法，等价于 `{'speed_max': 40.0, ...}`。`40.`、`.03` 都是合法浮点数字面量。Python 3 的 `/` 是真除法，`1/6` 为浮点数，约 0.1667。

字典推导式：

```python
{key: vehicle[key] for key in vehicle_keys if key != 'hover_thrust'}
```

表示循环取键、过滤掉 hover_thrust，再组成新字典。等价于：

```python
values = {}
for key in vehicle_keys:
    if key != 'hover_thrust':
        values[key] = vehicle[key]
```

`vehicle[key]` 缺键会抛 KeyError，本函数没有把这个错误包装成 ValueError。因此传入的 vehicle 字典应当是已加载校验的机体配置。False 和 None 以外的错误类型，也可能引发 TypeError，而不是文档中概括的 ValueError。

悬停推力初值为什么是推重比的倒数？若总推力与归一化指令近似线性，最大总推力为 Tmax，重量为 mg，推重比 λ=Tmax/(mg)，悬停需 T=mg，则归一化悬停推力 u_hover=mg/Tmax=1/λ。当前 λ=6，因此约 1/6。这依赖执行模型/归一化约定，不是所有真实电机遥控油门的通用公式。

启动流程之后还会按生成 SDF 标定，并覆盖 limits['hover_thrust']，写入 thrust_calibration，再校验推力区间。因此这里的倒数是初值，不应绕过实际标定。

`config.update(values)` 原地修改 config：同名键被覆盖，新键被加入。它返回 None。不能写 `config = config.update(values)`，否则 config 会变成 None。这里修改的是刚从文件读出来的字典，不会写回 YAML；也没有直接修改传入的 vehicle 字典。

## 7. 正数、有限数与区间（79–85 行）

```python
for name in positive:
    if (type(config.get(name)) not in (int, float)
            or not math.isfinite(config[name])
            or config[name] <= 0):
        raise ValueError(f'{name} must be finite and positive')
```

循环变量 name 每次是一个键名。`config.get(name)` 在缺键时返回 None，不立刻抛 KeyError；`config[name]` 则缺键就抛 KeyError。

三个拒绝条件是：类型不对；非有限值；小于等于 0。`math.isfinite` 对正常有限数为 True，对 NaN、正无穷和负无穷为 False。只检查 `value <= 0` 不够，因为 NaN 与有序比较的结果通常为 False。

`or` 短路很重要：缺键返回 None 后，第一个条件已为 True，因此后面的 `config[name]` 不会执行，能够按预期抛带字段名的 ValueError，而不是 KeyError。

为什么用 type 精确比较，而不是 isinstance(value, (int,float))？Python 中 bool 是 int 的子类，isinstance(True,int) 为 True，但 type(True) 是 bool。当前写法拒绝把 True 当作数值 1，也拒绝把 False 当作 0；还会拒绝 Decimal 和一些 NumPy 数字类型。正常 safe_load 产生的基本 int/float 符合这个约定。

`f'{name} must ...'` 是 f-string，花括号内表达式会求值并插入文本。例如 name='accel_max'，错误会指出 accel_max。

```python
if (not 0 < config['tilt_max_deg'] < 89
        or not 0 < config['thrust_min'] < config['hover_thrust'] < config['thrust_max'] <= 1):
    raise ValueError('invalid tilt/thrust bounds')
```

这是 Python 链式比较。`0 < x < 89` 等价于 x>0 且 x<89，但链中间表达式只求值一次；它不是把 0<x 的布尔结果再与 89 比较。推力关系要求：

```text
0 < 最小推力 < 悬停推力 < 最大推力 ≤ 1
```

每个值单独为正，不代表它们相互关系合理；例如最小推力 0.3、悬停推力 0.1667 就要拒绝。

```python
if config['solver_budget_ratio'] > 1:
    raise ValueError(...)
```

结合前面正数检查，得到 0<ratio≤1。GUIDANCE_PERIOD_S=0.02 s，ratio=0.9 时求解预算为 0.018 s=18 ms 墙钟时间。它不把仿真采样率改成别的值，也不保证优化在所有情况下严格 18 ms 内返回。solver_maxiter 则是另一种迭代数量限制，不能代替耗时检查。

## 8. 默认布尔值、迭代次数、顶层白名单（86–94 行）

```python
config.setdefault('align_yaw_to_target', True)
```

setdefault 在键不存在时才添加默认值。如果配置明确为 False，保留 False；如果为 None，也保留 None，随后类型检查会拒绝它。与 `config.get(...) or True` 不同，后者会误把显式 False 变成 True。

```python
for name in ('acceleration_decoupled', 'enable_fov_constraints', 'align_yaw_to_target'):
    if type(config.get(name)) is not bool:
        raise ValueError(...)
```

只有 align_yaw_to_target 有兼容默认值，另外两个仍必须存在；布尔值必须是 Python bool。YAML `false` 通常解析为 False，带引号的 `"false"` 则是字符串，会被拒绝。数字 0/1 也不接受。

```python
if type(config.get('solver_maxiter')) is not int or config['solver_maxiter'] <= 0:
    raise ValueError(...)
```

要求精确的正整数。40 合格，40.0、True、0、负数均不合格。缺字段通过短路按 ValueError 报告。

```python
allowed = {*positive, 'solver_maxiter', 'acceleration_decoupled', ...}
if set(config) - allowed:
    raise ValueError(f'unknown guidance fields: {sorted(set(config)-allowed)}')
```

allowed 是 set（集合），不是 dict，因为元素之间没有 key:value。集合不保留业务顺序，不允许重复元素。`*positive` 将元组所有元素展开到集合中，不是乘法，也不是指针。

`set(config)` 把字典的键组成集合，不取其值。`-` 是集合差运算：`实际键 - 允许键` 得到不认识的键。空集合为假，非空集合为真，因此 if 可以直接检查这个结果。`sorted` 返回排序后的列表，让错误信息更稳定易读。

白名单能防止拼写错误被静默忽略，例如 enable_fov_constraint 少了 s。但它只限制多余字段，不会凭空保证所有必需字段齐全；缺字段由前后各项检查负责。thrust_calibration 被允许存在，但本函数不深入校验它内部的所有标定元数据。

## 9. PI 子配置与跨模块关系（95–98 行）

```python
from acceleration_tracking import validate_config
validate_config(config.get('acceleration_tracking'))
if (config['acceleration_tracking']['enabled']
        and config['acceleration_tracking']['command_accel_max'] < config['accel_max']):
    raise ValueError('command_accel_max must cover accel_max')
```

把 PI 内部结构交给自己的模块检查，可以避免在两个模块重复维护同一套子字段规则。validate_config 要求精确字段集合、enabled 为 bool；其余数值有限，ki 可以为 0，其余数值必须大于 0。即使 enabled=False，子配置仍要完整有效，代码没有跳过校验。

嵌套字典下标从外到内取值：先得到 acceleration_tracking 对应的 dict，再取 enabled 或 command_accel_max。

`and` 短路：只有 enabled 为 True 才检查上限覆盖关系。若名义 accel_max=100，而 PI 最终 command_accel_max=20，启用 PI 后就会让它先天无法覆盖名义额度，因而拒绝。相等允许。这只是在校验两个配置额度的关系，不证明 FOV 修改后的任意指令一定能被 PI 执行。

## 10. 校验方法集合和默认方法（99–107 行）

```python
methods = config.get('methods', {})
if not isinstance(methods, dict):
    raise ValueError('methods must be a mapping')
if 'velocity_los' in methods:
    raise ValueError(...)
if set(methods) != {'pursuit', 'pn', 'parallel_truth'}:
    raise ValueError(...)
if config.get('default_method') not in methods:
    raise ValueError('invalid default_method')
```

`get('methods', {})` 在键缺失时返回空字典。如果键存在但值为 None，不使用默认空字典，而是返回 None，随后类型校验拒绝。

set 相等比较忽略顺序，要求元素一模一样。因此当前实现要求三个方法全部配置完整，不是“只提供本轮要用的方法就行”；缺一个或多一个都不允许。旧 velocity_los 先给出更具体的迁移提示。

`default_method not in methods` 检查默认方法名称是否是 methods 的键。例如默认 pn，methods 中必须有 pn。

## 11. 逐方法字段：循环、字典推导、continue 与集合并（108–126 行）

```python
for method, fields in methods.items():
    if not isinstance(fields, dict):
        raise ValueError(...)
```

`.items()` 产生 (键,值) 对；`method, fields` 是解包赋值。例如 method='pursuit'，fields 是 speed、truth、velocity_gain 组成的子字典。

PN 分支：

```python
if method == 'pn':
    from pn_math import validate_parameters
    if type(fields.get('truth')) is not bool:
        raise ValueError(...)
    validate_parameters({k:v for k,v in fields.items() if k != 'truth'}, config['accel_max'])
    continue
```

truth 是数据来源开关：True 使用同步真值，False 使用 LOS 估计输入；它不是“开启/关闭 PN”。先单独校验它，再创建去掉 truth 的新字典，传给纯数学参数校验函数。原 fields 没有被删键。

PN 校验要求六个数学参数完整且没有多余键：gain、closing_speed、closing_speed_gain、startup_speed 都有限且严格大于 0；forward_accel_min/max 有限且非负，并满足：

```text
0 ≤ forward_accel_min ≤ forward_accel_max ≤ accel_max
```

当前名义 PN 是侧向优先分配：总加速度额度先满足侧向需要，前向项使用剩余额度。这些参数在此只是校验；PN 公式在 pn_math.acceleration 执行。closing_speed_gain 单位 1/s；乘接近速度误差 m/s 得到 m/s²。

`continue` 结束本次循环，直接处理下一个 method。它不退出整个函数；`return` 才退出函数。PN 已有专门规则，不应该再进入后面仅适用于 pursuit/parallel_truth 的规则。

```python
if method == 'pursuit' and type(fields.get('truth')) is not bool:
    raise ValueError(...)
required = {'pursuit': ('speed', 'velocity_gain'),
            'parallel_truth': ('closing_speed', 'velocity_gain')}[method]
```

这里先创建一个临时字典，再立即用 `[method]` 索引。method 为 pursuit，required 就是 ('speed','velocity_gain')；为 parallel_truth，则是 ('closing_speed','velocity_gain')。不会对 pn 索引这个字典，因为前面 continue 已跳过。

前面已严格限定 methods 的三个键，因此也不会正常遇到未知 method，避免这里抛 KeyError。

pursuit 的核心速度误差思想是 a=Kv(v_des-v_own)，其中 v_des=speed*u，u 为 LOS 单位向量。parallel_truth 使用目标速度和所需接近速度构造期望速度。这里只检查字段的结构与正数性，不计算 a。

```python
if set(fields) != set(required) | ({'truth'} if method == 'pursuit' else set()):
    raise ValueError(...)
```

逐层拆开：

```python
expected = set(required)
extra = {'truth'} if method == 'pursuit' else set()
expected = expected | extra
if set(fields) != expected:
    raise ValueError(...)
```

`A if condition else B` 是条件表达式，依据条件选择 A 或 B。`set()` 创建空集合；`{}` 创建的是空字典，不能混淆。`|` 是集合并集，将两边允许字段合起来；这里不是逻辑 or。

由于 `|` 的优先级高于 `!=`，原式比较的是“实际字段集合是否不等于计算后的期望集合”。

所以 pursuit 只能且必须有 truth/speed/velocity_gain；parallel_truth 只能且必须有 closing_speed/velocity_gain，不允许额外加 truth。

```python
for key in required:
    value = fields.get(key)
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(...)
```

再次检查必需数值字段。不能为 0、负数、字符串或布尔值。即使某个方法不是 default_method，也照样校验，以便切换方法时配置已经完整一致。

## 12. 返回与真实启动流程（127 行）

```python
return config
```

返回刚加载、合并、校验过的 dict 对象。没有写回 YAML，没有冻结字典，没有变成类，也没有创建 ROS 参数服务。调用方仍能修改它；启动器后续确实会写入 SDF 标定结果。

典型启动顺序：

1. 启动器读取 vehicle_performance_config，得到 performance 或空模式。
2. 调用 `load_limits(guidance_path, vehicle=performance or False)`。
3. 将机体参数、相机和模型生成过程串起来，按最终模型标定 hover_thrust。
4. 写出会话 guidance.resolved.yaml。
5. 制导节点调用 `load_limits(args.guidance_config)` 读取完整会话配置。此时 vehicle=None 且五个机体字段齐全，不再用默认机体覆盖已经标定的值。

`performance or False` 使用 or 的对象返回语义：正常非空 performance 字典原样传入；缺省 None 则传 False，明确选择 X500 分支。

这解释了为什么配置要区分源码文件和 resolved 文件，也解释了为什么仅修改 YAML 不会自动更新正在运行的节点：函数在调用时读文件，返回普通内存字典，没有文件监控或热加载机制。

## 13. 可以手算的例子

当前源码 guidance.yaml 中没有五个机体字段。默认 custom_drone.yaml 给出：

```python
speed_max = 60.0
tilt_max_deg = 82.0
thrust_min = 0.03
thrust_max = 1.0
thrust_to_weight = 6.0
```

因此普通 `load_limits()` 合并后的对应值为：

```python
{
    'speed_max': 60.0,
    'tilt_max_deg': 82.0,
    'thrust_min': 0.03,
    'thrust_max': 1.0,
    'hover_thrust': 1 / 6.0,
    # 以及原 guidance.yaml 的其他字段
}
```

它检查 0<82<89 和 0<0.03<1/6<1≤1，均成立。若 solver_budget_ratio=.9、solver_maxiter=40，预算与迭代配置合法。此后不意味着每一条控制加速度都满足推力上限；那需要控制执行路径自己检查。

## 14. 阅读时应留意的实现边界

- 名字叫 limits，但返回的是整个制导配置，包含方法参数、开关、PI 与求解设置。
- 函数不读取 camera_up.yaml，因此相机 tilt_deg 的范围不在这里检查。
- positive、allowed、required 是参数名集合/清单，不是实时控制状态。
- resolved 的识别依据是五个字段是否齐全，不是文件名中是否带 resolved。
- 显式传 vehicle 会覆盖整组字段，包括 resolved 文件已有的字段。
- vehicle 预期已加载校验；任意错误对象未必转成 ValueError。文档的异常概括不能取代实际异常路径。
- thrust_calibration 的内部结构不在此处完整校验。
- 每次遇到首个错误就抛异常，不会一次汇总所有配置错误。
- 当前没有改动函数或参数；本文属于学习说明。
