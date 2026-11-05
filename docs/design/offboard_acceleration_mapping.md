> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 按实际模式选择PX4加速度映射

当前规则：PX4接受 Land、Return 或精确降落并进入对应实际模式时，`MPC_ACC_DECOUPLE=1`；其他实际模式（包括人工起飞、Hold 和 Offboard）保持0。制导配置 `guidance.yaml: acceleration_decoupled=false` 描述 Offboard 计算映射。

| 参数/信号 | 类别与单位 | 坐标/参考 | 唯一来源与生效 |
|---|---|---|---|
| acceleration_decoupled=false | 制导控制映射，布尔 | NED运动加速度，非含重力比力 | guidance.yaml；构建并重启；true配置拒绝启动以避免失配 |
| MPC_ACC_DECOUPLE | PX4控制映射，0/1 | 姿态生成中的垂直加速度耦合 | px4_mapping_monitor按VehicleStatus.nav_state管理；启动临时为1 |
| offboard_mapping_ready | 制导执行门控，布尔 | 无坐标系 | 参数监视器发布；读回0、实际模式消息新鲜且切换后已过1.2秒仿真时间才为true |

采用VehicleStatus实际nav_state，不依赖QGC或脚本命令是否被接受。因此Land、Return、手动切模和PX4自动返航均按实际状态处理；指令被拒绝时不会误切换。只有MPC_ACC_DECOUPLE允许此项模式相关变化，其余固定映射仍检查，三轴rate K仍按现有调参规则处理。

## 切换流程

1. 启动时临时设1；首次收到有效实际模式后，若不是 Land/Return/精确降落，就写0并读回。正常人工起飞与Hold阶段已经预热 Offboard 所需的0。
2. 进入 Land/Return/精确降落时写1；离开这些模式时写0。模式消息短暂过期时保留最后目标值，不凭缺消息猜测模式。
3. 本机PX4 mc_pos_control以1秒仿真时间的SubscriptionInterval消费parameter_update；因此读回不等于控制器已立即使用，门控还等待1.2秒仿真时间。
4. 等待期间保留Offboard心跳，只发送零加速度中立设定点，航向取实际姿态；不发布PN执行指令，不提交PI积分。中立指令是特殊交接行为，不伪装成PN执行，并允许绕过正常jerk限制；但它是实际成功发布的ROS消息，必须刷新发布活性，并作为恢复后第一条指令的变化限制参考。零加速度不是制动或位置保持，存在初始速度时仍会前移。状态为mapping_wait。
5. 就绪后按原false耦合映射执行制导。模式信息或就绪消息过期时暂停制导指令。
6. 正常从人工起飞/Hold进入 Offboard 时无需再等模式切换参数。直接从 Land/Return 返回 Offboard 仍须等待；用户已说明不会这样操作。

“成功发布”仅指ROS发布调用成功，不代表PX4已接收或执行；`executed`诊断中的`jerk_bypass=true`表示该条中立交接指令绕过了正常变化限制，恢复后的变化限制以实际发送的零加速度为参考。

1.2秒是依据当前PX4源码更新间隔的保守交接，不是控制器已应用参数的显式确认。正常起飞阶段足以完成预热；若启动后立即进入 Offboard 或从 Land/Return 直接返回，仍可能看到 `mapping_wait`。中立零加速度不是位置保持，存在初始速度时仍可能漂移；正式接管继续要求现有低速/位置门槛。

监视器利用本机px4-param二进制控制当前本地SITL实例，不是可直接部署到真实飞控的远程参数协议实现。参数写入或读回错误会按现有必需进程策略终止本次仿真会话；不能将该行为直接搬到实机。

## 日志与入口

- `scripts/px4_mapping_monitor.py`：模式订阅、参数切换、readback和就绪发布；`px4_acceleration_mapping.jsonl`记录仿真时间、实际模式、请求和读回。
- `scripts/guidance_node.py`：launch通过require-mapping-ready启用门控。
- `scripts/acceleration_interface_test.py`：小阶跃工具使用同样门控。
- `test/test_mode_mapping.py`：所有模式的目标值和等待检查；`test_execution_mapping.py`：未就绪时只发中立指令，禁止记录PN执行。
- `scripts/measure_performance_response.py --axis landing --offboard-hover`：零加速度Offboard→Land回归；可加 `--landing-command return --landing-cycles 2 --world baylands` 检查返航和重复使用。Return测试仅在测试会话设置返航高度10 m、下降高度5 m、落地等待0，避免把自动返航升高时间误算成异常。

构建后需退出旧会话并重新普通启动，旧运行进程不会自动加载新脚本。QGC原生按钮实操验收与脚本触发模式验证分别记录。

## 历史验证结果（旧策略：仅Offboard为0）

- 全套colcon：672 tests、0 errors、0 failures、64 skipped。
- default世界Offboard悬停→Land通过：Offboard读回0；Land读回1；接地后最大倾角0.256°、10秒最大漂移0.000773 m、最大水平速度0.0129 m/s。正常解除武装后继续观察10秒。
- baylands同一会话两次Offboard→Return→落地通过：两次最大倾角1.9223°/1.9226°，最大水平漂移0.000049/0.000052 m；均正常解除武装且后观察10秒。Return测试参数与普通默认不同的高度/等待值已逐项归档，不能称为原生QGC按钮验收。
- 首次重复Return试验第二次解锁被拒绝；测试脚本现于重复解锁前切回Hold，原失败attempt保留，没有强制解锁。
- 实际PN接管：mapping_wait从21.34 s到22.62 s（1.28秒仿真时间），之后记录102个PN执行样本，无制导fault。退出后实际Land模式读回1。
- 该PN试验原记录标为cleanup失败，复核后改判为**观察预算超时、落地结果未确认**：2秒PN结束速度约30.5 m/s、高度约20.7 m，Land后的制动过程又升至约57 m，未在既定30秒内解除武装。原探针finally又等待30秒，结束时仍在接近地面，原始cleanup字段保留，补充landing-review.json说明，不能据此认定飞机无法正常落地，也不能以接口通过替代整次飞行通过。用户同意按高速工况增加观察时间；PN探针现提供 --landing-timeout（墙钟秒，默认120），超时单列observation_timeout，不作为物理性能失败，但未补齐证据前仍不允许采纳调参结果。倾倒/漂移/正常解除武装要求不变。
- 前一次PN探针因默认东向机头与北向接管门槛不符，未进入Offboard；补跑按默认东向90°定义工况，误差门槛未放宽。两次均保留。

所有来源、模式切换时间线和失败attempt索引见 验证证据（`../verification/2026-10-29-pn-tuning/mode-switch-evidence.json`；原始产物已清理，仅保留报告）。原始日志根目录 `/home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/`。这些结果不能证明新策略已经完成飞行闭环验收。上述历史结果对应的 PX4 控制源码未修改；后续独立补丁 `environment/patches/px4-airborne-handover.patch` 已加入 `mc_pos_control` 空中接管倾角初始化（仅空中 Offboard 接管强制 `MPC_TILTMAX_AIR`，地面起飞保留原坡道），QGC 原生按钮实操仍需用户验收。

## 参数巡检与就绪心跳的并发／故障边界

`px4_mapping_monitor.py`使用`SingleThreadedExecutor`与两个后台I/O工作线程：

| 路径 | 调度与职责 | 阻塞操作 |
|---|---|---|
| 心跳与状态订阅 | ROS线程每0.1仿真秒发布Bool；立即撤销旧模式验证 | 仅Future异常轮询、内存判断及发布，无参数／文件I/O |
| 动态映射 | 每0.1仿真秒尝试提交后台工作，每0.5仿真秒开始读回 | 设置／读取MPC_ACC_DECOUPLE与jsonl写入 |
| 固定巡检 | 每2仿真秒读取requested中的其余参数 | 参数读取与快照写入 |

三条路径可以并行，两个慢检查同时执行也不占用ROS心跳线程。
ROS调度器为每条后台路径各保留一个Future，未完成时不重复提交，禁止自身重入、避免任务积压。
心跳每个tick轮询已完成Future的异常，将后台故障传播到executor.spin()，使节点退出。
subprocess及文件操作均在状态锁外执行。
状态锁只保护共享状态及就绪发布，故障和心跳使用同一把锁。

模式变化立即将验证值撤销并递增版本号。参数设置／读回捕获其启动时的模式版本，
返回时只接纳当前版本结果；Land后又切回原模式，也不能接纳此前在途的旧结果。
1.2秒PX4预热等待从参数设置完成的仿真时间开始计算。
状态过期不凭空生成模式切换；新的有效模式消息仍可触发映射。

ready=true必须同时满足：

- 未锁存故障，实际状态消息在2仿真秒内且时钟未倒退；
- 当前模式要求耦合且读回为0，设置完成后已过1.2仿真秒；
- 最近成功动态验证从**读回开始时刻**起算，在仿真时间与单调墙钟上均未超过
  `VERIFICATION_MAX_AGE_NS`规定的有效期（数值只在监控脚本维护）。

有效期到达时发布false，不能无限重复旧验证。较慢但仍有效的检查期间，
心跳可以继续发布true；超出有效期后需等新的有效验证恢复。
模式变更、未验证或过期时照常每0.1仿真秒发布false。
时钟回退后必须重设、验证并重新等待预热。
这项缓存验证有效期与制导节点0.5秒的**消息接收新鲜度门槛**是不同约束，后者未放宽。

读取失败、2秒墙钟subprocess超时、非有限值或不允许的参数变化会锁存故障，
在锁内发布false，并将异常保存在Future；下一心跳将其传播给执行器，使节点非正常退出。
在途读回不能解除故障；日志／快照写入失败同样退出。
Bool消息无送达确认，节点失联后仍由制导节点的消息新鲜度门控保护。

固定巡检排除动态`MPC_ACC_DECOUPLE`，保留三个`MC_*RATE_K`增益的有限数值调整规则，
其他参数按原1e-4容差检查。快照字段结构保持，actual只含固定巡检结果。
`px4_acceleration_mapping.jsonl`保留原字段，新增`completed_sim_ns`与`read_wall_s`，
分别记录读回结束仿真时间与本次CLI读取墙钟耗时，便于拆分后续调度延迟。
PN、FOV、PI及接近后的动作不变。

[第二轮验证与运行说明](../verification/vehicle-control/2026-11-01-heartbeat-io.md)。
