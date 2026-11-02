> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

> 最新验证：模式切换后的悬停Land与同会话两次Return通过；PN门控接管通过，但高速PN试验的Land收尾超时，不能宣称完整飞行通过。累计20/300次启动。见 [当前报告](../../../design/offboard_acceleration_mapping.md#历史验证结果旧策略仅offboard为0)。

> 当前采用用户指定的模式规则：Offboard时false，其他模式true；由现有参数监视器动态管理，不修改PX4源码。下面全局true与接地源码补丁仅为历史对照/未采用方案。见 [当前切换流程](../../../design/offboard_acceleration_mapping.md)。

> 最新决定：用户要求保留制导指令跟随关系，已撤回默认true，恢复false。下文解耦通过记录仅作为根因对照证据，不是当前默认配置的验收。拟以PX4接地分支最小修复替代，尚未应用到外部PX4源码。

# 默认落地修复：自动回归通过，QGC实操待验收

## 最新结果（2026-10-29）

根因是PX4接地后内部向下100 m/s²的收推力指令，遇到 `MPC_ACC_DECOUPLE=0`，被转换成82°倾角指令，随后电机差动推倒机体。支撑盒实际已加载，独立无电机落地检查能稳定支撑。旧三次健康记录不能证明落地稳定。

已将唯一配置来源 `guidance.yaml` 的 `acceleration_decoupled` 改为true，同时用于PX4参数和本项目映射计算。未修改PX4上游、质量、惯量、PID、PN增益和落地检测门槛。没有强制disarm，也没有扩大支撑。

| 回归 | 接地后最大倾角 | 10 s最大水平漂移 | 最大水平速度 | 结果 |
|---|---:|---:|---:|---|
| 单参数对照，default，Offboard→Land | 0.097° | 0.000286 m | 0.00482 m/s | 通过 |
| 安装默认，default，Auto Takeoff→Land | 0.065° | 0.000188 m | 0.00238 m/s | 通过 |
| 安装默认，default，Auto Takeoff→Land | 0.154° | 0.000446 m | 0.00846 m/s | 通过 |
| baylands同会话第1次 | 1.923° | 0.000057 m | 0.00077 m/s | 通过 |
| baylands同会话第2次 | 1.922° | 0.000011 m | 0.000073 m/s | 通过 |

均在Land后30秒内正常解除武装，并继续观察10秒。三次default中首例采用临时单参数配置，后两例使用已安装的新默认。baylands用新默认且两次均未进入Offboard，不改出生点。详见 结果与来源哈希（`fixed-landing-evidence.json`；原始产物已清理，仅保留报告）、控制指令时间线（`landing-control-evidence.json`；原始产物已清理，仅保留报告）、[参数原理和制导影响](../../../history/px4_acceleration_decoupling.md)。

源码与工作区安装配置已核对；各新会话参数读回 `MPC_ACC_DECOUPLE=1`。首次全套colcon663 tests、0 errors、0 failures、64 skipped；之后更新记录器/回归工具并通过映射/跟踪/落地评分针对测试144 passed。同一会话重复起降已实际运行验证工具流程。最终工作区重新构建、对应colcon针对检查亦通过（汇总635 tests、0 errors、0 failures、64 skipped；该汇总包括保留结果，不表示重跑整套）。无PX4会话遗留；没有提交或推送。

当前累计15次启动，剩余285次：原9次，加未解锁运行时诊断1次、无电机接触诊断1次、解耦对照1次、默认回归2次、baylands双循环1次。全部写入共享launches.jsonl；一次启动中的两个起降循环按一个启动计数。原失败和旧判据result.json保留，不覆盖。

QGC原生按钮路径尚未操作，不能宣称该项已验收。按下文步骤用普通默认launch复验。制导映射已有单元测试覆盖，但解耦会影响同时进行水平/垂直加速的实际响应；旧PN飞行结论不能直接迁移，尚未重新调参。

---

## 历史阻断记录（修复前）

2026-10-29：已接入默认支撑，但落地问题未解决，PN搜索不启动。

## 结果

- 默认 `custom_drone.yaml` 增加 0.24×0.24×0.01 m 支撑碰撞盒；原圆柱保留，质量、质心、惯量、转子和推力配置未改。旧两份配置保存在 `config-baseline/`，原始试验归档未删除。
- 工作区构建通过；源码与安装 YAML 字节一致。新会话生成支撑位姿 z=-0.3395 m，底面 z=-0.3445 m。`default-model-evidence.json` 保存生成 SDF 哈希及三个历史健康来源映射。
- 新版默认配置未解锁释放检查通过，正常退出。归档：`/home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/default-release-a1/`。
- 第一轮 default 世界起飞/悬停/Land 回归失败。真值仿真时间 39.18 s：高度1.722 m、倾角0.12°；42.58 s：高度0.173 m、倾角6.27°；45.98 s：高度0.079 m、倾角104.26°。46.18 s解除武装，之后持续侧倒。
- 该次启动时脚本尚使用旧的响应/解除武装判据，因此 `result.json` 中的 acceptance_passed=true **不是落地验收通过**；独立 `landing-assessment.json` 明确否决，原文件保留。后续脚本已接入接地稳定性判据，缺失证据也判失败。
- 复核原三次健康通过的末尾真值倾角分别为104.27°、104.62°、105.11°。它们只能支持响应和正常解除武装，不能支持落地不倾倒。生成物理文件一致也不能证明接触运行有效。

## 当前诊断边界

现有证据说明正常解除武装与落地稳定必须分别验收；0.24 m支撑方案尚不足以证明修复。接地前姿态接近水平，接地后快速倾倒。需进一步核对Gazebo实际加载的展开模型及接触、模型/链接参考点和初始位置。没有扩大支撑、调PID、放宽门槛或强制解除武装。

本次记录器发现 vehicle_status 和 command_ack 的版本化topic名称需分别使用 v4、v1，已修正；该次旧名称订阅为空。ActuatorMotors未由当前PX4 DDS输出，电机证据需从该次ULog补齐。不能把空文件当作观测到零输出。

## 运行与待验收

QGC本地原生界面无法通过本会话现有浏览器自动化工具操作，尚未实操验收。修复接触根因后，先通过三次自动回归，再执行普通默认baylands路径：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

另一个终端在相同ROS环境运行被动记录器（输出目录必须不存在）：

```bash
python3 /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/bearing_only_guidance_sim/test/record_qgc_landing.py /home/lazzzy/Projects/ros2_ws/experiment_data/pn_tuning_2026-10-29/qgc-landing-a1
```

QGC起飞至10 m，短时悬停，点击降落；解除武装后观察10秒。同会话再做一次。记录器不发送控制命令，Ctrl+C关闭归档。启动前应核对topic发现及数据接收；当前文档提供步骤，不声称记录器已在QGC会话运行。

## 验证、预算和保留项

首次整套colcon：657 tests，0 errors，0 failures，64 skipped。落地评分与恢复检查针对测试3 passed；新增测试已登记到CMake。最终工作区重建及落地/恢复/健康/机体针对colcon检查通过，汇总634 tests、0 errors、0 failures、64 skipped（选择执行后的汇总不等同于重新运行整套）。没有提交或推送。

账本原7次，本轮新增释放检查与落地回归各1次，累计9次，剩余291次。账本与所有原始记录仍在上述experiment_data根目录。保留配置基线、失败attempt及独立判决；构建目录、测试日志仅供复现。曾误在仓库根执行构建，产生被gitignore忽略的build/install/log；正式验证和运行使用工作区根的安装目录，未清理用户数据。

未完成：根因最终闭合、三次落地回归、QGC两次起降、完整阶段调度、冒烟、PN搜索及holdout。按落地失败停止批次规则，当前不推荐新PN参数，制导默认值保持。
