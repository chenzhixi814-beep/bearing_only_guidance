> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-25 制导执行链路修正

本轮保留原有未提交工作，直接修改当前 checkout；未创建 worktree，未提交 commit。

## 实现与验收边界

- 数学与消息状态机：独立符号、竖直 LOS、移动目标、旋转等价、三方法×三约束模式的固定保持/恢复回归已执行。执行指令采用世界 NED，不添加重力。失视在下一控制周期捕获新鲜有效的 PX4 局部位置与航向，持续保持固定目标，可见且候选可用时直接恢复；无可见性延时或滞回。数据失效、停更和定位失效仍走输入故障，不伪造保持。
- 参数与理想模型映射：已验证计算和未解锁 PX4 参数读回。**这不等于空中加速度接口响应通过。** 零加速度与各轴小阶跃响应仍须操作者手动完成。
- 飞行闭环：**未验收**。未自动解锁、起飞或切模式。不能用未解锁 SITL、公式回放或静态可行性替代飞行验收。

`guidance.yaml` 集中保存默认算法、每个方法的速率/增益/约束模式及共用能力限制。默认 PN + static_filter，其他真值方法也默认 static_filter，velocity_los 为 `'off'`。PN 增益 3、前向加速度 2、共用 accel_max=5、speed_max=30；追踪 speed 与平行接近 closing_speed 分别为 1，速度误差增益分别为 1。追踪速率低于目标速率时不保证追上。

`guidance_config` 选择文件；`guidance_method` 是可选算法入口。旧 `guidance_speed`、`constraint_mode` 和 `pn_*` launch/CLI 参数报错并指向 YAML 字段，不再覆盖/二次裁剪。启动打印并保存最终 `guidance.resolved.yaml`。三方法使用同一个 accel_max；诊断分别保存 unsaturated、nominal、candidate、selected、executed 和 saturation_ratio（实际保留的模长比例）。只有 publish() 成功返回后更新加速度历史与 executed，预览/位置保持不进入该历史。

## 模型推力标定

从实际使用的 x500 SDF 与相机 x500_base 覆盖文件解析：

| 项目 | 本机值 |
|---|---:|
| 总质量（含四个转子） | 2.0643076923 kg |
| 单电机推力常数 | 1.709716e-5 |
| 单电机最大转速 | 1000 rad/s |
| 归一化悬停推力 m×g/(4×k×ωmax²) | 0.29601324183 |
| 旧映射，指令 0.6、最小转速 150 的理想向上偏差 | 约 4.6243 m/s² |
| 新线性映射，标定悬停指令的理想竖直偏差 | 0 m/s² |

加速度实验中同时设置 THR_MDL_FAC=1、SIM_GZ_EC_MIN1…4=0、SIM_GZ_EC_MAX1…4=模型最大转速，配合计算所得 MPC_THR_HOVER，再关闭 HTE。四个相同直立转子、质量/转速/常数、SDF 层级等假设不满足时拒绝启动。优先资源目录固定到所检查的 x500/x500_base。静态筛选与 PX4 使用同一份解析后的映射参数。

这会改变加速度实验中 Acro 的油门曲线；不改质量、电机物理参数或上游 PX4 源码。普通手动和 velocity_los 会话不应用这组推力曲线/HTE 改动。MC_AIRMODE=2 与 MAN_ARM_GESTURE=0 配套，操作者需独立解锁/上锁按钮。启动参数读回保存于 px4_parameters.actual.tsv；有效 joystick 输入出现后独立监视器每 2 秒只读复核参数，保存 px4_parameters.after_joystick.json，失配使会话失败。未收到输入不会生成后一个文件。

## 最近三次异常日志回放

来源为 22:32、22:35、22:37 三次本地会话中的 ULog，完整路径与逐样本向量见 legacy-replay.json（`artifacts/2026-10-25-execution-chain/legacy-replay.json`；原始产物已清理，仅保留报告）。`scripts/replay_execution_chain.py` 独立使用向量投影计算 PN，显式重建旧二次上限；分别保存未限幅公式、限幅结果、接收轨迹、飞控局部位置控制器采用的加速度与本机估计运动加速度。

| 会话 | 请求/实际上限 m/s² | 加速度样本 | 进入时速率 m/s | 重建误差中位数/最大值 m/s² | 首次位置保持距首条加速度 |
|---|---|---:|---:|---:|---:|
| 22:32 | 10 / 5 | 48 | 37.36 | 0.0349 / 0.2242 | 3.2 s |
| 22:35 | 20 / 5 | 20 | 52.38 | 0.0327 / 0.1295 | 3.6 s |
| 22:37 | 20 / 5 | 24 | 51.67 | 0.0477 / 0.1700 | 1.8 s |

三次初始参数均为 THR_MDL_FAC=0、SIM_GZ_EC_MIN1=150、MPC_THR_HOVER≈0.6、MC_AIRMODE=1、MAN_ARM_GESTURE=1。它们支持链路/配置问题的判断，不能证明“PN 公式算反”。回放采用最近 ULog 真值与控制器样本，**不是原 ROS 同步快照的精确重放**；记录了采样时差，不能将采样误差解释为公式误差，也不能把瞬时指令与瞬时运动差直接判为内环误差。

## 人工接口与飞行验收步骤（待执行）

使用 `enable_guidance:=true guidance_interface_test:=true` 启动同一标定会话，启动器将制导节点替换为阶跃工具，禁止两个轨迹发布者并行。该工具等待操作者通过 `/sim/interface_test/command`（geometry_msgs/Vector3）选择零或单轴 ±1、±2 m/s²；手动阶段只有心跳，armed+Offboard 才发布加速度。命令示例见 [包 README](../../../bearing_only_guidance_sim/README.md)。工具没有解锁、起飞或切模式接口。

先由操作者手动建立稳定低速空中状态、触发接口试验。`interface-test.jsonl` 保存命令、实际发布记录、真值速度差分加速度、速度、倾角与模式状态。只在低速、姿态与阶跃响应均稳定的窗口统计：零指令竖直平均偏差绝对值 <0.3 m/s²，各轴 ±1/±2 的平均误差绝对值 <0.5 m/s²；保留瞬态和窗口边界证据，未达标继续定位映射/内环，不进入闭环验收。

接口通过后，三种方法分别由操作者从运动中的 Acro 切入 Offboard，记录完整 ROS 诊断与 ULog。覆盖包络内接管、超速约束不可行后的固定保持减速、失视持续保持、重新可见立即恢复、再次失视及人工退出/解除 armed。保持允许先减速、过冲后回到固定位置，不承诺瞬停或任意初态成功拦截。数据故障继续单独验证。

物理 joystick 接入后的真实参数复核仍须操作者确认；自动测试中的合成外发话题只检验监视器路径，不能代替硬件输入验收。相机 ros_gz_bridge 关闭时的 -11 按独立退出问题记录，不纳入制导数学/接口响应结论。

## 本轮实际验证结果

最终补充了名义候选复核也必须满足求解预算的检查；对应纯函数测试与 ament 全量回归通过，并在最终安装代码上再次运行 PN + static_filter 未解锁会话（1 passed（`artifacts/2026-10-25-execution-chain/final-filter-pytest.txt`；原始产物已清理，仅保留报告））。

| 检查 | 结果 | 证据 |
|---|---|---|
| 独立数学、配置、模型、发布失败与保持状态机 | 133 passed | focused-pytest.txt（`artifacts/2026-10-25-execution-chain/focused-pytest.txt`；原始产物已清理，仅保留报告） |
| colcon build（ROS 2 Lyrical，显式 /usr/bin/python3） | 三包成功 | build.txt（`artifacts/2026-10-25-execution-chain/build.txt`；原始产物已清理，仅保留报告） |
| ament / colcon test-result | 425 tests，0 errors，0 failures，55 skipped（含显式 opt-in SITL） | ament-results.txt（`artifacts/2026-10-25-execution-chain/ament-results.txt`；原始产物已清理，仅保留报告） |
| 三真值方法×三约束模式 + velocity_los，target_point 未解锁会话 | 10 passed；零轨迹；参数读回与 HTE 检查通过 | unarmed-matrix-pytest.txt（`artifacts/2026-10-25-execution-chain/unarmed-matrix-pytest.txt`；原始产物已清理，仅保留报告）、详细会话（`artifacts/2026-10-25-execution-chain/unarmed-matrix.json`；原始产物已清理，仅保留报告） |
| 无相机的独立阶跃工具，未解锁门控、合成 joystick 触发实值检查 | 1 passed；心跳存在，轨迹为零；Airmode=2、gesture=0、THR_MDL_FAC=1、电机最小值=0 | interface-unarmed.json（`artifacts/2026-10-25-execution-chain/interface-unarmed.json`；原始产物已清理，仅保留报告）、pytest（`artifacts/2026-10-25-execution-chain/interface-unarmed-pytest.txt`；原始产物已清理，仅保留报告） |
| 旧 launch 参数冲突 | `pn_accel_max:=20` 在进程启动前明确报错，指出 accel_max YAML 字段 | retired-argument.txt（`artifacts/2026-10-25-execution-chain/retired-argument.txt`；原始产物已清理，仅保留报告） |
| 零/小阶跃空中接口响应 | **未执行，未通过验收** | 等待操作者 |
| 三方法人工闭环、物理 joystick 接入 | **未执行，未通过验收** | 等待操作者 |

矩阵中的 10 次相机会话均在关闭时记录 camera ros_gz_bridge=-11，`clean_shutdown=false`。测试通过只表示上述门控、计算和参数检查通过，**不能写作干净关闭通过**。对应退出码保留在详细会话 JSON；无相机的阶跃工具会话正常结束。

跟踪与保持消息的控制层级和 NaN 字段对照了 [PX4 Offboard 接口说明](https://docs.px4.io/main/en/flight_modes/offboard)。当前实现始终留在 Offboard，通过 acceleration/position 心跳选择接口，不请求 PX4 Position/Hold 模式。

复现入口：

```bash
source /opt/ros/lyrical/setup.bash
source /home/lazzzy/Projects/ros2_ws/install/setup.bash
# 在源码 checkout 中执行；以下两项从不自动解锁/起飞/切模式
GUIDANCE_SITL_TEST=1 python3 -m pytest bearing_only_guidance_sim/test/test_sitl_acceptance.py -k 'test_guidance_session and target_point' -q
GUIDANCE_SITL_TEST=1 python3 -m pytest bearing_only_guidance_sim/test/test_sitl_acceptance.py -k test_interface_tool_unarmed_and_mapping_monitor -q
```
