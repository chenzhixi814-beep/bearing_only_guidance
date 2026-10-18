# 仿真后续调整清单

本文记录当前本地改动审核中发现的六项问题、潜在故障及解决建议，供手动逐项调整。所有待办均未因写入本文而视为已实现；实施后应记录实际验证结果。

## 当前依据与调整约束

- 对比基线：`d630e9c — Initialize bearing-only guidance project`。
- 已有自动化验证：49 个单元用例、5 个真实 Gazebo 集成场景，以及完整启动和 Bridge 抓流检查。详见[启动修复验收记录](verification/2026-10-16-startup-repair.md)。这些结果不等于下面六项边界均已验收。
- 用户后续人工确认：遥控器手动操作及 PJ 曲线监视未发现新问题，补充了此前桌面人工验收的记录。
- 保持三路 `/sim/truth/.../state` 话题名、`EntityState` 类型与字段兼容。2026-10-18 按用户要求，X500 state 的位置原点改为 EKF 参考建立时刻的真值位置；两个目标仍为世界原点，原始世界状态保留在 snapshot。PJ 位置与速度统一使用 state。
- 保留现有 ROS Lyrical/ament 工具链、默认桌面体验和已确定的坐标系约定。不在这些调整中实现测角、跟踪或控制算法。

| 编号 | 问题性质 | 主要故障 | 建议处理顺序 |
|---|---|---|---|
| 1 | 已确认的持续健康检查缺口 | IMU 断流漏报 | 优先 |
| 2 | 重置后的恢复能力有限 | time-only 与完整世界重置均使 PX4 lockstep、IMU、真值和 `/clock` 未恢复 | 明确支持范围 |
| 3 | 已验证并接受的性能及生命周期边界 | 当前测试负载下无持续 RTF 下降；必需运动目标删除会停止插件时钟并触发会话清理 | 保留现有简单结构；性能退化或目标可选需求出现时再改造 |
| 4 | 已确认的版本记录缺陷 | 无法准确追溯试验源码及产物 | 近期 |
| 5 | 清理及安装的异常条件边界 | 残留进程、终端异常、不完整安装 | 近期 |
| 6 | 精确评估前缺失的接口能力 | 时间或空间错配导致误差失真 | 算法精确评估前完成 |

## 1. IMU 持续健康检查不足

### 当前实现与触发条件

相关代码：[session_monitor.py](../bearing_only_guidance_sim/scripts/session_monitor.py)。

监视器启动时设置 `imu = False`，收到一条 IMU 消息后设置为 `True`，之后不再清除。因此，当前检查只能证明“收到过”，不能证明数据仍在持续更新。

可能的触发条件包括 DDS 连接异常、消息导出停止、订阅链路故障，以及 PX4 某个模块异常但进程仍然存活。

### 可能造成的故障

- PJ 的 IMU 曲线停止更新，其他数据和仿真仍在运行，监视器却不报告异常。
- 消费者重复使用旧状态，误以为输入有效；后续算法接入后影响更大。
- 进程存活检查不能发现这类数据层故障。

ROS 导出的 IMU 断流不代表 PX4 内部一定失去 IMU。手动飞行可能继续正常，因此不能用“仍可操纵”证明监视链路健康。

### 解决方案

- [✓] 监视器记录 IMU 时间戳前进的最近墙钟时间；重复时间戳不刷新健康状态，时间戳回退时重建基准。
- [✓] 增加 `imu_timeout`（默认 2 秒）并在持续超限后按现有会话失败策略退出；分别报告消息断流与时间戳停滞。
- [✓] 通过 Gazebo `/world/<world>/stats` 的 `paused` 状态豁免正常暂停；恢复后给 IMU 一个 `imu_timeout` 宽限期。状态消息超过 `max(imu_timeout, 2s)` 未更新时，初始化失败或运行中按暂停状态未知处理并结束会话。
- [✓] 在 0.5×、1×、2× 仿真倍率下运行，确认无异常退出；实测 RTF 分别为 0.5、1.0000225005062613、1.9994531495635943。监视器经两次 1 秒 SIGSTOP/SIGCONT 后会话仍运行，无误报。

不能仅以 `/clock` 不前进判断暂停：Gazebo 卡住时也可能不再推进时钟。

### 验收清单

- [✓] 保持 PX4 与 Agent 存活时停止 uXRCE-DDS 客户端，监视器在 2 秒阈值后报告 IMU 断流并触发会话退出。
- [✓] 持续注入重复时间戳消息并停止 PX4 uXRCE-DDS 客户端，监视器报告 `PX4 IMU timestamp stopped advancing`，重复消息不能维持健康状态。
- [✓] 正常暂停约 10 秒并恢复后未误报；恢复后继续运行至断流测试，监视器保持健康。
- [✓] `[READY]` 后暂停 Gazebo 服务器，监视器报告 `Gazebo world statistics stopped updating; pause state is unknown` 并结束会话。
- [✓] 0.5×、1×、2× 仿真倍率及两次 1 秒监视器调度暂停后均未误报。

### 手动验收：IMU 时间戳回退恢复

在一次新的、正在运行的 SITL 会话中执行。测试发布器持续提供 IMU 消息，在隔离 PX4 DDS 输出后注入时间戳回退：

1. 等待启动终端显示 `[READY]`。
2. 在第二个终端运行以下命令；看到 `[PUBLISHING]` 后保持发布器运行。

   ```bash
   source /opt/ros/lyrical/setup.bash
   source /home/lazzzy/Projects/ros2_ws/install/setup.bash
   python3 /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance/bearing_only_guidance_sim/test/manual_imu_timestamp_reset.py
   ```

3. 在 PX4 控制台输入 `uxrce_dds_client stop`，随后回到第二个终端按 Enter 注入回退。
4. 确认测试终端打印 `[INJECTED]`，主启动终端在之后至少 5 秒内没有 `[SESSION FAILED]`，会话仍运行。
5. 在测试终端按 Ctrl+C 停止合成消息。预期监视器随后报告 `PX4 IMU stream interrupted` 并按策略结束会话。

若步骤 4 在 5 秒内报错，记录完整 `[SESSION FAILED]` 原因；若步骤 5 未触发断流错误，也记录终端输出。

## 2. 重置后的监视状态处理不足

### 当前实现与触发条件

相关代码：[session_monitor.py](../bearing_only_guidance_sim/scripts/session_monitor.py)、[truth_system.cpp](../bearing_only_guidance_sim/src/truth_system.cpp)。

原实现把重置当作重新初始化，并尝试等待组件恢复。SITL 实测表明 time-only 和完整世界重置会使 PX4 lockstep、IMU、真值及 `/clock` 不再同步；自动恢复在当前配置下不可用。继续等待只会保留一层没有实用效果的恢复逻辑。

### 可能造成的故障

- 重置后组件没有同步恢复，继续运行会让 PX4 状态与 Gazebo 模型状态不一致。
- 如果监视器只等旧组件恢复，可能将旧状态误当作新时间段的健康状态。
- model-only 请求没有触发目前可观察的时钟/epoch 信号，监视器无法可靠发现这种重置。

### 解决方案

- [✓] 检测 Gazebo `WorldStatistics.sim_time` 或 `/clock` 回退、真值时间戳回退及 `(run_id, epoch)` 变化。
- [✓] 检测到可观察的仿真重置时立即报告“重置后需重启 SITL”并结束会话；删除 30 秒自动恢复等待和 `[RECOVERED]` 路径。
- [✓] 已确认 time-only 与完整世界重置在当前 PX4 lockstep 配置下均不能恢复；model-only 未触发监视器可识别的重置事件，状态变化仍需实体位姿观测确认。
- [✓] 明确禁止在运行中的 SITL 会话执行 model-only 重置；需要重置时重启整组会话。

### 验收清单

- [✓] time-only 与完整世界重置均被检测；会话不报告恢复就绪，并结束运行。
- [✓] 已记录 model-only 的盲区及运行中不支持的操作约束。
- [✓] 重建后确认重置检测立即退出，并打印明确的重启提示。

移除自动恢复逻辑后，已重新构建并运行包内自动化用例：60 项通过，0 错误、0 失败。2026-10-17 手动确认：time-only 重置后立即报告 `simulation reset detected: Gazebo world statistics time moved backward; restart the SITL session`，启动器随即清理会话。不再等待或验收 `[RECOVERED]`。

### 手动验收：SITL 重置检测与明确退出

先重新构建并在启动终端 source 工作区，确保运行的是当前 `session_monitor.py`。启动 SITL，等待 `[READY]` 后再重置。当前设计不尝试在 PX4 lockstep 内自动恢复；验收目标是检测到时钟回退后立即以清晰原因结束会话。

在另一个已 source ROS/Gazebo 环境的终端，用 Gazebo WorldControl 服务发起重置。先按本次 launch 的 `world:=...` 参数设置变量；省略参数时项目默认是 `baylands`：

```bash
WORLD=default  # 若省略 world 参数则改为 baylands
gz service -s "/world/${WORLD}/control" \
  --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'reset: {time_only: true}'
```

若服务调用超时，不要重复发送；看启动终端是否报告重置失败。预期错误包含 `simulation reset detected` 和 `restart the SITL session`。不要等待 `[RECOVERED]`，该状态已从设计中移除。

2026-10-17 time-only 手动结果：确认 `/world/<world>/control` 必须与本轮 launch 的 `world:=...` 一致。重置触发 `Gazebo world statistics time moved backward`，插件报告 `RESET: rediscovering entities`，PX4 lockstep 将 absolute time 重设到 4000 us；随后 IMU、真值及 `/clock` 未恢复。旧实现等待 30 秒后报告 `reset recovery timeout` 并退出。结论：**time-only reset 在当前 PX4 lockstep 配置下不支持自动恢复；重置后应重新启动整组 SITL。**

同日 model-only 手动结果：本轮以 `world:=default` 启动，因此 `/world/default/control` 路径正确。连续两次请求均返回 `data: true`，表示服务接受请求；日志没有 `[RESET]` 或 `[RECOVERED]`，监视器继续运行。当前监视器通过仿真时钟回退、真值时间戳回退及 `(run_id, epoch)` 变化识别重置；model-only 没有触发这些可观测变化，因此此次结果不能证明模型位姿是否复位，也不能算作监视器恢复测试通过。运行中的 SITL 若重置模型状态可能使 PX4 内部状态与模型状态失配；除非单独验证模型位姿和 PX4 状态，否则建议重启整组会话。

同日完整世界重置手动结果：启动终端出现 `[RESET] Gazebo world statistics time moved backward`，插件报告 `RESET: rediscovering entities`，PX4 lockstep 将 absolute time 重设到 4000 us，随后出现 IMU/气压计/磁力计超时。旧实现 30 秒后报告 `reset recovery timeout: PX4 IMU, complete truth / target motion plugin, Gazebo ROS clock` 并关闭会话。结论：**重置检测有效，自动恢复不支持；当前 lockstep 配置应重启整组 SITL。**

model-only 请求两次返回 `data: true`，但未触发时钟回退或 epoch/run_id 变化，监视器无从可靠识别；运行期间不要使用，需重置模型时重新启动整组 SITL。完整重置与 time-only reset 的恢复能力已由上述会话验证为不支持。

ROS 时间允许暂停及回退，消费者需显式处理：[ROS 时间设计说明](https://github.com/ros2/design/blob/gh-pages/articles/130_ros_time.md)。

## 3. 物理步内发布 ROS 的性能与耦合风险

### 当前实现与触发条件

相关代码：[truth_system.cpp](../bearing_only_guidance_sim/src/truth_system.cpp)。

`PostUpdate` 内直接读取、转换并发布 ROS 消息。它保证同一步采样，但也让物理更新路径承担通信工作。目标运动、真值采样及 ROS `/clock` 由挂在 `target_drone` 上的同一插件承担。

当前尚未测出性能故障。发布是否阻塞取决于 RMW、DDS 配置和运行负载，不能把 `publish()` 当成必定立即返回的操作。可靠写入存在阻塞可能：[Fast DDS 发布行为说明](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/dds_layer/publisher/dataWriter/publishingData.html)。

### 可能造成的故障

- 发布或日志处理变慢，推迟下一物理步，仿真实时倍率下降。
- GUI、操纵响应和数据到达出现延迟，PJ 更新可能成批到达。
- 时间戳仍然一致，但实际运行已变慢；只查采样时间无法发现此问题。
- 删除或损坏运动目标，可能同时失去采样和 ROS 时钟。

是否触发 PX4 的其他故障保护取决于相应时间基准和链路，不能仅凭上述风险认定会失控。

### 解决方案

- [✓] 测量正常运行及 200 ms 慢订阅者压力下的 RTF 和消息频率；均值接近 1×，未观察到持续性能退化。
- [✓] 确认真值发布端和慢订阅端使用 KeepLast、深度 10 的有界历史。
- [✓] 删除运动目标会卸载其模型插件并停止 `/clock`；监视器检测后立即结束整组会话。
- [✓] 保持现有单插件结构，不增加发布线程或世界级插件。当前目标属于会话必需组件，丢失后整组退出符合策略；现有测量没有显示拆分的收益。

物理回调耗时和单次 `publish()` 耗时未单独计时。当前总体 RTF 与慢订阅测试没有显示性能问题，因此不额外加入计时设施；若后续出现持续 RTF 下降，再针对回调路径测量。可靠 QoS 使用有限的 KeepLast 历史，慢订阅者来不及处理时不保证保留每个历史样本。

### 验收清单

- [✓] 记录正常和慢订阅压力场景的实时倍率及主要消息频率；回调和发布耗时保留为性能退化出现后的定向诊断项。
- [✓] 慢订阅者使用 KeepLast、深度 10 的有界历史；200 ms 回调压力下未观察到持续 RTF 下降。
- [✓] 未引入独立发布线程或缓存队列，因此对应的线程退出/重置死锁验收不适用。
- [✓] 保持原真值接口和 PJ 行为兼容；本项未改动接口或布局。
- [✓] 验证运动目标删除会停止共享 ROS 时钟并触发监视器清理；认定必需目标丢失时终止整组会话是当前预期行为，无需拆分时钟插件。

### 手动测量记录

- 首轮 Gazebo `/world/default/stats` 样本中，RTF 约为 `0.9995–1.0007`，step size 为 4 ms，表现接近 1×。目前只记录了启动后的短时样本，不能视为完整 30 秒区间统计。
- Bridge 抓流 30 秒成功：X500 真值 1500 条、固定目标 1499 条、运动目标 1500 条、PX4 IMU 7500 条；三路真值共享时间戳 1499 个。约对应 50 Hz 真值与 250 Hz IMU，流量正常。
- 关闭 PJ 的 30 秒对照轮共 293 个 RTF 样本：最小 `0.963884`、平均 `0.999752`、最大 `1.009848`。后续对照轮共 294 个样本：最小 `0.962815`、平均 `0.999677`、最大 `1.001547`。与关闭 PJ 基线均值相差约 `0.000075`（约 `0.008%`），没有显示持续性能差异；两轮都有短时低 RTF。RTF 只能反映总体仿真速度，不能测出插件回调或 `publish()` 耗时。
- 200 ms 回调延迟的可靠 QoS 订阅测试期间，30 秒 RTF 共 293 个样本：最小 `0.977607`、平均 `0.999910`、最大 `1.017773`，未显示持续变慢。订阅器最终处理 401 条；总运行时间未记录，不能据此推算丢失数或积压时长。发布端和订阅端均为 KeepLast、深度 10，历史队列有界。
- 未单独计时插件回调和 `publish()`；当前总体 RTF 与慢订阅者结果没有给出拆分线程/插件的依据。

### 手动验证：删除运动目标时的会话行为

在独立 SITL 会话中以 `world:=default` 启动并等待 `[READY]`。从另一个已 source ROS/Gazebo 环境的终端删除 `target_drone`：

```bash
gz service -s /world/default/remove \
  --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "target_drone" type: MODEL'
```

2026-10-17 手动结果：`/world/default/remove` 返回 `data: true`；监视器报告 `runtime component lost: Gazebo ROS clock` 并立即结束整组会话。由于真值、运动和 `/clock` 由挂在 `target_drone` 上的同一插件提供，删除模型会卸载插件。该目标目前属于完整会话必需组件，因此将其丢失视为会话失败并清理是可接受行为；只有将来要求目标丢失后仿真仍继续，才需要把时钟生命周期从该模型中拆出。

## 4. 安装后的版本清单取错源码目录

### 当前实现与已确认现象

相关代码：[environment_manifest.py](../bearing_only_guidance_sim/scripts/environment_manifest.py)。

脚本从自身路径向上推导源码仓库根目录。在源码目录中该推导成立，安装到 `install/.../share/...` 后则不成立。实际运行记录中的 `project_head` 和 `px4_msgs_tree` 已返回“不是 Git 仓库”。

### 可能造成的故障

- 仿真能运行，但结果无法准确关联到当时源码和构建产物。
- 只记 HEAD 也不足以识别当前大量未提交及未跟踪的改动。
- 源码修改但未重建时，可能把新源码身份误当成旧二进制身份。
- 迁移机器或复现实验时，出现“版本相同、结果不同”，难以定位差异。

### 解决方案

- [✓] 构建/安装阶段从明确的源码路径生成版本记录，并将记录安装到包 share 目录。
- [✓] 记录构建时提交号、dirty 状态、相关改动文件及 SHA256，覆盖新增但未忽略的项目文件；另记录 vendored `px4_msgs` 文件树摘要。
- [✓] 运行时读取安装记录，不再从安装目录推测源码仓库根目录；源码目录仍可访问时报告构建后的变化。
- [✓] 为安装的采样插件、脚本、消息接口及解析配置记录 SHA256，并比对实际安装文件。
- [✓] 分开记录构建源码清单与安装产物哈希；无法读取的清单或产物带有明确原因。
- [✓] 每次构建重生成，且安装阶段再以实际安装文件覆盖产物哈希，避免把构建目录的二进制误报为安装文件。

2026-10-17 验证：`colcon build --packages-up-to bearing_only_guidance_sim` 成功；从已安装包导入清单后，构建记录可读、源码工作树匹配，当前 21 项安装产物均与记录哈希匹配。未运行测试套件。

### 验收清单

- [✓] 从源码构建后，在安装目录运行能得到正确版本记录。
- [✓] 修改源码而不重建时，通过与记录的源码清单比对报告变化，安装产物身份仍取安装文件实际哈希。
- [✓] 未提交和新增源文件的变化能够区分（`git status` 与 tracked/untracked 文件哈希清单）。
- [✓] 源码仓库不可访问时，安装记录和安装文件哈希仍可读取；访问失败信息明确标记未知。

## 5. 退出清理与 Bridge 安装的异常条件边界

### 5.1 退出清理

相关代码：[px4_terminal.py](../bearing_only_guidance_sim/scripts/px4_terminal.py)。

当前已有进程组信号转发及 TERM/KILL 升级，但包装器被 SIGKILL 时无法执行 `finally`；脱离原进程组的后代不受原组信号控制；`child.wait()` 只等待直接子进程，不能证明所有后代都已退出。清理目前执行两次，且终端恢复或描述符关闭抛出异常时，可能跳过后续清理。

可能的故障包括残留 PX4/Gazebo、端口占用、下次启动遇到旧世界，以及强杀后终端回显状态异常。

解决方案：

- [ ] 将清理集中到一个幂等入口，避免重复执行。
- [ ] 用嵌套 `try/finally` 保证终端恢复、描述符关闭和子进程清理互不阻断。
- [ ] 检查本次会话的后代进程及端口，不能仅以直接子进程退出作为完成依据。
- [ ] 若需要覆盖整个启动器被强杀的场景，使用外部监督，例如 systemd 用户服务/cgroup，按控制组回收后代。
- [ ] 保留手动恢复终端的说明，例如异常回显时执行 `stty sane`。

不要用全局 `pkill px4` 或 `pkill gz` 代替会话级清理，避免误杀其他试验。

验收清单：

- [ ] 正常 Ctrl+C、子进程异常及忽略 SIGTERM 时均有界结束。
- [✓] 自动化子项：`test_cleanup_kills_sigterm_ignoring_group` 对忽略 SIGTERM 的独立进程组执行 TERM/KILL 清理并通过（包含在 `test_runtime.py` 中）。
- [ ] 包装器被强杀后，记录后代回收结果和仍存在的限制。
- [ ] 故障注入到终端恢复或描述符关闭路径后，其余清理仍执行。
- [ ] 进程及端口释放，终端可正常输入和回显，可再次启动。
- [ ] 不影响同时运行的其他会话。

### 5.2 Bridge 安装

相关代码：[install_foxglove_bridge_local.sh](../bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh)。

当前安装器先把旧目录移到备份，再把新目录移入正式位置。两次移动之间被强杀或断电时，正式路径可能缺失；并发安装也可能互相干扰。下载后记录 SHA256 说明实际下载了什么，但不等于重装时已按预期清单验证。

可能的故障包括 Bridge 正式目录缺失、重装版本不一致、包能解压但运行时依赖不完整。当前机器正常使用尚未发现问题，新安装流程还没有真实重装验收。

解决方案：

- [ ] 增加安装互斥，拒绝或等待并发安装。
- [ ] 提供中断恢复记录，并评估“版本目录＋原子切换活动链接”的替换方式。
- [ ] 固定版本重装时比较预期版本、架构及 SHA256，而不只生成新的清单。
- [ ] 切换前做实际加载或启动检查，成功后再清理旧版本。
- [ ] 验证所选目录布局与 CMake 安装打包行为兼容。

验收清单：

- [✓] 安装脚本 Bash 语法检查通过：`bash -n bearing_only_guidance_sim/scripts/install_foxglove_bridge_local.sh`。
- [ ] 下载失败、包损坏、解压失败、切换中断及并发安装不会破坏可恢复性。
- [ ] 预期校验不匹配时明确拒绝。
- [ ] 在临时目录或隔离环境验证完整重装，不直接破坏当前可用安装。
- [ ] 新安装能够实际运行 Bridge，并通过 PJ 所需话题的抓流验证。

## 6. PX4 估计状态与 Gazebo 真值的时间及空间映射

2026-10-18 位置原点补偿：按用户确认的小范围同轴约定，新增 `/sim/truth/x500_0/state_spawn_relative`，以首个有效 X500 真值位置作为出生点并减去该固定平移；PJ 布局三轴位置对比改用此话题。原始世界真值、速度、姿态及采样时间不变；PX4 初始化误差保留，不通过估计值拟合消除。此项只完成出生点位置换算，不代表 DDS 时间对齐已完成。

同日运行中核对发现：首帧原点不能直接视为 EKF 初始化参考位置。当前会话首帧世界 NED 高度为 `-0.2398432 m`，EKF 参考原点对应约 `-0.1430664 m`，两者相差约 `0.0968 m`。减法与符号已由 231 对同时间戳真值核实，但“与 EKF 原点对齐”尚未成立，需修正原点选取依据。详见[位置补偿原点核对](verification/2026-10-18-position-origin-inspection.md)。

2026-10-18 修正实现：保留补偿话题名，将原点改为未受 DDS 时间偏移改写的 `ref_timestamp` 对应的 Gazebo 真值位置；等待有效参考并从真值历史插值，不再使用首帧。平移数值只来自 Gazebo，缺少有效括区时不发布补偿值。静止初始化假设、时钟适用范围和失败行为见[接口约定](design/simulation_interfaces.md)。

按用户最新要求，X500 只保留 `/sim/truth/x500_0/state` 并直接发布补偿状态；删除 `state_spawn_relative`，原始世界位置仍可从聚合快照读取。

修正验收：相关 21 项测试通过，工作区构建成功；实际 Baylands SITL 达到 READY，250 对同时间戳样本验证采用的平移量与参考时刻 Gazebo 真值完全一致，参考时刻为 `2.336 s`、垂向原点约 `-0.141038 m`；旧话题不存在，测试会话正常关闭。见[验收记录](verification/2026-10-18-ekf-reference-origin-fix.md)。

### 当前基础与缺失能力

相关约定：[仿真接口](design/simulation_interfaces.md)、[坐标系定义](design/coordinate_frames.md)。

底层并非完全没有同步：本机 PX4 的 Gazebo 桥接在同步 SITL 时钟，DDS 序列化代码也会对 `timestamp` 和 `timestamp_sample` 加同步偏移。项目尚未把这些关系完整记录、验证并提供给配对与评估逻辑。

真值使用 Gazebo 采样时间，DDS 消息使用转换后的 PX4 时间，到达时间又包含传输与调度延迟。暂停、重置及同步偏移变化均会影响配对。

空间上，两者都采用 NED 轴向不代表原点相同：Gazebo 世界原点与 EKF 局部原点不同；估计器位置、航向和速度还可能重置。比较时也需统一模型原点、质心或传感器参考点。

### 可能造成的故障

- 把不同时刻的数据相减，将时序偏差误认为估计误差。例如 5 m/s 的运动中，100 ms 错配可带来约 0.5 m 的位置差。
- 将固定原点偏移或航向差误认为算法偏差。
- 跨越估计器重置或仿真重置配对，产生跳变和错误统计。
- 后续测角、解耦或误差评估使用不一致的机体参考点。

当前按到达时间显示的 PJ 曲线适合实时观察趋势，不能直接作为同一物理时刻的精确误差依据。这项缺失不说明现有手动飞行或 PJ 抓流发生故障。

### 解决方案

- [✓] 建立离线评估入口 [`aligned_evaluator.py`](../bearing_only_guidance_sim/scripts/aligned_evaluator.py)，输入独立 JSONL 记录与标定文件，保留原始消息和现有 PJ 数据流。
- [~] 核对本机 PX4 uXRCE-DDS 时间转换源码：同步偏移加到 `timestamp` 和 `timestamp_sample`；关闭同步时不加偏移。DDS 会话偏移并不直接给出 Gazebo 仿真时钟映射；每段实际映射仍需独立标定，格式见[评估记录与标定格式](design/aligned_evaluator.md)。
- [✓] 按采样时间做真值括区插值，支持最大括区间隔；拒绝最近到达配对和无限外推。
- [~] 定义并验证空间旋转矩阵格式及 `p_N = R_NG p_G + translation_N_m` 方向；实际空间变换和参考点的独立标定仍未提供。
- [✓] 映射段绑定 PX4 位置、速度、航向和四元数重置计数；计数不匹配时拒绝评估。
- [✓] 通过 run_id/epoch 与显式映射段约束配对；映射无效、过期或真值区间过大时输出无效原因。
- [✓] 结果写到标准输出的独立 JSONL，不重写原时间戳或状态。

不要随意对整段轨迹做最佳拟合来消除偏差，否则可能把真实估计误差一起消掉。应使用已知初始化条件或独立标定依据，并记录标定误差。

### 验收清单

- [ ] 已知运动场景中，时间配对误差在明确范围内，且不随消息传输延迟改变。
- [ ] 覆盖仿真倍率变化、暂停/恢复、DDS 时间偏移变化及重置。
- [ ] 已知空间偏移和姿态下，变换方向、单位、四元数约定和参考点一致。
- [ ] 重置或映射失效后，不产生跨段或伪装有效的误差统计。
- [ ] 原 PJ 监视方式和布局仍然可用。

## 实施记录

建议顺序：先处理 1、2，再处理 4 和 5；3 先测量后改造；6 在精确算法评估前完成。每项修改分别验证，避免把多种故障来源混在一次大改中。

| 编号 | 实施日期 | 实际修改 | 验证结果与证据 | 剩余限制 |
|---|---|---|---|---|
| 1 | 2026-10-17 | 增加 IMU 时间戳进展与墙钟超时检查；以 Gazebo world stats 识别暂停并处理恢复宽限和状态失联；新增 `imu_timeout` 参数。 | 包级 58 项测试通过。人工 SITL：正常暂停约 10 秒后恢复未误报；断流测试后会话按预期退出；重复时间戳持续发布时报告 `PX4 IMU timestamp stopped advancing`（日志：`/home/lazzzy/.ros/log/2026-10-17-00-24-00-073776-lazzy-1632338`）；0.5×/1×/2× 均无异常退出，RTF 分别为 0.5、1.0000225005062613、1.9994531495635943；监视器两次 1 秒 SIGSTOP/SIGCONT 后会话仍运行；运行中暂停 Gazebo 服务器后报告状态未知并按策略退出（日志：`/home/lazzzy/.ros/log/2026-10-17-00-50-05-298348-lazzy-1661334`）。 | 时间戳回退后的恢复仍待验收。 |
| 2 | 待填 | 待填 | 待填 | 待填 |
| 3 | 2026-10-17 | 测量正常运行和 200 ms 慢订阅者压力下的 RTF/流量；验证删除运动目标后监视器因 ROS clock 丢失立即清理会话。依据结果保留单插件结构，不增加线程或世界级插件。 | 关闭 PJ 30 秒 RTF 均值 0.999752；后续对照轮 0.999677；慢订阅者期间 0.999910。抓流约 50 Hz 真值、250 Hz IMU；慢订阅者处理 401 条，QoS 历史深度 10。删除 `target_drone` 服务返回 true 后报告 `runtime component lost: Gazebo ROS clock` 并退出。 | 未单独计时回调和 `publish()`；若将来观察到持续 RTF 下降，再做定向测量。 |
| 4 | 待填 | 待填 | 待填 | 待填 |
| 5 | 2026-10-17 | 未修改第 5 项代码；按用户要求对可自动执行的现有验收做检查。 | `test_runtime.py`：10 项通过，其中包含忽略 SIGTERM 的进程组清理故障用例；Bridge 安装脚本 `bash -n` 通过。 | Ctrl+C 桌面退出、终端恢复故障注入、进程/端口释放及 Bridge 隔离重装仍需后续手动验收。 |
| 6 | 2026-10-17 | 新增只读离线对齐评估 CLI 和记录/标定格式说明；梳理本机 PX4 uXRCE-DDS 同步偏移源码。 | Python 语法编译通过；尚未执行仿真数据评估。 | 本机 Gazebo↔PX4 时间映射、`T_NG` 与参考点尚无独立标定数值；需要实验标定后才能验收精确误差。 |
