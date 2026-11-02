> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 2026-10-19 公共基础设施归属 world 与目标删除回归

问题根因：公共 TruthSystem 曾由 target_drone 的 SDF 加载，删除该模型连带卸载唯一 ROS 时钟，session_monitor 因关键组件丢失关闭整组会话。

修复：公共插件由 load_world_system.py 通过 `/world/<world>/entity/system/add` 服务显式挂载到 world；C++ Configure 检查 World 组件，拒绝任何模型挂载。目标生成脚本不携带公共插件。world 系统按名称查找当前实体，目标不存在时跳过其运动/采样，不退出公共系统，也不自动重建已删除目标。

TruthSnapshot 增加 x500_valid、target_point_valid、target_drone_valid。每个实体独立采样、独立失效；缺失数据填 NaN，Header 保持当前采样时间，其他实体正常输出。sim_truth 仅发布有效实体，seeker 只依赖 X500 和所选目标；删除未选目标不影响制导。删除所选目标会输出无效观测、停止心跳和轨迹，保留 PX4 的 Offboard 丢失处置；Gazebo 不因目标删除退出。监视器仍将 X500 真值失效或公共时钟丢失视为关键故障。

## 验证

- 从工作区根目录构建三个包通过；消息定义变化后已重新 source 安装空间。
- 完整 ament 单元测试通过，包含有效标志消费、缺失未选目标仍有测角、目标监视单独停发。
- `GUIDANCE_GZ_TEST=1 python3 -m pytest bearing_only_guidance_sim/test/test_gazebo_integration.py -q`：5 passed，覆盖 hover、line、circle、0.5×/1×/2×、暂停恢复与 reset。每个场景依次删除 target_drone、target_point、X500，确认对应状态无效且 NaN，仍有唯一时钟及持续快照，Gazebo 进程继续运行。新增时钟订阅曾因测试 QoS 不匹配失败，改为 sensor_data 后全部通过。
- 新启动完整无界面 PX4 SITL：world 服务加载公共系统成功，完整会话与制导均进入 READY；未解锁或切模式。
- `manual_world_target_removal.py` 在该专用测试会话实际删除两个目标，结果见 JSON（`artifacts/2026-10-19-world-target-removal.json`；原始产物已清理，仅保留报告）：
  - 删除 target_drone 后 2 s：100 个快照、501 个时钟、100 个心跳；X500/红球有效、无人机目标无效，seeker valid 与 guidance ready 均 true。
  - 删除 target_point 后 2 s：100 个快照、501 个时钟、0 个心跳；X500 有效、两个目标无效，seeker valid 与 guidance ready 均 false。
- 实际 SITL 日志目录：`/home/lazzzy/.ros/log/2026-10-19-03-15-37-712234-lazzy-218572`。删除后无 SESSION FAILED；验证完成后由 launch SIGINT 正常关闭。

这次只读和删除测试针对专用未解锁仿真，不代表飞行中删除当前跟踪目标后的 PX4 降级动作已经人工验收。复用本脚本会真正删除目标，只应用于专用测试会话。

改动保持未提交；用户下次启动前应重新 source 工作区并重启仿真/PJ，避免旧 TruthSnapshot 消息定义混用。

## 后续修复：baylands 启动时序

用户实际 baylands GUI 启动失败。复现发现 system/add 服务已经公布，但 ECM 中 world 尚未构造：插件 Configure 收到 entity=0，按 World 组件查询同样返回 0。旧加载脚本仅等服务出现就提交请求；default 加载较快，先前验证未覆盖该条件。旧 Configure 还会抛出 runtime_error，导致 Gazebo 服务器终止。

修复后的 loader 先订阅 Gazebo 原生 `/world/<world>/stats`，必须收到 iterations>0 的统计，再在服务可用时提交插件。没有使用固定启动延时或硬编码世界实体 ID。Configure 对无效/非 world 挂载输出包含实体 ID 的诊断后停用插件，所有更新回调检查初始化状态，不再由这个错误抛异常终止服务器。

Gazebo 10.5 的 [SystemManager 实现](https://github.com/gazebosim/gz-sim/blob/gz-sim10_10.5.0/src/SystemManager.cc) 中，system/add 的成功回复只表示请求已入队；实体 ID=0 时实际 world 解析发生在后续处理队列时，因此不能把服务回复当作插件已经成功挂载。

验证结果：

- 构建通过，完整 colcon 汇总 132 tests，0 errors，0 failures，0 skipped。
- 新增确定性回归：服务已出现但尚无有效 stats 时不提交插件；iterations=0 仍不提交；无有效统计则超时。
- 五个真实 Gazebo 场景改为通过实际 loader 动态挂载公共插件，再检查轨迹、暂停/reset 与模型删除。hover、line、circle 0.5×/1× 通过；2× 场景曾因测试在 loader 子进程尚未退出时立即 poll 误报，改为有界 wait 后该场景单独重跑通过。
- baylands 无 GUI SITL 正常达到完整 READY 和制导 ready；运行目录 `/home/lazzzy/.ros/log/2026-10-19-03-24-52-747927-lazzy-229790`。
- 在该 baylands 专用未解锁会话重跑目标删除：删除 drone 后红球制导保持就绪且有心跳；删除红球后无效测角、0 心跳，公共时钟继续。见 baylands 删除证据（`artifacts/2026-10-19-baylands-world-target-removal.json`；原始产物已清理，仅保留报告）。
- baylands + GUI + camera_follow=true 启动也通过：日志有 `Starting gz gui`、完整会话 READY、制导 ready 和 `Following x500_0`，无挂载错误。运行目录 `/home/lazzzy/.ros/log/2026-10-19-03-26-40-356464-lazzy-233670`。未启动 QGC，未解锁或切模式；验证后向 launch 发送 SIGINT。

原 world SDF 的 relative_to 警告仍存在，但修复后的同一世界可正常启动，未修改仓库外 world 文件。修改保持未提交。
