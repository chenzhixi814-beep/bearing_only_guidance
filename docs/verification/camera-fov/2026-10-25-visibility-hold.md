> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 真值持续计算、可见执行与固定位置保持验证

本轮保留原有未提交修改，在当前 checkout 实施；未提交 Git commit，未创建 worktree，未发送解锁、起飞或模式切换命令。

## 实现与自动测试

真值方法先计算，再独立选择执行接口。手动阶段持续计算和准备心跳、零轨迹；armed+Offboard 中实际目标中心可见且指令可用即直接接入，不增加低速、倾角、额外边缘裕量、持续可见时间或起步斜坡。实际失视、尚未首次可见、static_filter 无候选/超时均进入固定 PX4 局部位置与航向保持，心跳继续并重试；恢复时直接接入当前加速度，允许阶跃。

测试覆盖三方法×三约束模式的跟踪→失视→保持不漂移→恢复→再次捕获→人工退出/重新进入；也覆盖未解锁、带速度与倾角接管、等待首次可见、筛选失败重试、边缘可见但无期望裕量、解除 armed、输入失效、100 ms 真值/局部位置边界、实际发布间隔、重复时间、发布间隔故障、两种轨迹 NaN 字段与心跳标志、诊断序列化失败后正常控制发布。滤波器的 previous 只由执行方记录；离线积分模型显式记录自身历史。

启动相机参数检查新增 rate、near/far、frame/topic 和零杆臂的类型/有效性检查，安装角统一读取相机配置。GuidanceStatus 新增 state 字段，需要重建消息包并重新 source 工作区。

完整 pytest、ament、构建和未解锁 SITL 的最终日志见本页下方归档。SITL 不替代人工飞行闭环测试。

## 离线数学实验

静态扫描与 30 组对照（`artifacts/2026-10-25-visibility-hold/offline/comparison.md`；原始产物已清理，仅保留报告）使用当前速度前向包络 `|v+a·dt|≤30` 和显式模拟执行历史；参数与模型记录在 JSON（`artifacts/2026-10-25-visibility-hold/offline/comparison.json`；原始产物已清理，仅保留报告）。静态扫描 169 个方向、20,449 个网格候选，4,504 个网格候选可行；选择器找到 156/169 个方向的可行候选。

15 个 static_filter 理想积分组合中 12 个达到 10 m；parallel_truth/straight/10、pursuit_truth/straight/20、pn_truth/sine/20 在无可行候选时终止。最大选择器耗时约 23.16 ms，说明 18 ms 是接受结果的协作式截止预算，不能保证 Python 线程在预算内返回。求解耗时受调度影响，重复实验可能改变终止时刻。该模型没有 PX4 位置保持或姿态过渡动态，无解时仍终止数学实验，不能据此评价实际自动恢复或方法优劣。

## 人工闭环边界

仍须人工解锁、起飞并切入 Offboard，验证实际减速定点、保持期间目标不漂移、重新可见后恢复及反复切换。没有自动搜索，保持后静止目标仍在图像外会继续保持。**当前期望姿态可行不保证实际姿态过渡持续可见。** 本轮不增加预测控制、姿态响应模型、优化线程或纯方位估计。

相机 ros_gz_bridge 的关闭 -11 异常继续单独记录；会话 stopped 不等价于 clean_shutdown，测试通过不表示已修复该依赖异常。

## 最终验证结果

- 构建（`artifacts/2026-10-25-visibility-hold/build.txt`；原始产物已清理，仅保留报告）：按工作区规定命令构建 3 个包成功。
- 完整 pytest（`artifacts/2026-10-25-visibility-hold/pytest.txt`；原始产物已清理，仅保留报告）：330 passed、54 skipped；跳过显式启用的集成测试。
- ament 汇总（`artifacts/2026-10-25-visibility-hold/ament-result.txt`；原始产物已清理，仅保留报告）：401 tests、0 errors、0 failures、54 skipped。CTest/pytest 计数口径不同，不相加。
- 未解锁 SITL（`artifacts/2026-10-25-visibility-hold/sitl-pytest.txt`；原始产物已清理，仅保留报告）：12 passed。三方法×三模式×红球 9 会话，另有 velocity_los 红球基线及 pn_truth/static_filter 的 straight/sine 2 会话。全部未解锁、不起飞、不切模式；确认有限预览、心跳、JSON 来源/源与控制时间、零 PX4 轨迹及退出后无会话进程残留。
- 逐会话参数与关闭状态（`artifacts/2026-10-25-visibility-hold/sitl-sessions.json`；原始产物已清理，仅保留报告）：11 个加速度会话只读核对请求与实值一致，水平/上升/下降上限均为 30.0，HTE 均为 not running；保留固定映射和 HTE 停止的原实验设置。启动初期真值可先于模式消息到达，允许 fault 诊断与后续 preview 同时存在于记录中，期间始终零轨迹。

会话汇总（`artifacts/2026-10-25-visibility-hold/sitl-summary.json`；原始产物已清理，仅保留报告）：12/12 会话关闭时相机桥接退出 -11，clean_shutdown=0/12；其他回收检查通过。最大计算周期 9.183 ms，最大关闭时间 1.168 s。这些是实测值，不是实时性保证。
