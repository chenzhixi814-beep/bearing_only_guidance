# attitude 加速度参考观测补齐

attitude tracking 将本次 convert_acceleration 输入的 NED 质心运动加速度参考暂存，只有姿态消息 ROS publish 成功返回后才写入 command_output；随后沿用现有 NED/FRD 观测发布路径。发布失败、清除执行历史、holding 交接时清除待发布参考。没有修改姿态转换、控制门控或配置。

消息语义及入口见 [command_modes.md](../../design/command_modes.md) 和 [字段字典](../../operations/plotjuggler_field_dictionary.md)。参考单位 m/s²；FRD 使用当前实际姿态，参考不等于推力限幅后的运动加速度或实际反馈。

验证：

- 三个 ROS 包构建成功，安装 share/scripts/guidance_node.py 与源码 cmp 一致。
- test_attitude_guidance.py + test_attitude_conversion.py：33 passed；覆盖参考一致性、成功发送 NED/FRD、失败不发送和待发布状态清理。
- 全包 colcon：992 tests，0 errors，6 failures，68 skipped。6 包括两个失败套件计数，实际四个失败用例：test_configuration_contract 的两个 alternative_tuning 用例触发 attitude 禁用 FOV/PI 约束；test_execution_gate 的两个用例没有得到预期 acceleration setpoint。全包回归未通过，未修改这些配置或放宽其断言。
- 使用项目既有 ROS 系统工具链，未安装或迁移依赖；ROS_DOMAIN_ID=173/174 隔离测试，未停止用户会话。未进行新仿真飞行或飞行闭环验收。

重新启动仿真/制导节点后进入 armed+Offboard attitude tracking，在 PlotJuggler 中查看 acceleration_command_ned/vector/x,y,z 与 acceleration_command_frd/vector/x,y,z；原布局可继续使用。未接管时 acceleration_command 同样发布筛选后的参考预览；acceleration_setpoint 保持原有预览语义。FRD 需要可用实际姿态。50 Hz 仿真定时器不代表接收或界面刷新频率。

日志集中在仓库 artifacts/2026-11-05-attitude-telemetry/，仅供验证复现；源码、测试、设计说明为需保留的交付文件。未提交或推送。

## 预览阶段补正

用户反馈起飞前仍缺字段，复核发现未接管的 command_output 分支仍仅允许 acceleration 模式。已移除此模式限定，保持 holding/fault 门控不变。新增未接管的节点 cycle 回归，验证未发送姿态控制消息时 NED/FRD 两话题均已发送。定向测试更新为 34 passed；此前全包结果见上。当前检查时未发现运行中的 guidance_node/foxglove/PlotJuggler 进程，默认 ROS 域中对应话题不存在，因此未验证用户实际界面或连接。
