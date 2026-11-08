# 2026-11-08 机型配置合并验证

按用户要求，将独立参数基线合入 config/custom_drone.yaml 的 parameters，按 Pitch、Roll、Yaw 排列 K/P/I/D 和 Acro 满杆角速率。物理配置逐字段、全部15项控制参数逐值与合并前一致，包括Pitch/Roll满杆166°/s、Yaw满杆100°/s及K=1/1/0.28；无调参。机型身份仍为custom_drone、22000。

删除源码及安装目录的旧参数文件与parameter_baseline.py入口，启动只使用vehicle_performance_config。vehicle_parameters.py保留白名单/范围校验、启动读回检查及标准QGC导入；导出完整机型配置，保留物理字段、未选择参数和三轴分组。旧parameter_baseline启动参数明确报迁移提示。

- 全套pytest：925通过、65跳过；相关colcon测试及test-result见归档。
- colcon构建在/home/lazzzy/Projects/ros2_ws完成，安装配置与源码逐字节一致。
- 新的未解锁会话runtime-merged达到READY；SYS_AUTOSTART=22000，15项启动实际读回均与统一配置一致。
- 所有本次会话均已结束，shutdown_complete=true。未重新进行飞行测试；用户此前报告手动飞行及自动制导正常，本次仅验证配置合并及加载，未将其冒充新飞行验收。

归档位于[data/merged-vehicle-config-2026-11-08](../../../data/merged-vehicle-config-2026-11-08/)：physical-before.yaml、controls-before.yaml为合并前证据；merge-equivalence.json、installed-session-check.json及测试/构建日志为验证证据；runtime-merged为原始会话，check_session.py仅供复现。未提交、未推送、未清理用户数据。

当前操作见[统一机型配置指南](../../operations/custom_drone_configuration.md)。旧独立化报告描述的是当时实施状态，后续以本报告与统一配置为准。
