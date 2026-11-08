# 2026-11-08 自定义模型独立化验证

本次在当前 main 直接实施，未建分支/工作树，未提交或推送。moment_constant=0.01、初始三轴 RATE_K=0.28、实体/话题/消息字段保持。物理模型及参数基线已安装；外部 PX4 新增 airframe 22000 并注册一次，已重建。

## 结果与边界

| 检查 | 结果与证据 |
|---|---|
| 迁移前测试 | 877通过、69跳过、6失败。两个配置传播用例需显式 acceleration 模式；两个执行门用例需固定 acceleration+truth；绘图用例不应固定用户布局方向；接触测试的 moment_constant 旧断言改为0.01。只修改测试假设，未改产品布局/飞行参数 |
| 模型等价 | 质量、质心、机身/汇总惯量、分配参数 rtol=1e-9、atol=1e-12；规范化传感器XML及电机参数/接口一致。model-equivalence.json |
| 无运行模型继承 | 对不存在的PX4目录仍可生成模型；模板无include/嵌套模型、无X500 URI/网格/资源链接。运行只复制项目模板与STL |
| SDF与实际加载 | gz sdf -k 返回Valid；保留gz_frame_id扩展警告。默认模型与启用相机模型均实际加载并READY；日志里的spawn解析路径为会话models/custom_drone/model.sdf |
| airframe | 源、PX4注册目录、构建产物SHA256均为5b52c1d779badcb3286d02d8f28de791af413ae7b0c01fc9fadaef21312bb3ca；注册计数1；--check/--apply幂等；未知文件/身份冲突测试通过 |
| 全新rootfs | 新目录无共享BSON导入；rcS自动初始化SITL校准标识。SYS_AUTOSTART读回22000；默认三轴0.28；未增加校准种子 |
| 未保存改动隔离 | isolation-unsaved会话把滚转K临时改为0.47，结束后isolation-fresh读回0.28 |
| 保存后加载 | 从已结束会话和标准五列测试文件保存基线，新会话读回0.31/0.32/0.33；启用相机后READY。导出文件为合成格式验证fixture，不宣称来自QGC实际人工调参 |
| 非法输入 | 基线schema/机型/ID、白名单、范围、非有限值、覆盖强制键；QGC缺失/重复/类型/CSV；未结束会话、错误机型、安装目录输出均拒绝。预览不写，备份与原子替换测试通过 |
| 原生X500 | 实际make px4_sitl gz_x500启动成功，随后SIGINT；两份源模型及4001 airframe哈希与迁移前一致。不比较原生启动会写的build参数文件；未做原生飞行验收 |
| 环境 | 现有清单补入imu-sample-time/rate-telemetry补丁，五个补丁均already_applied；记录PX4 HEAD、airframe与模型来源；更新environment/baseline.json |
| 解锁 | 单独发出普通commander arm，未force。CLI返回0不等于解锁成功：日志Arming denied，状态Disarmed。本次未运行QGC，持续健康失败是No connection to the GCS；启动早期system power unavailable随后消失。没有添加电源/链路检查绕过 |
| 人工飞行与闭环 | 人工解锁、悬停、三轴响应和制导闭环待验收；本次不提供首次接近距离、失视或饱和改善结论 |

启动校验曾发现MPC_ACC_DECOUPLE的竞态：模式管理在rcS读回前已将1切到0。已让该动态键沿用原模式管理并验证0/1合法性，固定映射和基线初值仍严格验证。最终默认会话runtime-final达到READY；所有自建会话均已停止、shutdown_complete=true。

## 测试与部署

普通全套pytest最终909通过、65跳过（实际Gazebo/飞行类按原有环境开关选择）；colcon构建、测试及test-result在/home/lazzzy/Projects/ros2_ws执行。colcon最终结果见集中日志。偏航测试使用实际生成的CT/KM和本机ControlAllocator.cpp的0.05弱轴规则，保持矩阵秩4；单位CT会丢失偏航行。

当前默认配置仍为三轴0.28；往返验证基线为data/baselines/verification-custom-drone.yaml，只供复现，不是推荐飞行调参值。源码与安装默认配置哈希、安装airframe及模型在最终构建后再次核对。

## 产物位置与保留

集中归档：[data/migration-2026-11-08](../../../data/migration-2026-11-08/)。其中：

- before-hashes.json、effective-calibration.json、effective_models、custom_drone.yaml、x500*.sdf、4001_gz_x500、px4-diff.patch、environment-before.json：迁移前证据，建议保留。
- model-equivalence.json、isolation-results.json、native-x500-result.json、arming-attempt.json、environment-after.json、sdf-check.log、final-tests.log、colcon-*.log：验证结果，建议保留。
- runtime-*、isolation-*：原始会话及日志，包含失败尝试与最终结果；未自动清理。
- check_*.py、verify_model.py、distinct-gains.params、independent-models*：仅供复现，不作为运行配置；不会自动加载。
- [data/airframe-install-backups](../../../data/airframe-install-backups/)：外部PX4修改前的CMake备份、restore.json；恢复需先检查后续外部修改，再按操作指南重建。

操作见[基线指南](../../operations/custom_drone_baselines.md)，原理及输入输出见[设计说明](../../design/custom_drone_independence.md)。下一步由操作者连接QGC和遥控，在同工况下分别验收解锁、人工悬停/三轴响应、制导闭环；记录首次接近最短距离、失视、推力/倾角饱和并区分仿真秒与墙钟秒。
