> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 自定义机体质量属性和电机几何接入

已将用户确认的 CAD 数据接入 Gazebo 会话模型，并同步配置 PX4 电机分配。
本次完成构建和带相机无解锁启动检查，**没有执行起飞或宣称控制器匹配通过**。

## 使用方式

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py \
  vehicle_performance_config:=$(ros2 pkg prefix --share bearing_only_guidance_sim)/config/performance_custom_drone.yaml \
  enable_guidance:=false enable_los_estimator:=false
```

默认不传性能配置时仍为原基线。旧 `performance_6to1_200kph.yaml` 仍为 X500 等效机体；
新机体必须选 `performance_custom_drone.yaml`。修改后重启生效，不修改外部 PX4 模型。

## 物理参数及近似

- 全部 link 总质量 1.2309012 kg；保留独立转子的质量并从机身扣除，反算机身质心。
- 整机质心、FRD/FLU 轴变换和中心张量来自[设计文档附录 C/D](../../design/custom_drone_parameters.md)。
- 对角轴距 234 mm，桨平面距 CAD 原点 269.5 mm；编号 FR、RL、FL、RR，旋向 CCW、CCW、CW、CW。
- 推力均沿 FLU +Z，PX4 FRD 推力轴为 (0,0,−1)，分配位置相对整机汇总质心计算。
- 机身使用用户允许的 CAD 中心惯量近似。旋翼惯量额外叠加，完整汇总张量写入标定记录，
  不声称整机惯量精确等于 CAD。
- 6:1 最大静推力 72.4261035 N；电机常数 1.81065259e−5；悬停比例 1/6。
  200 km/h 无风平衡阻力初值 0.0231378448，未进行极速校准。
- 旋翼质量/惯量、电机动态、0.016 m 反扭矩系数继承；PX4 KM 同步为 ±0.016。
- 外观沿用 X500，旧碰撞删除后使用近似圆柱；传感器位置近似共点放在机身质心，
  不表示真实传感器安装。base_link 真值质心与整机质心相差约 4.55 mm（竖直）。
- 三轴 K=0.28 作为旧模型人工检查所得初值写入新配置，未对新机体调参验收。

## 检查与证据

聚焦测试覆盖源文件不被修改、相机保留、整机质量和加权质心、惯量变换、对角轴距、
电机编号/偏航反扭矩符号、推力标定，以及既有启动/映射回归。

带相机、关闭制导的无解锁会话达到 READY。所有请求的 PX4 参数逐项读回检查通过，
含四电机位置、轴、CT/KM 和三轴 K。MCAP 已逐条读取：clock 2413 条、同步真值 483 条
（有效 X500 348 条）、本地位置 315 条、实际姿态 294 条。ULog 可解析，84 个数据集。
制导关闭，因此不要求产生制导状态或有效制导轨迹。

退出时仍出现既有 camera ros_gz_bridge `−11`，已保留日志；不宣称干净退出。

原始试验目录：
[/home/lazzzy/Projects/ros2_ws/experiment_data/performance_6to1_200kph/custom_airframe/20261027T093900_unarmed_camera_r01/](../../../../../experiment_data/performance_6to1_200kph/custom_airframe/20261027T093900_unarmed_camera_r01)。
其中包含 MCAP、ULog、命令、会话最终 SDF、环境与构建指纹、参数请求/读回及 SHA-256 清单。

最终模型标定（`artifacts/2026-10-27-custom-airframe/vehicle_performance.resolved.json`；原始产物已清理，仅保留报告） ·
参数读回（`artifacts/2026-10-27-custom-airframe/parameters.verified.json`；原始产物已清理，仅保留报告） ·
离线检查（`artifacts/2026-10-27-custom-airframe/offline-check.json`；原始产物已清理，仅保留报告）


构建成功；聚焦测试 **56 passed**。全套 colcon 测试已运行：564 tests、57 skipped，
汇总 9 failures，仍为前次工作区中的 6 个 pytest 断言和 3 个失败套件，集中在
static_constraints、LOS 初始参数断言和 PlotJuggler 相机布局；本次未改动这些默认参数/布局。

构建日志（`artifacts/2026-10-27-custom-airframe/build.txt`；原始产物已清理，仅保留报告） ·
聚焦测试（`artifacts/2026-10-27-custom-airframe/focused-tests.txt`；原始产物已清理，仅保留报告） ·
全套测试结果（`artifacts/2026-10-27-custom-airframe/colcon-test-result.txt`；原始产物已清理，仅保留报告）

后续人工飞行发现 CT=1 导致偏航分配被 PX4 弱效能过滤清零。
上面的无解锁参数读回检查未能暴露这一缺陷；现已修复为共同尺度 CT=6.5，
KM 保持 ±0.016。详见[偏航失效诊断与修复](2026-10-27-yaw-allocation.md)。
