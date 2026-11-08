# 反扭矩配置验证（2026-11-06）

唯一手动入口：包内 config/custom_drone.yaml 顶层 moment_constant=0.020 m。
含义是单桨轴向反扭矩大小/推力，旋向决定符号，不是角阻尼或 PID。
vehicle_performance.py 在会话模型中覆盖四个 momentConstant，再由最终值生成分配参数；
省略配置时继承上游值，不增加默认值。calibration.moment_constant 记录实际采用值。

生成链：安装 YAML → prepare_performance → 会话 x500 SDF →
custom_airframe.allocation_parameters → PX4 启动覆盖。
源码改动后在 /home/lazzzy/Projects/ros2_ws 中 source /opt/ros/lyrical/setup.bash，
按仓库说明 colcon build，再 source install/setup.bash，重启 ros2 launch
bearing_only_guidance_sim sitl.launch.py；运行会话不热加载。

## 结果

- 构建成功（build.log），安装目录 YAML 已核实为 0.020。
- 相关测试 83 项通过：vehicle_performance 18、vehicle_bounds 8、execution_mapping 57。
  覆盖有限正数/拒绝布尔、四电机覆盖、旧配置继承、分配符号与弱轴过滤、上游保护。
- 临时目录调用安装配置生成模型：四电机 0.020；
  KM=[+0.020,+0.020,-0.020,-0.020]，CT 全部 6.5。
- comparison.json 对照省略该字段与提供该字段：
  mass_kg、airframe（含惯量）、motor_constant、hover_thrust、max_rot_velocity 完全一致；
  上游两份 SDF SHA256 前后相同。测试也比较电机时间常数不变。
- 端口/进程检查无运行 PX4 会话后，独立关闭 GUI/QGC/相机/制导启动，
  未解锁，达到 READY；sitl.log 含四 KM 和 CT 的实际参数输出。
  临时直接执行 px4-param 时缺 libgz-utils.so.4，未用于结论；
  启动器环境中的参数输出成功。
- 启动使用 45 秒 timeout，SIGINT 后另给 20 秒退出，包装器最终返回137；
  随后进程检查未见 PX4、gz sim 或本次 launch 残留。不能据此认定优雅退出已验证。
- test-result.log 汇总包含既存测试结果：configuration_contract 两项
  attitude/FOV约束冲突，以及未在本轮重跑的 execution_gate 两项失败。
  本次三组相关测试无失败；不宣称仓库全套测试通过。

## 重启后的判断方法

检查新会话 vehicle_performance.resolved.json 的 config.moment_constant 和
calibration.moment_constant 均为0.020；最终模型四个 momentConstant 均为0.020；
PX4 终端执行 param show CA_ROTOR*_KM，应依次为 +0.020、+0.020、-0.020、-0.020。
CT 应保持6.5，悬停推力约1/6，最大转速1000 rad/s。

验证层级为数学/模型生成、安装配置、PX4参数及未解锁启动，不包含飞行闭环。
同推力差下理论反扭矩提高25%，不代表闭环性能改善。

## 产物追溯

本目录保留构建/测试/启动日志、三份测试XML、生成SDF、解析报告及对照JSON，
用于复现；JSON/SDF中的临时绝对路径只记录当次来源，临时目录已自动释放。
原始启动会话位于 data/sessions/2026-11-06-16-47-55-547225-lazzy-1831538，
仍保留。源码配置、实现、测试和说明需要保留；本目录是验证产物，可用于复核，
不作为运行配置。未提交或推送，未清理用户数据。
