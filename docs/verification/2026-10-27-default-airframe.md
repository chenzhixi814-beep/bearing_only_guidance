# 自定义机体参数复核与默认加载

`sitl.launch.py` 默认读取安装目录的 `performance_custom_drone.yaml`，由其引用
`custom_drone.yaml`；没有复制参数、增加预设层或启动脚本。构建并加载工作区后：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

默认人工飞行，不自动解锁，不启动制导或 LOS 估计器。保持 `guidance.yaml` 中的方法初值，
没有切换 `guidance_6to1_truth.yaml`。显式路径可覆盖性能配置；
`vehicle_performance_config:="''"` 恢复原 X500。默认性能配置会应用固定推力映射并停止 HTE，
这同样适用于人工飞行。历史报告描述各自当时的状态，不回写为新默认。

## 输入、近似与推导

参考原点保持为导引头顶点。CAD 右／后／下质心为
`(0.079445145, 0.28283770, 186.94390) mm`，FLU 为
`(-0.00028283770, -0.000079445145, -0.18694390) m`。
整机质量 CAD 输入为 **1.2309012 kg**，机身 **1.1665935076923075 kg**，
另有四个各 **0.016076923076923075 kg** 的继承转子，没有重复计重。
X 布局对角轴距 234 mm，桨平面距顶点 269.5 mm。

用户允许的机身近似采用 CAD 整机中心惯量，转换到 FLU，单位 kg·m²：

```text
[[ 0.0090388635,   -0.000020451598,  0.000041079738],
 [-0.000020451598,  0.0090205901,    0.000015536263],
 [ 0.000041079738,  0.000015536263,  0.0047579110  ]]
```

独立读取最终 SDF 五个连杆，按各自质心做平行轴求和后，完整整机中心张量为：

```text
[[ 0.009943006650456, -0.000020453122654,  0.000042664094940],
 [-0.000020453122654,  0.010027663060566,  0.000015981286654],
 [ 0.000042664094940,  0.000015981286654,  0.005744219185659]]
```

这不是 CAD 整机惯量的精确复现。转子质量及惯量、电机加减速时间常数
**0.0125／0.025 s**、反扭矩比例 **0.016 m** 均为继承近似，未经实测辨识。

使用 g=9.80665 m/s² 独立复算：

| 项目 | 复算值与性质 |
|---|---|
| 推重比 | 6:1，等效能力目标 |
| 最大总静推力 | 72.42610351788 N，每电机 18.10652587947 N |
| 最大转速 | 1000 rad/s，继承建模约定 |
| 推力常数 | 1.810652587947e−5 N/(rad/s)² |
| 悬停比例 | 1/6 |
| 水平稳态极速 | 200 km/h = 55.5556 m/s，目标，未飞行验收 |
| 二次阻力 | mg√(6²−1)/v² = 0.0231378447667 N/(m/s)²，力平衡反推初值 |
| 20 m/s 阻力平衡前向加速度 | 7.5189933251 m/s²，仅参考，不覆盖 PN 当前前向项 |
| 水平速度包络／PX4 上限 | 60 m/s |
| PX4 上升／下降上限 | 40／40 m/s |
| 倾角／滚转俯仰故障阈值 | 82°／85°，保留故障检测 |
| 归一化推力范围 | 0.03–1.0 |
| 三轴角速度 K | 0.28，候选参数 |
| 分配 CT／KM | 6.5／±0.016，保留已修复的偏航分配 |

深红机身、临时旋转桨叶和静止 STL 桨叶保持不变，没有调整外观角度。
网格导引头 `(0,162,0) mm` 转换后对齐原点；同一变换下的 CAD 质心与五连杆加权质心一致。
传感器、碰撞体仍是原有近似，未开展 PID、极速或制导精度验收。

独立复算脚本及逐连杆数据：
[check_physics.py](artifacts/2026-10-27-default-airframe/check_physics.py)、
[physics-check.json](artifacts/2026-10-27-default-airframe/physics-check.json)。

## 构建与测试

构建成功。新增启动声明回归覆盖默认自定义机体、显式配置路径、显式空值，
同时核对默认制导关闭及 `guidance.yaml` 路径。聚焦测试 **58 passed**。
全套包测试 **566 tests、57 skipped、9 failures**；其中六个 pytest 断言失败、
三个失败套件，与此前报告一致：`test_static_constraints` 两项、`test_los_guidance` 三项、
`test_camera_up` 一项。没有通过改动制导初值或相机布局消除既有失败。

[构建](artifacts/2026-10-27-default-airframe/build.txt) ·
[聚焦测试](artifacts/2026-10-27-default-airframe/focused-tests.txt) ·
[全套测试详细结果](artifacts/2026-10-27-default-airframe/colcon-test-result.txt)。

## 隔离无解锁启动

使用独立 GZ partition、ROS_DOMAIN_ID=185、`world:=default`，关闭 GUI、QGC、Foxglove，
保留相机。以下三种分支均达到 READY，并读取本机 `/fmu/out/vehicle_status_v4`
确认 `arming_state=1`（未解锁）；未发布解锁或飞行命令：

| 分支 | 结果 |
|---|---|
| 不传性能参数 | 自定义机体；全部请求参数与 PX4 实际值匹配 |
| 显式 `performance_6to1_200kph.yaml` | 旧 X500 等效性能模型，无自定义质量属性 |
| `vehicle_performance_config:="''"` | 原 X500，无性能配置派生模型 |

默认分支额外逐项核对三轴 K、四电机 CT/KM、水平及垂直速度、悬停和推力上下限、
倾角及故障阈值。最终模型五连杆质量/质心/张量与独立复算一致；
`guidance.resolved.yaml` 的完整 `methods` 与源 `guidance.yaml` 一致。

Lyrical 的 `ros2 launch` 在进入启动文件前拒绝裸 `vehicle_performance_config:=`。
现兼容字面带引号空值 `"''"` 或 `'""'`，内部还原为空；程序化传入的真正空字符串仍有效。
前期探针话题版本、ROS echo 输出分隔符、参数 JSON 字符串类型适配及裸空值拒绝的日志
均保留在同一 artifacts 目录；最终三分支结果见
[startup-results.json](artifacts/2026-10-27-default-airframe/startup-results.json)。
[check_startup.py](artifacts/2026-10-27-default-airframe/check_startup.py) 仅为本次验证驱动，
不是新增的日常启动入口。

全部会话均已发送 SIGINT 并退出，检查时无残留 PX4、Gazebo 或 MicroXRCEAgent。
**退出并非完全干净**：相机 `ros_gz_bridge` 仍出现既有 `−11`，会话报告保留
`[SHUTDOWN ERROR]`，不以 launch 返回 0 掩盖此问题。启动时无 GCS 等预检提示同样保留。
本次仅验证配置、数学及无解锁启动，未重新调 PID、未开展极速或制导精度验收。

原始命令、日志、ULog、最终 SDF、参数请求/实际读回及会话状态保存在
[artifacts 目录](artifacts/2026-10-27-default-airframe/)。所有改动留在当前 checkout，未提交 Git。
