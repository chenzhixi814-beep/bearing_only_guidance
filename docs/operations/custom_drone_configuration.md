# custom_drone 配置

只维护一份 [config/custom_drone.yaml](../../bearing_only_guidance_sim/config/custom_drone.yaml)：上半部分为物理与性能配置，airframe 为几何/电机配置，parameters 按 Pitch、Roll、Yaw 排列 K/P/I/D 和 Acro 满杆角速率（°/s）。所有值以文件当前内容为准。

源码修改后构建并在新终端加载：

```bash
cd /home/lazzzy/Projects/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch bearing_only_guidance_sim sitl.launch.py
```

默认读取安装目录的 config/custom_drone.yaml。也可用 `vehicle_performance_config:=/绝对路径/custom_drone.yaml` 读取完整机型配置，无需重建。已删除独立参数基线文件及 parameter_baseline 启动参数。外部配置的 visual_mesh 相对该 YAML 所在目录解析。

QGC 临时改值不会自动跨会话保留。需要导入时，结束合并后的新会话，再使用标准五列 `.params` 导出：

```bash
cd /home/lazzzy/Projects/ros2_ws/src/bearing_only_guidance
/usr/bin/python3 bearing_only_guidance_sim/scripts/vehicle_parameters.py save \
  --session /绝对路径/已结束会话目录 \
  --qgc-params /绝对路径/QGC导出.params \
  --output bearing_only_guidance_sim/config/custom_drone.yaml
# 默认预览；核对后添加 --yes，备份旧文件并原子写入，再构建、source。
```

保存完整机型配置，物理字段和未选择的控制参数保留会话启动快照值；默认提取十五项登记控制参数。重复 --param 可只更新指定项目。输出的 STL 路径转为绝对路径，因此临时输出可放在 data/ 下直接加载。保存前确认会话对应的物理配置仍是你希望采用的版本。

仅允许登记参数及本机 PX4 合法范围，拒绝身份、校准、执行器、项目强制键；要求 shutdown_complete=true，不要求 clean_shutdown=true。不写安装目录。QGC 文件与会话关联由操作者负责。

新会话核对 vehicle_parameters.resolved.json 的路径、config_sha256 与 parameters；px4_parameters.initial.verified.json 为初始实际读回，SYS_AUTOSTART 应为22000。完整启动快照为 vehicle_config.resolved.yaml。READY 不等于飞行验收。

独立 airframe 安装：源码 scripts/install_custom_airframe.py --px4-dir /home/lazzzy/Projects/PX4-Autopilot --check；缺失时 --apply 后在 PX4 目录 make px4_sitl_default。备份位于 data/airframe-install-backups。

原生 X500 在外部 PX4 目录运行 `make px4_sitl gz_x500`，不要与现有会话争用资源。
