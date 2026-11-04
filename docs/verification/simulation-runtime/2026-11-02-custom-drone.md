# custom_drone 命名统一验证（2026-11-02）

默认自定义机体的模型、实体、观测话题与消息字段统一命名。动力学、制导配置、坐标系、参考点与频率不变；开始工作前已有的 camera_up.yaml、guidance.yaml 修改予以保留。没有提交或推送。

## 实现入口与生效

- [标识与模型导出](../../../bearing_only_guidance_sim/scripts/vehicle_identity.py)：唯一默认模型/实例标识，复制最终 x500/x500_base 会话模板，重写模型名、元数据及模型资源 URI，保留相机与物理参数。
- [启动流程](../../../bearing_only_guidance_sim/launch/sitl.launch.py)：默认 `gz_custom_drone`、显式 autostart 4001；向世界插件、跟随相机、电机监视器传递所选实体。空性能配置保留 x500_0 分支。
- [消息定义](../../../bearing_only_guidance_msgs/msg/TruthSnapshot.msg)：custom_drone、custom_drone_valid。所有当前消费者、JSON 分析键和 PlotJuggler 输入同步更新。
- [接口映射与操作](../../../bearing_only_guidance_sim/README.md#机体接口更名)：重建工作空间后，在新终端 source install/setup.bash，再重启发布者和使用方。旧消息录包不保证兼容，没有别名或双重发布。

## 验证层级

工作空间构建消息包、px4_msgs 和仿真包成功。新 shell 中 `ros2 launch ... --show-args` 成功；安装后的启动脚本、标识模块、电机监视器和三份配置逐字节匹配源码。已检查推力、悬停值和倾角参数约束。包级 `colcon test` / `colcon test-result --verbose`：798 tests，0 errors，0 failures，64 skipped。

隔离启动使用独立 Gazebo partition 和 ROS domain 184，关闭 GUI/QGC/Bridge，保持相机和 seeker 开启；不停止用户会话，端口忙时由启动器拒绝启动。首次默认分支验收通过。最终扩展验收 **2 passed**（默认 custom_drone 与原 x500 回退，46.76 s 墙钟时间）。扩展探针接收新真值、估计、相机图像与电机监视消息，并检查实体、有效快照、公共话题、暂停/恢复与正常关闭。Gazebo topic_info 的第二列表不能用作订阅证明，因此电机订阅以 ROS 监视器收到实际 Gazebo 命令后发布的 JointState 为证。相机 ROS 输出为 image_fov，image_raw 是 Gazebo 输入；早期探针失败日志保留以供追溯。

验证属于数学/消息/未解锁仿真启动与链路验证。没有解锁、飞行闭环、首次接近距离、失视或饱和验收；没有测量/更改仿真采样、接收或界面刷新频率。GUI 跟随只验证启动参数传递，未做可见窗口跟随验收。

## 复现与归档

日志及会话生成模型统一保存于 `/home/lazzzy/Projects/ros2_ws/log/custom-drone-20261102/`，包括 build-final.log、test-results.log、installed-config.log、launch-arguments.log、sitl-verified.log 及对应会话目录。源码和本文应保留；日志/生成模型仅用于验证复现，不是源码依赖，不应提交。历史报告、environment 基线及上游模板仍保留原始 x500 名称。

扩展未解锁验收命令（在仓库根目录 source ROS 和 workspace install 后）：

```bash
GUIDANCE_SITL_TEST=1 python3 -m pytest -x -s bearing_only_guidance_sim/test/test_sitl_acceptance.py -k 'interrupt and target_point'
```

此命令分别覆盖 custom_drone 默认分支和 x500 回退分支。完整包级测试按 AGENTS.md 从工作空间根目录运行。
