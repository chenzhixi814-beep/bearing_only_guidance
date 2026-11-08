# 失视延续与最小距离

模拟导引头接管后失视：重发最后成功 ROS 发布的姿态四元数、推力及偏航角速度，仅更新时间戳。并非 PX4 接收确认，也不保证保持速度或高度。不设失视时限；恢复有效 LOS 和角速度后自动恢复。通信、定位与估计器故障仍执行现有故障保护。退出接管清除缓存。

入口：guidance_node.py 的 attitude_tick、published_attitude。

显示入口：camera_fov_overlay.py 的 MinimumDistance 和 annotate。最小距离为同一 TruthSnapshot 中主机与所选目标质心差的欧氏范数，单位米；按接收到的真值采样更新，随图像刷新。已解锁 Offboard 开始新统计，退出冻结；世界重置清空。该显示数据不进入制导。

验证：相关 LOS 和图像测试 57 项通过；从 ROS 工作空间根构建 3 个包成功。未执行飞行闭环验证。重新 source install/setup.bash 并重启会话后，在图像 Az/El 下检查 Min distance，退出后检查 Last min distance，再次接管确认重置。
