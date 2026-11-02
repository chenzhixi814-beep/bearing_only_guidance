> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# PJ 采样时间轴验证

修改前仓库所有未提交文件已保存至 `main` 并推送 `origin/main`。
双方提交号核对一致：`849a0b2c99fadc9ffa425d7faffb94ccf71d02ef`。
本次时间轴实现保持未提交，不修改 PX4 源码或 EKF。

## 已执行

- 按仓库命令构建 ROS 包成功；`colcon test` / `colcon test-result --verbose`：84 tests，0 errors/failures/skips。
- 新测试覆盖整数微秒转换、正负加速度相对时间、无效标志/非有限值/零时间、四元数排列、原值保留、延迟后时间不变及全部八页无原始 `/fmu` 曲线绑定。
- 两次实际 headless SITL，默认出生点与 `PX4_GZ_MODEL_POSE=10,20,0`，均达到 READY，五路带 Header 的绘图输出齐全。
- 启动日志确认 `UXRCE_DDS_SYNCT` 从 1 改为 0；`launch.resolved.json` 保存设置。
- 两次均运行 0.5×、1×、2×，五路采样时间与 Gazebo `/clock` 位于同一仿真时间域。默认实测约 0.500、0.999、1.972；暂停两秒时钟不变，恢复后继续。
- 默认 Gazebo 真值参考位置约 `(-0.000704,0.007570,-0.141038)` m NED。
- 非零出生点世界位置约 `(19.986,10.013,-0.184)` m NED，补偿真值约 `(0.000047,0,-0.000027)` m；估计约 `(0.0182,-0.0158,0.0564)` m。保留估计残差，无额外拟合。
- ROS domain 185 中将原始 LocalPosition 消息延迟 250 ms 才发送，经真实 ROS 转换节点输出仍为 `1234567000 ns`，数值完全保留。
- 两次测试会话均通过 SIGINT（等效 Ctrl+C）停止；退出时的 PX4 130/Agent -2 是中断退出码。

## PJ 桌面限制

布局全部曲线及姿态公式输入已更新，八页、公式和单位保留；旧主机时间范围改为 0–5 秒。
本机 `~/.config/PlotJuggler/PlotJuggler4.conf` Foxglove 数据源的
`use_timestamp` 已从 false 改为 true，原配置备份为 `.conf.before-sample-time`。
该设置是本机磁盘配置，其他机器仍须手动启用。检测到已有 PJ 进程，当前进程的内存设置未更改，退出时可能覆盖磁盘配置；应在 PJ 界面确认启用消息时间戳。

本次 computer-use 返回空 apps/browsers，且原生桌面控制被禁用，因此**未完成 PJ 逐页视觉验收，也未操作清空已有内存缓存**。
下次打开 PJ，停止旧流、清空缓存，加载更新的布局并重新连接，使用自动缩放/跟随确认八页均为仿真秒横轴。
没有把静态布局检查报告为视觉验收。

详细结果见同目录 `artifacts/2026-10-18-plot-sample-*.json`；可复现脚本为
`bearing_only_guidance_sim/test/manual_plot_sample_time.py` 和 `manual_plot_sample_delay.py`。
