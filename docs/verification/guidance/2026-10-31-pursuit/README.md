> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# pursuit 合并验证

入口统一为 `guidance_method:=pursuit`；`methods.pursuit.truth` 独立于 PN。
配置、公式和操作说明见[包 README](../../../../bearing_only_guidance_sim/README.md#统一速度追踪-pursuit)。

在 `/home/lazzzy/Projects/ros2_ws` 执行指定 colcon 构建及全包测试：709 tests，0 errors，0 failures，64 skipped。计数包含 colcon/CTest 汇总，跳过项目不代表验证完成。新增 pursuit 配置测试 9 项通过；既有 LOS 恢复、FOV、PI、航向、PN 和 parallel 回归通过。

新进程从 ament 安装目录解析 guidance.yaml，确认 default_method=pn，pursuit 参数为 truth=true、20 m/s、3/s；分别创建真值与 LOS 节点并检查订阅互斥。日志见 installed-inputs.log。未 spin 节点、启动 SITL 或发送飞行指令，验证层级为数学、消息和节点接口，不是飞行闭环。

保留 build.log、test.log、test-result.log、installed-inputs.log 作为本次复现证据。历史配置和实验记录未迁移。没有提交或推送。

手动验证时在工作区 source ROS 与 install/setup.bash 后运行：

```bash
ros2 launch bearing_only_guidance_sim sitl.launch.py enable_guidance:=true guidance_method:=pursuit
```

更改输入源请编辑唯一配置 methods.pursuit.truth，重新构建并启动新会话，核对会话 guidance.resolved.yaml 和诊断 source/method_parameters。LOS 默认从历史 1 m/s、1/s 改成 20 m/s、3/s；实际飞行效果需人工验收，记录首次接近最短距离、失视、推力/倾角饱和，并区分仿真时间和墙钟时间。
