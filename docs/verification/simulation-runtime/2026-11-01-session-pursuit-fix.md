> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 日志迁移与 pursuit 验收修复

## 修改范围与参数

保留原有未提交修改，不提交或推送，不改变制导公式、参数默认值或飞行调参。

| 参数 | 类别 | 单位、坐标系、参考点 | 唯一配置来源与生效 |
|---|---|---|---|
| `data_dir` | 存储：归档根目录 | 路径；无坐标系、参考点 | launch 参数，新会话生效 |
| `ROS_LOG_DIR` | 存储：初始日志根目录 | 路径；无坐标系、参考点 | 启动前环境变量 |
| `guidance_method` | 控制：算法选择 | 无量纲；无坐标系、参考点 | launch 参数，pursuit 场景统一传 `pursuit` |
| `methods.pursuit.truth` | 观测：真值或 LOS | 布尔值；沿用现有坐标系和参考点 | 测试生成的 `guidance.yaml`，启动时解析 |

## 实现与原因

[session_recording.py](../../../bearing_only_guidance_sim/scripts/session_recording.py)
的 `relocate_session(log_dir, data_dir)` 返回迁移后的会话路径。
`shutil.move()` 跨文件系统会复制后删除，已经打开的日志句柄仍指向原 inode，
后续日志可能写入已删除文件。因此改为 `os.rename()`，只允许同文件系统重命名。
成功后原路径保留符号链接，重复调用返回相同目标路径；已有目标（含悬空符号链接）拒绝覆盖。
`EXDEV` 错误说明源、目标及启动前设置 `ROS_LOG_DIR` 的办法，其他异常原样传播。
失败时可创建归档根目录，但不创建目标会话，不删除源目录，也不创建源路径别名。

[sitl.launch.py](../../../bearing_only_guidance_sim/launch/sitl.launch.py)
沿用现有 `_start()` 错误归档机制；迁移是 `_start_session()` 的首个动作，
因此跨盘错误发生在子进程启动前，`startup-error.log` 留在原会话目录。
操作示例见 [README](../../../bearing_only_guidance_sim/README.md#会话数据与完整录制)。

[test_sitl_acceptance.py](../../../bearing_only_guidance_sim/test/test_sitl_acceptance.py)
保留 `pursuit_los` / `pursuit_truth` 场景标签，实际传 `guidance_method:=pursuit`，
并分别写入 `methods.pursuit.truth=false/true`。
两种来源都核对最终 `guidance.resolved.yaml` 的 truth 与 FOV 开关。

## 验证与复现

所有产物集中在 artifacts/2026-11-01-session-pursuit-fix（`artifacts/2026-11-01-session-pursuit-fix/`；原始产物已清理，仅保留报告）。
沿用项目的 ROS 系统 Python 与 colcon 工具链，未安装依赖或迁移环境。

- 构建：3 个包成功；`build.log`。
- 安装一致性：迁移脚本与 launch 文件的源码、安装副本 SHA256 一致；`installed-sha256.txt`。
- 日志回归：9 项通过，包括同一打开句柄迁移前后写入、重复调用、已有目标保护、模拟及真实跨盘、其他异常原样传播；`recording.log` / `recording.xml`。
- 真实跨盘：项目文件系统与 `/dev/shm`，未跳过。
- 安装版 launch 跨盘失败：非零退出、原日志与错误归档保留、无目标会话、未启动子进程；`cross-device-*.log` / `cross-device-launch.json`。临时 `/dev/shm` 测试目录在归档后由测试清理。
- 包测试：796 项，0 错误、0 失败、64 跳过；`package-test.log`、`test-results.log` 与 `package-results/`。
- pursuit SITL：全部 12 项串行运行，墙钟 195.92 秒，7 通过、5 失败；`sitl.log` / `sitl.xml`。
  独立核对全部 12 个安装版会话的最终配置，`default_method=pursuit`、truth 和 FOV 均与场景一致；`sitl-summary.json`。

### SITL 未通过项与退出问题

5 项失败为 `pursuit_truth` 的 FOV 关闭直线／正弦目标，以及 FOV 开启的全部三个目标。
失败均发生在 `px4_parameters.actual.tsv` 与请求值比较处：`MPC_ACC_DECOUPLE`
请求 `1`、回读 `0`。在该断言之前的配置、真值诊断来源与诊断未执行状态检查通过。
9 个会话归档中可见此参数差异（LOS 场景原测试不执行该回读断言），
详见 `parameter-mismatches.json`。
现有 launch 启动值为 `1`，运行中的 `px4_mapping_monitor.py` 会动态写入该参数；
因此请求值快照与后续回读可能不同，不能将本次失败解释为 pursuit 配置映射失败。
本轮没有修改这一既有断言或控制参数；后续应按实际模式、写入时间和回读时间单独验证动态映射。

10 个会话另有相机 `ros_gz_bridge` 退出码 `-11`，其中一个还有映射监视器退出码 `1`。
既有测试只检查会话 `stopped`，不要求 `clean_shutdown=true`，因此部分测试通过也不代表干净退出。
完整退出错误见 `sitl-summary.json`，不得将本轮结果表述为全部正常退出验收通过。
结束后未发现 PX4／Gazebo SITL／Agent／参数桥残留进程，UDP 8888 已释放，
见 `remaining-processes.log`（空文件）和 `agent-port.log`。
复现全部场景使用下方命令；仅复现失败场景可传入 `sitl.log` 末尾列出的完整失败 node ID。

从工作区根目录构建、测试：

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-up-to bearing_only_guidance_sim --cmake-args \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
colcon test --packages-select bearing_only_guidance_sim
colcon test-result --verbose
```

确认无用户 SITL 占用后，在源码项目目录串行运行 12 项（每次使用新的产物目录，
pytest 的 `--basetemp` 会清空指定目录）：

```bash
GUIDANCE_SITL_TEST=1 /usr/bin/python3 -m pytest -v -s \
  bearing_only_guidance_sim/test/test_sitl_acceptance.py \
  -k 'test_guidance_session and pursuit' \
  --basetemp=/绝对路径/新的验收目录/sitl \
  --junitxml=/绝对路径/新的验收目录/sitl.xml
```

保留本说明、测试摘要、XML 与安装一致性证据；`sitl/` 内完整配置、启动日志和会话状态
供复现与排查使用，不属于源码。没有清理用户历史数据。

## 验证边界

覆盖文件系统日志行为、配置解析、ROS 消息和未解锁 SITL 会话。
LOS 初始目标可能不可见，沿用原测试允许未 ready 的规则；解析开关核对不等于已验证
运动中 LOS 跟踪。通过的测试检查无执行轨迹、无 offboard 激活，并检查退出状态和进程清理；
5 个失败场景在参数断言处提前退出，不能声称完成了其后的全部检查。
本次没有飞行闭环验收，也没有测量首次接近距离、飞行失视或推力／倾角饱和。
测试中的消息样本数与墙钟超时不代表仿真采样频率、接收频率或界面刷新频率。
