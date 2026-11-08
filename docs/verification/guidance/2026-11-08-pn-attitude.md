# PN 姿态单一路径与三模式验证（2026-11-08）

基线为 HEAD `6c90ec05a32cc8708a800b76ae7d447bdf42f459` 加实施前工作树，包含用户既有的机体/参数修改；不是纯 HEAD。未提交、未推送、未建 worktree。

## 实现与参数语义

删除加速度 Offboard tracking、静态 FOV/执行包络、加速度 PI、动态 monitor、其他制导律和重复 nominal 包装。PN 唯一入口 pn_math.acceleration；基础姿态转换不变，后接 center/blend。失锁仍位置保持。

| 项目 | 类别/单位/参考 | 唯一来源与生效 |
|---|---|---|
| mode / blend_weight | 控制选择 / 无量纲 [0,1] | guidance.yaml，默认 pn/0.5；重建/source/重启 |
| accel_max | 控制参考预算 m/s²，NED 净加速度 | guidance.yaml；不是融合后实际加速度 |
| camera tilt / origin | 观测几何，度/米，机体固定安装 | camera_up.yaml → 会话 resolved |
| video/seeker FOV | 显示/观测，完整角度 deg | 相机配置，图像和有限视场有效性保留 |
| thrust_max / hover | 控制标定，无量纲 | 机体+会话标定；center 主动选最大推力 |
| PX4 decoupling | 静态 PX4 参数，整数1 | 启动请求+精确读回；不再动态改写 |

最新用户决定：自动试验直接按起飞后的实际状态接管，删除固定位置、速度、航向及目标相位接管门限，不再强制转到0°；保留记录实际初态、有效输入、armed/Offboard 和失锁/故障处理。

## 备份与可追溯产物

集中目录：`/home/lazzzy/Projects/ros2_ws/verification/pn-attitude-20261108/`。

- `source-files-before.tar.gz`：实施前完整 tracked/untracked 源码备份；两份姿态文件在最初未修改，备份内恢复为 HEAD 原文。`baseline-source/` 为从备份提取的旧实现，用于生成 golden。
- `source-before.tar.gz`：第一次整目录备份中断产物，不可用于恢复；原因与有效备份见 backup-notes.txt。不得将其当作备份完成证据。
- `pn-golden.json`：旧实现固定输入输出，生产测试 fixture 为 `test/fixtures/algorithm/pn-attitude-golden.json`，只迁移配置 schema，不重算期望输出。
- build/test/install 审计与各 flight-* 会话包含 resolved 配置、参数、原始采样及退出日志，应保留；临时 baseline-source 和中断备份仅供追溯，不是运行依赖，未擅自删除。
- 一次 colcon 误在源码目录启动，已停止其构建进程并将新生成的 build/install/log 移入 `misplaced-build/`；源码目录不保留这些目录。有效构建只认工作区根目录日志。

## 验证层级

删除前 focused 101 passed。新增姿态数学、配置迁移、消息独占、失锁/重捕获、一次转换/周期、符号连续、反平行与倒置覆盖；PN golden 数学诊断容差1e-9，消息float32容差1e-6。

全量结果、安装审计及飞行实测在本文件后续表中记录。optical_error_rad 是目标姿态的几何误差；真实图像误差需用实际姿态/目标几何独立计算。数学或消息通过不能代替飞行验收。

## 飞行工况与限制

使用现有单实例、default 世界、独立会话目录，不扩展多实例 launch。启动前检查 PX4/Agent 进程和UDP8888，未停止用户会话。工具临时 COM_RC_IN_MODE=4、NAV_DLL_ACT=0，仅限各自会话，不改项目默认配置。

受控短时工况：静止点 ENU=(53.6,0,210)m，起飞请求10m，制导窗口约1仿真秒；相机安装15°，初始近光轴。输入truth=true，权重0.5，除模式与结束命令外 PN/机体参数一致。初态以各会话实际采样为准，不声称严格相同。

前两次 flight-pn、flight-pn-heading 被旧航向门限阻止，均未进入制导；保留失败证据，不计为 PN 闭环成功。flight-pn-90 使用出生航向记录完成短时 PN 接管。center 已删除航向门限；blend 使用最终简化脚本，不再有固定位置、速度或航向接管门限。

center 约6×悬停推力，无速度/高度闭环或角度安全门；blend 只混合姿态，推力沿用PN。退化标志和反平行确定性不代表动态安全；本轮不修正非零杆臂。短窗口只验证执行与状态链，不证明首次接近、持续保视或拦截效果。

## 本轮结果

- 工作区根目录构建通过；当前注册的38组测试共712项，0 errors、0 failures、52 skipped（660项执行通过）。工作区默认 test-result 汇总1053项包含旧版本残留XML，不能作为当前测试数量；`current-test-results/` 仅复制当前注册XML，历史结果未删除。
- 173项重点数学/状态/配置测试通过；后续新增PN节点倒置覆盖也通过全量运行。数学golden与原实现一致。显式开启一次完整未解锁SITL测试通过（1 passed，17.16s），核对READY、姿态heartbeat、无控制发布、配置/参数读回和正常退出；首次运行因测试报告仍读取已删除elapsed_ms字段失败，修正该报告字段后复跑通过，保留两次日志。
- 安装脚本缺失/多余/哈希差异均为空；10个本轮退役脚本已清除，另一个历史遗留target_drone_system.py已备份后由明确安装清理项移除。
- 旧 guidance_method launch 调用在启动进程前明确报退役错误。节点旧CLI由argparse拒绝，旧配置由迁移表拒绝。

| 模式 | tracking样本/窗口 | 实际光轴误差范围 | 最大实际倾角 | 实际失视 | 推力范围 | 窗口内最短距离 |
|---|---|---|---|---|---|---|
| pn | 54 / 1.08s | 0.19–13.98° | 14.49° | 0 | 1.0–1.0 | 184.33m |
| center | 55 / 1.10s | 0.19–0.81° | 1.12° | 0 | 1.0–1.0 | 184.59m |
| blend | 54 / 1.08s | 0.24–8.18° | 9.32° | 0 | 1.0–1.0 | 184.64m |

三组窗口内均未出现接近速度正→负的首次最近点，表中距离只是窗口采样最小值，不能作为首次接近最短距离。初始高度/速度不完全相同，尤其PN旧稳定门限与center/blend起飞接管时机不同；这些短时结果只说明指令生成与执行链，不构成严格性能排名。实际光轴误差用同步真值姿态/几何独立计算，非命令光轴诊断。

PN/center 向PX4请求Land，blend请求Return，PX4日志确认进入相应模式并退出姿态Offboard；但均未在各自60/90秒墙钟观察预算内完成解除armed。结论为**降落/返航完成未通过验收**，不将请求接受、模式切换或正常退出等同于落地成功。三组接管推力均达上限且高度/速度快速增长，本轮不调整PN参数或另做降落控制改造。

三组参数读回均为MPC_ACC_DECOUPLE=1、FD_FAIL_R/P=0，resolved配置匹配请求。每个会话均正常结束启动器，未遗留PX4/Agent进程；没有停止或占用用户已有会话。

原始脚本的first_approach曾包含退出Offboard后的样本，不能用作制导最近点。`evaluate_flights.py` 与 `flight-summary.json` 已限定成功发布tracking窗口；新脚本也限制只在Offboard内更新。复现可运行：

```bash
# 从源码checkout，先source ROS与工作区安装环境；资源空闲时运行
python3 bearing_only_guidance_sim/test/manual_los_flight.py /绝对路径/全新目录 \
  --guidance-config /绝对路径/模式配置.yaml --target-point 53.6 0 210 \
  --flight-seconds 1 --landing-timeout 90
# Return观察另加 --end-command return；模式配置只改attitude_guidance.mode
```

后续算法评价应延长制导窗口并固定/记录实际初态，再评价首次接近、失视和饱和；本轮没有飞行闭环证明长期保视或拦截通过。无需恢复固定航向/位置/速度接管门限。

`preserved-user-files.json` 对机体配置、package.xml、custom_airframe、camera_up、thrust_calibration、vehicle_identity、vehicle_performance、environment/baseline逐字节核对备份，均未改变。
