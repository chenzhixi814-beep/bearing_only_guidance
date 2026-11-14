# 2026-11-08 独立核心迁移验收

架构与字段定义见 [独立核心文档](../../design/independent_guidance_core.md)，
构建与回放命令见 [核心 README](../../../bearing_only_guidance_core/README.md)。
本轮没有提交、推送或创建 worktree；基线提交为 `5d377deab25415d619dd3549cede4354b2c047bf`。

## 修改及基线

新增 plain CMake C++17/Eigen 核心、独立 JSONL 回放程序、原生 ROS 适配器。
配置由 Python 现有解析入口合并机体标定，同一对象导出 YAML 和 version=1 的 resolved JSON。
正常启动拒绝 null 失视阈值；仅离线 `--test-reference` 可保留旧无限重发行为。
标准 launch 已只使用 C++，临时双实现开关删除；Python 节点源文件保留测试参考并排除安装，
更新安装时移除旧 Python 入口。源码与可执行文件哈希纳入 build provenance。

首次相关基线测试：161 通过、4 失败。4 项失败均在 test_attitude_guidance.py，
旧断言要求失视立刻 holding，而既有源码已为 holding_last_command。
修正测试的期望和确认发布方法后，165 项全部通过；没有通过更改算法或重写预期数值消除差异。
固定 oracle 由未改变的 Python 算法产生，来源、种子及生成器随测试保留。
随后单独启用 C++ 的 3 s 新策略，不修改 Python 参考状态机。

## 证据分层

| 层次 | 已执行验证 | 范围 |
|---|---|---|
| 数学与状态 | 1,464 数学/估计器事件 + 575 LOS 接管事件 + 565 同步真值事件匹配 Python oracle | 普通数值 2e-9；ROS float32 2e-7；acos 在极点附近 5e-8；四元数比较旋转等价 |
| 新失视策略 | pn/center/blend 的 3 s 边界、首个超时周期、保持点锁存、自动恢复、再次失视 | 原生 C++ 测试；没有历史命令时立即保持；故障不获宽限 |
| 故障与调度 | 无确认的发布间隙、模式准备期、未来模式、时钟回退、重置、非法输入/保持位置、通信超时 | 离线；重复/未来/过期观测及 epoch 变化另有 oracle |
| 无 ROS 构建 | env -i PATH=/usr/bin:/bin 下配置/构建/CTest/安装，3 个 CTest 通过 | 测试比较器仅 Python 标准库；算法库及回放运行不需要 Python |
| 安装接口 | 外部 /tmp/bog-consumer 通过 find_package 与 namespace target 链接并执行；ldd 无 ROS 库 | 安装接口不引用源树；库使用 Eigen，JSON 仅在运行层 |
| 工作区 | packages-up-to 构建；colcon test/test-result 收集 plain CMake 与 ament 结果 | 最终 1,064 项，0 错误、0 失败、52 跳过；跳过包含其他 opt-in 仿真 |
| 默认未解锁启动 | 无实现开关、无相机的默认入口：223 LOS、222 状态、0 姿态 setpoint；未 armed | 节点名包含 los_estimator/guidance_node；采样时间推进；正常清理 |
| armed 消息与闭环 | 专用 ROS domain 183/GZ partition，起飞、Offboard、观测门失视、位置保持、恢复、降落解锁 | 配置、消息逐周期检查及最终指标见下方本地归档；仅证明该测试工况 |

原生接口保留所有既有话题与 QoS。LOS 消息增加 receive_stamp（估计器接收的仿真时间）；
header.stamp 为采样时间，publish_stamp 为计算发布时刻。旧回放未记录接收时刻时为 0，
不补造时间。控制成功发布与 PX4 接受/实现期望加速度分别记录、分别判断。

## armed 工况与判据

测试相对生产基线显式降低控制需求：PN gain=3、closing_speed=1 m/s、
closing_speed_gain=1/s、forward_accel_min=0.1 m/s²、accel_max=2 m/s²、mode=pn；
机体标定不变。相机 seeker/video full FOV=150°，目标点 ENU=(20,0,150) m，起飞高度 10 m。
这是状态切换工况，不是生产参数性能比较。多个重跑均保持同一请求配置，并记录实际解析结果。

测试门只改持续到达观测的可见性，不停止 LOS 估计器；每个控制周期检查：

- grace 时姿态和推力保持逐次一致；3 s 从最后有效源采样计时，不从注入命令或重复发布计时。
- holding 时只发布位置 setpoint、心跳 position=true/attitude=false、没有姿态 setpoint。
- 保持位置锁存不随本机继续运动改变；观测恢复后自动 tracking。
- 测试结束发送 Land，确认正常 disarm，继续观测 10 s 后退出自己的会话。

控制窗口固定为约 6 仿真秒；墙钟耗时单独记录。首次接近只统计接管至评估截止的真值，
不允许将降落后的延迟消息计入首次接近。当前工具已修正该截止条件；早期尝试原始
first_approach 中可能出现降落阶段的大间隙或 crossing，不能作为制导窗口指标使用。
最终指标见归档 release-armed/summary.json 与 takeover.json；首个接近未完成时只报告窗口内最小距离。

## 最终默认入口会话指标

| 项目 | 结果 |
|---|---|
| 最后有效 LOS 采样 → 首次位置保持 | 3.016 仿真秒；前一控制周期为 2.996 s，符合 >3 s 首周期切换 |
| 状态序列 | tracking → holding_last_command → holding → tracking |
| 接管观测窗口 | 6.044 仿真秒 / 5.764 墙钟秒 |
| 控制消息 | position_interface / hold_point_latched / repeat_attitude_thrust 全部 true |
| 窗口内最小采样距离 | 135.80565 m；首次接近 crossing 未完成，不作拦截效果验收 |
| 最大真值采样间隔 | 0.02 仿真秒；评估截止条件已排除降落阶段 |
| tracking 期望归一化推力范围 | 0.16665218–0.16666594；推力裁剪计数 0 |
| tracking 最大期望倾角 | 0.00063978 rad；未施加额外倾角限幅 |
| 失视估计器发布 | 152 条，最大相邻间隔 0.02 仿真秒；不是通信断流 |
| 接收时间 | MCAP 2,575 条 LOS 中 2,426 条有记录；全部接收时刻≤计算发布时刻 |
| 配置和二进制 | JSON.guidance 与 resolved YAML 完全相同；timeout=3；native hash 匹配安装 provenance |
| 结束 | 无接管故障；正常 Land/disarm；进程返回 0；UDP 8888 已释放 |

此表来自 release-armed/summary.json、configuration-and-time.json 与原始 MCAP，
不把 ready/启动成功替代闭环。请求配置、解析配置、消息与飞行响应证据分别保留。

## center 过渡和限制

离线 center 专项的初始 tilt=1.5708 rad（90°）、thrust=1，连续重发至 3 s，
采样初始 t=1 s 时在 t=4.02 s 切位置接口。pn/blend 的同组测试分别记录
约 1.19759/1.38411 rad 与 0.457113 推力。参见 state-transitions.log。
这是离线指令证据，**center 大倾角、最大推力进入位置保持没有 armed 闭环验收**。

当前全姿态映射没有实际倾角限幅；本轮没有增加限幅。armed 检查记录期望推力裁剪标志与
期望倾角，未对 PX4 全部执行器饱和做专项验收；保持与恢复通过不等于实飞安全结论。
没有接入真实硬件，也没有验证硬件时钟同步或所有生产工况的拦截性能。

## 异常与记录保留

- 首轮含相机未解锁会话：两 C++ 节点正常退出，camera ros_gz_bridge 清理时段错误；
  该次清理不计通过，后续关闭相机的专用会话正常退出。
- 首次 armed 驱动新增行误用 nanoseconds()，在 tracking 后、失视注入前退出；
  正常降落与清理，结果 closed_loop=false；保留为失败尝试，后续已修复。
- 两个临时外部消息探针遇到 NumPy float32 JSON 序列化问题；未将其结果作为证据。
  正式驱动改用显式 float 转换，保存 control_messages.jsonl 并完成检查。
- 一次 colcon 误从源码目录启动，立即终止；确认并移除了仅该次新建的 build/install/log。
  此后所有 colcon 显式在 /home/lazzzy/Projects/ros2_ws 执行；误启动日志保留。

本地产物集中于 [data/core-migration-2026-11-08](../../../data/core-migration-2026-11-08)：
请求/解析配置、所有尝试日志、MCAP/ULog、源码快照、哈希清单、独立构建和工作区检查日志。
该目录受现有 /data/ 忽略规则保护，不纳入源码提交；需要保留以复现本轮结果。
核心源码、fixture/oracle、配置及本说明是需版本控制的交付内容，仍未暂存。
/tmp/bog-core 和 /tmp/bog-consumer 是可重建的临时构建/安装目录，不是唯一证据源。
