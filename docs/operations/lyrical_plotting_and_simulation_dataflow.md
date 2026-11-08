# 当前仿真数据流

> 2026-10-31 注：`velocity_los`/`velocity_guidance` 已移除，当前制导入口为 `guidance_node.py`，输出为加速度/位置保持；下文“人工速度 Offboard”章节仅作历史记录。

当前 PJ 监视字段及操作以 [PlotJuggler 字段词典](plotjuggler_field_dictionary.md) 为集中入口。下文保留数据流及历史变更背景。

```mermaid
flowchart LR
  PX4[PX4 uORB] --> DDS[MicroXRCE DDS]
  DDS --> ROS[原 PX4 ROS 话题]
  GZ[world 层公共系统：时钟/物理采样/目标轨迹] --> SNAP[同步 TruthSnapshot + 每实体有效标志]
  GZ --> CLOCK[唯一 ROS /clock]
  SNAP --> SPLIT[sim_truth 拆分]
  SPLIT --> LEGACY[公共 target EntityState]
  SPLIT --> REL[主机 state 初始化参考点相对真值]
  SNAP --> SEEK[可选 sim_seeker 理想测角]
  SEEK --> OBS[C 系两角 rad]
  OBS --> GUIDE[guidance_node]
  ROS --> GUIDE
  GUIDE --> CMD[心跳与加速度 Offboard]
  GUIDE --> BRIDGE
  SPLIT --> EVAL[独立目标相对位置评估]
  EVAL --> BRIDGE
  ROS --> BRIDGE[Foxglove Bridge]
  LEGACY --> BRIDGE
  REL --> BRIDGE
  BRIDGE --> PJ[PlotJuggler]
```

原始世界真值保留在聚合快照中。PJ 布局的主机位置与速度曲线统一使用 `/sim/truth/custom_drone_0/state`，将世界 NED 位置减去 EKF 参考建立时刻对应的主机真值位置（只用参考时间，不用估计位置计算平移），速度和姿态来源不变。主真值从物理更新采样，避免旧位姿和新速度混合后盖上新时间戳。聚合消息是内部接入点，不替代既有绘图话题。

[快速启动](../../bearing_only_guidance_sim/README.md)列出绘图设置；[接口约定](../design/simulation_interfaces.md)定义采样、时间段、速度来源及 QoS。[旧数据流记录](../history/lyrical_dataflow_before_sync.md)仅供历史查询，其中启动后微秒、DDS 同步时间和旧真值来源的描述不再作为当前接口依据。

## 2026-10-18 采样时间轴更新

PJ 布局已从原始 `/fmu` 字段改为 `plot_samples.py` 输出的五个带 Header 的
`/sim/estimate`、`/sim/imu` 话题；姿态真值改用同一 `state` 的 orientation。
启动器固定 `PX4_PARAM_UXRCE_DDS_SYNCT=0`；所有 PJ 曲线应使用消息时间戳，
从仿真零点起计秒，切换后清空旧缓存。详细话题映射、恢复参数及手动测试见
[bearing_only_guidance_sim/README.md](../../bearing_only_guidance_sim/README.md)。


## 人工速度 Offboard 数据流（2026-10-19）

当前仅 PN 姿态/推力制导，输入源由 methods.pn.truth 选择；运行和三模式见[模式说明](../design/command_modes.md)。


公共系统通过 world 的 entity/system/add 服务加载，不属于任何模型。删除未选目标仅使其有效标志为 false、单体监视停发；删除所选目标使测角无效并停制导，world 时钟与其他真值仍继续。缺失实体数值为 NaN，消费者必须检查有效标志。
