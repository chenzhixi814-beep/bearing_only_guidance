# 当前仿真数据流

```mermaid
flowchart LR
  PX4[PX4 uORB] --> DDS[MicroXRCE DDS]
  DDS --> ROS[原 PX4 ROS 话题]
  GZ[Gazebo 物理步与目标轨迹] --> SNAP[同步 TruthSnapshot]
  GZ --> CLOCK[唯一 ROS /clock]
  SNAP --> SPLIT[sim_truth 拆分]
  SPLIT --> LEGACY[目标 EntityState 话题]
  SPLIT --> REL[X500 state 初始化参考点相对真值]
  SNAP --> SEEK[可选 sim_seeker 骨架]
  SEEK --> OBS[无效 BearingObservation]
  ROS --> BRIDGE[Foxglove Bridge]
  LEGACY --> BRIDGE
  REL --> BRIDGE
  BRIDGE --> PJ[PlotJuggler]
```

原始世界真值保留在聚合快照中。PJ 布局的 X500 位置与速度曲线统一使用 `/sim/truth/x500_0/state`，将世界 NED 位置减去 EKF 参考建立时刻对应的 X500 真值位置（只用参考时间，不用估计位置计算平移），速度和姿态来源不变。主真值从物理更新采样，避免旧位姿和新速度混合后盖上新时间戳。聚合消息是内部接入点，不替代既有绘图话题。

[快速启动](../../bearing_only_guidance_sim/README.md)列出绘图设置；[接口约定](../design/simulation_interfaces.md)定义采样、时间段、速度来源及 QoS。[旧数据流记录](../history/lyrical_dataflow_before_sync.md)仅供历史查询，其中启动后微秒、DDS 同步时间和旧真值来源的描述不再作为当前接口依据。
