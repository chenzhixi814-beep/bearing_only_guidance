# PN 单一制导律与输入源（2026-11-01）

## 当前入口

`guidance_method:=pn`（默认方法也为 pn）。只维护 `methods.pn` 一份参数。

| 参数 | 类别 | 单位/参考 | 唯一来源与生效 |
|---|---|---|---|
| truth | 观测输入选择 | bool；true=同步真值；false=LOS估计 | methods.pn.truth；重启会话，不热切换 |
| gain | 控制 | 无量纲导航系数 | methods.pn；源码配置改后工作区构建并重启 |
| closing_speed | 控制 | m/s，期望径向闭合速度 | 同上 |
| closing_speed_gain | 控制 | 1/s，径向速度误差增益 | 同上 |
| forward_accel_min/max | 控制 | m/s²，沿LOS起步预留/需求上限 | 同上 |
| startup_speed | 控制条件 | m/s，自身NED速度模长阈值 | 同上 |

向量均为NED，LOS指向目标。true的Vc来自目标相对速度；false使用观测时刻自身速度沿滤波LOS的投影，不是真实运动目标闭合速度。纯方位约束使用方向近似，truth约束使用质心到目标的米制位置并处理杆臂。

```yaml
default_method: pn
methods:
  pn:
    truth: true
    gain: 6.0
    closing_speed: 30.0
    closing_speed_gain: 1.0
    forward_accel_max: 15.0
    forward_accel_min: 2.0
    startup_speed: 2.0
```

其余方法和公共限制保留，以上不是完整配置。false会强制启动seeker和LOS估计器；制导节点仅订阅LosEstimate。true则订阅TruthSnapshot。日志method统一为pn，source与method_parameters.truth说明输入源。

## 删除内容与行为变化

删除固定前向legacy公式、law选择器、双份PN字段、专门的旧律/双律回放工具及旧律专用测试。旧方法名pn_truth/pn_los和旧配置字段明确拒绝，不做隐式转换。历史记录、manifest和配置基线不改写；新试验需迁移配置、重新冻结哈希。

唯一公式是既有侧向优先分配，详见[pn_allocation.md](pn_allocation.md)。不再持续沿LOS施加固定20 m/s²；期望接近速度、误差增益、前向上下限、起步阈值全部生效。超过期望速度时不主动反向制动，也没有到点停车。不能将更换算法后的轨迹差异归于配置重构，必须重新飞行验证。

FOV、PI、航向开关以及其他方法数值保持本轮修改前的配置。配置以安装副本和新会话guidance.resolved.yaml核对，外部指定guidance_config时也必须是新格式。

## 实现入口与验证

- scripts/pn_math.py：唯一纯数学分配公式；没有legacy分派。
- scripts/static_constraints.py：严格校验methods.pn及truth布尔值。
- scripts/guidance_node.py：truth选择输入、几何/投影、诊断。
- launch/sitl.launch.py：观测依赖启用、解析副本及启动。

已在工作区根目录构建；全量Python测试583 passed、64 skipped。安装节点在隔离ROS域未启动飞行的检查中：true仅订阅真值控制输入、false仅订阅LOS控制输入，投影模式分别为米制位置/单位方向。昂贵仿真测试未启用，不代表飞行闭环验收。
