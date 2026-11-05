# PN 调参与验证协议

> 2026-11-04 注：`law` 字段已删除，PN 只有 `priority_allocation`；`pn_truth` 现写作 `pn` 且 `methods.pn.truth: true`。以下冻结门限和历史 campaign 结论不改。

本协议取代 2026-10-29 work-report 中的待评审门限。manifest 是唯一可执行配置来源；仓库中的 campaign.json 是模板，不能直接开飞。冻结清单必须包括工具哈希、基线 YAML 快照及 SHA、健康证据、试验队列与比较身份。

## 范围与参数

只优化 pn_truth；机体质量、质心、惯量保持 CAD 理论值，不重新辨识。分别报告参数来源与 SITL 动态健康验证状态。保留当前默认值，全部验收通过后才考虑更新。

| 参数 | 语义 / 单位 | 来源与生效 |
|---|---|---|
| law / gain | 控制律 / 无量纲 PN 增益 | trial guidance.yaml，新会话加载 |
| closing_speed | 相对 LOS 接近速度，m/s | 同上 |
| closing_speed_gain / ki | s⁻¹ | 同上 |
| kp | 无量纲 | 同上 |
| 加速度额度 | NED 向量模长或沿 LOS 分量，m/s² | 同上 |
| feedback_cutoff_hz | 反馈滤波，Hz | 同上 |
| 目标轨迹 | ENU 位置和 m/s 速度；真值转换 NED | trial targets.yaml |
| 相机 | 观测及约束几何 | trial camera.yaml |

固定 accel_max=30、距离200 m、目标高度50 m、起飞高度10 m。核心试验关闭FOV；前视约束验证单独进行。位置和加速度参考沿用质心约定。

## 实施与健康检查

1. 修工具、针对性测试、构建、colcon；核对源码/安装/会话解析配置。
2. `test/check_target_release.py <唯一输出目录>`：无制导、不解锁，检查保持、释放、重复释放、时间和正常退出。
3. `scripts/measure_performance_response.py --axis pitch --root <健康目录>` 三次。每次3 s悬停漂移≤2 m、末垂直速度≤0.5 m/s；1 m/s²阶跃2 s；响应幅度≥0.03 rad、拟合成功、RMS<0.15、参数距边界超过区间0.1%；降落退出成功。
4. P0/S10/S20冒烟各一次。P0为12 s，其余20 s，均从首个实际tracking指令计时。

CAD参数不变；τ/delay只作健康诊断，不直接导出PN或PI稳定性上界。健康失败先诊断；修复后重新完成三次，不选择性丢弃失败结果。

## 评分和搜索

正式评分仅接受插值脱靶；sampled仅诊断。run/epoch变化、时间非单调、插值缺失均明确拒绝。S10/S20用于调参；P0不计分；N10/N20保留验证。

原始legacy每直线场景三次，冻结 d_ref=max(脱靶中位数,0.02 m)、t_ref=max(时间中位数,1 s)。J=0.7 d/d_ref+0.3 t/t_ref。

每轴三配置×两场景筛选；有改善的挑战者与incumbent分别每场景五次独立确认。配对键为comparison_id/scenario_id/repeat；同侧重复有效样本拒绝，attempt不改变配对身份。

R为两个场景的中位数损失比等权平均；场景内配对bootstrap 2000次，固定种子。R≤0.95、各场景≤1.05、95%区间上界<1、限幅增加≤10个百分点且无性能或收尾失败才采纳。不再设置额外的相对或绝对接近时间淘汰门限；移动试验20 s超时仍为失败。

一轮搜索：legacy gain→固定前向；allocated gain→closing_speed→forward_accel_max。具体网格见manifest。反馈保持现状。之后独立20次比较最佳两律，再独立20次比较ki=0与0.5；不搜索其他反馈参数。

Holdout：候选与原始legacy在N10/N20各三次，复用对应速度直线尺度；每场景比≤1.05、均值≤1.03、脱靶≤5 m、接近≤12 s，无性能/收尾失败。失败不改默认，也不使用该批holdout继续搜索。前视FOV开启的P0/S10/S20各一次，不代表默认相机或operational seeker效果。

## 失败、预算和归档

基础设施/接管前/指标无效最多补跑一次；再失败停止。接管后fault、holding、无crossing属于性能失败，不能过滤后通过。收尾失败停止。有效负结果保留incumbent。

最多198次计划启动，总上限300；启动失败、补跑均计数。不能反复加样本直到显著。改变控制实现、场景或规则后相关比较作废。

`run_tuning_campaign.py --campaign <冻结清单> --root <目录>` 默认dry-run；显式 `--execute` 串行执行并记录ledger、拒绝覆盖。各阶段必须使用独立确认数据。保留原始日志、配置快照及所有attempt；不提交、不推送、不清理用户数据。
