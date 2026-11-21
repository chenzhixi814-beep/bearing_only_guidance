# 文档阅读入口

日常启动与配置入口是[仿真包 README](../bearing_only_guidance_sim/README.md)。参数默认值以配置文件为唯一来源，本页只提供阅读路线。

1. **运行仿真**：从[运行目录](operations/README.md)进入环境复现、配置生效、失视/FOV 操作与绘图字段说明。
2. **理解原理**：从[设计目录](design/README.md)进入坐标系、接口、跟踪控制算法与执行映射。
3. **核对近期验收**：从[验收目录](verification/README.md)查看滚动 24 小时内的报告。

## 维护约定

- `docs/` 只保留现行设计、运行说明和最近 24 小时的验收记录；运行日志、录包、配置快照和分析输出放在忽略目录 `data/`。
- 例外：`rk3588_onboard/docs/` 保留一份当前审计参考集（6 份关键记录、风险登记和证据索引），用于板载安全/部署追溯；其余历史报告和原始产物不再保留，需要追溯时使用 Git 历史。
- 部分历史标识符（如 `custom_drone`、`target_drone`、`sim_seeker`）为保持 ROS 接口与配置兼容而保留；文档正文使用中性术语。
- 测试依赖放入 `bearing_only_guidance_sim/test/fixtures/`，不能依赖文档中的临时产物。
