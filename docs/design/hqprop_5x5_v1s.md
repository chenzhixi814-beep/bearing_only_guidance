# HQProp 5×5 二叶桨参数

2026-11-06查询。暂按多旋翼型号 HQProp 5X5V1S，产品代码 DP5X5V1S-PC 整理；用户尚未提供包装版本，不能排除同品牌 Thin Electric 5X5 等其他产品。

来源：[HQProp 官方产品页](https://www.hqprop.com/hq-durable-prop-5x5v1s-2cw2ccw-poly-carbonate-p0182.html)。

| 参数 | 官方规格 / SI换算 |
|---|---|
| 直径 | 5 inch = 127 mm |
| 半径 | 63.5 mm，按直径换算 |
| 名义螺距 | 5 inch = 127 mm |
| 叶片数 | 2 |
| 材料 | 聚碳酸酯 PC |
| 单只完整桨重量 | 3.33 g = 0.00333 kg |
| 桨毂直径 | 13.2 mm |
| 桨毂厚度 | 7.1 mm |
| 中心安装孔 | 5 mm |
| 旋向 | CW、CCW；每包2只CW+2只CCW |
| 转接环 | 不含 |

5×5分别表示直径和名义螺距，二叶版本不能与5×5×3V1S混用。名义螺距不是飞行一转必然前进的距离，也不能单独确定推力或反扭矩。

官方产品页未给出最大允许转速、旋转惯量、推力/转速曲线、扭矩/转速曲线或无量纲气动系数。不能单凭尺寸和重量确定 Gazebo motorConstant、momentConstant 或电机时间常数；此前T-MOTOR测试中的T5150也不是HQ 5X5V1S，不应直接移用其性能数据。

建模应匹配此桨与V2207 V2 1950KV及指定电压，获得同工况 F、Q、ω，再拟合 k_f=F/ω²、k_q=Q/ω²；Gazebo momentConstant=Q/F=k_q/k_f，单位m。整机CAD若已包含桨质量和惯量，不应重复计入。

本轮仅整理资料，未修改仿真配置。

## 补充检索：气动数据是否公开

2026-11-06继续核对官网和公开实验资料：未找到明确对应本款二叶桨、可下载的F/Q/RPM或CT/CQ/CP数据表。这里只表示当前公开检索未找到，不代表厂家没有内部试验数据或不能按需提供。

检索到RMIT的IMAV2021论文 [Propulsive efficiency of small multirotor propellers in fast forward flight](https://www.imavs.org/papers/2021/21.pdf)，使用RCbenchmark 1580测量推力、扭矩和转速，包含标为HQ 5×5的结果。但正文第2页明确所有试验桨均为HQProp V1S **三叶**，不能作为本款二叶桨的直接参数来源。

可向厂家/商家索取：确认型号DP5X5V1S-PC（二叶），提供静态空气中同一测点的RPM、推力N、轴扭矩N·m、空气密度/温度；最好覆盖单桨约3N悬停推力至最大转速，同时给出电机/ESC/电压和CW/CCW条件。若提供无量纲CT/CQ/CP，须一并给出定义，特别是转速使用rev/s还是rad/s。仅电压、电流、推力表不足以准确标定Q/F。
