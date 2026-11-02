> 2026-11-01 归档说明：原始产物已清理，仅保留报告。下文日志片段、命令及产物路径保留为历史记录；所依赖的本地产物已删除，不能据此直接重放或复算。原有结论、数值及验收边界不变。

# 离线即时约束对照

模型：理想加速度积分，姿态瞬间到达 PX4 期望姿态。不是 PX4 飞行结果；不包含姿态过渡、延迟、扰动。
统一初态：本机 NED (0,0,-10)，速度零；目标 ENU (200,0,50)，期望接近速度 10 m/s。
静态扫描先于选择器比较；固定 yaw=0、a_D=0，网格仅是可行域切片，不能证明全域无解。

扫描摘要：`{"samples": 169, "grid_commands": 20449, "grid_feasible": 4504, "selector_feasible": 156, "selector_max_ms": 18.03010201547295, "selector_over_20ms": 0, "wall_seconds": 1.319172321993392}`

|目标|速度|方法|约束|结束(s)|原因|最近距离(m)|修正步|期望失视步|最低像素裕量|P99(ms)|最大(ms)|超20ms步|
|---|---:|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
|point|0|pursuit_truth|off|20.66|10m|9.81|0|0|2.67|0.05|0.06|0|
|point|0|pursuit_truth|static_filter|20.66|10m|9.81|0|0|2.67|0.07|0.08|0|
|point|0|pn_truth|off|13.94|10m|9.64|0|0|81.45|0.06|0.06|0|
|point|0|pn_truth|static_filter|13.94|10m|9.64|0|0|81.45|0.07|0.07|0|
|point|0|parallel_truth|off|20.66|10m|9.81|0|0|2.67|0.06|0.06|0|
|point|0|parallel_truth|static_filter|20.66|10m|9.81|0|0|2.67|0.07|0.08|0|
|straight|10|pursuit_truth|off|10.84|10m|9.97|0|0|34.69|0.06|0.06|0|
|straight|10|pursuit_truth|static_filter|10.84|10m|9.97|0|0|34.69|0.07|0.07|0|
|straight|10|pn_truth|off|9.88|10m|9.95|0|0|77.65|0.06|0.06|0|
|straight|10|pn_truth|static_filter|9.88|10m|9.95|0|0|77.65|0.07|0.09|0|
|straight|10|parallel_truth|off|19.42|10m|9.96|0|0|-5.05|0.06|0.06|0|
|straight|10|parallel_truth|static_filter|0.66|infeasible|197.44|33|0|0.00|20.12|23.16|1|
|straight|20|pursuit_truth|off|24.90|10m|9.83|0|717|-476.06|0.07|10.08|0|
|straight|20|pursuit_truth|static_filter|7.32|infeasible|18.50|3|0|49.31|0.74|18.06|0|
|straight|20|pn_truth|off|7.26|10m|9.81|0|0|67.15|0.06|0.06|0|
|straight|20|pn_truth|static_filter|7.26|10m|9.81|0|0|67.15|0.07|0.08|0|
|straight|20|parallel_truth|off|18.18|10m|9.96|0|143|-300.83|0.06|0.06|0|
|straight|20|parallel_truth|static_filter|13.96|10m|9.90|440|0|-0.00|2.58|8.15|0|
|sine|10|pursuit_truth|off|59.20|10m|9.76|0|2180|-133.87|0.06|0.07|0|
|sine|10|pursuit_truth|static_filter|20.44|10m|9.98|250|0|-0.00|3.09|13.58|0|
|sine|10|pn_truth|off|11.00|10m|9.78|0|0|30.52|0.06|0.06|0|
|sine|10|pn_truth|static_filter|11.00|10m|9.78|0|0|30.52|0.07|0.08|0|
|sine|10|parallel_truth|off|19.90|10m|9.83|0|173|-61.76|0.06|0.11|0|
|sine|10|parallel_truth|static_filter|19.32|10m|9.84|398|0|-0.00|6.73|8.43|0|
|sine|20|pursuit_truth|off|34.46|10m|9.95|0|954|-98.68|0.06|0.06|0|
|sine|20|pursuit_truth|static_filter|31.14|10m|9.92|836|0|-0.00|3.16|4.70|0|
|sine|20|pn_truth|off|120.00|120s|15.04|0|1585|-119.41|0.06|0.11|0|
|sine|20|pn_truth|static_filter|11.56|infeasible|14.75|91|0|-0.00|11.33|18.05|0|
|sine|20|parallel_truth|off|27.24|10m|9.98|0|473|-1263.59|0.06|0.06|0|
|sine|20|parallel_truth|static_filter|20.18|10m|10.00|535|0|-0.00|3.48|6.50|0|

实际姿态像素裕量、实际失视和 PX4 闭环接近性能需人工接管后记录 `/sim/guidance/constraints`。
约束无解与截止时间退出属于实验结果，不应隐藏或当作拦截成功。Python/SLSQP 不提供硬实时保证。
