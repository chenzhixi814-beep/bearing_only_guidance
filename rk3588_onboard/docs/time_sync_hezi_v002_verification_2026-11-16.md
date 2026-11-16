# hezi v002运行下的时间链路检查

## 本轮结论与边界

60秒并行诊断显示PX4→RK3588的TIMESYNC与ODOMETRY动态时间映射正常；hezi时间字段与板端单调接收时钟在数值上衔接。固定60ms沿用用户暂行约定，不要求室内锁定，不修改有效标志检查或100ms门槛。

hezi待机flags仍为0，不能声明真实有效视觉观测或真实曝光精度已经验收。未解锁、不发送控制，不测飞行闭环或外部真值绝对同步精度。

## 怎么测（本轮实际执行）

先检查/proc进程fd确认ttyS9空闲、UDP12345无人绑定，保留hezi运行。两个终端分别执行（再次测试需改成新的会话目录）：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run /dev/ttyS9 60 460800 \
  /root/rk3588_onboard/logs/sync-hezi-v002-01 \
  --sample-verified --legacy-timesync --odometry-hz=100
```

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision 60 \
  /root/rk3588_onboard/logs/sync-vision-v002-01 \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json
```

run是通信／时间诊断，不是control。此处--sample-verified沿用已核实生产固件采样语义；--legacy-timesync沿用已确认的厂家异常目标字段兼容，不放宽RTT或时效阈值。不得在未知固件上不经核对照搬。

启动前10秒被动观察，随后约1Hz TIMESYNC；至少5个合格响应才可用。接受响应要求匹配PX4来源与请求，RTT≤20ms，同步有效还要求最后接受响应距今小于3秒。判读需区分初始化与稳态，而不是只截末尾valid=1。

## PX4时间映射结果

|指标|结果|
|---|---:|
|同步响应／接受|50 / 50|
|RTT中位／P95／最大|4.959 / 5.414 / 6.344 ms|
|ODOMETRY|5915条，首尾窗口99.414 Hz|
|第20秒后窗口|40.018 s，3978条，99.405 Hz|
|第20秒后同步有效覆盖|100%|
|全会话同步有效覆盖|77.31%，包含前期被动观察和初始化|
|映射可用样本|4573条ready|
|映射样本年龄中位／P95／最大|7.226 / 9.928 / 19.451 ms|
|未来／过期样本拒绝|0 / 0|
|采样重复／倒退|0 / 0|
|reset_counter变化|1次，9→10，约第24.136秒|
|退出恢复|原间隔10000µs，恢复后GET再次确认10000µs；dirty=0，退出0|

同步offset定义为PX4−RK3588，因启动原点不同约为−545秒，不要求接近0。50个响应中offset约从−545.339秒变化到−545.270秒，现有动态偏移／频率差跟踪用于补偿，不能简单锁死为启动时常量；本轮未调整算法或参数。RTT反映往返质量，不直接等同于绝对同步误差。

## hezi同域数值与历史匹配诊断

- 约50.016Hz，3001条报文；本轮保存3001条逐帧记录，退出log_dropped=5（其他诊断记录可能缺失）。flags全部0，不作为核心有效视觉输入。
- 原始result−capture全部60ms，按暂行约定记录。
- 原始receive−result中位0.0394ms、P95 0.0548ms、最大0.1496ms。
- 原始receive−capture中位60.0394ms、最大60.1496ms。这些是原始数值对照，不因字段里有值而改写有效位。

离线将两份日志按保存的板端received_ns合并，复用time-inspect/TimeMatcher，以hezi原始capture_time_ns构造**仅用于时间诊断的匹配请求**，不将待机报文送入LOS或控制。

排除初始化和两进程启动／结束边界后，共2001个请求：1998个匹配成功，3个missing_left_sample。三个失败分别发生在估计器重置后4.86、24.49、44.92ms：历史epoch已切换，但请求的60ms前时刻仍在旧段，因而拒绝跨重置拼接。这是连续性隔离行为，不是TIMESYNC失效；稳态同步覆盖仍为100%。

run原本约1Hz的live_diagnostic使用observation_ns=now，而最新遥测来自过去，因而可能显示waiting_right_sample；不能把这个当前时刻诊断当成实际视觉采样匹配失败。应检查sync_valid、ready样本和真实／约定采集时间的历史匹配。

## 资源、归档与复现

hezi始终PID829，两程序正常退出后无onboard_runtime残留，没有停止用户程序。只临时设置并恢复ODOMETRY间隔，未改持久参数。

证据集中在 `rk3588_onboard/artifacts/verification/sync-hezi-v002-20261116/`：

- sync-hezi-v002-01/及sync-vision-v002-01/：原始日志与配置；两份console.log。
- time-analysis.json：同步与里程计统计，可用tools/analyze_time.py重算。
- cross-time-analysis.json：hezi原始时间字段及仅诊断匹配统计。
- raw-vision-time-match-input/output.jsonl：显式标明diagnostic_only的离线匹配输入及结果。

板端与本地timing.jsonl、vision.jsonl的SHA256分别一致：

- 03e56d4b03a363a831d66126dcb039c56f716c5657777da625350e775e194818
- c91f1d3d773c3ae8410ae06cc00b94753a2191e07a3ae9ee70b5fd1914062fda
