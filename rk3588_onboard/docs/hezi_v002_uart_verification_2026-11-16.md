# hezi v002 运行时 MAVLink 串口释放核对

## 结论

本次30秒未解锁实机检查通过：新版hezi运行时不持有 `/dev/ttyS9`；板载程序能独占打开该口并接收接近100 Hz的ODOMETRY。测试窗口未发现完整帧丢失迹象，不外推为任意负载下永久零丢包或飞行闭环通过。

## 操作与资源证据

- hezi版本SHA256：bd0b10c54a645b67bc5144557d32554a72779e7d76843c9ffa7cddce24dea7a4。
- 检查前hezi PID829；/proc所有进程fd扫描未发现ttyS9持有者。
- 运行：`onboard_runtime_aarch64 mavlink time-readback /dev/ttyS9 30 460800 /root/rk3588_onboard/logs/hezi-v002-uart-01`。
- 检查期间，ttyS9唯一可见持有者为读回进程PID2942、fd7；hezi仍为PID829。
- 正常退出码0；再次扫描ttyS9无持有者，hezi仍为PID829。
- 飞控心跳armed=0、扩展状态on_ground。没有停止hezi或其他用户会话，没有发送控制或模式命令。
- 只查询ODOMETRY间隔，ACK接受、原间隔10000µs（100Hz）；没有SET，dirty=0，没有更改消息流。

## 接收与连续性

|指标|结果|
|---|---:|
|板端单调计时窗口|30.000 s|
|完整MAVLink帧|4266|
|ODOMETRY|2959|
|ODOMETRY数/整个会话时长|98.63 Hz|
|首尾有效ODOMETRY窗口频率|(N−1)/首尾时间差＝99.42 Hz|
|接收间隔中位/P95/最大|9.648 / 12.248 / 22.918 ms|
|接收间隔超过20ms|7次|
|原始采样间隔中位/P95/最大|9.996 / 10.621 / 12.496 ms|
|采样时间重复/倒退|0 / 0|
|全局reset_counter变化|0|
|PX4 sys1/comp1完整帧全局序号缺口|0|
|原始CRC有效帧与CSV元信息逐条顺序核对|4266/4266一致|
|未成帧杂字节|0|
|退出边界末尾残帧字节|136|
|平均接收量|25808 B/s|

MAVLink序号是同来源多消息共用，不能拿相邻ODOMETRY的序号差当作ODOMETRY丢包数。本次结合全局序号、采样时间和CRC完整扫描判断未见丢帧迹象。末尾136字节是停止边界的未完整帧，保留记录，不宣称原始文件每个字节都能组成完整消息。约100Hz采样并不要求每个用户态接收间隔严格10ms，调度与分批读取会改变到达间隔。

本轮是只读间隔查询模式，未主动进行TIMESYNC；只分析原始采样时间连续性，没有验收视觉/飞控时间匹配或绝对延迟。

## 证据

板端会话 `/root/rk3588_onboard/logs/hezi-v002-uart-01/`，控制台日志在同级 `.console.log`。完整文件已拉回 `rk3588_onboard/artifacts/verification/hezi-v002-uart-20261116/`，统计为analysis.json。板端与本地rx.bin、messages.csv哈希一致。

- rx.bin SHA256：dc88eac0ad1e57a52a5a57ef31419638ec2d09820ad3ca3bbf0acec7a522a87b
- messages.csv SHA256：9c455773679f2eb1deb3b286285576ad9020e0bdda7d37921fc825a20280ede6
