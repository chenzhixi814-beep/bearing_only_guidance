# 新飞控 control 禁发联合接收测试

结论：联合接收和禁发行为符合本次预期；核心原因提示及日志完整性需复核。未验证有效目标制导和 Offboard 执行。

日志：new-fc-control-dry-01/control.jsonl、control.resolved.json，以及同级 console.log、exit。退出文件为0，control_stop.result=0。START至STOP约300.013秒。以下频率、年龄和接收间隔统计排除启动前20秒。

|检查项|实测及含义|
|---|---|
|配置生效|921600 bit/s，ODOMETRY请求100 Hz；采样语义已确认；同步地址默认兼容；视觉UDP127.0.0.1:12345|
|禁发|enable_control_tx=false；14286条核心周期记录的tx_enabled全部false；无control_sent记录|
|飞控状态|累计29838条；稳定阶段27938条全部sync_valid=true、reason=ready|
|飞控频率|99.77 Hz；已保存相邻样本最长17.84 ms|
|状态年龄|收到时年龄中位数5.43 ms、最大12.74 ms；核心周期使用时最大18.89 ms|
|连续性|全部记录epoch=0、reset_counter=8，没有观察到估计重置|
|核心周期|稳定阶段日志约49.95 Hz；skipped_cycles累计0；已保存周期最长间隔40.48 ms，存在日志丢弃，不能当作精确执行间隔|
|视觉|保存14937条逐帧记录；稳定阶段约49.79 Hz，最长接收间隔22.04 ms；协议正常，待机帧不转发|
|核心状态|全部preview，无有效目标；不要求engaged或控制输出|
|结束恢复|恢复10000 µs间隔并读回确认，known=1、dirty=0|
|日志完整性|control_stop.log_dropped=17；不能声明所有事件和周期记录完整|

## 原因提示问题

稳定阶段核心周期持续显示sync invalid，但同时期里程计全部同步有效。源码中启动同步无效会调用Guidance::invalidate，随后缺少有效视觉输入的preview分支沿用保存的失效原因。因此这是历史原因残留，不能据此判定当前同步失效。需要修正诊断原因表达并做针对性回归；本次未更改或部署程序。

control_fault仅记录heartbeat stale、sync invalid、runtime stopping；前两项对应初始化，最后一项为结束流程。周期数据仍持续到测试结束。日志不完整的限制仍需保留。

## 尚未验证

有效视觉帧时间匹配、目标跟踪、姿态推力计算效果、设定值发送以及PX4接收采用均未验收。所用control_dry_run配置是禁发诊断配置，不是实机标定。未连接板卡，未检查退出后的端口释放或板端与下载文件的哈希一致性。无需为本报告修改原始日志。
