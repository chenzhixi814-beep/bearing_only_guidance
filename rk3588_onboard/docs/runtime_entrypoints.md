# 板载程序的运行入口

同一个`onboard_runtime_aarch64`提供9种入口，另有`--help`。入口名跟在程序名后面；不需要安装9个程序。

|入口|用途|输入|控制设定值发送许可|
|---|---|---|---|
|mavlink|飞控通信检查、消息间隔管理|串口|否；基本模式先接收，识别PX4后发身份心跳；子命令可查询或临时设置消息频率|
|run|飞控里程计、时间同步及诊断日志采集|串口|否；仍有心跳、同步和间隔管理交互|
|vision|单独检查hezi视觉数据|本机UDP|否，不打开飞控串口|
|control|真实输入下运行共享估计与跟踪控制核心并发送设定值|串口，可选视觉UDP|是，需显式`--enable-control-tx`；实际写出看`control.jsonl`|
|replay|按输入事件重新运行算法|JSON配置及标准输入事件流|否，只输出算法结果与编码诊断|
|inspect|检查保存的MAVLink数据|JSON配置及标准输入二进制数据|否|
|preview|跟随增长的原始MAVLink文件查看诊断|JSON配置及原始文件|否|
|time-inspect|离线检查同步/里程计记录，可处理观测时间匹配请求|标准输入或时间记录文件|否|
|time-preview|跟随时间记录文件，持续显示当前时间匹配诊断|时间记录文件|否|

常用命令结构：

```text
程序 mavlink 串口 时长秒 波特率
程序 run 串口 时长秒 波特率 新日志目录 [时间选项]
程序 vision 时长秒 新日志目录 [--vision-config 配置文件]
程序 control 核心配置 串口 时长秒 波特率 新日志目录 [选项]
```

时间选项的采样语义和旧固件兼容不能盲用，完整操作见[测试目录](testing/README.md)。control需要实际机体配置，完整选项见[运行说明](control_runtime.md)。不要把测试夹具作为实机标定。

常见区别：run是飞控诊断，不会自动把另一个vision进程的数据接进算法。正式联合运行使用control加--vision-config。mavlink HEARTBEAT是身份心跳，不是Offboard控制指令。

mavlink下还包括telemetry、telemetry-readback、guidance-telemetry、guidance-readback、time-telemetry、time-readback；readback只查询消息间隔，其余相应配置可临时请求频率并在结束时恢复。旧31/32高频配置保留为历史兼容，不作为当前ODOMETRY接入默认步骤。

同一时间只能有一个串口读取者，vision与接入视觉的control也不能同时占UDP端口。离线入口不访问真实飞控。程序不是只要启动就自动控制飞机，也不会自动解锁或切换Offboard。打开串口、授予发送许可、该周期具备发送条件，是三个独立状态；`control --help` 会单独说明这一点。串口仍发送用于消息间隔管理的 COMMAND_LONG 510/511 和 TIMESYNC，但不发送解锁或切模式命令。
