# TIMESYNC收件地址检查：默认兼容

2026-11-17软件行为调整；仅针对时间同步消息，不改变其他消息的寻址或控制发送开关。

## 当前策略

|选项|类别与含义|配置来源与生效|
|---|---|---|
|不加地址选项|观测接入：忽略TIMESYNC回复的目标地址异常|程序默认值，启动生效；无单位和坐标系|
|--strict-timesync-address|观测接入：目标地址必须是本板端或允许的广播形式|run、control、时间遥测命令行，启动生效|
|--legacy-timesync|兼容旧命令的别名；与默认行为一致|可省略；不能与strict选项同时使用|

飞控来源(sysid/compid)、回复原样带回当前请求的时间标记、RTT≤20ms、至少5次接受及3秒时效、时间异常检查继续保留。不是默认接受任意同步消息，也不是关闭所有MAVLink地址检查。

旧版板端默认严格检查，需要legacy选项；这次编译的新程序默认兼容。更新前旧板端命令仍需保留legacy。日志CLOCK_POLICY.legacy_timesync=1表示兼容，0表示严格；异常地址仍记TIMESYNC_ADDRESS，是否采用看accepted。control.resolved.json的board_runtime.strict_timesync_address记录实际选择。

## 对正式control的影响

control与run使用同一串口同步实现。同步不可用会阻止有效状态接入，control按已有保护停止输出/锁存故障；改默认值只是避免异常目标字段单独导致拒绝，不能保证同步永不失效。控制发送许可仍默认关闭，仍需enable-control-tx与--sample-verified；不改变解锁或Offboard模式。

当前新飞控1.17.0（d6f12ad1...）实测目标地址异常，显式legacy测试成功。源码回复只填写时间字段而未整体初始化，符合扩展目标字段未正确填写的风险；完整实机根因仍需对应MAVLink构建依赖核实。修复固件后可显式开启严格检查再回归。

## 运行示例

新版默认兼容：

```sh
./onboard_runtime_aarch64 run /dev/ttyS9 60 921600 \
  /root/rk3588_onboard/logs/new-fc-sync-default-01 \
  --sample-verified --odometry-hz=100
```

同样命令加`--strict-timesync-address`即可启用严格检查，需换新日志目录。对仍有异常地址的当前固件，严格模式预计无法保持同步。sample-verified仍必须依据实际固件采样语义，不因本次调整自动默认开启。

只在电脑修改、构建和测试，不自动连接、替换或运行板端程序。手动更新沿用备份→上传临时文件→权限→同目录替换→散列核对的流程，必须采用本次产物哈希而非旧921600版本哈希。源码及编译验证不代表正式飞行验收。
