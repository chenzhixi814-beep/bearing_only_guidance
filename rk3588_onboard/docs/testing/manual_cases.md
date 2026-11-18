# 手动基础测试用例

## 共同准备

电脑执行`ssh root@192.168.1.164`。认证失败时使用`ssh -4 -i ~/.ssh/id_ed25519_jetson_codex root@192.168.1.164`。
飞控保持未解锁，hezi上电自启并保持运行。按[日志手册](log_reference.md)检查串口持有者，并用`cat /proc/net/udp`检查12345端口（十六进制3039）。发现已有接收程序先核对，不停止用户会话。

|参数|类别/单位|来源、生效与含义|
|---|---|---|
|ttyS9、460800|通信/bit/s|命令行启动生效；两端一致|
|900|测试管理/单调秒|命令行；不包括退出恢复耗时|
|odometry-hz=100|观测请求/Hz|临时设置，退出恢复；不是实收频率保证|
|sample-verified、legacy-timesync|观测语义/协议兼容|仅适用于已核实当前厂家固件，不照搬至未知固件|
|vision_hezi_v1.json|观测配置|板端configs文件，启动加载；X水平向右、Y垂直向上、度|
|约1Hz输出|显示|不等于100Hz飞控或50Hz视觉接收频率|

不改控制参数、100ms有效期或暂行60ms。板端时钟日期可能为1970年，以单调时间统计。

## B01 基础通信

按日志手册依次执行T01启动、T02心跳、T04间隔读回，不能同时运行多个串口用例。间隔查询要有ACK与读回值，退出0不够。视觉可先执行B02的vision命令，把900改为60并使用新目录。
通过条件：程序正常、飞控心跳来源正确、未解锁、间隔可读、视觉协议正确。原始日志需保留。

## B02 900秒并行稳定性（默认基础回归）

在电脑打开两个终端，分别SSH登录同一块RK3588。以下命令均在板卡执行。每次把`manual-01`替换成新的统一编号；目录已存在时换编号，不删除。先在任一窗口执行：

```sh
mkdir -p /root/rk3588_onboard/logs
```

终端A：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 run /dev/ttyS9 900 460800 \
  /root/rk3588_onboard/logs/manual-01-flight \
  --sample-verified --legacy-timesync --odometry-hz=100 \
  > /root/rk3588_onboard/logs/manual-01-flight.console.log 2>&1
rc=$?
echo "$rc" > /root/rk3588_onboard/logs/manual-01-flight.exit
```

终端B立即运行：

```sh
/root/rk3588_onboard/bin/onboard_runtime_aarch64 vision 900 \
  /root/rk3588_onboard/logs/manual-01-vision \
  --vision-config /root/rk3588_onboard/configs/vision_hezi_v1.json \
  > /root/rk3588_onboard/logs/manual-01-vision.console.log 2>&1
rc=$?
echo "$rc" > /root/rk3588_onboard/logs/manual-01-vision.exit
```

两个进程分别独占串口和UDP，不组合成算法闭环。重定向后窗口不滚动是正常现象；可开第三个SSH窗口用`tail -f`查看console文件。查看窗口Ctrl+C只停止tail，不停止诊断。不要关闭运行诊断的SSH窗口。

观察启动、第5分钟、第10分钟及结束；预期前10秒被动观察，至少5个合格同步响应后开始有效映射。等待两窗口返回提示符，并查看保存的exit文件。

电脑在仓库根目录执行，目标目录必须是新的：

```sh
mkdir -p rk3588_onboard/artifacts/verification/manual-01
scp -O -r root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision.console.log \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-flight.exit \
  root@192.168.1.164:/root/rk3588_onboard/logs/manual-01-vision.exit \
  rk3588_onboard/artifacts/verification/manual-01/
python3 rk3588_onboard/tools/report_stability.py \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-flight \
  rk3588_onboard/artifacts/verification/manual-01/manual-01-vision
```

报告命令会在终端打印最终结论与逐项判定，并生成：

`rk3588_onboard/artifacts/verification/manual-01/B02-report.md`

打开该Markdown文件即可阅读；终端也可执行`cat rk3588_onboard/artifacts/verification/manual-01/B02-report.md`。无需先运行旧的两个分析命令，报告直接读取原始日志。已有报告不会覆盖；重新生成用`--output 新文件路径.md`。exit文件应与会话目录同级，并采用“目录名.exit”。退出码0只表示报告生成成功，不代表测试通过；看报告首行“最终结论”。

判定优先级为未通过、证据不足、需复核、通过。报告读取900秒日志，允许运行跨度1秒边界差；稳态统计仍排除前20秒。缺失的板端资源检查、两端哈希核对、独立CRC重放不由此命令验收。

需要详细原始统计时仍可分别使用analyze_time.py和analyze_mavlink.py。标准库分析命令不安装依赖。记录板端和本地日志SHA256对比结果。必要的CRC独立重放还需要与二进制对应的CRC表，见日志手册。

### B02判读表

|项目|通过目标及复核方法|
|---|---|
|完成与退出|两路900秒、exit=0、完整结束记录；无串口故障或意外解锁|
|频率|稳态飞控95～105Hz、视觉47.5～52.5Hz为暂定回归范围，不是程序硬门槛|
|同步|steady_after_20s.sync_valid_fraction目标1；同时检查max_interval_including_boundaries_ms，不能忽略无包窗口|
|间隔|稳态任一路超过100ms需复核；视觉汇总receive_age只反映检查时刻，不能代替逐帧最大间隔|
|RTT|accepted_rtt_ms结合拒绝/重建事件看；已接受RTT必受20ms过滤，不能仅凭其最大值判稳定|
|飞控样本|稳态持续ready，未来/过期/倒退/重复逐项核对，年龄不持续增长；最大有效年龄不超过现有100ms门槛|
|视觉|protocol_valid与datagrams一致；待机flags=0、new_frames=0、eligible=0、capture_age=null允许存在|
|重置|记录reset和epoch变化，解释跨段拒绝；频繁重置需复核|
|日志|无解析错误，检查log_dropped；缺失时不能证明完整逐帧或绝对零丢包|
|恢复|events中原间隔已GET核实恢复、dirty=0且无RESTORE_REQUIRED；退出后资源释放，hezi仍运行|

频率越界、出现间断或少量日志丢弃先记“需复核”；崩溃、无法持续接收、稳态同步持续无效或恢复失败记“失败”。缺日志无法证明则记“证据不足”。不把初始化sync_invalid记为稳态故障。

## B03 异常与恢复（本轮不执行人工断流）

每种故障单独新建会话，先稳定30秒再注入，记下单调时刻；不要同时断两路。正常Ctrl+C使用原T05，结束独立读回确认恢复。视觉断流由操作者明确选择停止生产者或其他可恢复方法，并负责恢复；飞控断流优先使用可恢复的通信连接操作，不直接断电或kill -9代替测试。
预期诊断显示数据停止、接收年龄增长或同步过期；恢复后重新收到数据并重新建立同步。未接control时不据此声称控制保护已验证。具体硬件断开方法与操作者约定后再执行，不改网络配置。

## B04 有效观测与算法（条件具备后）

先独立vision：锁定后核对有效标志、帧号、时间戳更新；目标右/上移动核对X/Y与核心映射；丢失时检查明确失视。之后按[控制运行说明](../control_runtime.md)进行关闭发送的联合输入计算，检查观测匹配、重置隔离和输出。离线回放使用原T06～T08。待机日志不能替代有效目标验收。

## B05 控制接口（独立专项）

参考控制运行说明，先仿真或拆桨台架，明确发送开关、人工模式操作和终止条件后另立会话。分别证明编码、完整发送、PX4接收、PX4采用及退出行为。本手册B02不启动control，不发送解锁或模式切换命令。

## 每次结果记录模板

记录日期、用例、操作者、硬件/固件、程序与配置哈希、会话目录、参数、运行时长、统计窗口、频率/间隔/RTT/年龄分布、重置、拒绝原因、日志缺失、恢复与退出码、结论（通过/需复核/失败/证据不足）、未验收范围。原始日志保留；临时分析可重算，但不擅自删除。

自动报告采用直接描述现象的名称：“最长多久没收到飞控数据”是相邻两条飞控数据之间最长等待时间，不是飞控数据自身的延迟；“飞控数据的时间是否一直能换算”指收到的数据能否被放进板卡时间轴，用于后续视觉时间匹配。报告同时解释实际数字、要求和待处理事项。
