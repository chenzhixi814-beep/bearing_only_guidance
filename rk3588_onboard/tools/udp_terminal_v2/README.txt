RK3588 UDP 接收、协议解析与文本记录工具 v2

一、直接运行
1. 对旧接收器按 Ctrl+C，释放 127.0.0.1:12345；不需要停止发送程序。
2. 电脑解压整个压缩包，将 udp_terminal_v2 文件夹传到板子 /root。
3. 板子串口或 SSH 终端执行：
       cd /root/udp_terminal_v2
       sh test_udp.sh
4. 程序显示 RAW_LOG、PARSED_LOG 的实际文件路径。每次启动创建独立目录：
       logs/run_进程号_随机字符/raw_udp.txt
       logs/run_进程号_随机字符/parsed_udp.csv
   不覆盖已有日志。两文件均为 Linux 支持的普通文本。
5. Ctrl+C 正常结束，刷新日志并释放端口。

板子不需要联网、编译器、Python 或 nc。脚本自动选择 ARM64/ARMv7 静态程序。
脚本使用 Unix LF，无 BOM；上传时不要转换成 Windows CRLF。

二、参数与终端显示
    sh test_udp.sh [端口] [终端HEX最多字节数] [日志根目录] [显示方式]
默认：12345、0（完整HEX）、脚本目录/logs、summary。
summary：每秒显示最近一包原始数据、解析结果和统计，第一包立即显示。
all：逐包显示原始HEX和解析结果，基本延续 v1 的逐包打印行为。
none：关闭周期显示和逐包显示，只输出启动文件路径和结束统计。

示例：
    sh test_udp.sh
    sh test_udp.sh 12345 0 /root/udp_terminal_v2/logs all
    sh test_udp.sh 12345 32 /root/udp_terminal_v2/logs summary
    sh test_udp.sh 12345 0 /root/my_udp_logs none

终端HEX显示字节数只影响屏幕，不截断日志或接收缓冲区。
默认 summary 适合 50 Hz：减少串口打印对接收的影响，但两份日志仍逐包记录。
all 模式和大包完整打印可能超过串口带宽，造成收包延迟甚至丢包。

三、依据用户提供的 feikong_up_2() 解析
下标从 0 开始；每个 UDP 数据报必须恰好包含一帧 32 字节。

字节 0、1：帧头 EE 16。没有把 0x16 擅自解释成长度。
字节 2 bit7：video_flag_is_1 = (g_video_flag == 1)。
字节 2 bit2：track_not_standby = (g_iTrackState11111 != STATE_STANDBY)。
             该位不能直接解释成“锁定成功”，因为其他非待机状态也会置位。
字节 3 bit5：recording。
字节 4：给定代码初始化为 0，按保留字节观察。
字节 5：由给定代码推定模式，正常条件是 g_video_flag 取 1 或 2：
         00 -> video_flag_from_mode=2, pip=0
         20 -> video_flag_from_mode=2, pip=1
         A0 -> video_flag_from_mode=1, pip=0
         80 -> video_flag_from_mode=1, pip=1
         未知模式 -> mode_known=0，video_flag_from_mode=-1，pip=-1。
         mode_flag_consistent 检查上述推定与字节2 bit7 是否一致；未知为 -1。
         注意：发送端变量若不属于任何分支，字节5也可能保留初始化的00，
         因此00不能无条件证明发送端 g_video_flag 一定为2。
字节 6、7：小端有符号 int16，记为 x_raw；errx=x_raw/100.0。
字节 8、9：小端有符号 int16，记为 y_raw；erry=y_raw/100.0。
字节 10..30：给定代码初始化为 0，按保留字节观察。
字节 31：sum(data[0..30]) & 0xFF；与收到的校验值比较。

errx/erry 是还原发送端量化后的数值，保留两位小数。
没有重新乘相机系数，也没有把它们当成原始 g_OffsetX11111/g_OffsetY11111。
物理单位需由发送端设计确认，工具不擅自标注“度”“像素”或“米”。
发送端 int16 赋值已丢失的精度，接收端无法恢复。

四、日志含义
raw_udp.txt：每个收到的数据报一行，包含包号、UTC、单调时间、源IP/端口、
             实际长度、接收间隔及完整HEX，包括零长度包和协议无效包。
parsed_udp.csv：每个收到的数据报一行，与 raw_udp.txt 通过 packet_id 对齐。
               普通CSV文本，可在Linux用cat/tail查看，也可传回电脑用Excel分析。
               前导0的HEX字段在Excel自动打开时可能被改写，建议按文本列导入。
两份日志的包号是接收器本次启动后的本地计数，不是发送端帧序号。

valid=1：长度32、帧头正确、累加校验正确。
valid=0：BAD_LENGTH、BAD_HEADER、BAD_CHECKSUM 或 BAD_HEADER_AND_CHECKSUM。
错误包不会静默丢弃：原始数据照常保存，解析CSV记录错误。
长度错误时，协议字段留空；长度32但帧头/校验错误时，仍输出诊断解码字段，
这些字段不得当成可信业务数据。分析业务数值时请筛选 valid=1。
未知模式、bit7与模式矛盾、保留字节非零会单独标记，不能仅凭valid忽略它们。
reserved_nonzero=1：字节4或10..30存在非零值。
INFO1/INFO2保留完整字节，除了已知位以外的其他位不自行定义。

CSV列：
packet_id：接收包号
timestamp_utc：板载系统时钟的UTC时间（结尾Z），时钟未校准可能显示1970年
monotonic_us：CLOCK_MONOTONIC微秒，用于抵抗系统时钟校时跳变
dt_ms：相邻两包的用户态接收时间差，首包为0
source_ip/source_port：发送源地址和端口，截图中源端口5002不影响接收12345
length：UDP有效载荷的实际长度
valid/error/header_ok/checksum_ok：有效性和校验状态
checksum_received_hex/checksum_calculated_hex：收到/计算的累加和，十六进制
info1_hex/video_flag_is_1/track_not_standby：信息反馈1
info2_hex/recording：信息反馈2
mode_hex/mode_known/video_flag_from_mode/pip/mode_flag_consistent：模式解释
x_raw/y_raw：有符号16位原始整数
errx/erry：原始整数除以100
reserved_nonzero：保留字节异常指示

五、统计与保存行为
window_rx_hz：最近约1秒窗口的接收包速率，包含协议错误包。
avg_since_first_hz：首包到末包的历史平均接收频率；停发后该历史值仍保留。
idle_ms 和 WAIT 用于判断当前是否停发；不能只看历史平均值。
按每周期一包计算，50 Hz对应约20 ms。接收间隔不是精确发送时间戳，
终端/文件写入可能影响接收时刻，不能把它当作硬实时发送抖动的精密测量。

日志每约1秒刷新一次stdio缓冲，Ctrl+C或SIGTERM退出时也会刷新。
不是每包fsync，kill -9/断电可能丢失尾部数据；磁盘满/写入错误会报告并退出。
日志持续增长直到停止；每次运行独立保存，不自动删除历史记录。

六、端口与帧边界
只绑定127.0.0.1和指定端口，不监听外部网口，不转发数据，不解析串口数据。
不设置SO_REUSEADDR/SO_REUSEPORT；已有接收程序占用时会报Address already in use。
它是主动接收测试程序，不是旁路抓包器，不与原业务接收器同时占用端口。
只接收启动以后到达的数据，无法补读过去无人接收时丢弃的UDP数据。
若1个UDP数据报包含多帧，或32字节被拆成多个数据报，当前版本标记BAD_LENGTH，
不会猜测拼包；需要确认实际转发协议后再修改。

七、源码与验证
源码：udp_receiver.c、feikong_protocol.c、feikong_protocol.h。
本地有GCC：
    gcc -O2 -Wall -Wextra -std=c11 udp_receiver.c feikong_protocol.c -o udp_receiver_local
    ./udp_receiver_local 12345 0 ./logs summary
预编译复现（电脑已有Zig）：
    zig cc -target aarch64-linux-musl -O2 -static -Wall -Wextra -Werror -std=c11 udp_receiver.c feikong_protocol.c -o bin/udp_receiver_aarch64
    zig cc -target arm-linux-musleabihf -mcpu=cortex_a7 -O2 -static -Wall -Wextra -Werror -std=c11 udp_receiver.c feikong_protocol.c -o bin/udp_receiver_armv7
musl许可见MUSL_COPYRIGHT.txt。
同源码已在Linux x86_64验证协议、错误包、日志和周期收包；预编译ARM版本
完成架构和静态链接检查。当前版本尚未在用户的真实RK3588上实测。
examples目录为构造的协议演示数据，不是用户实际采集数据。
SHA256SUMS.txt用于文件传输校验。
