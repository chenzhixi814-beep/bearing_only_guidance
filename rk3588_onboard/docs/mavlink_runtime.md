新增 `control` 运行与共享配置开关见[控制运行说明](control_runtime.md)；原 `run` 仍为诊断入口。

# 运行接口与数据语义

板端程序复用现有 LOS 估计与跟踪控制核心，不依赖 ROS。`run`/`preview` 用于软件回放和实机预览，**没有控制发送器**；`control` 另有显式许可的发送路径。构建命令和运行示例见[部署说明](development_and_deployment.md)。

## 三种运行模式

|模式|输入|输出与用途|
|---|---|---|
|replay|完整配置 JSON + stdin 事件 JSONL|stdout 为核心 JSONL；stderr 为测试控制消息 hex；兼容原 bog_replay|
|inspect|完整配置 JSON + stdin 原始 MAVLink 字节|帧数、PX4 身份及缺失契约诊断|
|preview|完整配置 JSON + 探针增长中的 rx.bin|约每秒显示一次诊断；核心 tick 间隔 20 ms，不喂入缺契约实机观测|

探针是串口唯一所有者，preview 只读文件。reader_activity_fresh 仅表示读者近期读到了心跳；它不代表采样新鲜度。预览的时间是文件读取时间，准确接收时间和频率应看探针 CSV。

`run`/`preview` 当前应看到 core_input_ready=false、state=preview、send=false、physical_control_tx=0。`control` 可通过 `--vision-config` 接入视觉并用显式许可发送；不能通过伪造 armed/offboard 或补默认有效标志使其进入控制。

## 配置来源

通过现有 resolved_core_config.py 从 guidance、camera、los_estimator 和 vehicle 配置导出完整 JSON，板端只读取这份快照，不另设一套算法默认值。

已记录板端配置为 /root/rk3588_onboard/configs/preview.simulation-resolved.json，来自仿真，仅供预览与软件验证；实际机体、安装及推力标定未完成，不能用于实机控制。

## 模块入口

|文件|职责|
|---|---|
|[mavlink.hpp](../include/rk3588_onboard/mavlink.hpp)|接收类型、独立 Receiver、观测结构、ControlCodec|
|[core_adapter.hpp](../include/rk3588_onboard/core_adapter.hpp)|core_observation、feed_attitude、feed_local，适配现有核心|
|[parser.h](../include/rk3588_onboard/parser.h)、[serial.h](../include/rk3588_onboard/serial.h)|调用者独立的解析状态、串口独占与设置恢复|
|[timesync.h](../include/rk3588_onboard/timesync.h)|时钟偏移和质量检查|
|[runtime.cpp](../src/runtime.cpp)|复用核心 event_runner，提供三种运行模式|

适配器遇到缺字段会抛出错误；调用方不能捕获后继续把旧输入当成新样本。跟踪速度与保持位置已拆分，详见[核心状态与高频方案](../../docs/design/guidance_telemetry_profile.md)。

## 时间、坐标与有效性

消息31、32不再做字段解码或接收缓存；仍保留成帧、来源、序号及消息ID记录。运动状态由ODOMETRY提供。Attitude、LocalState仅作为核心适配接口的数据契约保留，Receiver不再构造它们。此修改不调整飞控发送流或遥测模式的消息间隔请求。

|字段|含义与单位|约束|
|---|---|---|
|Metadata.received_ns|单调接收时间，ns|文件诊断中只是读取时间，不能冒充原接收或采样时间|
|sample_ns|已核实并转换到主机单调域的采样时间，ns|不能由接收时间强行生成；与核心 tick 同域|
|Attitude.wxyz / rates|Hamilton 四元数，FRD→NED；机体系角速度 rad/s|四元数、采样时间及重置语义均须验证|
|LocalState.position / velocity|NED，m / m/s；PX4 局部估计器原点|有限性、新鲜度、有效性分别检查|
|reset_counter / resets|姿态及 xy/z/vxy/vz/heading 连续性计数|当前基础消息不提供，保持未知|
|position_valid / velocity_valid|估计器有效性|LOCAL_POSITION_NED 不提供；健康位图不能替代|
|Observation.alpha / beta|核心相机 C 系角度，rad|先确认厂家单位、轴向、参考点及安装关系|
|run_id / epoch / frame_id|运行、连续性及可选生产帧号|接收序号不能冒充生产帧号|
|VisualStatus|unknown / valid / lost|协议校验正确或非待机不能证明 valid|

视觉实际 UDP 尚未绑定到核心。默认 Observation 为 unknown；缺采样时间、运行标识或明确状态不能作为有效观测。厂家原 32 字节协议见[UDP 说明](udp_protocol.md)。

## 控制消息编码

ControlCodec 只输出字节数组，不包含串口或 UDP 发送器：

- 姿态：SET_ATTITUDE_TARGET，mask=7；四元数平方模偏差不超过 0.001，推力为 [0,1] 正标量，不静默裁剪。
- 位置：SET_POSITION_TARGET_LOCAL_NED，mask=2552，MAV_FRAME_LOCAL_NED。
- 两者均要求明确目标身份、有限值及未过期的有效期。

回放中的 published 表示模拟传输完成，不是飞控接收证据。心跳也不是 Offboard 设定值流。未来控制发送需要单独验证 PX4 接收、模式切换及故障行为。

## 时间同步与消息恢复

telemetry 被动接收 10 秒后请求遥测并发送约 1 Hz TIMESYNC；telemetry-readback 仅查询间隔，不调整流、不发 TIMESYNC 请求。高频命令另见[探针说明](../tools/mavlink_probe/README.md)。

同步只处理已识别 PX4 来源、匹配当前 ts1 的响应：RTT 超过 20 ms 拒绝；至少 5 个有效样本后可用，超过 3 秒失效；远端时钟回退或偏移跳变超过 5 ms 重新积累。offset 为远端时间减本机时间，ns，不修改本机墙钟。

探针退出会尝试恢复消息间隔，无法恢复时报 RESTORE_REQUIRED。恢复 ACK 不是实际恢复证据，须独立查询读回；现已增加恢复后 GET 读回核对；原延迟 ACK 关联问题和本轮修复验收均保留记录。
