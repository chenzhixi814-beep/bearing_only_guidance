// 板载 C 和 C++ 层之间的接口。communication.c 持有串口，同步回调 control_runtime.hpp。
// 诊断模式也使用这套 C 接口，可以只登记遥测观察回调。

#pragma once
#include "odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
// 依次传入时钟同步状态、可空的里程计、单调接收时刻 ns、接受标志、原因和调用方上下文。
// 返回非零表示调用方处理失败。
typedef int (*onboard_event_sink)(const onboard_timesync *,
                                  const onboard_odometry *, int64_t, int,
                                  const char *, void *);
extern onboard_event_sink onboard_sink;
extern void *onboard_sink_context;
// Terminal outcome of one control candidate on the serial owner. The serial
// owner reports exactly one result per candidate that reached its write path;
// candidates that end before final framing are closed by control_candidate.
enum {
    ONBOARD_TX_COMPLETE = 0,  /* whole frame accepted by the OS */
    ONBOARD_TX_PARTIAL = 1,   /* frame only partly written */
    ONBOARD_TX_ERROR = 2,     /* write failed before/at the first byte */
    ONBOARD_TX_CANCELLED = 3  /* framed, but zero bytes were written */
};
typedef struct {
    // 一次发送终态的板端单调时间，单位 ns。payload 指向通信层的内存，只在回调期间读取。
    int64_t now_ns;
    int outcome;
    const char *reason;          /* static storage, never NULL */
    int bytes;                   /* bytes accepted by the OS */
    int err;                     /* errno when applicable, else 0 */
    int msgid;                   /* finalized message id, 0 when none */
    int frame_bytes;             /* finalized frame length, 0 when none */
    const unsigned char *payload;/* finalized payload bytes, NULL when none */
    int payload_len;
} onboard_tx_result;
typedef struct {
    unsigned long serial_tx_frames; /* every MAVLink frame on this port */
    unsigned long write_errors;
    unsigned long partial_writes;
    unsigned long eagain;
    unsigned long deadline_misses;
    unsigned long polls;
} onboard_link_stats;
typedef struct {
    const char *reason;   /* NULL when the transport completed normally */
    const char *restore;
    const char *interval;
    int original_interval_us;
    int interrupted;
} onboard_run_status;
// Optional control hooks share the existing serial owner. All callbacks are
// synchronous on that owner's thread; NULL preserves diagnostic behaviour.
typedef struct {
    // context 由 C++ 保存控制对象地址，C 层在每次调用时原样传回。
    void *context;
    // 下次控制周期的单调时间截止点，供通信层计算 poll() 等待时间。
    int64_t next_tick_ns;
    // 可选输入描述符，在线控制时指向视觉 UDP。-1 表示未配置。input() 用来读取已就绪输入。
    int input_fd;
    int (*input)(void *);
    void (*event)(const char *, void *);
    void (*frame)(const mavlink_message_t *, int64_t, void *);
    // cycle() 推进周期。take() 将候选编码到调用方缓冲区并给出失效时刻，返回帧字节数、0（无帧）或负值（错误）。
    int (*cycle)(const onboard_timesync *, int64_t, int, void *);
    int (*take)(int64_t, unsigned, uint8_t *, int64_t *, void *);
    // valid_packet() 在写出前复核仍可发送。sent() 在整帧被本机设备接收时回调，tx_result() 记录最终写出结果。
    int (*valid_packet)(int64_t, void *);
    void (*sent)(int64_t, void *);
    void (*fault)(const char *, void *);
    void (*tx_result)(const onboard_tx_result *, void *);
    void (*link_stats)(const onboard_link_stats *, void *);
    void (*before_cleanup)(const onboard_timesync *, int64_t, int, void *);
    onboard_run_status *run_status;
} onboard_control_hooks;
extern onboard_control_hooks *onboard_control;
// C 通信入口采用 argc/argv 参数形式，供统一程序的子命令复用。
int onboard_mavlink_main(int argc, char **argv);
int onboard_validate_control_args(int argc, char **argv);
#ifdef __cplusplus
}
#endif
