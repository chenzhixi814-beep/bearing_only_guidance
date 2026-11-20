#pragma once
#include "odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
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
// Optional control hooks share the existing serial owner. All callbacks are
// synchronous on that owner's thread; NULL preserves diagnostic behaviour.
typedef struct {
    void *context;
    int64_t next_tick_ns;
    int input_fd;
    int (*input)(void *);
    void (*event)(const char *, void *);
    void (*frame)(const mavlink_message_t *, int64_t, void *);
    int (*cycle)(const onboard_timesync *, int64_t, int, void *);
    int (*take)(int64_t, unsigned, uint8_t *, int64_t *, void *);
    int (*valid_packet)(int64_t, void *);
    void (*sent)(int64_t, void *);
    void (*fault)(const char *, void *);
    void (*tx_result)(const onboard_tx_result *, void *);
    void (*link_stats)(const onboard_link_stats *, void *);
} onboard_control_hooks;
extern onboard_control_hooks *onboard_control;
int onboard_mavlink_main(int argc, char **argv);
#ifdef __cplusplus
}
#endif
