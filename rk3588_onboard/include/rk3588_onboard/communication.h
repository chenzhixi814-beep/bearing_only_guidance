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
} onboard_control_hooks;
extern onboard_control_hooks *onboard_control;
int onboard_mavlink_main(int argc, char **argv);
#ifdef __cplusplus
}
#endif
