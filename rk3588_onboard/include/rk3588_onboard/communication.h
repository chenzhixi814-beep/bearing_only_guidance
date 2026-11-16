#pragma once
#include "odometry.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef int (*onboard_event_sink)(const onboard_timesync *, const onboard_odometry *, int64_t, int, const char *, void *);
extern onboard_event_sink onboard_sink;
extern void *onboard_sink_context;
int onboard_mavlink_main(int argc, char **argv);
#ifdef __cplusplus
}
#endif
