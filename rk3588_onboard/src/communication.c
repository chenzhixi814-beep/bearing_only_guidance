// MAVLink 串口入口。独立诊断和在线控制共用同一个串口循环。

#define _DEFAULT_SOURCE
#include <common/mavlink.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "rk3588_onboard/communication.h"
// 由 C++ 在进入扩展循环前登记，退出后清除。NULL 时保留独立诊断模式。
onboard_control_hooks *onboard_control = NULL;
onboard_event_sink onboard_sink = NULL;
void *onboard_sink_context = NULL;
static volatile sig_atomic_t running = 1;
// 信号处理函数只修改退出标志，让主循环自己关串口和恢复终端设置。
static void stop(int s) {
    (void)s;
    running = 0;
}
// 毫秒时钟用于循环期限和统计。采样对齐另用 clock.h 的纳秒接口。
static uint64_t ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
#include "rk3588_onboard/clock.h"
#include "telemetry_internal.h"
static const char mavlink_usage[] =
    "mavlink <device> <seconds> <baud> [new_session] "
    "[--odometry-hz=100] [--strict-timesync-address]\n";

int onboard_validate_control_args(int argc, char **argv) {
    struct telemetry_args args;
    return parse_telemetry_args(argc, argv, 1, &args);
}

int onboard_mavlink_main(int argc, char **argv) {
    if (!onboard_control && argc == 2 && !strcmp(argv[1], "--help")) {
        fputs(mavlink_usage, stdout);
        puts("  Full PX4 communication check (ODOMETRY default: 20 Hz).\n"
             "  Omit new_session for terminal output without log files.");
        return 0;
    }
    int result = telemetry_main(argc, argv);
    if (!onboard_control && result == 2) {
        fputs(mavlink_usage, stderr);
        fputs("MAVLINK_RESULT status=FAIL reason=invalid_arguments "
              "restore=NOT_NEEDED exit=2\n", stderr);
    }
    return result;
}
