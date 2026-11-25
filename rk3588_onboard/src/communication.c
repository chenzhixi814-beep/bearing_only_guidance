// C 通信入口。带 telemetry 子命令时转入 telemetry_internal.h；直接传设备路径时运行基础串口探针。
// 基础探针负责识别 PX4、读帧和周期回送心跳。在线 control 通过回调进入扩展循环。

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
// 扩展子命令先分发；去掉子命令名称后，设备路径仍位于 argv[1]。
int onboard_mavlink_main(int argc, char **argv) {
    if (argc > 1 && !strcmp(argv[1], "time-telemetry"))
        return telemetry_main(argc - 1, argv + 1, 4);
    if (argc > 1 && !strcmp(argv[1], "time-readback"))
        return telemetry_main(argc - 1, argv + 1, 5);
    if (argc > 1 && !strcmp(argv[1], "guidance-telemetry"))
        return telemetry_main(argc - 1, argv + 1, 2);
    if (argc > 1 && !strcmp(argv[1], "guidance-readback"))
        return telemetry_main(argc - 1, argv + 1, 3);
    if (argc > 1 && !strcmp(argv[1], "telemetry"))
        return telemetry_main(argc - 1, argv + 1, 0);
    if (argc > 1 && !strcmp(argv[1], "telemetry-readback"))
        return telemetry_main(argc - 1, argv + 1, 1);
    if (argc < 2 || argc > 4) {
        fprintf(stderr,
                "Usage: %s device [duration_seconds=30] "
                "[baud=115200]\nSelectable 57600/115200/460800/921600 8N1; "
                "receive-only until PX4 heartbeat; sends only 1Hz HEARTBEAT.\n",
                argv[0]);
        return 2;
    }
    char *end;
    long duration = argc >= 3 ? strtol(argv[2], &end, 10) : 30;
    if (duration < 1 || duration > 3600 || (argc >= 3 && *end)) {
        fputs("Invalid duration\n", stderr);
        return 2;
    }
    long baud = argc == 4 ? strtol(argv[3], &end, 10) : 115200;
    if ((baud != 57600 && baud != 115200 && baud != 460800 && baud != 921600) ||
        (argc == 4 && *end)) {
        fputs("Supported baud: 57600,115200,460800,921600\n", stderr);
        return 2;
    }
    onboard_serial serial;
    if (onboard_serial_open(&serial, argv[1], baud)) {
        perror("exclusive serial open");
        return 1;
    }
    // 串口已经独占打开，后面的退出路径统一调用 onboard_serial_close()。
    int fd = serial.fd;
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGHUP, stop);
    setvbuf(stdout, NULL, _IOLBF, 0);
    printf("OPEN %s %ld 8N1 no-flow duration=%ld; no commands/setpoints\n",
           argv[1], baud, duration);
    uint64_t start = ms(), report = start, next_tx = 0, last_hb = 0, bytes = 0,
             frames = 0, hbs = 0, txs = 0;
    int result = 0;
    uint8_t sysid = 0;
    mavlink_message_t msg;
    mavlink_status_t status = {0};
    uint8_t out[MAVLINK_MAX_PACKET_LEN];
    size_t out_len = 0, out_pos = 0;
    // 一次 poll() 同时关注可读与可写。保留 out_pos，以便下轮继续写剩余字节。
    while (running && ms() - start < (uint64_t)duration * 1000) {
        struct pollfd p = {fd, POLLIN | (out_len ? POLLOUT : 0), 0};
        int ready = poll(&p, 1, 100);
        if (ready < 0) {
            if (errno == EINTR)
                continue;
            perror("poll");
            result = 1;
            break;
        }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fputs("Serial disconnected/error\n", stderr);
            result = 1;
            break;
        }
        if (p.revents & POLLIN) {
            uint8_t buf[1024];
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n < 0 && errno != EAGAIN && errno != EINTR) {
                perror("read");
                result = 1;
                break;
            }
            for (ssize_t i = 0; i < n; i++) {
                bytes++;
                if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                    frames++;
                    if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                        mavlink_heartbeat_t hb;
                        mavlink_msg_heartbeat_decode(&msg, &hb);
                        hbs++;
                        printf("RX HEARTBEAT sys=%u comp=%u autopilot=%u "
                               "type=%u armed=%u\n",
                               msg.sysid, msg.compid, hb.autopilot, hb.type,
                               !!(hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED));
                        if (hb.autopilot == MAV_AUTOPILOT_PX4 &&
                            msg.compid == MAV_COMP_ID_AUTOPILOT1) {
                            if (!sysid)
                                sysid = msg.sysid;
                            if (msg.sysid == sysid)
                                last_hb = ms();
                        }
                    }
                }
            }
        }
        uint64_t now = ms();
        if (out_len && (p.revents & POLLOUT)) {
            ssize_t n = write(fd, out + out_pos, out_len - out_pos);
            if (n > 0) {
                out_pos += (size_t)n;
                if (out_pos == out_len) {
                    out_len = out_pos = 0;
                    txs++;
                }
            } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
                perror("write");
                result = 1;
                break;
            }
        }
        // 只有识别到 PX4 且最近仍收到它的心跳，才排入板载心跳。单独运行此探针时只发送这一类消息。
        if (sysid && now - last_hb < 3000 && now >= next_tx && !out_len) {
            mavlink_message_t hb;
            mavlink_msg_heartbeat_pack(sysid, MAV_COMP_ID_ONBOARD_COMPUTER, &hb,
                                       MAV_TYPE_ONBOARD_CONTROLLER,
                                       MAV_AUTOPILOT_INVALID, 0, 0,
                                       MAV_STATE_STANDBY);
            out_len = mavlink_msg_to_send_buffer(out, &hb);
            out_pos = 0;
            next_tx = now + 1000;
        }
        if (now - report >= 1000) {
            printf("STATS bytes=%llu frames=%llu heartbeat=%llu "
                   "tx_heartbeat=%llu px4_fresh=%d\n",
                   (unsigned long long)bytes, (unsigned long long)frames,
                   (unsigned long long)hbs, (unsigned long long)txs,
                   sysid && now - last_hb < 3000);
            report = now;
        }
    }
    if (onboard_serial_close(&serial)) {
        perror("restore settings");
        result = 1;
    }
    printf("STOP bytes=%llu frames=%llu heartbeat=%llu tx_heartbeat=%llu\n",
           (unsigned long long)bytes, (unsigned long long)frames,
           (unsigned long long)hbs, (unsigned long long)txs);
    if (!result && !sysid)
        result = 3;
    return result;
}
