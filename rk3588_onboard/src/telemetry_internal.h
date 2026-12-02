// 扩展串口事件循环，由 communication.c 在同一 C 编译单元引入。
// 推荐先读 telemetry_main() 的初始化和 while 循环，再分开跟踪心跳、时间映射、消息间隔和控制写出。
// 在线 control 与诊断模式共用一个串口所有者；回调把业务处理交给上层。

/* Serial owner shared by diagnostic and explicitly enabled control runtimes. */
#include "rk3588_onboard/odometry.h"
#include "rk3588_onboard/parser.h"
#include "rk3588_onboard/serial.h"
#include "rk3588_onboard/timesync.h"
#include <math.h>
#include <stdarg.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>

// Transport lifecycle/restore evidence goes to the bounded async control log.
// control 模式将文本事件交给异步 JSON 日志，独立诊断则写入已打开的文本文件。
static void event_log(FILE *file, const char *format, ...) {
    va_list args;
    va_start(args, format);
    if (onboard_control) {
        char line[1024];
        vsnprintf(line, sizeof(line), format, args);
        onboard_control->event(line, onboard_control->context);
    } else
        vfprintf(file, format, args);
    va_end(args);
}
/* Terminal state of the control frame the serial owner currently holds. Runs
 * synchronously on the owner's thread; frame_bytes is the finalized length. */
static void control_tx_result(int outcome, const char *reason, int bytes,
                              int err, const mavlink_message_t *m,
                              int frame_bytes) {
    onboard_tx_result r;
    if (!onboard_control || !onboard_control->tx_result)
        return;
    memset(&r, 0, sizeof r);
    r.now_ns = onboard_now_ns();
    r.outcome = outcome;
    r.reason = reason ? reason : "unknown";
    r.bytes = bytes;
    r.err = err;
    if (m) {
        r.msgid = m->msgid;
        r.frame_bytes = frame_bytes;
        r.payload = (const unsigned char *)m->payload64;
        r.payload_len = m->len;
    }
    onboard_control->tx_result(&r, onboard_control->context);
}
// target 是临时请求的消息间隔，original 是读回的原间隔，单位微秒。
// known 标记原值是否已知，dirty 标记这一路可能已改动而需要恢复。
struct stream_request {
    unsigned id;
    int target, original, known, dirty;
};
// 从动态管理名单中排除协议管理和控制所需条目。
static int protected_message(unsigned id) {
    // Identity, parameter/mission/command services, interval replies and
    // events.
    switch (id) {
    case 0:
    case 20:
    case 21:
    case 22:
    case 23:
    case 37:
    case 38:
    case 39:
    case 40:
    case 41:
    case 42:
    case 43:
    case 44:
    case 45:
    case 46:
    case 47:
    case 51:
    case 73:
    case 75:
    case 76:
    case 77:
    case 110:
    case 117:
    case 118:
    case 119:
    case 120:
    case 121:
    case 122:
    case 126:
    case 244:
    case 248:
    case 253:
    case 320:
    case 321:
    case 322:
    case 323:
    case 324:
    case 246:
    case 247:
    case 263:
    case 180:
    case 395:
    case 280:
    case 410:
    case 411:
    case 412:
    case 413:
        return 1;
    default:
        return 0;
    }
}
// mode 选择基础遥测、制导遥测或时间遥测。各自的 readback 变体只查询消息间隔。
static int telemetry_main(int argc, char **argv, int mode) {
    int query_only = mode == 1 || mode == 3 || mode == 5,
        guidance_profile = mode == 2 || mode == 3, time_profile = mode >= 4;
    // 时间模式选项控制旧固件目标地址兼容和临时请求频率。
    // 默认兼容未正确填写TIMESYNC目标扩展字段的固件；来源、请求和时间质量检查仍保留。
    int legacy_timesync = 1, odometry_interval_us = 50000;
    int strict_address = 0, explicit_legacy = 0;
    if (time_profile) {
        if (argc < 5 || argc > 8)
            return 2;
        for (int k = 5; k < argc; k++) {
            if (!strcmp(argv[k], "--sample-verified"))
                continue; // Accepted for older launch scripts.
            else if (!strcmp(argv[k], "--legacy-timesync"))
                explicit_legacy = 1;
            else if (!strcmp(argv[k], "--strict-timesync-address"))
                strict_address = 1;
            else if (!strcmp(argv[k], "--odometry-hz=100"))
                odometry_interval_us = 10000;
            else
                return 2;
        }
        if (strict_address && explicit_legacy) {
            fputs("Conflicting TIMESYNC address options\n", stderr);
            return 2;
        }
        legacy_timesync = !strict_address;
    } else if (argc != 5 && !(guidance_profile && argc == 6)) {
        fprintf(stderr, "invalid telemetry arguments\n");
        return 2;
    }
    char *end;
    long seconds = strtol(argv[2], &end, 10);
    if (*end || seconds < 1 || seconds > 3600)
        return 2;
    long baud = strtol(argv[3], &end, 10);
    if (*end ||
        (baud != 57600 && baud != 115200 && baud != 460800 && baud != 921600))
        return 2;
    if (!onboard_control && mkdir(argv[4], 0755)) {
        perror("new session directory");
        return 1;
    }
    char path[4096];
    FILE *raw = NULL, *csv = NULL, *events = NULL, *timing = NULL;
#define OPEN_LOG(var, name, mode)                                              \
    do {                                                                       \
        if (snprintf(                                                          \
                path, sizeof(path), "%s%s%s", (name)[0] == '/' ? "" : argv[4], \
                (name)[0] == '/' ? "" : "/", name) >= (int)sizeof(path) ||     \
            !(var = fopen(path, mode))) {                                      \
            perror(name);                                                      \
            goto logs_fail;                                                    \
        }                                                                      \
    } while (0)
    OPEN_LOG(raw, onboard_control ? "/dev/null" : "rx.bin", "wb");
    OPEN_LOG(csv, onboard_control ? "/dev/null" : "messages.csv", "w");
    OPEN_LOG(events, onboard_control ? "/dev/null" : "events.log", "w");
    OPEN_LOG(timing, onboard_control ? "/dev/null" : "timing.jsonl", "w");
    setvbuf(timing, NULL, _IONBF, 0);
    setvbuf(raw, NULL, _IONBF, 0);
    setvbuf(csv, NULL, _IONBF, 0);
    setvbuf(events, NULL, _IONBF, 0);
    if (!onboard_control)
        setvbuf(stdout, NULL, _IOLBF, 0);
    fprintf(csv, "rx_monotonic_ms,seq,sysid,compid,mavlink_version,msgid,px4,"
                 "producer_time_ms,values\n");
    onboard_serial serial;
    if (onboard_serial_open(&serial, argv[1], baud)) {
        perror("exclusive serial open");
        goto logs_fail;
    }
    int fd = serial.fd;
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGHUP, stop);
    // 整理会话要查询的消息列表；时间模式将目标限定在 ODOMETRY。
    struct stream_request req[256] = {{31, 100000, 0, 0, 0},
                                      {32, 200000, 0, 0, 0},
                                      {245, 1000000, 0, 0, 0},
                                      {1, 1000000, 0, 0, 0}};
    int nreq = 4;
    if (time_profile) {
        req[0] = (struct stream_request){331, odometry_interval_us, 0, 0, 0};
        nreq = 1;
    }
    if (guidance_profile) {
        req[0].target = 10000;
        req[1].target = 20000;
        req[nreq++] = (struct stream_request){111, 1000000, 0, 0, 0};
    }
    // Optional inventory from this UART's status, or prior MANAGED entries for
    // readback.
    if (guidance_profile && argc == 6) {
        FILE *ids = fopen(argv[5], "r");
        unsigned id;
        if (!ids) {
            perror("managed IDs");
            onboard_serial_close(&serial);
            goto logs_fail;
        }
        while (fscanf(ids, "%u", &id) == 1) {
            if (id > 65535 || protected_message(id)) {
                fclose(ids);
                onboard_serial_close(&serial);
                goto logs_fail;
            }
            int exists = 0;
            for (int j = 0; j < nreq; j++)
                if (req[j].id == id)
                    exists = 1;
            if (!exists) {
                if (nreq == 256) {
                    fclose(ids);
                    onboard_serial_close(&serial);
                    goto logs_fail;
                }
                req[nreq++] = (struct stream_request){id, -1, 0, 0, 0};
            }
        }
        int invalid = !feof(ids);
        fclose(ids);
        if (invalid) {
            onboard_serial_close(&serial);
            goto logs_fail;
        }
    }
    // Discover PX4 periodic traffic during passive sampling. Never manage
    // service/event traffic.
    unsigned char seen[65536] = {0};
    unsigned managed_counts[256] = {0};
    int profile_reported = 0;
    uint64_t start = ms(), last_hb = 0, next_hb = 0, report = 0, deadline = 0,
             finish = 0, last[4] = {0};
    char latest[4][1024] = {{0}}, heartbeat_values[1024] = "";
    // 串口唯一所有者同时维护时钟状态与里程计状态；零初始化表示尚未同步。
    // next_sync是下一次请求调度时间(ms)，sync_reply暂存需要回复给PX4的请求ts1(ns)。
    onboard_timesync sync = {0};
    onboard_odometry odometry = {0};
    uint64_t next_sync = 0;
    int64_t sync_reply = 0;
    unsigned counts[4] = {0}, total = 0, gcs = 0, tx = 0;
    unsigned long write_errors = 0, partial_writes = 0, eagain = 0,
                  deadline_misses = 0, poll_count = 0;
    unsigned sys = 0;
    // index 指向当前消息，waiting 表示命令已发出。ACK 说明命令结果，
    // got_interval 说明收到了所需的间隔值，两者分别核对。
    int result = 0, index = 0, phase = 0, waiting = 0, ack = -1,
        got_interval = 0, cleanup = 0, disconnected = 0;
    /* phase 0=query, 1=set; cleanup restores every possibly applied SET,
     * including ACK timeout. */
    // 共享输出缓冲只装一帧。olen 是总长，opos 是已写出的字节数。
    uint8_t out[MAVLINK_MAX_PACKET_LEN];
    size_t olen = 0, opos = 0;
    int control_packet = 0;
    int control_frame_bytes = 0;
    int disconnect_errno = 0;
    int64_t control_until = 0;
    mavlink_message_t msg, control_msg;
    onboard_parser parser = {0};
    event_log(events,
              "START monotonic_ms=%llu device=%s baud=%ld identity=PX4_sys/191 "
              "passive_ms=10000 duration=%ld\n",
              (unsigned long long)start, argv[1], baud, seconds);
    event_log(events,
              "CLOCK_POLICY algorithm=alpha_beta_v1 sample_time_source=ODOMETRY.time_usec "
              "legacy_timesync=%d odometry_interval_us=%d\n",
              legacy_timesync, odometry_interval_us);
    // 循环依次处理退出条件、poll、已收到的串口和视觉数据、控制周期及发送。
    // 退出有单独的收尾阶段，此时串口保持可用以完成消息间隔恢复。
    while (1) {
        uint64_t now = ms();
        int fresh = sys && now - last_hb < 3000;
        poll_count++;
        if (disconnected && control_packet) {
            partial_writes += opos != 0;
            control_tx_result(opos ? ONBOARD_TX_PARTIAL : ONBOARD_TX_ERROR,
                              opos ? "partial_then_disconnect"
                                   : "disconnect_before_write",
                              (int)opos, disconnect_errno, &control_msg,
                              control_frame_bytes);
            control_packet = 0;
            olen = opos = 0;
        }
        if (!cleanup &&
            (!running || now - start >= (uint64_t)seconds * 1000 || result)) {
            if (onboard_control)
                onboard_control->fault("runtime stopping",
                                       onboard_control->context);
            if (control_packet && !opos) {
                control_tx_result(ONBOARD_TX_CANCELLED, "runtime_stopping", 0,
                                  0, &control_msg, control_frame_bytes);
                olen = 0;
                control_packet = 0;
            }
            // 记录进入收尾的状态并重置间隔事务游标。已有部分写出的帧优先完成。
            cleanup = 1;
            index = 0;
            waiting = 0;
            phase = 0;
            finish = now + (uint64_t)nreq * 7000 + 5000;
            /* Complete a queued packet before restoration, never truncate a
             * MAVLink frame. */
            event_log(events, "CLEANUP at=%llu\n", (unsigned long long)now);
        }
        // 没有新响应时也主动使旧同步失效；消费者还会独立检查超时，避免只依赖新报文触发。
        if (sync.samples && sync.last > 0 &&
            onboard_now_ns() - sync.last >= 3000000000LL)
            onboard_sync_reset(&sync);
        if (cleanup &&
            ((index >= nreq && !olen) || now >= finish || disconnected)) {
            if (control_packet) {
                partial_writes += opos != 0;
                deadline_misses++;
                control_tx_result(opos ? ONBOARD_TX_PARTIAL
                                       : ONBOARD_TX_CANCELLED,
                                  opos ? "partial_then_timeout" : "deadline",
                                  (int)opos, 0, &control_msg,
                                  control_frame_bytes);
                result = 1;
            }
            break;
        }
        // 等待上限为 20 ms。接近下一控制周期时进一步缩短 poll() 的等待。
        int wait_ms = 20;
        if (onboard_control && !cleanup) {
            int64_t remain = onboard_control->next_tick_ns - onboard_now_ns();
            wait_ms = remain <= 0 ? 0 : (int)((remain + 999999) / 1000000);
            if (wait_ms > 20)
                wait_ms = 20;
        }
        struct pollfd polls[2] = {
            {fd, POLLIN | (olen ? POLLOUT : 0), 0},
            {onboard_control && !cleanup ? onboard_control->input_fd : -1,
             POLLIN, 0}};
        int r = poll(polls, 2, wait_ms);
        struct pollfd p = polls[0];
        if (r < 0 && errno != EINTR) {
            disconnect_errno = errno;
            perror("poll");
            result = 1;
            disconnected = 1;
            continue;
        }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            // poll reports events, not errno. Map invalid descriptors and
            // I/O errors explicitly; a plain hangup has no errno.
            disconnect_errno = p.revents & POLLNVAL ? EBADF :
                               p.revents & POLLERR ? EIO : 0;
            event_log(events, "SERIAL_DISCONNECTED\n");
            result = 1;
            disconnected = 1;
            continue;
        }
        // 诊断先保存本次原始串口字节，再逐字节解析；一条 read() 与一条 MAVLink 消息并无固定对应关系。
        if (p.revents & POLLIN) {
            uint8_t buf[2048];
            ssize_t n = read(fd, buf, sizeof(buf));
            if (n < 0 && errno != EAGAIN && errno != EINTR) {
                disconnect_errno = errno;
                result = 1;
                disconnected = 1;
                continue;
            }
            if (n > 0 && fwrite(buf, 1, n, raw) != (size_t)n)
                result = 1;
            for (ssize_t b = 0; b < n; b++)
                if (onboard_parse(&parser, buf[b], &msg)) {
                    if (onboard_control)
                        onboard_control->frame(&msg, onboard_now_ns(),
                                               onboard_control->context);
                    now = ms();
                    total++;
                    char values[1024] = "", stamp[32] = "";
                    if (msg.msgid == 0) {
                        mavlink_heartbeat_t h;
                        mavlink_msg_heartbeat_decode(&msg, &h);
                        if (!sys && h.autopilot == MAV_AUTOPILOT_PX4 &&
                            msg.compid == 1) {
                            sys = msg.sysid;
                            event_log(events, "PX4_ID sys=%d comp=1\n", sys);
                        }
                        if (h.type == MAV_TYPE_GCS)
                            gcs++;
                        snprintf(values, sizeof(values),
                                 "base_mode=%u;custom_mode=%u;system_status=%u;"
                                 "autopilot=%u;type=%u;armed=%u",
                                 h.base_mode, h.custom_mode, h.system_status,
                                 h.autopilot, h.type,
                                 !!(h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED));
                        if (msg.sysid == sys && msg.compid == 1 &&
                            h.autopilot == MAV_AUTOPILOT_PX4) {
                            last_hb = now;
                            snprintf(heartbeat_values, sizeof(heartbeat_values),
                                     "%s", values);
                            if (!onboard_control &&
                                (h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)) {
                                event_log(events, "ARMED_ABORT\n");
                                result = 1;
                            }
                        }
                    }
                    // 只有首次确认的 PX4 主组件更新同步、里程计及消息间隔应答。
                    int px4 = sys && msg.sysid == sys && msg.compid == 1;
                    // TIMESYNC接收入口：先筛选已识别的PX4来源，再区分请求(tc1=0)与响应(tc1>0)。
                    if (px4 && msg.msgid == 111) {
                        mavlink_timesync_t a;
                        mavlink_msg_timesync_decode(&msg, &a);
                        // 目标地址允许本板端或广播；legacy选项仅放宽旧厂家固件异常目标字段。
                        // 即使启用legacy，源sysid/compid和本次请求ts1仍必须正确，不能接受任意来源响应。
                        int addressed =
                            (!a.target_system || a.target_system == sys) &&
                            (!a.target_component || a.target_component == 191);
                        // 收到PX4自己的同步请求时回显其ts1；这与本板端主动估计偏移的请求是两个方向。
                        if (!query_only && a.tc1 == 0 && addressed)
                            sync_reply = a.ts1;
                        // 在处理完整响应时直接读取纳秒时钟，不再用毫秒时间乘回纳秒冒充精度。
                        int64_t received = onboard_now_ns();
                        if (!addressed)
                            event_log(events,
                                      "TIMESYNC_ADDRESS target_system=%u "
                                      "target_component=%u legacy_allowed=%d\n",
                                      a.target_system, a.target_component,
                                      legacy_timesync);
                        int accepted =
                            (addressed || legacy_timesync) &&
                            onboard_sync_reply(&sync, a.tc1, a.ts1, received);
                        event_log(events,
                                  "TIMESYNC at_ms=%llu received_ns=%lld "
                                  "accepted=%d samples=%u rtt_ns=%lld "
                                  "offset_remote_minus_local_ns=%lld valid=%d "
                                  "epoch=%llu seq=%u ts1_ns=%lld tc1_ns=%lld\n",
                                  (unsigned long long)now, (long long)received,
                                  accepted, sync.samples, (long long)sync.rtt,
                                  (long long)sync.offset,
                                  onboard_sync_valid(&sync, received),
                                  (unsigned long long)sync.epoch, (unsigned)msg.seq,
                                  (long long)a.ts1, (long long)a.tc1);
                        fprintf(timing,
                                "{\"type\":\"sync\",\"received_ns\":%lld,"
                                "\"accepted\":%s,\"sync_valid\":%s,\"epoch\":%"
                                "llu,\"offset_ns\":%lld,\"rtt_ns\":%lld}\n",
                                (long long)received,
                                accepted ? "true" : "false",
                                onboard_sync_valid(&sync, received) ? "true"
                                                                    : "false",
                                (unsigned long long)sync.epoch,
                                (long long)sync.offset, (long long)sync.rtt);
                        if (onboard_sink &&
                            onboard_sink(&sync, NULL, received, accepted, NULL,
                                         onboard_sink_context))
                            result = 1;
                    }
                    if (px4 && msg.msgid == 111)
                        event_log(events, "CLOCK_DRIFT ppb=%lld epoch=%llu\n",
                                  (long long)sync.drift_ppb,
                                  (unsigned long long)sync.epoch);
                    // ODOMETRY接收入口：解码、连续性检查、动态时间映射，随后写入结构化时间日志。
                    // 同步状态sync与上面的111分支共享，所以采样转换使用最近有效的动态偏移。
                    if (px4 && msg.msgid == 331) {
                        const char *reason = onboard_odometry_update_checked(
                            &odometry, &msg, &sync, onboard_now_ns(),
                            !onboard_control);
                        onboard_odometry_log(timing, &odometry, &sync, reason,
                                             sys, msg.seq);
                        if (onboard_sink &&
                            onboard_sink(&sync, &odometry, odometry.received_ns,
                                         0, reason, onboard_sink_context))
                            result = 1;
                    }
                    // 31/32仅保留成帧与元信息记录；运动状态统一从ODOMETRY解码。
                    if (msg.msgid == 245) {
                        mavlink_extended_sys_state_t a;
                        mavlink_msg_extended_sys_state_decode(&msg, &a);
                        const char *land = a.landed_state == 1   ? "on_ground"
                                           : a.landed_state == 2 ? "in_air"
                                           : a.landed_state == 3 ? "takeoff"
                                           : a.landed_state == 4 ? "landing"
                                                                 : "undefined";
                        snprintf(values, sizeof(values),
                                 "landed_state=%u;landed=%s;vtol_state=%u",
                                 a.landed_state, land, a.vtol_state);
                    } else if (msg.msgid == 1) {
                        mavlink_sys_status_t a;
                        mavlink_msg_sys_status_decode(&msg, &a);
                        snprintf(values, sizeof(values),
                                 "present=%u;enabled=%u;health=%u",
                                 a.onboard_control_sensors_present,
                                 a.onboard_control_sensors_enabled,
                                 a.onboard_control_sensors_health);
                    } else if (msg.msgid == 244) {
                        mavlink_message_interval_t a;
                        mavlink_msg_message_interval_decode(&msg, &a);
                        snprintf(values, sizeof(values),
                                 "message_id=%u;interval_us=%d", a.message_id,
                                 a.interval_us);
                        if (px4 && waiting &&
                            ((!cleanup && phase == 0) ||
                             (cleanup && phase == 2)) &&
                            index < nreq && a.message_id == req[index].id &&
                            a.interval_us != 0 && a.interval_us >= -1 &&
                            (double)(float)a.interval_us ==
                                (double)a.interval_us) {
                            if (!cleanup)
                                req[index].original = a.interval_us;
                            got_interval =
                                cleanup ? (a.interval_us == req[index].original)
                                        : 1;
                        }
                    } else if (msg.msgid == 77) {
                        mavlink_command_ack_t a;
                        mavlink_msg_command_ack_decode(&msg, &a);
                        snprintf(values, sizeof(values),
                                 "command=%u;result=%u;target_system=%u;target_"
                                 "component=%u",
                                 a.command, a.result, a.target_system,
                                 a.target_component);
                        if (px4 && waiting &&
                            (!a.target_system || a.target_system == sys) &&
                            (!a.target_component ||
                             a.target_component == 191) &&
                            a.command ==
                                ((cleanup && phase == 2) || (!cleanup && !phase)
                                     ? 510
                                     : 511))
                            ack = a.result;
                    }
                    if (guidance_profile && px4 && now - start < 10000 &&
                        msg.msgid < 65536) {
                        unsigned id = msg.msgid;
                        // Responses, identity, events and forwarded sources
                        // remain untouched.
                        int protected = protected_message(id);
                        if (!protected && !seen[id]) {
                            seen[id] = 1;
                            int exists = 0;
                            for (int j = 0; j < nreq; j++)
                                if (req[j].id == id)
                                    exists = 1;
                            if (!exists && nreq < 256)
                                req[nreq++] =
                                    (struct stream_request){id, -1, 0, 0, 0};
                        }
                    }
                    for (int j = 0; j < nreq; j++)
                        if (px4 && msg.msgid == req[j].id)
                            managed_counts[j]++;
                    fprintf(csv, "%llu,%u,%u,%u,%u,%u,%d,%s,%s\n",
                            (unsigned long long)now, msg.seq, msg.sysid,
                            msg.compid, msg.magic == MAVLINK_STX ? 2 : 1,
                            msg.msgid, px4, stamp, values);
                    for (int j = 0; j < 4; j++)
                        if (px4 && msg.msgid == req[j].id) {
                            last[j] = now;
                            counts[j]++;
                            snprintf(latest[j], sizeof(latest[j]), "%s",
                                     values);
                        }
                }
        }
        now = ms();
        fresh = sys && now - last_hb < 3000;
        // 本轮先处理视觉输入，再检查是否到了控制周期。
        if (onboard_control && !cleanup && running && !result &&
            polls[1].revents) {
            if ((polls[1].revents & (POLLERR | POLLHUP | POLLNVAL)) ||
                onboard_control->input(onboard_control->context)) {
                onboard_control->fault("visual socket failure",
                                       onboard_control->context);
                result = 1;
            }
        }
        if (onboard_control && !cleanup && running && !result &&
            onboard_control->cycle(&sync, onboard_now_ns(), fresh,
                                   onboard_control->context))
            result = 1;
        if (onboard_control && !cleanup && (!running || result))
            onboard_control->fault("runtime stopping",
                                   onboard_control->context);
        if (control_packet && !opos &&
            !onboard_control->valid_packet(onboard_now_ns(),
                                           onboard_control->context)) {
            control_tx_result(ONBOARD_TX_CANCELLED,
                              (!running || result) ? "runtime_stopping"
                                                   : "validity_recheck",
                              0, 0, &control_msg, control_frame_bytes);
            olen = 0;
            control_packet = 0;
        }
        // 待发控制帧有单调时钟截止时刻。写出前失效可以取消；已写出部分后超时则记录链路失败。
        if (control_packet && onboard_now_ns() >= control_until) {
            deadline_misses++;
            onboard_control->fault("control transmission deadline",
                                   onboard_control->context);
            if (opos) {
                partial_writes++;
                control_tx_result(ONBOARD_TX_PARTIAL, "partial_then_timeout",
                                  (int)opos, 0, &control_msg,
                                  control_frame_bytes);
                control_packet = 0;
                result = 1;
                disconnected = 1;
                continue;
            }
            control_tx_result(ONBOARD_TX_CANCELLED, "deadline", 0, 0,
                              &control_msg, control_frame_bytes);
            olen = 0;
            control_packet = 0;
        }
        // 允许部分写入。EAGAIN 代表当前缓冲区不可写，保留偏移等待下一轮。
        if (olen && (p.revents & POLLOUT)) {
            ssize_t n = write(fd, out + opos, olen - opos);
            if (n > 0) {
                opos += n;
                if (opos == olen) {
                    olen = opos = 0;
                    tx++;
                    if (control_packet) {
                        // The OS serial interface has accepted the complete
                        // frame. This is not proof of physical transmission or
                        // PX4 receipt. sent() counts it before deciding whether
                        // its contents are still usable, so rejected writes
                        // remain auditable.
                        onboard_control->sent(onboard_now_ns(),
                                              onboard_control->context);
                        control_tx_result(ONBOARD_TX_COMPLETE, "complete",
                                          control_frame_bytes, 0, &control_msg,
                                          control_frame_bytes);
                        control_packet = 0;
                    }
                }
            } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
                const int write_errno = errno;
                write_errors++;
                if (control_packet) {
                    partial_writes += opos != 0;
                    control_tx_result(opos ? ONBOARD_TX_PARTIAL
                                           : ONBOARD_TX_ERROR,
                                      opos ? "partial_then_error"
                                           : "first_write_error",
                                      (int)opos, write_errno, &control_msg,
                                      control_frame_bytes);
                    control_packet = 0;
                }
                result = 1;
                disconnected = 1;
            } else if (n < 0 && errno == EAGAIN) {
                eagain++;
            }
        }
        // 处理当前消息间隔事务的应答或超时。收尾阶段按原间隔设置，再通过查询确认。
        if (waiting && (!olen) &&
            ((ack >= 0 && ack != MAV_RESULT_IN_PROGRESS &&
              ((cleanup ? phase != 2 : phase != 0) ||
               ack != MAV_RESULT_ACCEPTED || got_interval)) ||
             now >= deadline)) {
            event_log(events,
                      "RESULT at=%llu stage=%s id=%u ack=%d "
                      "interval_received=%d original=%d\n",
                      (unsigned long long)now,
                      cleanup ? "restore"
                      : phase ? "set"
                              : "query",
                      req[index].id, ack, got_interval, req[index].original);
            // 正常阶段先 GET 原值（0），再按需 SET（1）。收尾阶段先 SET 原值（0），
            // 再进入 phase=2 做 GET；只有 ACK 成功且读回值等于原值才清除 dirty。
            if (cleanup) {
                if (phase == 0) {
                    phase = 2;
                } // SET ACK 无法关联消息 ID；必须随后独立 GET 核对。
                else {
                    if (ack == MAV_RESULT_ACCEPTED && got_interval)
                        req[index].dirty = 0;
                    index++;
                    phase = 0;
                }
            } else if (!phase) {
                if (ack == MAV_RESULT_ACCEPTED && got_interval) {
                    req[index].known = 1;
                    if (query_only) {
                        index++;
                        phase = 0;
                    } else
                        phase = 1;
                } else {
                    index++;
                    phase = 0;
                }
            } else {
                index++;
                phase = 0;
            }
            waiting = 0;
        }
        if (!cleanup && !waiting && index >= nreq && !profile_reported) {
            event_log(events, "PROFILE_READY monotonic_ms=%llu managed=%d\n",
                      (unsigned long long)now, nreq);
            profile_reported = 1;
        }
        // 退出阶段只处理可能改动过的消息间隔，恢复后读回确认。
        if (cleanup && !waiting) {
            while (index < nreq && !req[index].dirty)
                index++;
            if (index >= nreq)
                continue;
        }
        if (!olen && fresh && (!result || cleanup) && !waiting &&
            index < nreq && (cleanup || now - start >= 10000)) {
            mavlink_message_t c;
            int command = (cleanup ? phase == 2 : phase == 0) ? 510 : 511;
            float interval = cleanup ? req[index].original : req[index].target;
            /* Never restore an ambiguous interval zero. A timeout is possibly
             * applied, so mark dirty before sending. */
            if (!cleanup && phase)
                req[index].dirty = 1;
            mavlink_msg_command_long_pack(
                sys, 191, &c, sys, 1, command, 0, req[index].id,
                command == 511 ? interval : 0, 0, 0, 0, 0, 0);
            olen = mavlink_msg_to_send_buffer(out, &c);
            opos = 0;
            waiting = 1;
            ack = -1;
            got_interval = 0;
            deadline = now + 2000;
            event_log(events,
                      "SEND at=%llu command=%d id=%u interval=%.0f stage=%s\n",
                      (unsigned long long)now, command, req[index].id,
                      command == 511 ? interval : 0,
                      cleanup ? "restore"
                      : phase ? "set"
                              : "query");
        } else if (!olen && fresh && now >= next_hb) {
            mavlink_message_t h;
            mavlink_msg_heartbeat_pack(
                sys, 191, &h, MAV_TYPE_ONBOARD_CONTROLLER,
                MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_STANDBY);
            olen = mavlink_msg_to_send_buffer(out, &h);
            opos = 0;
            next_hb = now + 1000;
        }
        // 回复PX4请求：tc1填本机当前ns，ts1回显对端请求；不把这条回复当成本机的同步样本。
        if (!olen && fresh && !cleanup && !result && !query_only &&
            now - start >= 10000 && sync_reply) {
            mavlink_message_t m;
            mavlink_msg_timesync_pack(sys, 191, &m, onboard_now_ns(),
                                      sync_reply, sys, 1);
            olen = mavlink_msg_to_send_buffer(out, &m);
            opos = 0;
            sync_reply = 0;
        }
        // 主动约1
        // Hz请求：tc1=0，ts1=板端发送前时刻，并保存到pending等待原样返回。
        // 只在心跳新鲜、被动观察阶段结束且非退出/只读模式时发送；字节实际写出由串口队列处理。
        if (!olen && fresh && !cleanup && !result && !query_only &&
            now - start >= 10000 && now >= next_sync) {
            mavlink_message_t m;
            sync.pending = onboard_now_ns();
            mavlink_msg_timesync_pack(sys, 191, &m, 0, sync.pending, sys, 1);
            olen = mavlink_msg_to_send_buffer(out, &m);
            event_log(events, "TIMESYNC_REQUEST seq=%u ts1_ns=%lld\n",
                      (unsigned)m.seq, (long long)sync.pending);
            opos = 0;
            next_sync = now + 1000;
        }
        // 只有当前公共发送缓冲空闲、且运行阶段允许时，才向 C++ 索取下一条控制帧。
        if (onboard_control && !olen && !cleanup && !result && running) {
            int size =
                onboard_control->take(onboard_now_ns(), sys, out,
                                      &control_until, onboard_control->context);
            if (size < 0 || size > MAVLINK_MAX_PACKET_LEN)
                result = 1;
            else if (size) {
                // Re-finalize on the serial owner's channel: all message types
                // share seq.
                onboard_parser cp = {0};
                mavlink_message_t cm;
                int decoded = 0;
                for (int b = 0; b < size; b++)
                    if (onboard_parse(&cp, out[b], &cm))
                        decoded = 1;
                const mavlink_msg_entry_t *entry =
                    decoded ? mavlink_get_msg_entry(cm.msgid) : NULL;
                if (!entry) {
                    control_tx_result(ONBOARD_TX_CANCELLED, "framing_error", 0,
                                      0, NULL, 0);
                    result = 1;
                } else {
                    mavlink_finalize_message(&cm, sys, 191, entry->min_msg_len,
                                             cm.len, entry->crc_extra);
                    olen = mavlink_msg_to_send_buffer(out, &cm);
                    opos = 0;
                    control_msg = cm;
                    control_frame_bytes = (int)olen;
                    control_packet = 1;
                }
            }
        }
        if (onboard_control && onboard_control->link_stats &&
            now - report >= 1000) {
            onboard_link_stats st = {tx, write_errors, partial_writes, eagain,
                                     deadline_misses, poll_count};
            onboard_control->link_stats(&st, onboard_control->context);
            report = now;
        }
        if (!onboard_control && now - report >= 1000) {
            printf("SUMMARY elapsed=%.1f px4=%s hb_age_ms=%lld frames=%u "
                   "gcs_hb=%u tx_frames=%u",
                   (now - start) / 1000.,
                   (result  ? "STOPPING"
                    : fresh ? "fresh"
                            : "TIMEOUT"),
                   sys ? (long long)(now - last_hb) : -1, total, gcs, tx);
            for (int j = 0; j < 4; j++)
                printf(" id%u_count=%u_age_ms=%lld", req[j].id, counts[j],
                       last[j] ? (long long)(now - last[j]) : -1);
            if (!last[1])
                printf(" local_position=未收到/估计器可能未就绪");
            printf("\n  HEARTBEAT %s %s\n",
                   fresh && !result ? "fresh" : "STALE", heartbeat_values);
            for (int j = 0; j < 4; j++)
                if (last[j])
                    printf("  id%u age_ms=%llu %s %s\n", req[j].id,
                           (unsigned long long)(now - last[j]),
                           fresh && !result &&
                                   now - last[j] < (j < 2 ? 1000 : 3000)
                               ? "fresh"
                               : "STALE",
                           latest[j]);
            report = now;
        }
        if (ferror(raw) || ferror(csv) || ferror(events) || ferror(timing)) {
            fputs("LOG_WRITE_FAILED: telemetry no longer fresh; stopping\n",
                  stderr);
            result = 1;
        }
    }
    for (int j = 0; j < nreq; j++)
        // 收尾未确认的间隔必须留出明确日志和失败退出码。随后仍尝试关闭串口和日志。
        if (req[j].dirty) {
            event_log(events,
                      "RESTORE_REQUIRED id=%u original_interval_us=%d\n",
                      req[j].id, req[j].original);
            fprintf(stderr, "RESTORE_REQUIRED id=%u original_interval_us=%d\n",
                    req[j].id, req[j].original);
            result = 1;
        }
    for (int j = 0; j < nreq; j++)
        event_log(events,
                  "MANAGED id=%u target=%d original=%d known=%d dirty=%d "
                  "received=%u\n",
                  req[j].id, req[j].target, req[j].original, req[j].known,
                  req[j].dirty, managed_counts[j]);
    if (onboard_control && onboard_control->link_stats) {
        onboard_link_stats st = {tx, write_errors, partial_writes, eagain,
                                 deadline_misses, poll_count};
        onboard_control->link_stats(&st, onboard_control->context);
    }
    event_log(events, "STOP monotonic_ms=%llu frames=%u result=%d\n",
              (unsigned long long)ms(), total, result);
    if (onboard_serial_close(&serial))
        result = 1;
    if (fclose(timing))
        result = 1;
    if (fclose(raw))
        result = 1;
    if (fclose(csv))
        result = 1;
    if (fclose(events))
        result = 1;
    return result ? result : sys ? 0 : 3;
logs_fail:
    if (timing)
        fclose(timing);
    if (raw)
        fclose(raw);
    if (csv)
        fclose(csv);
    if (events)
        fclose(events);
    return 1;
}
