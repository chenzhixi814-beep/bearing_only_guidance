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

// 每个间隔归入后一个包所在的摘要窗口，上一帧时刻跨窗口保留。
struct odometry_rx_intervals {
    int64_t previous_ns, max_gap_ns;
    int64_t *period_errors_ns;
    size_t count, capacity;
};

static int record_odometry_interval(struct odometry_rx_intervals *intervals,
                                    int64_t received_ns, int64_t target_ns) {
    int64_t previous_ns = intervals->previous_ns;
    intervals->previous_ns = received_ns;
    if (!previous_ns)
        return 0;
    if (intervals->count == intervals->capacity) {
        size_t capacity = intervals->capacity ? intervals->capacity * 2 : 128;
        if (capacity < intervals->capacity ||
            capacity > SIZE_MAX / sizeof(*intervals->period_errors_ns))
            return 1;
        int64_t *errors = realloc(intervals->period_errors_ns,
                                  capacity * sizeof(*errors));
        if (!errors)
            return 1;
        intervals->period_errors_ns = errors;
        intervals->capacity = capacity;
    }
    int64_t gap_ns = received_ns - previous_ns;
    if (gap_ns > intervals->max_gap_ns)
        intervals->max_gap_ns = gap_ns;
    intervals->period_errors_ns[intervals->count++] = llabs(gap_ns - target_ns);
    return 0;
}

static int compare_period_errors(const void *left, const void *right) {
    int64_t a = *(const int64_t *)left;
    int64_t b = *(const int64_t *)right;
    return (a > b) - (a < b);
}

struct telemetry_args {
    const char *session;
    int legacy_timesync, odometry_interval_us;
    long seconds, baud;
};

static int parse_telemetry_args(int argc, char **argv, int allow_continuous,
                                struct telemetry_args *args) {
    args->session = argc >= 5 && argv[4][0] != '-' ? argv[4] : NULL;
    args->odometry_interval_us = 50000;
    int strict_address = 0, explicit_legacy = 0;
    int first_option = args->session ? 5 : 4;
    if (argc < first_option || argc > first_option + 3)
        return 2;
    for (int k = first_option; k < argc; k++) {
        if (!strcmp(argv[k], "--sample-verified"))
            continue; // Accepted for older launch scripts.
        else if (!strcmp(argv[k], "--legacy-timesync"))
            explicit_legacy = 1;
        else if (!strcmp(argv[k], "--strict-timesync-address"))
            strict_address = 1;
        else if (!strcmp(argv[k], "--odometry-hz=100"))
            args->odometry_interval_us = 10000;
        else
            return 2;
    }
    if (strict_address && explicit_legacy) {
        fputs("Conflicting TIMESYNC address options\n", stderr);
        return 2;
    }
    args->legacy_timesync = !strict_address;
    char *end;
    if (allow_continuous && !strcmp(argv[2], "continuous")) {
        args->seconds = 0;
    } else {
        args->seconds = strtol(argv[2], &end, 10);
        if (*end || args->seconds < 1 || args->seconds > 3600)
            return 2;
    }
    args->baud = strtol(argv[3], &end, 10);
    if (*end || (args->baud != 57600 && args->baud != 115200 &&
                 args->baud != 460800 && args->baud != 921600))
        return 2;
    return 0;
}

static int telemetry_main(int argc, char **argv) {
    struct telemetry_args args;
    if (parse_telemetry_args(argc, argv, onboard_control != NULL, &args))
        return 2;
    int health_check = !onboard_control;
    const char *session = args.session;
    long seconds = args.seconds, baud = args.baud;
    int legacy_timesync = args.legacy_timesync;
    int odometry_interval_us = args.odometry_interval_us;
    onboard_run_status *run_status = onboard_control ? onboard_control->run_status : NULL;
    const char *startup_error = "transport_log_open_error";
    if (!onboard_control && session && mkdir(session, 0755)) {
        perror("new session directory");
        if (health_check)
            puts("MAVLINK_RESULT status=FAIL reason=session_directory "
                 "restore=NOT_NEEDED exit=1");
        return 1;
    }
    char path[4096];
    FILE *raw = NULL, *csv = NULL, *events = NULL, *timing = NULL;
    int discard_logs = onboard_control || !session;
#define OPEN_LOG(var, name, mode)                                              \
    do {                                                                       \
        if (snprintf(                                                          \
                path, sizeof(path), "%s%s%s", (name)[0] == '/' ? "" : session, \
                (name)[0] == '/' ? "" : "/", name) >= (int)sizeof(path) ||     \
            !(var = fopen(path, mode))) {                                      \
            if (health_check) perror(name);                                    \
            goto logs_fail;                                                    \
        }                                                                      \
    } while (0)
    OPEN_LOG(raw, discard_logs ? "/dev/null" : "rx.bin", "wb");
    OPEN_LOG(csv, discard_logs ? "/dev/null" : "messages.csv", "w");
    OPEN_LOG(events, discard_logs ? "/dev/null" : "events.log", "w");
    OPEN_LOG(timing, discard_logs ? "/dev/null" : "timing.jsonl", "w");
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
        startup_error = "serial_open_error";
        if (health_check) perror("exclusive serial open");
        goto logs_fail;
    }
    int fd = serial.fd;
    running = 1;
    signal(SIGINT, stop);
    signal(SIGTERM, stop);
    signal(SIGHUP, stop);
    struct stream_request req = {331, odometry_interval_us, 0, 0, 0};
    int profile_reported = 0;
    uint64_t start = ms(), last_hb = 0, next_hb = 0, report = start, deadline = 0,
             finish = 0, last_odometry = 0;
    // 串口唯一所有者同时维护时钟状态与里程计状态；零初始化表示尚未同步。
    // next_sync是下一次请求调度时间(ms)，sync_reply暂存需要回复给PX4的请求ts1(ns)。
    onboard_timesync sync = {0};
    onboard_odometry odometry = {0};
    uint64_t next_sync = 0;
    int64_t sync_reply = 0;
    unsigned odometry_frames = 0, total = 0, tx = 0;
    uint64_t rx_bytes = 0;
    unsigned ready_samples = 0, previous_rx = 0, previous_ready = 0;
    struct odometry_rx_intervals rx_intervals = {0};
    const char *sample_status = "not_received";
    enum { QUERY_PENDING, QUERY_FAILED, SET_PENDING, SET_FAILED,
           ALREADY_TARGET, SET_ACKED } interval_status = QUERY_PENDING;
    const char *const interval_labels[] = {
        "QUERY_PENDING", "QUERY_FAILED", "SET_PENDING", "SET_FAILED",
        "ALREADY_TARGET", "SET_ACKED"};
    int restore_needed = 0, window_ready = 0, interrupted = 0;
    const char *health_issue = "not_checked";
    const char *runtime_error = NULL;
    unsigned long write_errors = 0, partial_writes = 0, eagain = 0,
                  deadline_misses = 0, poll_count = 0;
    unsigned sys = 0;
    // interval_done 表示本阶段间隔事务已结束，waiting 表示已发出命令。
    // got_interval 说明收到了所需的间隔值，两者分别核对。
    int result = 0, interval_done = 0, phase = 0, waiting = 0, ack = -1,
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
    if (health_check) {
        report = start;
        printf("MAVLINK status=WARMUP device=%s baud=%ld target_hz=%d "
               "passive_s=10 session=%s\n",
               argv[1], baud, 1000000 / odometry_interval_us,
               session ? session : "none");
    }
    // 循环依次处理退出条件、poll、已收到的串口和视觉数据、控制周期及发送。
    // 退出有单独的收尾阶段，此时串口保持可用以完成消息间隔恢复。
    while (1) {
        uint64_t now = ms();
        int fresh = sys && now - last_hb < 3000;
        poll_count++;
        if (health_check && !cleanup) {
            int64_t now_ns = onboard_now_ns();
            int sync_valid = onboard_sync_valid(&sync, now_ns);
            uint64_t window_ms = now - report;
            if (window_ms >= 1000)
                window_ready = ready_samples != previous_ready;
            health_issue =
                !sys ? "no_px4_heartbeat"
                : !fresh ? "heartbeat_stale"
                : !odometry_frames ? "odometry_missing"
                : now - last_odometry >= 1000 ? "odometry_stale"
                : !sync_valid ? "timesync_invalid"
                : !odometry.mapped ? sample_status
                : !window_ready ? "no_valid_odometry_in_window"
                : interval_status != ALREADY_TARGET && interval_status != SET_ACKED
                    ? interval_labels[interval_status]
                : !tx ? "no_complete_serial_write"
                : NULL;
            if (window_ms >= 1000) {
                double rate_scale = 1000. / window_ms;
                double jitter_p95_ms = -1., gap_max_ms = -1.;
                if (rx_intervals.count) {
                    qsort(rx_intervals.period_errors_ns, rx_intervals.count,
                          sizeof(*rx_intervals.period_errors_ns),
                          compare_period_errors);
                    // 最邻近秩，ceil(0.95 * count) 对应以下零基下标。
                    size_t p95 = rx_intervals.count - rx_intervals.count / 20 - 1;
                    jitter_p95_ms = rx_intervals.period_errors_ns[p95] / 1e6;
                    gap_max_ms = rx_intervals.max_gap_ns / 1e6;
                }
                printf("\nMAVLINK status=%s reason=%s elapsed_s=%.1f\n"
                       "  LINK      px4_sys=%u hb_age_ms=%lld rx_bytes=%llu rx_frames=%u\n"
                       "  TIMESYNC  sync=%s sync_samples=%u rtt_ms=%.2f\n"
                       "  ODOMETRY  odom_rx_hz=%.1f odom_valid_hz=%.1f odom=%s\n"
                       "            odom_rx_jitter_p95_ms=%.2f odom_rx_gap_max_ms=%.2f\n"
                       "  INTERVAL  interval=%s original_interval_us=%d\n"
                       "  SERIAL    tx_written=%u tx_errors=%lu\n",
                       runtime_error || result ? "DEGRADED" :
                           now - start < 10000 ? "WARMUP" :
                           health_issue ? "DEGRADED" : "OK",
                       runtime_error ? runtime_error :
                           health_issue ? health_issue : "none",
                       (now - start) / 1000., sys,
                       sys ? (long long)(now - last_hb) : -1,
                       (unsigned long long)rx_bytes, total,
                       sync_valid ? "VALID" : "INVALID", sync.samples,
                       sync.samples ? sync.rtt / 1e6 : -1.,
                       (odometry_frames - previous_rx) * rate_scale,
                       (ready_samples - previous_ready) * rate_scale,
                       sample_status, jitter_p95_ms, gap_max_ms,
                       interval_labels[interval_status],
                       req.known ? req.original : 0, tx, write_errors);
                previous_rx = odometry_frames;
                previous_ready = ready_samples;
                rx_intervals.count = 0;
                rx_intervals.max_gap_ns = 0;
                report = now;
            }
        }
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
            (!running || (seconds > 0 && now - start >= (uint64_t)seconds * 1000) || result)) {
            interrupted = !running;
            if (onboard_control) {
                if (onboard_control->before_cleanup)
                    onboard_control->before_cleanup(&sync, onboard_now_ns(), fresh,
                                                    onboard_control->context);
                onboard_control->fault("runtime stopping",
                                       onboard_control->context);
            }
            if (control_packet && !opos) {
                control_tx_result(ONBOARD_TX_CANCELLED, "runtime_stopping", 0,
                                  0, &control_msg, control_frame_bytes);
                olen = 0;
                control_packet = 0;
            }
            // 记录进入收尾的状态并重置间隔事务游标。已有部分写出的帧优先完成。
            cleanup = 1;
            if (health_check) {
                printf("MAVLINK status=RESTORING interval=%s restore=%s\n",
                       interval_labels[interval_status],
                       restore_needed ? "PENDING" : "NOT_NEEDED");
                report = now;
            }
            interval_done = 0;
            waiting = 0;
            phase = 0;
            finish = now + 12000;
            /* Complete a queued packet before restoration, never truncate a
             * MAVLink frame. */
            event_log(events, "CLEANUP at=%llu\n", (unsigned long long)now);
        }
        // 没有新响应时也主动使旧同步失效；消费者还会独立检查超时，避免只依赖新报文触发。
        if (sync.samples && sync.last > 0 &&
            onboard_now_ns() - sync.last >= 3000000000LL)
            onboard_sync_reset_reason(&sync, "timesync_timeout");
        if (cleanup &&
            ((interval_done && !olen) || now >= finish || disconnected)) {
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
        if (health_check && cleanup && now - report >= 1000) {
            printf("MAVLINK status=RESTORING elapsed_s=%.1f tx_written=%u\n",
                   (now - start) / 1000., tx);
            report = now;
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
            runtime_error = "serial_poll_error";
            disconnect_errno = errno;
            if (health_check) perror("poll");
            result = 1;
            disconnected = 1;
            continue;
        }
        if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            runtime_error = "serial_disconnected";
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
                runtime_error = "serial_read_error";
                disconnect_errno = errno;
                result = 1;
                disconnected = 1;
                continue;
            }
            if (n > 0) {
                if (health_check)
                    rx_bytes += (uint64_t)n;
                if (fwrite(buf, 1, n, raw) != (size_t)n) {
                    runtime_error = "log_write_error";
                    result = 1;
                }
            }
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
                        snprintf(values, sizeof(values),
                                 "base_mode=%u;custom_mode=%u;system_status=%u;"
                                 "autopilot=%u;type=%u;armed=%u",
                                 h.base_mode, h.custom_mode, h.system_status,
                                 h.autopilot, h.type,
                                 !!(h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED));
                        if (msg.sysid == sys && msg.compid == 1 &&
                            h.autopilot == MAV_AUTOPILOT_PX4) {
                            last_hb = now;
                            if (!onboard_control &&
                                (h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)) {
                                event_log(events, "ARMED_ABORT\n");
                                runtime_error = "px4_armed";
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
                        if (a.tc1 == 0 && addressed)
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
                    if (px4 && msg.msgid == req.id) {
                        odometry_frames++;
                        last_odometry = now;
                        const char *reason = onboard_odometry_update_checked(
                            &odometry, &msg, &sync, onboard_now_ns(),
                            !onboard_control);
                        if (health_check) {
                            sample_status = reason;
                            ready_samples += odometry.mapped != 0;
                            if (!cleanup && !result &&
                                record_odometry_interval(&rx_intervals,
                                                         odometry.received_ns,
                                                         (int64_t)odometry_interval_us * 1000)) {
                                runtime_error = "odometry_statistics_allocation_error";
                                result = 1;
                            }
                        }
                        onboard_odometry_log(timing, &odometry, &sync, reason,
                                             sys, msg.seq);
                        if (onboard_sink &&
                            onboard_sink(&sync, &odometry, odometry.received_ns,
                                         0, reason, onboard_sink_context)) {
                            runtime_error = "state_adapter_error";
                            result = 1;
                        }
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
                            !interval_done && a.message_id == req.id &&
                            a.interval_us != 0 && a.interval_us >= -1 &&
                            (double)(float)a.interval_us ==
                                (double)a.interval_us) {
                            if (!cleanup)
                                req.original = a.interval_us;
                            got_interval =
                                cleanup ? (a.interval_us == req.original)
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
                    fprintf(csv, "%llu,%u,%u,%u,%u,%u,%d,%s,%s\n",
                            (unsigned long long)now, msg.seq, msg.sysid,
                            msg.compid, msg.magic == MAVLINK_STX ? 2 : 1,
                            msg.msgid, px4, stamp, values);
                }
        }
        now = ms();
        fresh = sys && now - last_hb < 3000;
        // 本轮先处理视觉输入，再检查是否到了控制周期。
        if (onboard_control && !cleanup && running && !result &&
            polls[1].revents) {
            if ((polls[1].revents & (POLLERR | POLLHUP | POLLNVAL)) ||
                onboard_control->input(onboard_control->context)) {
                runtime_error = "vision_io_error";
                onboard_control->fault("visual socket failure",
                                       onboard_control->context);
                result = 1;
            }
        }
        if (onboard_control && !cleanup && running && !result &&
            onboard_control->cycle(&sync, onboard_now_ns(), fresh,
                                   onboard_control->context)) {
            runtime_error = "control_cycle_error";
            result = 1;
        }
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
                runtime_error = "serial_write_error";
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
                      req.id, ack, got_interval, req.original);
            // 正常阶段先 GET 原值（0），再按需 SET（1）。收尾阶段先 SET 原值（0），
            // 再进入 phase=2 做 GET；只有 ACK 成功且读回值等于原值才清除 dirty。
            if (cleanup) {
                if (phase == 0) {
                    phase = 2;
                } // SET ACK 无法关联消息 ID；必须随后独立 GET 核对。
                else {
                    if (ack == MAV_RESULT_ACCEPTED && got_interval)
                        req.dirty = 0;
                    interval_done = 1;
                    phase = 0;
                }
            } else if (!phase) {
                if (ack == MAV_RESULT_ACCEPTED && got_interval) {
                    req.known = 1;
                    if (health_check && req.original == req.target) {
                        event_log(events, "INTERVAL_UNCHANGED id=%u interval_us=%d\n",
                                  req.id, req.original);
                        interval_status = ALREADY_TARGET;
                        interval_done = 1;
                    } else {
                        interval_status = SET_PENDING;
                        phase = 1;
                    }
                } else {
                    interval_status = QUERY_FAILED;
                    interval_done = 1;
                    phase = 0;
                }
            } else {
                interval_status = ack == MAV_RESULT_ACCEPTED ? SET_ACKED : SET_FAILED;
                interval_done = 1;
                phase = 0;
            }
            waiting = 0;
        }
        if (!cleanup && !waiting && interval_done && !profile_reported) {
            event_log(events, "PROFILE_READY monotonic_ms=%llu managed=1\n",
                      (unsigned long long)now);
            profile_reported = 1;
        }
        // 退出阶段只处理可能改动过的消息间隔，恢复后读回确认。
        if (cleanup && !waiting) {
            if (!req.dirty)
                interval_done = 1;
            if (interval_done)
                continue;
        }
        if (!olen && fresh && (!result || cleanup) && !waiting &&
            !interval_done && (cleanup || now - start >= 10000)) {
            mavlink_message_t c;
            int command = (cleanup ? phase == 2 : phase == 0) ? 510 : 511;
            float interval = cleanup ? req.original : req.target;
            /* Never restore an ambiguous interval zero. A timeout is possibly
             * applied, so mark dirty before sending. */
            if (!cleanup && phase) {
                req.dirty = 1;
                restore_needed = 1;
            }
            mavlink_msg_command_long_pack(
                sys, 191, &c, sys, 1, command, 0, req.id,
                command == 511 ? interval : 0, 0, 0, 0, 0, 0);
            olen = mavlink_msg_to_send_buffer(out, &c);
            opos = 0;
            waiting = 1;
            ack = -1;
            got_interval = 0;
            deadline = now + 2000;
            event_log(events,
                      "SEND at=%llu command=%d id=%u interval=%.0f stage=%s\n",
                      (unsigned long long)now, command, req.id,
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
        if (!olen && fresh && !cleanup && !result &&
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
        if (!olen && fresh && !cleanup && !result &&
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
        if (ferror(raw) || ferror(csv) || ferror(events) || ferror(timing)) {
            runtime_error = "log_write_error";
            if (health_check)
                fputs("LOG_WRITE_FAILED: telemetry no longer fresh; stopping\n",
                      stderr);
            result = 1;
        }
    }
    int restore_failed = req.dirty;
    if (restore_failed) {
        event_log(events, "RESTORE_REQUIRED id=%u original_interval_us=%d\n",
                  req.id, req.original);
        if (health_check)
            fprintf(stderr, "RESTORE_REQUIRED id=%u original_interval_us=%d\n",
                    req.id, req.original);
        result = 1;
    }
    event_log(events,
              "MANAGED id=%u target=%d original=%d known=%d dirty=%d received=%u\n",
              req.id, req.target, req.original, req.known, req.dirty, odometry_frames);
    if (onboard_control && onboard_control->link_stats) {
        onboard_link_stats st = {tx, write_errors, partial_writes, eagain,
                                 deadline_misses, poll_count};
        onboard_control->link_stats(&st, onboard_control->context);
    }
    if (health_check && olen && !runtime_error) {
        runtime_error = "serial_write_incomplete";
        result = 1;
    }
    if (health_check && !result)
        result = interrupted ? 1 : !sys ? 3 : health_issue ? 1 : 0;
    event_log(events, "STOP monotonic_ms=%llu frames=%u result=%d\n",
              (unsigned long long)ms(), total, result);
    if (onboard_serial_close(&serial)) {
        if (!runtime_error)
            runtime_error = "serial_close_error";
        result = 1;
    }
    int close_error = fclose(timing);
    close_error |= fclose(raw);
    close_error |= fclose(csv);
    close_error |= fclose(events);
    if (close_error) {
        if (!runtime_error)
            runtime_error = "log_close_error";
        result = 1;
    }
    if (run_status) {
        run_status->reason = restore_failed ? "interval_restore_unconfirmed" :
                             runtime_error ? runtime_error :
                             result ? "transport_error" : NULL;
        run_status->restore = restore_failed ? "FAILED" :
                              restore_needed ? "CONFIRMED" : "NOT_NEEDED";
        run_status->interval = interval_labels[interval_status];
        run_status->original_interval_us = req.known ? req.original : 0;
        run_status->interrupted = interrupted;
    }
    if (health_check)
        printf("\nMAVLINK_RESULT status=%s reason=%s exit=%d\n"
               "  INTERVAL  restore=%s interval=%s original_interval_us=%d\n"
               "  SERIAL    tx_written=%u tx_errors=%lu runtime_error=%s\n",
               !result ? "PASS" :
                   interrupted && !runtime_error && !restore_failed
                       ? "INCOMPLETE" : "FAIL",
               restore_failed ? "interval_restore_unconfirmed" :
                   runtime_error ? runtime_error :
                   interrupted ? "interrupted" :
                   health_issue ? health_issue : "none",
               result, restore_failed ? "FAILED" :
                   restore_needed ? "CONFIRMED" : "NOT_NEEDED",
               interval_labels[interval_status], req.known ? req.original : 0,
               tx, write_errors, runtime_error ? runtime_error : "none");
    free(rx_intervals.period_errors_ns);
    return result ? result : sys ? 0 : 3;
logs_fail:
    if (run_status)
        run_status->reason = startup_error;
    if (health_check)
        puts("MAVLINK_RESULT status=FAIL reason=startup_error "
             "restore=NOT_NEEDED exit=1");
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
