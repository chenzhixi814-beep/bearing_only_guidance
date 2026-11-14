#define _POSIX_C_SOURCE 200809L
#include "feikong_protocol.h"
#include <arpa/inet.h>
#include <errno.h>
#include <inttypes.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    uint64_t id, mono_us;
    double gap_ms;
    char utc[40], ip[INET_ADDRSTRLEN];
    unsigned port;
    size_t length;
} PacketMeta;

static volatile sig_atomic_t running = 1;
static void stop_receiver(int sig) { (void)sig; running = 0; }

static uint64_t monotonic_us(void) {
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) {
        perror("clock_gettime"); exit(1);
    }
    return (uint64_t)t.tv_sec * UINT64_C(1000000) + (uint64_t)t.tv_nsec / 1000;
}

static void utc_timestamp(char *out, size_t capacity) {
    struct timespec t;
    struct tm tm;
    char base[20];
    if (clock_gettime(CLOCK_REALTIME, &t) != 0 || !gmtime_r(&t.tv_sec, &tm) ||
        !strftime(base, sizeof(base), "%Y-%m-%dT%H:%M:%S", &tm)) {
        snprintf(out, capacity, "unknown"); return;
    }
    snprintf(out, capacity, "%s.%06uZ", base,
             (unsigned)(t.tv_nsec / 1000) % 1000000U);
}

static unsigned parse_number(const char *s, unsigned maximum, const char *name) {
    char *end;
    unsigned long value;
    errno = 0;
    if (!*s || *s == '-') goto bad;
    value = strtoul(s, &end, 10);
    if (errno || *end || value > maximum) goto bad;
    return (unsigned)value;
bad:
    fprintf(stderr, "Invalid %s: %s\n", name, s); exit(2);
}

static int ensure_directory(const char *name) {
    char path[4096];
    struct stat st;
    size_t i, n = strlen(name);
    if (!n || n >= sizeof(path)) { errno = ENAMETOOLONG; return -1; }
    memcpy(path, name, n + 1);
    for (i = 1; i <= n; ++i) {
        if (path[i] == '/' || path[i] == '\0') {
            char saved = path[i];
            path[i] = '\0';
            if (mkdir(path, 0755) != 0 && errno != EEXIST) return -1;
            if (stat(path, &st) != 0) return -1;
            if (!S_ISDIR(st.st_mode)) { errno = ENOTDIR; return -1; }
            path[i] = saved;
        }
    }
    return 0;
}

static void write_hex(FILE *stream, const uint8_t *data, size_t length) {
    size_t i;
    for (i = 0; i < length; ++i) fprintf(stream, "%s%02X", i ? " " : "", data[i]);
}

static void write_raw(FILE *stream, const PacketMeta *m, const uint8_t *data,
                      unsigned preview) {
    size_t shown = m->length;
    if (preview && shown > preview) shown = preview;
    fprintf(stream, "RX #%" PRIu64 " utc=%s mono_us=%" PRIu64
            " from=%s:%u len=%zu dt_ms=%.3f HEX=",
            m->id, m->utc, m->mono_us, m->ip, m->port, m->length, m->gap_ms);
    write_hex(stream, data, shown);
    if (shown < m->length) fprintf(stream, " ... (%zu bytes omitted)", m->length - shown);
    fputc('\n', stream);
}

static void write_csv(FILE *stream, const PacketMeta *m, const FeikongFrame *f) {
    fprintf(stream, "%" PRIu64 ",%s,%" PRIu64 ",%.3f,%s,%u,%zu,%d,%s",
            m->id, m->utc, m->mono_us, m->gap_ms, m->ip, m->port, m->length,
            f->valid, f->error);
    if (!f->available) {
        /* 19 remaining fields; preserve a rectangular CSV even for empty UDP. */
        unsigned i;
        for (i = 0; i < 19; ++i) fputc(',', stream);
        fputc('\n', stream); return;
    }
    fprintf(stream, ",%d,%d,%02X,%02X,%02X,%d,%d,%02X,%d,%02X,%d,%d,%d,%d,%d,%d,%.2f,%.2f,%d\n",
            f->header_ok, f->checksum_ok, f->checksum_rx, f->checksum_calc,
            f->info1, f->video_flag_is_1, f->track_not_standby, f->info2,
            f->recording, f->mode, f->mode_known, f->video_flag_from_mode,
            f->pip, f->mode_flag_consistent, f->x_raw, f->y_raw,
            f->errx, f->erry, f->reserved_nonzero);
}

static void print_parsed(const PacketMeta *m, const FeikongFrame *f) {
    printf("PARSED #%" PRIu64 " valid=%d status=%s", m->id, f->valid, f->error);
    if (f->available) {
        printf(" header=%d checksum=%02X/%02X video_is_1=%d track_not_standby=%d"
               " recording=%d mode=0x%02X video_from_mode=%d pip=%d"
               " x_raw=%d y_raw=%d errx=%.2f erry=%.2f",
               f->header_ok, f->checksum_rx, f->checksum_calc, f->video_flag_is_1,
               f->track_not_standby, f->recording, f->mode,
               f->video_flag_from_mode, f->pip, f->x_raw, f->y_raw, f->errx, f->erry);
        if (!f->mode_known) printf(" WARNING=UNKNOWN_MODE");
        else if (!f->mode_flag_consistent) printf(" WARNING=MODE_BIT7_CONFLICT");
        if (f->reserved_nonzero) printf(" WARNING=RESERVED_NONZERO");
    }
    putchar('\n');
}

int main(int argc, char **argv) {
    unsigned port = 12345, preview = 0;
    const char *log_root = "./logs", *display = "summary";
    char session[4352], raw_path[4400], csv_path[4400];
    FILE *raw = NULL, *csv = NULL;
    int fd = -1, result = 0, all, quiet;
    uint8_t data[65536];
    struct sockaddr_in local;
    struct sigaction action;
    PacketMeta m;
    FeikongFrame frame;
    uint64_t total = 0, valid = 0, first = 0, last = 0, report, idle_report, window_count = 0;
    if (argc > 5) {
        fprintf(stderr, "Usage: %s [port=12345] [max_console_hex_bytes=0]"
                " [log_root=./logs] [display=summary|all|none]\n", argv[0]); return 2;
    }
    if (argc > 1) port = parse_number(argv[1], 65535, "port");
    if (!port) { fputs("Port must be 1..65535\n", stderr); return 2; }
    if (argc > 2) preview = parse_number(argv[2], 65535, "max_console_hex_bytes");
    if (argc > 3) log_root = argv[3];
    if (argc > 4) display = argv[4];
    all = !strcmp(display, "all");
    quiet = !strcmp(display, "none");
    if (!all && !quiet && strcmp(display, "summary")) {
        fputs("display must be summary, all or none\n", stderr); return 2;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    memset(&action, 0, sizeof(action)); action.sa_handler = stop_receiver;
    sigemptyset(&action.sa_mask);
    if (sigaction(SIGINT, &action, NULL) || sigaction(SIGTERM, &action, NULL)) {
        perror("sigaction"); return 1;
    }
    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { perror("socket"); return 1; }
    memset(&local, 0, sizeof(local)); local.sin_family = AF_INET;
    local.sin_port = htons((unsigned short)port);
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    /* Exclusive bind. Never set SO_REUSEADDR/SO_REUSEPORT here. */
    if (bind(fd, (struct sockaddr *)&local, sizeof(local)) != 0) {
        perror("bind"); fputs("Stop the old receiver first; do not share this port.\n", stderr);
        close(fd); return 1;
    }
    if (ensure_directory(log_root) != 0) {
        perror("create log root"); close(fd); return 1;
    }
    snprintf(session, sizeof(session), "%s/run_%ld_XXXXXX", log_root, (long)getpid());
    if (!mkdtemp(session)) { perror("create session directory"); close(fd); return 1; }
    snprintf(raw_path, sizeof(raw_path), "%s/raw_udp.txt", session);
    snprintf(csv_path, sizeof(csv_path), "%s/parsed_udp.csv", session);
    raw = fopen(raw_path, "w"); csv = fopen(csv_path, "w");
    if (!raw || !csv) { perror("open log files"); result = 1; goto cleanup; }
    setvbuf(raw, NULL, _IOFBF, 65536); setvbuf(csv, NULL, _IOFBF, 65536);
    fputs("# Full UDP datagrams, including invalid frames. UTC depends on board clock.\n", raw);
    fputs("packet_id,timestamp_utc,monotonic_us,dt_ms,source_ip,source_port,length,valid,error,"
          "header_ok,checksum_ok,checksum_received_hex,checksum_calculated_hex,info1_hex,"
          "video_flag_is_1,track_not_standby,info2_hex,recording,mode_hex,mode_known,"
          "video_flag_from_mode,pip,mode_flag_consistent,x_raw,y_raw,errx,erry,reserved_nonzero\n", csv);
    if (fflush(raw) != 0 || fflush(csv) != 0) { perror("flush logs"); result = 1; goto cleanup; }
    printf("Listening UDP 127.0.0.1:%u; display=%s; Ctrl+C to stop\n", port, display);
    printf("RAW_LOG=%s\nPARSED_LOG=%s\n", raw_path, csv_path);
    puts("Logs always contain every received datagram; console HEX limit does not truncate logs.");
    report = idle_report = monotonic_us();
    memset(&m, 0, sizeof(m)); memset(&frame, 0, sizeof(frame));
    while (running) {
        struct pollfd pfd = { fd, POLLIN, 0 };
        int ready = poll(&pfd, 1, 250);
        uint64_t now;
        if (ready < 0) {
            if (errno == EINTR) continue;
            perror("poll"); result = 1; break;
        }
        now = monotonic_us();
        if (ready > 0 && (pfd.revents & POLLIN)) {
            struct sockaddr_in peer;
            socklen_t peer_length = sizeof(peer);
            ssize_t n = recvfrom(fd, data, sizeof(data), 0,
                                 (struct sockaddr *)&peer, &peer_length);
            if (n < 0) {
                if (errno == EINTR) continue;
                perror("recvfrom"); result = 1; break;
            }
            now = monotonic_us();
            m.id = ++total; m.mono_us = now; m.length = (size_t)n;
            m.gap_ms = total > 1 ? (double)(now - last) / 1000.0 : 0;
            m.port = (unsigned)ntohs(peer.sin_port);
            if (!inet_ntop(AF_INET, &peer.sin_addr, m.ip, sizeof(m.ip))) strcpy(m.ip, "unknown");
            utc_timestamp(m.utc, sizeof(m.utc));
            if (total == 1) first = now;
            last = idle_report = now; ++window_count;
            frame = feikong_decode(data, m.length);
            if (frame.valid) ++valid;
            write_raw(raw, &m, data, 0); write_csv(csv, &m, &frame);
            if (ferror(raw) || ferror(csv)) { perror("write logs"); result = 1; break; }
            if (all || (total == 1 && !quiet)) {
                write_raw(stdout, &m, data, preview); print_parsed(&m, &frame);
            }
        } else if (ready > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
            fprintf(stderr, "Socket poll error: 0x%x\n", (unsigned)pfd.revents);
            result = 1; break;
        }
        now = monotonic_us();
        if (now - report >= UINT64_C(1000000)) {
            if (fflush(raw) != 0 || fflush(csv) != 0) {
                perror("flush logs"); result = 1; break;
            }
            if (!quiet) {
                if (!all && total) { write_raw(stdout, &m, data, preview); print_parsed(&m, &frame); }
                printf("STATS total=%" PRIu64 " valid=%" PRIu64 " invalid=%" PRIu64
                       " window_rx_hz=%.2f avg_since_first_hz=%.2f idle_ms=%.1f\n",
                       total, valid, total - valid,
                       (double)window_count * 1000000.0 / (double)(now - report),
                       total > 1 && last > first ? (double)(total - 1) * 1000000.0 / (double)(last - first) : 0.0,
                       total ? (double)(now - last) / 1000.0 : (double)(now - idle_report) / 1000.0);
            }
            report = now; window_count = 0;
        }
        if (now - idle_report >= UINT64_C(2000000)) {
            if (!quiet) puts("WAIT: no UDP packet received in the last 2 seconds");
            idle_report = now;
        }
    }
    printf("Stopped. total=%" PRIu64 " valid=%" PRIu64 " invalid=%" PRIu64 "\n",
           total, valid, total - valid);
cleanup:
    if (raw && fclose(raw) != 0) { perror("close raw log"); result = 1; }
    if (csv && fclose(csv) != 0) { perror("close parsed log"); result = 1; }
    if (fd >= 0) close(fd);
    return result;
}
