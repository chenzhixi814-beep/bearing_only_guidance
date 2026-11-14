#include "feikong_protocol.h"
#include <string.h>

static int signed_le16(const uint8_t *p) {
    unsigned u = (unsigned)p[0] | ((unsigned)p[1] << 8);
    return u >= 32768U ? (int)u - 65536 : (int)u;
}

FeikongFrame feikong_decode(const uint8_t *d, size_t length) {
    FeikongFrame f;
    unsigned sum = 0;
    size_t i;
    memset(&f, 0, sizeof(f));
    f.video_flag_from_mode = f.pip = f.mode_flag_consistent = -1;
    f.error = "BAD_LENGTH";
    if (length != 32) return f;
    f.available = 1;
    f.header_ok = d[0] == 0xee && d[1] == 0x16;
    for (i = 0; i < 31; ++i) sum += d[i];
    f.checksum_calc = sum & 0xffU;
    f.checksum_rx = d[31];
    f.checksum_ok = f.checksum_calc == f.checksum_rx;
    f.valid = f.header_ok && f.checksum_ok;
    if (f.valid) f.error = "OK";
    else if (!f.header_ok && !f.checksum_ok) f.error = "BAD_HEADER_AND_CHECKSUM";
    else if (!f.header_ok) f.error = "BAD_HEADER";
    else f.error = "BAD_CHECKSUM";
    f.info1 = d[2];
    f.info2 = d[3];
    f.video_flag_is_1 = (d[2] >> 7) & 1;
    f.track_not_standby = (d[2] >> 2) & 1;
    f.recording = (d[3] >> 5) & 1;
    f.mode = d[5];
    switch (d[5]) {
        case 0x00: f.video_flag_from_mode = 2; f.pip = 0; break;
        case 0x20: f.video_flag_from_mode = 2; f.pip = 1; break;
        case 0xa0: f.video_flag_from_mode = 1; f.pip = 0; break;
        case 0x80: f.video_flag_from_mode = 1; f.pip = 1; break;
        default: break;
    }
    f.mode_known = f.video_flag_from_mode != -1;
    if (f.mode_known)
        f.mode_flag_consistent = f.video_flag_is_1 == (f.video_flag_from_mode == 1);
    f.x_raw = signed_le16(d + 6);
    f.y_raw = signed_le16(d + 8);
    f.errx = (double)f.x_raw / 100.0;
    f.erry = (double)f.y_raw / 100.0;
    f.reserved_nonzero = d[4] != 0;
    for (i = 10; i < 31; ++i) if (d[i]) f.reserved_nonzero = 1;
    return f;
}
