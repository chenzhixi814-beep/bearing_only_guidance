#ifndef FEIKONG_PROTOCOL_H
#define FEIKONG_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>

typedef struct {
    int available, valid, header_ok, checksum_ok;
    unsigned checksum_rx, checksum_calc, info1, info2, mode;
    int video_flag_is_1, track_not_standby, recording;
    int mode_known, video_flag_from_mode, pip, mode_flag_consistent;
    int x_raw, y_raw, reserved_nonzero;
    double errx, erry;
    const char *error;
} FeikongFrame;

/* One UDP datagram must contain exactly one 32-byte feikong_up_2 frame. */
FeikongFrame feikong_decode(const uint8_t *data, size_t length);
#endif
