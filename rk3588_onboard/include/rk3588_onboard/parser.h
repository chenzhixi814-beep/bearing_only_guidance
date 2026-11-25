// MAVLink 字节流拆帧。串口一次 read() 可以只读到半帧，也可以读到多帧。
// 循环逐字节调用 onboard_parse()，由解析器在多次 read() 之间保留已经收到的内容。

// 逐字节 MAVLink 解析的最小 C 接口；不负责串口读写或业务处理。
#ifndef ONBOARD_PARSER_H
#define ONBOARD_PARSER_H
#include <common/mavlink.h>
/* Caller-owned parser: independent serial links never share MAVLink channel
 * state. */
// 每条输入链路各持有一个解析器，并用零初始化开始接收。
// 保存尚未收齐的帧及解析状态，避免多个链路共用全局通道状态。
typedef struct {
    mavlink_message_t buffer;
    mavlink_status_t status;
} onboard_parser;
// 输入一个字节；只有完整帧通过解析校验时返回 1，并写入 m。
// 返回 0 可能表示帧未收齐或校验失败，调用方应继续喂入后续字节。
// CRC 正确不等于来源已认证，PX4 身份筛选由上层负责。
static inline int onboard_parse(onboard_parser *p, uint8_t b,
                                mavlink_message_t *m) {
    // result 是本次解析的状态输出，真正需要跨调用保存的是 p->status。
    mavlink_status_t result;
    return mavlink_frame_char_buffer(&p->buffer, &p->status, b, m, &result) ==
           MAVLINK_FRAMING_OK;
}
#endif
