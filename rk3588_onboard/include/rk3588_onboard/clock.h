// 时间链路第一步：读取 RK3588
// 当前时刻，供发送请求、接收响应、状态映射和运行层共用。
#ifndef ONBOARD_CLOCK_H
#define ONBOARD_CLOCK_H
#include <stdint.h>
#include <time.h>
/* 所有板端采样映射、收发计时和未来视觉时间统一使用此时钟，单位 ns。 */
static inline int64_t onboard_now_ns(void) {
    // CLOCK_MONOTONIC 不表示年月日；返回值只在同一系统启动与相同时间域内比较。
    // 失败返回 -1；本接口不执行 PX4 同步，也不提供相机曝光时间。
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        return -1;
    // timespec = 秒 + 秒内纳秒；统一为有符号64位纳秒，避免各模块自行换算单位。
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}
#endif
