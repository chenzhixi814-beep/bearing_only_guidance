// 板载统一时间入口。实机读 RK3588 的单调时钟，同机 SITL 读运行该进程的开发电脑时钟。
// 要计算两个事件的间隔，应先确认两者来自同一时间域。例如 PX4 的采样时刻要先经过 timesync.h 映射。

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
    // tv_sec 和 tv_nsec 分别是整秒和余下的纳秒。上层调用可用负值单独识别系统调用错误。
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        return -1;
    // timespec = 秒 + 秒内纳秒；统一为有符号64位纳秒，避免各模块自行换算单位。
    return (int64_t)t.tv_sec * 1000000000LL + t.tv_nsec;
}
#endif
