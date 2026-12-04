// PX4 到板端的时间换算。TIMESYNC 用纳秒交换时钟，ODOMETRY 的 time_usec 为微秒。
// 先从多次往返估算远端减本地的偏移，再把 PX4 采样时间投影到板端单调时钟。

// 时间链路第二步：估计“两个时钟之间的关系”，不修改任一设备的系统时钟。
// src/telemetry_internal.h 负责收发
// TIMESYNC；本文件只负责状态、计算与质量判定。
#ifndef ONBOARD_TIMESYNC_H
#define ONBOARD_TIMESYNC_H
#include <limits.h>
#include <stdint.h>
/* 时间均为 ns；offset = PX4 - RK3588。epoch 隔离失效/重启前后的样本。 */
typedef struct {
    // pending：本机请求发送时刻，必须与响应 ts1 相同，0表示无待匹配请求。
    // last：最后接受响应的板端接收时刻；remote：该响应中的PX4时刻 tc1。
    // offset：锚定在last附近的PX4−RK3588偏移估计；rtt：最后接受响应的往返耗时。
    int64_t pending, last, remote, offset, rtt;
    // 当前连续质量段内接受的响应数；接受一条响应不等于同步已经可用。
    unsigned samples;
    // 时间/状态连续性段编号。匹配缓存不跨段；估计器重置也可只增加epoch而保留同步。
    uint64_t epoch;
    const char *epoch_reason;
    int64_t drift_ppb; /* offset 的变化速率，ns/s；用于连续跟踪时钟频率差。 */
} onboard_timesync;
// 清除同步质量、在途请求与漂移估计，同时开启新段。
// 旧offset/rtt可能仍保留供诊断，但samples=0使它们不能通过有效性检查。
static inline void onboard_sync_reset_reason(onboard_timesync *s, const char *reason) {
    s->epoch_reason = reason;
    s->samples = 0;
    s->pending = 0;
    s->last = 0;
    s->remote = 0;
    s->drift_ppb = 0;
    s->epoch++;
}
static inline void onboard_sync_reset(onboard_timesync *s) {
    onboard_sync_reset_reason(s, "timesync_reinitialized");
}
// 同步可用需要至少5个接受样本、板端时间未回退，且最近响应距今严格小于3秒。
static inline int onboard_sync_valid(const onboard_timesync *s, int64_t now) {
    return s->samples >= 5 && now >= s->last && now - s->last < 3000000000LL;
}
/* 调用方先验证 MAVLink 来源和目标；响应匹配当前请求才消费。
 * 使用宽中间值防止异常远端时间触发有符号溢出。 */
// 只有对应当前请求且通过往返时间与连续性检查的响应才更新估计。
// 跟读时可先找 RTT 和中点，再看偏移滤波、漂移估计以及何时开始对外提供有效映射。
static inline int onboard_sync_reply(onboard_timesync *s, int64_t tc1,
                                     int64_t ts1, int64_t now) {
    // tc1=PX4响应时刻，ts1=原请求的板端发送时刻，now=板端收到响应的时刻。
    // 来源筛选由调用方完成；这里不接受其他请求的回复或负的往返时间。
    if (tc1 <= 0 || ts1 <= 0 || ts1 != s->pending || now < ts1)
        return 0;
    // 匹配请求只消费一次，后续重复响应不能再次参与滤波。
    s->pending = 0;
    int64_t rtt = now - ts1;
    if (rtt > 20000000) {
        onboard_sync_reset_reason(s, "timesync_rtt_exceeded");
        return 0;
    }
    // 假设去/回程延迟近似对称，以发送和接收的中点估计远端响应对应的本机时刻：
    // 观测offset = tc1 − (ts1 + RTT/2)。链路不对称仍会带来误差。
    int64_t offset = tc1 - (ts1 + rtt / 2);
    // dt是两次接受响应的间隔；按上次估计的变化速度预测这次offset。
    // drift_ppb单位ns/s，因此乘dt(ns)之后需要除以1e9。
    int64_t dt = now >= s->last ? now - s->last : 0;
    __int128 predicted =
        (__int128)s->offset + (__int128)s->drift_ppb * dt / 1000000000LL;
    // 观测值减预测值形成残差；渐进的时钟漂移不应被直接当成突然跳钟。
    __int128 delta = (__int128)offset - predicted;
    // 长时间无响应、远端时间倒退或预测残差超过5 ms时，放弃旧滤波状态重新积累。
    if ((s->last && (now < s->last || now - s->last >= 3000000000LL)) ||
        (s->remote && tc1 < s->remote) ||
        (s->samples && (delta > 5000000 || delta < -5000000)))
        onboard_sync_reset_reason(s,
            now < s->last ? "timesync_local_time_reversed" :
            s->last && now - s->last >= 3000000000LL ? "timesync_reply_gap" :
            s->remote && tc1 < s->remote ? "timesync_remote_time_reversed" :
            "timesync_offset_residual");
    // alpha-beta 跟踪偏移与频率差；5 ms
    // 检查针对预测残差，不针对逐渐累积的时钟漂移。 第二个样本初始化斜率，之后
    // alpha=1/2、beta=1/4；不放宽既有质量门槛。
    if (s->samples && dt > 0) {
        // rate更新频率差，filtered更新偏移；二者都用宽整数中间值，防止异常报文溢出。
        __int128 rate =
            s->samples == 1
                ? ((__int128)offset - s->offset) * 1000000000LL / dt
                : (__int128)s->drift_ppb + delta * 1000000000LL / dt / 4;
        __int128 filtered = s->samples == 1 ? offset : predicted + delta / 2;
        if (rate > INT64_MAX || rate < INT64_MIN || filtered > INT64_MAX ||
            filtered < INT64_MIN) {
            onboard_sync_reset_reason(s, "timesync_filter_overflow");
            return 0;
        }
        s->drift_ppb = (int64_t)rate;
        s->offset = (int64_t)filtered;
    } else
        s->offset = offset;
    // 记录本次接受响应的质量与时刻。返回1只表示接受本次响应，调用方仍须检查valid。
    s->rtt = rtt;
    s->last = now;
    s->remote = tc1;
    if (s->samples < UINT_MAX)
        s->samples++;
    return 1;
}
/* offset 锚定 last；查询时按当前时刻预测，避免两次 TIMESYNC 之间再次落后。
 * 这是时钟频率差估计，不是放宽允许的传感器数据年龄。 */
// 查询now时刻的动态偏移：offset(now) = offset(last) + drift×(now−last)。
// 输出参数只在返回1时可使用；它与原始观测offset、历史样本采用的offset应区分。
static inline int onboard_sync_offset(const onboard_timesync *s, int64_t now,
                                      int64_t *offset) {
    if (!onboard_sync_valid(s, now))
        return 0;
    __int128 v = (__int128)s->offset +
                 (__int128)s->drift_ppb * (now - s->last) / 1000000000LL;
    if (v > INT64_MAX || v < INT64_MIN)
        return 0;
    *offset = (int64_t)v;
    return 1;
}
/* 保留原始采样时间；同步无效时不返回可用映射。 */
// 把PX4采样时间us映射到板端ns：mapped = us×1000 − offset(now)。
// 注意这里是减法，因为offset定义为PX4−RK3588；本函数不验证传感器采样语义。
// 是否过期、是否在未来及是否可与其他观测匹配，由odometry.h等上层继续检查。
// 调用方获得的是映射后的采样时间；还需按业务检查未来时间、单调性和样本年龄。
static inline int onboard_sync_map(const onboard_timesync *s, uint64_t us,
                                   int64_t now, int64_t *mapped) {
    int64_t offset;
    if (!us || !onboard_sync_offset(s, now, &offset))
        return 0;
    __int128 t = (__int128)us * 1000 - offset;
    if (t < 0 || t > INT64_MAX)
        return 0;
    *mapped = (int64_t)t;
    return 1;
}
#endif
