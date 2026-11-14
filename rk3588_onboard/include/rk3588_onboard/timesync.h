// TIMESYNC 响应处理与质量判断；所有时间及偏移单位均为 ns。
// 只估计时钟偏移，不调整系统时钟，也不把消息生成时间变成真实采样时间。
#ifndef ONBOARD_TIMESYNC_H
#define ONBOARD_TIMESYNC_H
#include <stdint.h>
#include <stdlib.h>
// pending：待匹配请求的本机发送时间 ts1（0 表示无请求）。
// last：上次合格响应的本机接收时间；remote：对应远端时间 tc1。
// offset：远端时间减本机时间；rtt：往返时间；samples：当前质量段内合格样本数。
typedef struct {
    int64_t pending, last, remote, offset, rtt;
    unsigned samples;
} onboard_timesync;
/* remote - local offset; producer timestamps retain their original meaning. */
// 调用方须先核对消息来源；这里只核对请求时间、RTT 和时间连续性。
// 返回 1 表示本次响应被接受，不代表已经满足同步可用条件。
static inline int onboard_sync_reply(onboard_timesync *s, int64_t tc1,
                                     int64_t ts1, int64_t now) {
    // tc1 为远端响应时间，ts1 为请求中被回传的本机时间；拒绝无匹配或时间倒退。
    if (tc1 <= 0 || ts1 != s->pending || !s->pending || now < ts1)
        return 0;
    // 匹配响应只消费一次；往返超过 20 ms 时清空累积质量。
    s->pending = 0;
    int64_t rtt = now - ts1;
    if (rtt > 20000000) {
        s->samples = 0;
        return 0;
    }
    // 以本机发送与接收时间的中点近似远端响应对应的本机时刻。
    // 该近似受链路不对称影响，不等于已测得精确单向时延。
    int64_t offset = tc1 - (ts1 + rtt / 2);
    // 超过 3 秒未得到合格样本、远端回退或偏移跳变超过 5 ms，重新积累样本。
    if ((s->last && now - s->last > 3000000000LL) ||
        (s->remote && tc1 < s->remote) ||
        (s->samples && llabs(offset - s->offset) > 5000000))
        s->samples = 0;
    // 首个样本直接采用；后续按旧值 3/4、新值 1/4 平滑。
    // 已知边界问题：极大输入可能使这里的整数乘加溢出，见代码审查文档。
    s->offset = s->samples ? (s->offset * 3 + offset) / 4 : offset;
    s->rtt = rtt;
    s->last = now;
    s->remote = tc1;
    s->samples++;
    return 1;
}
// 至少累积 5 个合格样本，且最近样本距 now 小于 3 秒，才报告同步可用。
static inline int onboard_sync_valid(const onboard_timesync *s, int64_t now) {
    return s->samples >= 5 && now >= s->last && now - s->last < 3000000000LL;
}
#endif
