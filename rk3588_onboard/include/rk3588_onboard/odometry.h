// 里程计入口。先保存 MAVLink 原字段，然后检查 PX4 采样时间、坐标系和数值质量。
// 返回原因字符串供日志使用。调用方用 mapped 判断是否可以读取映射后的 sample_ns。

// 时间链路第三步：解码ODOMETRY并将经核实的采样时间转换到板端域。
// 调用入口在src/telemetry_internal.h的msgid=331分支；与TIMESYNC共享同一个同步状态。
#ifndef ONBOARD_ODOMETRY_H
#define ONBOARD_ODOMETRY_H
#include "parser.h"
#include "timesync.h"
#include <math.h>
#include <stdio.h>
/* 原始消息的语义和 global reset 原样保留；不构造核心有效性或五轴计数。 */
typedef struct {
    // 来自PX4的原始ODOMETRY字段，包括time_usec、姿态、位置、速度及坐标系。
    mavlink_odometry_t value;
    // received_ns来自板端接收计时；sample_ns是通过质量检查后的映射结果。
    // 只有mapped=1时sample_ns才可用；失效后旧数值可能还在，不能仅凭数值存在判断有效。
    int64_t received_ns, sample_ns;
    uint8_t sequence;
    // epoch是本对象已观察到的连续性段；last_us保存上一个原始采样时间以检测回退。
    uint64_t epoch, last_us;
    // 最近接受的映射采样时间，用于拒绝重复或倒退的样本；不是最近接收时间。
    int64_t last_mapped;
    // 保存飞控全局reset_counter；have_reset区分“尚无首样本”与合法计数0。
    unsigned last_reset;
    // mapped表示本条样本时间、坐标与姿态检查通过；各位置/速度分量可用性由消费者独立判断。
    int have_reset, mapped;
} onboard_odometry;
/* PX4 ODOMETRY.time_usec carries timestamp_sample. */
static inline const char *
onboard_odometry_update_checked(onboard_odometry *o, const mavlink_message_t *m,
                                onboard_timesync *s, int64_t now,
                                int require_velocity) {
    mavlink_msg_odometry_decode(m, &o->value);
    o->received_ns = now;
    o->sequence = m->seq;
    o->mapped = 0;
    mavlink_odometry_t *v = &o->value;
    // 同一段、同一重置计数下，先按生产端时间判重；动态offset变化不能把旧观测变成新观测。
    // 新epoch或估计器重置仍按原有分段规则处理，不跨段判重。
    int repeated = o->have_reset && o->epoch == s->epoch &&
                   v->reset_counter == o->last_reset &&
                   v->time_usec == o->last_us;
    // 原始采样时间倒退可能意味着时钟/运行段变化，保守重建同步。
    // 仅估计器计数变化时，下面只隔离状态缓存，不把它等同飞控时钟重启。
    if (o->last_us && v->time_usec < o->last_us)
        onboard_sync_reset_reason(s, "odometry_sample_time_reversed");
    else if (o->have_reset && v->reset_counter != o->last_reset) {
        // 估计状态跳变只隔离几何缓存；时钟并未重启，不丢弃已收敛的时钟映射。
        s->epoch++;
        s->epoch_reason = "odometry_reset_counter_changed";
    }
    o->last_us = v->time_usec;
    o->last_reset = v->reset_counter;
    o->have_reset = 1;
    // 新段不与旧段比较映射时间；TimeMatcher也会据同一epoch清空几何缓存。
    if (o->epoch != s->epoch) {
        o->last_mapped = 0;
        o->epoch = s->epoch;
    }
    if (repeated)
        return "nonadvancing_sample";
    // 当前匹配接口只支持姿态参考LOCAL_NED且速度也是LOCAL_NED；不自动猜测或转换其他帧。
    if (v->frame_id != MAV_FRAME_LOCAL_NED ||
        v->child_frame_id != MAV_FRAME_LOCAL_NED)
        return "unsupported_frame";
    double norm = 0;
    for (int i = 0; i < 4; i++) {
        if (!isfinite(v->q[i]))
            return "invalid_quaternion";
        norm += (double)v->q[i] * v->q[i];
    }
    if (fabs(norm - 1) > 0.001)
        return "invalid_quaternion";
    if (require_velocity &&
        (!isfinite(v->vx) || !isfinite(v->vy) || !isfinite(v->vz)))
        return "invalid_velocity";
    // 只有时钟映射有效才产生候选；随后拒绝未来、重复/倒退和超过100 ms的样本。
    if (!onboard_sync_map(s, v->time_usec, now, &o->sample_ns))
        return "sync_invalid";
    if (o->sample_ns > now)
        return "future_sample";
    if (o->last_mapped && o->sample_ns <= o->last_mapped)
        return "nonadvancing_sample";
    if (now - o->sample_ns > 100000000)
        return "sample_expired";
    // 全部检查通过才更新已接受时间；ready只表示本条可用于时间/几何匹配。
    o->last_mapped = o->sample_ns;
    o->mapped = 1;
    return "ready";
}
// Diagnostic time matching still requires velocity; control checks each field
// independently so an unavailable velocity does not block a usable position
// hold.
// 独立时间诊断还要求速度可用于匹配；在线控制按调用模式检查所需字段。
static inline const char *onboard_odometry_update(onboard_odometry *o,
                                                  const mavlink_message_t *m,
                                                  onboard_timesync *s,
                                                  int64_t now) {
    return onboard_odometry_update_checked(o, m, s, now, 1);
}
/* 非有限浮点用 JSON null 保存；结构化记录不能依赖文件读取时间恢复同步。 */
static inline void onboard_json_float(FILE *f, float v) {
    if (isfinite(v))
        fprintf(f, "%.9g", v);
    else
        fputs("null", f);
}
// 保留 PX4 微秒、板端单调纳秒及实际时钟偏移，便于离线重现接收时的判断。
static inline void onboard_odometry_log(FILE *f, const onboard_odometry *o,
                                        const onboard_timesync *s,
                                        const char *reason, unsigned sys,
                                        unsigned seq) {
    const mavlink_odometry_t *v = &o->value;
    // 为每条记录冻结其接收时刻采用的动态offset，便于离线核对换算；不使用日志读取时间。
    int64_t effective_offset = s->offset;
    onboard_sync_offset(s, o->received_ns, &effective_offset);
    fprintf(f,
            "{\"type\":\"odometry\",\"received_ns\":%lld,\"sample_us_px4\":%"
            "llu,\"sample_ns\":",
            (long long)o->received_ns, (unsigned long long)v->time_usec);
    if (o->mapped)
        fprintf(f, "%lld", (long long)o->sample_ns);
    else
        fputs("null", f);
    // mapped_candidate_ns仅为公式换算诊断，可能未通过样本校验。
    // 正式sample_ns仍受mapped保护，两者不能互换。
    int64_t candidate = 0;
    fputs(",\"mapped_candidate_ns\":", f);
    if (onboard_sync_map(s, v->time_usec, o->received_ns, &candidate))
        fprintf(f, "%lld", (long long)candidate);
    else
        fputs("null", f);
    fprintf(f,
            ",\"epoch\":%llu,\"offset_ns\":%lld,\"rtt_ns\":%lld,\"sync_valid\":"
            "%s,\"reason\":\"%s\",\"system\":%u,\"sequence\":%u,\"frame\":%u,"
            "\"velocity_frame\":%u,\"quality\":%d,\"reset_counter\":%u,\"q\":[",
            (unsigned long long)s->epoch, (long long)effective_offset,
            (long long)s->rtt,
            onboard_sync_valid(s, o->received_ns) ? "true" : "false", reason,
            sys, seq, v->frame_id, v->child_frame_id, v->quality,
            v->reset_counter);
    for (int i = 0; i < 4; i++) {
        if (i)
            fputc(',', f);
        onboard_json_float(f, v->q[i]);
    }
    fputs("],\"velocity\":[", f);
    onboard_json_float(f, v->vx);
    fputc(',', f);
    onboard_json_float(f, v->vy);
    fputc(',', f);
    onboard_json_float(f, v->vz);
    fputs("],\"position\":[", f);
    onboard_json_float(f, v->x);
    fputc(',', f);
    onboard_json_float(f, v->y);
    fputc(',', f);
    onboard_json_float(f, v->z);
    fputs("]}\n", f);
}
#endif
