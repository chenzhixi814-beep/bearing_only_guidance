// 共享核心的类型转换示例。先确认输入契约，再把同一份状态分发给估计器与制导。
// 在线 control 入口主要在 BoardControl 中直接接入 ODOMETRY。这里也用于适配契约测试。

// 把板端通信数据转换为共享跟踪控制核心输入；不采集数据，也不发送控制。
// 调用前须由上层补齐并核实时间域、有效性、坐标与重置语义，不能用默认值冒充。
#pragma once
#include "bearing_only_guidance_core/estimator.hpp"
#include "bearing_only_guidance_core/guidance.hpp"
#include "mavlink.hpp"
namespace onboard {
    // 视觉观测类型转换：缺采样时间、运行标识或明确状态时拒绝输入。
    // 函数只返回核心观测，调用方仍需交给 LosEstimator::observe。
    inline bog::Observation core_observation(const Observation &o) {
        if (!o.sample_ns || *o.sample_ns < 0 || o.run_id.empty() ||
            o.status == VisualStatus::unknown)
            throw std::invalid_argument("visual contract incomplete");
        // 只有 valid 状态要求角度有限；lost
        // 用于通知失视，不作为有效角度参与估计。
        if (o.status == VisualStatus::valid &&
            (!std::isfinite(o.alpha) || !std::isfinite(o.beta)))
            throw std::invalid_argument("visual angles nonfinite");
        // 保留采样时间、角度、运行/连续性标识、原因和接收时间。
        // lost 映射为核心 TARGET_LOST；frame_id 当前不在此处传入核心。
        // 同一帧分别携带采样时刻和接收时刻；前者用于匹配姿态，后者用于计时和诊断。
        return {*o.sample_ns,
                o.alpha,
                o.beta,
                o.status == VisualStatus::valid,
                o.run_id,
                o.epoch,
                o.status == VisualStatus::lost ? std::optional<int>(3)
                                               : std::optional<int>{},
                o.reason,
                o.receive_ns};
    }
    // 将同一个姿态样本分别送给 LOS 估计器和跟踪控制器，保持两者输入一致。
    inline void feed_attitude(bog::LosEstimator &estimator,
                              bog::Guidance &guidance, const Attitude &a) {
        // Validate the complete contract before either core receives a sample.
        // optional 的 ! 检查的是“有没有值”，不是计数是否等于 0；重置计数 0
        // 合法。
        if (!a.sample_ns || !a.reset_counter)
            throw std::invalid_argument(
                "attitude sample/reset contract incomplete");
        // Hamilton 四元数顺序为 w,x,y,z，表示 FRD 机体系到 NED 的旋转。
        // 检查有限性及模长，不在这里静默修正异常输入。
        bog::Quat q(a.wxyz[0], a.wxyz[1], a.wxyz[2], a.wxyz[3]);
        if (!q.coeffs().allFinite() || std::abs(q.norm() - 1) > 0.001)
            throw std::invalid_argument("invalid attitude");
        estimator.attitude(*a.sample_ns, q, *a.reset_counter);
        guidance.attitude(*a.sample_ns, q, *a.reset_counter);
    }
    // 一个局部状态分发到速度估计、跟踪和位置保持三个入口。
    // heading 为 NED 航向角（rad），sample_ns 必须与核心 tick
    // 在同一单调时间域。
    inline void feed_local(bog::LosEstimator &estimator,
                           bog::Guidance &guidance, const LocalState &s,
                           std::optional<double> heading) {
        // velocity_valid=false 是明确的无效样本，仍可向下传递；空 optional
        // 才表示契约缺失。
        // 位置有效性可以未知，此时只使位置保持无效，不阻断已齐全的速度输入。
        if (!s.sample_ns || !s.velocity_valid || !s.resets || !heading)
            throw std::invalid_argument("local state contract incomplete");
        bog::Vec p(s.position[0], s.position[1], s.position[2]),
            v(s.velocity[0], s.velocity[1], s.velocity[2]);
        if (!v.allFinite() || !std::isfinite(*heading))
            throw std::invalid_argument("local state nonfinite");
        // 连续性计数固定顺序：xy、z、vxy、vz、heading。
        std::vector<int> resets(s.resets->begin(), s.resets->end());
        // LOS 估计器使用速度匹配观测时刻；跟踪控制 tracking 使用速度与航向。
        estimator.velocity(*s.sample_ns, v, *s.velocity_valid, resets);
        guidance.tracking(
            {*s.sample_ns, v, *heading, *s.velocity_valid, resets});
        // 位置保持独立接收位置、航向与有效标志；未知 position_valid
        // 按无效处理。 位置有限性等后续检查由核心负责，这里不补造可用的位置。
        guidance.hold_position({*s.sample_ns, p, *heading,
                                s.position_valid.value_or(false), resets});
    }

} // namespace onboard
