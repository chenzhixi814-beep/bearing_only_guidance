// 诊断和离线回放用的时间匹配器。按原接收时序读取同步与里程计记录，再查询某个观测时刻。
// 在线制导实际使用共享 LosEstimator 自己的缓存，诊断结果可用于单独核对历史时间链。

#pragma once
#include "bearing_only_guidance_core/math.hpp"
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include <deque>
namespace onboard {
    // 消费探针的原始接收/映射记录；不以文件读取时间重新同步。
    // 只验证时间与几何可匹配，不声明估计有效性或控制就绪。
    class TimeMatcher {
        // 时间链路第四步：缓存统一时间域内的样本；stamp为采样时刻，q为姿态，velocity为NED速度。
        struct Sample {
            bog::Time stamp;
            bog::Quat q;
            bog::Vec velocity;
        };
        // 按接受的采样时间递增保存，最多200条；该匹配器不维护位置保持状态或核心状态机。
        std::deque<Sample> samples_;
        std::optional<std::uint64_t> epoch_;
        bool synchronized_ = false;
        // 最后一次被接受同步响应的原始接收时间；请求或拒绝响应不能续期。
        // optional区分尚无接受响应与合法的时间0，也不使用日志读取时间。
        std::optional<bog::Time> last_sync_;

      public:
        // 输入为探针timing.jsonl中的单条sync或odometry记录，按原接收顺序调用。
        // 真实相机尚未接入；未来相机只需把同域曝光时间交给match，不应重写这些采样时间。
        void ingest(const bog::runtime::Json &j) {
            auto epoch = j.at("epoch").get<std::uint64_t>();
            // 段号变化立即清缓存：新观测不能与重置前的姿态/速度插值。
            if (!epoch_ || *epoch_ != epoch) {
                samples_.clear();
                epoch_ = epoch;
            }
            auto received = j.at("received_ns").get<bog::Time>();
            // 同步记录更新质量；仅accepted响应更新有效期锚点，明确失效时清空缓存与锚点。
            if (j.at("type") == "sync") {
                synchronized_ = j.at("sync_valid").get<bool>();
                if (!synchronized_) {
                    samples_.clear();
                    last_sync_.reset();
                } else if (j.value("accepted", false))
                    last_sync_ = received;
                return;
            }
            synchronized_ = j.at("sync_valid").get<bool>();
            if (!synchronized_) {
                samples_.clear();
                return;
            }
            // 只缓存探针标为ready的正式映射。重复帧不刷新旧缓存，其余拒绝原因会清缓存。
            if (j.at("reason") != "ready" || j.at("sample_ns").is_null()) {
                if (j.at("reason") != "nonadvancing_sample")
                    samples_.clear();
                return;
            }
            // 读取原始接收时间与已映射采样时间，做第二道检查；即使离线重放也不能跳过。
            auto t = j.at("sample_ns").get<bog::Time>();
            bog::Quat q(
                j.at("q").at(0).get<double>(), j.at("q").at(1).get<double>(),
                j.at("q").at(2).get<double>(), j.at("q").at(3).get<double>());
            bog::Vec v(j.at("velocity").at(0).get<double>(),
                       j.at("velocity").at(1).get<double>(),
                       j.at("velocity").at(2).get<double>());
            if (t < 0 || t > received || received - t > bog::age ||
                !q.coeffs().allFinite() ||
                std::abs(q.squaredNorm() - 1) > 0.001 || !v.allFinite())
                return;
            if (!samples_.empty() && t <= samples_.back().stamp)
                return;
            // 仅对检查合格的近单位四元数归一化；重复或倒退时间在上一行已拒绝。
            samples_.push_back({t, q.normalized(), v});
            if (samples_.size() > 200)
                samples_.pop_front();
        }
        // observation=希望匹配的曝光/观测时间，now=本次计算时刻，二者均为板端单调ns。
        // 成功只返回匹配姿态和速度，core_input_ready仍为false，也不会触发控制发送。
        bog::runtime::Json match(bog::Time observation, bog::Time now) const {
            using bog::runtime::Json;
            Json r = {{"type", "match"},
                      {"observation_ns", observation},
                      {"now_ns", now},
                      {"matched", false},
                      {"core_input_ready", false},
                      {"physical_control_tx", 0}};
            // 所有拒绝分支沿用同一 JSON 输出结构，reason 区分同步失效、时效和样本缺失。
            auto fail = [&](const char *why) {
                r["reason"] = why;
                return r;
            };
            // 即使日志文件不再更新，也使用now检查3秒失效，不把历史有效状态永久保留。
            if (!synchronized_ || !last_sync_ || now < *last_sync_ ||
                now - *last_sync_ >= 3000000000LL)
                return fail("sync_invalid");
            if (observation < 0 || observation > now)
                return fail("future_observation");
            if (now - observation > bog::age)
                return fail("observation_expired");
            // 寻找包围观测时刻的左右姿态；右样本不得晚于本次计算now，不向观测时刻外推。
            const Sample *left = nullptr, *right = nullptr;
            for (const auto &s : samples_) {
                if (s.stamp <= observation)
                    left = &s;
                if (s.stamp >= observation && s.stamp <= now) {
                    right = &s;
                    break;
                }
            }
            // 缺左样本无法回找过去；缺右样本可等待后续输入，但观测仍受100
            // ms年龄约束。
            if (!left)
                return fail("missing_left_sample");
            if (!right)
                return fail("waiting_right_sample");
            if (observation - left->stamp > bog::age ||
                right->stamp - observation > bog::age)
                return fail("sample_gap");
            // 姿态用SLERP插值到观测时刻；速度采用不晚于观测的最近样本，不进行速度插值。
            auto q = left->q;
            // 精确命中某一采样时刻时直接用原四元数，避免左右时间相等时出现除零。
            if (right->stamp != left->stamp)
                q = left->q.slerp(double(observation - left->stamp) /
                                      double(right->stamp - left->stamp),
                                  right->q);
            // 返回所用段号、姿态、速度及速度采样时刻，供后续适配层判断，而非直接激活跟踪控制。
            r["matched"] = true;
            r["reason"] = "time_matched_only";
            r["epoch"] = *epoch_;
            r["q"] = {q.w(), q.x(), q.y(), q.z()};
            r["velocity"] = {left->velocity.x(), left->velocity.y(),
                             left->velocity.z()};
            r["velocity_sample_ns"] = left->stamp;
            return r;
        }
    };
} // namespace onboard
