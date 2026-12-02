// 板载在线控制和独立视觉诊断入口。先读文件末尾 control_main() 确认配置与回调，再跟读 BoardControl。
// 主路径为 PX4 心跳与里程计、视觉观测、共享估计和制导、设定值候选、串口写出反馈。
// ControlLog 单独写盘，日志按周期编号 cycle_id 和发送编号 tx_id 串起各阶段记录。

#pragma once
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include "communication.h"
#include "mavlink.hpp"
#include "vision_udp.hpp"
#include <atomic>
#include <condition_variable>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <thread>

namespace onboard {
    // 信号回调只记请求，故障解除仍由主线程根据后续心跳状态处理。
    inline volatile std::sig_atomic_t control_rearm_requested = 0;
    inline void request_control_rearm(int) { control_rearm_requested = 1; }
    // Only the writer thread touches disk after startup. Producers never wait
    // for disk or a full queue. Dropped diagnostics are counted, never control
    // inputs.
    class ControlLog {
        std::ofstream file_;
        std::mutex mutex_;
        std::condition_variable wake_;
        std::deque<std::string> queue_;
        bool stop_ = false;
        std::thread writer_;

      public:
        std::atomic<unsigned long> dropped{0};
        std::atomic<unsigned long> dropped_contention{0}, dropped_queue_full{0};
        std::atomic<bool> failed{false};
        // 后台线程交换出整批待写日志，释放队列锁后再写盘。
        explicit ControlLog(const std::filesystem::path &path) : file_(path) {
            if (!file_)
                throw std::runtime_error("cannot open control log");
            writer_ = std::thread([this] {
                for (;;) {
                    std::unique_lock<std::mutex> lock(mutex_);
                    wake_.wait(lock,
                               [this] { return stop_ || !queue_.empty(); });
                    if (queue_.empty() && stop_)
                        break;
                    // Take a batch in constant time; never hold the queue lock
                    // during disk writes or acquire it once per individual
                    // record.
                    std::deque<std::string> batch;
                    batch.swap(queue_);
                    lock.unlock();
                    for (const auto &line : batch)
                        file_ << line << '\n';
                    if (!file_)
                        failed = true;
                }
                file_.flush();
                if (!file_)
                    failed = true;
            });
        }
        // 生产者入队前序列化 JSON；队列满时计数并放弃本条日志，保持内存有界。
        void put(const bog::runtime::Json &value) {
            auto line = value.dump();
            // The lock only covers queue bookkeeping; disk writes happen after
            // the swap, so blocking here is bounded and keeps evidence complete.
            std::unique_lock<std::mutex> lock(mutex_);
            if (queue_.size() >= 1024) {
                ++dropped_queue_full;
                ++dropped;
                return;
            }
            const bool was_empty = queue_.empty();
            queue_.push_back(std::move(line));
            if (was_empty)
                wake_.notify_one();
        }
        void close() {
            if (!writer_.joinable())
                return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stop_ = true;
            }
            wake_.notify_one();
            writer_.join();
        }
        // 主循环返回后先等待日志线程写完，再在文件尾写最终会话摘要。
        void finish(int result, const char *type = "control_stop",
                    bog::runtime::Json extra = bog::runtime::Json::object()) {
            // The serial loop has stopped: drain first, then guarantee the
            // final summary instead of letting try-lock contention discard it.
            close();
            auto summary = bog::runtime::Json(
                {{"type", type},
                 {"result", result},
                 {"log_dropped", dropped.load()},
                 {"log_dropped_contention", dropped_contention.load()},
                 {"log_dropped_queue_full", dropped_queue_full.load()}});
            if (extra.is_object())
                for (auto it = extra.begin(); it != extra.end(); ++it)
                    summary[it.key()] = it.value();
            file_ << summary.dump() << '\n';
            file_.flush();
            if (!file_)
                failed = true;
        }
        ~ControlLog() { close(); }
    };

    // 串口事件循环在同一线程处理 PX4 遥测、可选的视觉 UDP 和控制周期。
    // 板载适配层把这些输入交给共享的 LosEstimator 和 Guidance。
    class BoardControl {
        friend struct BoardControlTestAccess;
        bog::GuidanceConfig config_;
        bog::Guidance guidance_;
        bog::LosEstimator estimator_;
        bog::StateBuffer match_states_; // 供视觉包到达时的诊断查询。
        ControlLog &log_;
        const bool sitl_skip_future_odometry_;
        const bool sitl_resume_prearm_sync_;
        bool enabled_, has_observation_ = false, latched_ = false,
                       sent_any_ = false;
        bool armed_ = false, offboard_ = false, rearm_requested_ = false;
        unsigned system_ = 0;
        bog::Time hb_ = -1, fault_hb_ = -1, last_cycle_ = 0;
        std::optional<bog::OdometryState> state_;
        std::optional<std::uint64_t> epoch_;
        // latest_ 等待取走，inflight_ 已交给串口。新周期可替换未取走的候选；已取走的由串口回报结果。
        std::optional<bog::ControlOutput> latest_, inflight_;
        std::optional<bog::ControlOutput> write_output_;
        std::uint64_t write_tx_ = 0, write_cycle_ = 0;
        bog::Time write_take_stamp_ = 0;
        std::uint64_t generation_ = 0, inflight_generation_ = 0;
        bool inflight_stopping_ = false;
        std::optional<bog::Time> first_sent_, last_sent_;
        std::string reason_;
        // Sending audit: one decision per scheduling slot, one terminal state per
        // candidate, and exactly one control_write per framed candidate.
        unsigned long cycle_id_ = 0, tx_id_ = 0, late_cycles_ = 0;
        std::uint64_t latest_tx_ = 0, inflight_tx_ = 0;
        std::uint64_t latest_cycle_ = 0, inflight_cycle_ = 0;
        bog::Time take_stamp_ = 0, last_now_ = 0, last_period_stamp_ = 0;
        bog::Time flight_mode_report_ = 0;
        bool logged_armed_ = false, logged_offboard_ = false;
        bool ready_ = false;
        std::string last_take_block_, post_write_, odometry_reason_;
        bog::Time last_observation_ = 0;
        onboard_link_stats link_{};
        std::string device_, baud_;
        // serial_total_ counts complete MAVLink frames written by the serial
        // owner, including frames rejected after the write by the checks in
        // sent(). sent_total_ and priming_total_ count only accepted writes.
        unsigned long encoded_total_ = 0, serial_total_ = 0, sent_total_ = 0,
                      priming_total_ = 0;
        std::unique_ptr<VisionUdp> vision_;
        bog::Time vision_report_ = 0;
        static bog::GuidanceConfig board_config(bog::GuidanceConfig c) {
            if (c.truth)
                throw std::invalid_argument(
                    "control requires LOS configuration (truth=false)");
            return c;
        }
        static bool priming(const bog::ControlOutput &o) {
            return !o.engaged && o.heartbeat &&
                   ((o.interface == bog::Interface::attitude && o.attitude &&
                     o.preview_error.empty()) ||
                    (o.interface == bog::Interface::position &&
                     o.position.allFinite() && std::isfinite(o.heading)));
        }
        std::string display_reason(const bog::ControlOutput &o,
                                   const bog::Estimate &e,
                                   bool forwarded) const {
            if (latched_)
                return "fault latched";
            if (o.state == "fault")
                return "core fault";
            if (!enabled_)
                return "tx disabled";
            if (o.send)
                return "send requested";
            if (priming(o))
                return "priming";
            if (o.state == "holding_last_command")
                return "holding last command";
            if (o.state == "holding")
                return "holding";
            if (!forwarded)
                return "waiting for visual observation";
            if (e.status == bog::TARGET_LOST || !e.los_valid)
                return "no valid target";
            if (e.status == bog::WAITING_ATTITUDE ||
                e.status == bog::WAITING_RATE)
                return "waiting for estimator";
            if (o.state == "tracking")
                return "tracking";
            return "preview";
        }
        void diagnostic(const bog::ControlOutput &o, const bog::Estimate &e,
                        bool forwarded, bog::Time now, unsigned skipped) {
            log_.put({{"type", "control_cycle"},
                      {"now_ns", now},
                      {"state", o.state},
                      {"reason", o.reason},
                      {"display_reason", display_reason(o, e, forwarded)},
                      {"send_requested", o.send},
                      {"tx_enabled", enabled_},
                      {"engaged", o.engaged},
                      {"latched", latched_},
                      {"skipped_cycles", skipped},
                      {"input_age_ns",
                       state_ ? bog::runtime::Json(now - state_->stamp)
                              : bog::runtime::Json(nullptr)},
                      {"estimator_status",
                       forwarded ? bog::runtime::Json(int(e.status))
                                 : bog::runtime::Json(nullptr)},
                      {"estimate_forwarded", forwarded},
                      {"observation_stamp", (forwarded && e.stamp > 0)
                                                ? bog::runtime::Json(e.stamp)
                                                : bog::runtime::Json(nullptr)},
                      {"los_valid", forwarded && e.los_valid},
                      {"rate_valid", forwarded && e.rate_valid},
                      {"velocity_valid", forwarded && e.velocity_valid},
                      {"log_dropped", log_.dropped.load()}});
        }
        static const char *estimator_name(int status) {
            switch (status) {
            case bog::OK:
                return "ok";
            case bog::TARGET_LOST:
                return "target_lost";
            case bog::WAITING_ATTITUDE:
                return "waiting_attitude";
            case bog::WAITING_RATE:
                return "waiting_rate";
            case bog::INPUT_TIMEOUT:
                return "input_timeout";
            case bog::RESET:
                return "reset";
            case bog::INVALID_INPUT:
                return "invalid_input";
            default:
                return "unknown";
            }
        }
        const char *mode_name() const {
            if (offboard_)
                return "offboard";
            if (armed_)
                return "armed";
            return "standby";
        }
        // One record per executed scheduling slot. block==NULL means this cycle
        // held send permission and produced a candidate for the send queue.
        // 控制周期统一写 control_cycle。它说明本周期做了什么、为何阻止输出以及采用了哪条估计。
        void decision(const onboard_timesync &sync, bog::Time now,
                      const char *block, unsigned skipped,
                      const bog::ControlOutput *o = nullptr,
                      const bog::Estimate *e = nullptr, bool forwarded = false,
                      bool priming = false, bog::Time period_ns = -1) {
            std::int64_t offset = 0;
            const bool have_offset = onboard_sync_offset(&sync, now, &offset);
            bog::runtime::Json j = {
                {"type", "control_cycle"},
                {"cycle_id", cycle_id_},
                {"now_ns", now},
                {"tx_block_reason",
                 block ? bog::runtime::Json(block) : bog::runtime::Json(nullptr)},
                {"state", o ? o->state : reason_},
                {"reason", o ? o->reason : reason_},
                {"display_reason",
                 o && e ? display_reason(*o, *e, forwarded)
                        : (block ? block : "")},
                {"send_requested", o ? o->send : false},
                {"tx_enabled", enabled_},
                {"engaged", o ? o->engaged : false},
                {"latched", latched_},
                {"skipped_cycles", skipped},
                {"input_age_ns",
                 state_ ? bog::runtime::Json(now - state_->stamp)
                        : bog::runtime::Json(nullptr)},
                {"estimator_status",
                 forwarded ? bog::runtime::Json(int(e->status))
                           : bog::runtime::Json(nullptr)},
                {"estimator_status_name",
                 forwarded ? bog::runtime::Json(estimator_name(int(e->status)))
                           : bog::runtime::Json(nullptr)},
                {"estimate_forwarded", forwarded},
                {"observation_stamp", (forwarded && e->stamp > 0)
                                          ? bog::runtime::Json(e->stamp)
                                          : bog::runtime::Json(nullptr)},
                {"los_valid", forwarded && e->los_valid},
                {"rate_valid", forwarded && e->rate_valid},
                {"velocity_valid", forwarded && e->velocity_valid},
                {"armed", armed_},
                {"offboard", offboard_},
                {"mode", mode_name()},
                {"heartbeat_age_ns",
                 hb_ < 0 ? bog::runtime::Json(nullptr)
                         : bog::runtime::Json(now - hb_)},
                {"sync_valid", onboard_sync_valid(&sync, now)},
                {"sync_offset_ns", have_offset ? bog::runtime::Json(offset)
                                               : bog::runtime::Json(nullptr)},
                {"odometry_age_ns",
                 state_ ? bog::runtime::Json(now - state_->stamp)
                        : bog::runtime::Json(nullptr)},
                {"odometry_reason", odometry_reason_.empty()
                                        ? bog::runtime::Json(nullptr)
                                        : bog::runtime::Json(odometry_reason_)},
                {"target_lost",
                 forwarded && e->status == bog::TARGET_LOST},
                {"observation_age_ns",
                 last_observation_ ? bog::runtime::Json(now - last_observation_)
                                   : bog::runtime::Json(nullptr)},
                {"has_latest", latest_.has_value()},
                {"priming", priming},
                {"output_interface",
                 o && o->interface != bog::Interface::none
                       ? bog::runtime::Json(o->interface == bog::Interface::position
                                            ? "position"
                                            : "attitude")
                   : bog::runtime::Json(nullptr)},
                {"output_stamp_ns",
                 o ? bog::runtime::Json(o->stamp) : bog::runtime::Json(nullptr)},
                {"cycle_period_ns",
                 period_ns >= 0 ? bog::runtime::Json(period_ns)
                                : bog::runtime::Json(nullptr)},
                {"late_cycles", late_cycles_},
                {"last_take_block",
                 last_take_block_.empty() ? bog::runtime::Json(nullptr)
                                          : bog::runtime::Json(last_take_block_)},
                {"log_dropped", log_.dropped.load()}};
            if (latest_tx_)
                j["tx_id"] = latest_tx_;
            log_.put(j);
        }

      public:
        static constexpr bog::Time period = 20000000;
        static constexpr bog::Time sitl_future_odometry_limit = 2000000;
        onboard_control_hooks hooks{};
        bog::runtime::Json summary() const {
            return {{"encoded_total", encoded_total_},
                    {"serial_total", serial_total_},
                    {"sent_total", sent_total_},
                    {"priming_total", priming_total_},
                    {"cycle_id", cycle_id_},
                    {"tx_id", tx_id_},
                    {"control_tx_frames", serial_total_},
                    {"serial_tx_frames", link_.serial_tx_frames},
                    {"write_errors", link_.write_errors},
                    {"partial_writes", link_.partial_writes},
                    {"eagain", link_.eagain},
                    {"deadline_misses", link_.deadline_misses},
                    {"polls", link_.polls}};
        }
        void link(const std::string &device, const std::string &baud) {
            device_ = device;
            baud_ = baud;
        }
        // 构造共享核心对象，再注册 C 回调。回调通过 context 找回当前控制对象。
        BoardControl(bog::GuidanceConfig c, double alpha, double beta,
                     bool enabled, ControlLog &log, bool sitl_skip_future_odometry = false,
                     bool sitl_resume_prearm_sync = false)
            : config_(board_config(c)), guidance_(config_),
              estimator_(c.camera_tilt, alpha, beta), log_(log),
              sitl_skip_future_odometry_(sitl_skip_future_odometry),
              sitl_resume_prearm_sync_(sitl_resume_prearm_sync),
              enabled_(enabled) {
            hooks.context = this;
            hooks.input_fd = -1;
            hooks.event = [](const char *line, void *p) {
                static_cast<BoardControl *>(p)->log_.put(
                    {{"type", "transport_event"}, {"event", line}});
            };
            hooks.frame = [](const mavlink_message_t *m, int64_t now, void *p) {
                static_cast<BoardControl *>(p)->frame(*m, now);
            };
            hooks.cycle = [](const onboard_timesync *s, int64_t now, int fresh,
                             void *p) {
                try {
                    auto &c = *static_cast<BoardControl *>(p);
                    if (control_rearm_requested) {
                        control_rearm_requested = 0;
                        c.request_rearm();
                    }
                    c.cycle(*s, now, fresh);
                    return 0;
                } catch (...) {
                    static_cast<BoardControl *>(p)->fault(
                        "control cycle exception");
                    return 1;
                }
            };
            hooks.take = [](int64_t now, unsigned sys, uint8_t *out,
                            int64_t *until, void *p) {
                try {
                    return static_cast<BoardControl *>(p)->take(now, sys, out,
                                                                *until);
                } catch (...) {
                    static_cast<BoardControl *>(p)->fault(
                        "control encoding exception");
                    return -1;
                }
            };
            hooks.valid_packet = [](int64_t now, void *p) {
                auto &c = *static_cast<BoardControl *>(p);
                return int(c.inflight_ &&
                           c.inflight_generation_ == c.generation_ &&
                           !c.latched_ && c.state_ && now >= c.state_->stamp &&
                           now - c.state_->stamp <= bog::age);
            };
            hooks.sent = [](int64_t now, void *p) {
                static_cast<BoardControl *>(p)->sent(now);
            };
            hooks.fault = [](const char *r, void *p) {
                static_cast<BoardControl *>(p)->fault(r);
            };
            hooks.tx_result = [](const onboard_tx_result *r, void *p) {
                static_cast<BoardControl *>(p)->tx_result(*r);
            };
            hooks.link_stats = [](const onboard_link_stats *s, void *p) {
                static_cast<BoardControl *>(p)->link_stats(*s);
            };
        }
        // 将视觉 UDP 的文件描述符注册到串口事件循环。
        void attach_vision(const VisionConfig &config, const std::string &run) {
            vision_ = std::make_unique<VisionUdp>(config, run);
            hooks.input_fd = vision_->fd();
            hooks.input = [](void *p) {
                auto &c = *static_cast<BoardControl *>(p);
                try {
                    c.vision_->drain([&](const VisionResult &r,
                                         bog::runtime::Json &j) {
                        if (r.observation) {
                            // 这里只记录到包时能否插值。估计器会保留观测，
                            // 等后续 ODOMETRY 到齐再尝试匹配。
                            auto m = c.match_states_.at(
                                r.observation->stamp,
                                r.observation->receive_stamp);
                            bog::runtime::Json diagnostic = {
                                {"type", "observation_match"},
                                {"phase", "udp_receive"},
                                {"frame_id", r.frame.frame_id},
                                {"target_valid", r.frame.target()},
                                {"observation_ns", r.observation->stamp},
                                {"received_ns", r.observation->receive_stamp},
                                {"approximate", r.frame.approximate()},
                                {"matched", bool(m)}};
                            if (m)
                                diagnostic.update({{"left_ns", m->left},
                                                   {"right_ns", m->right},
                                                   {"fraction", m->fraction},
                                                   {"epoch", m->state.epoch},
                                                   {"q",
                                                    {m->state.attitude.w(),
                                                     m->state.attitude.x(),
                                                     m->state.attitude.y(),
                                                     m->state.attitude.z()}},
                                                   {"position",
                                                    {m->state.position.x(),
                                                     m->state.position.y(),
                                                     m->state.position.z()}},
                                                   {"velocity",
                                                    {m->state.velocity.x(),
                                                     m->state.velocity.y(),
                                                     m->state.velocity.z()}}});
                            else
                                diagnostic["reason"] = "no_valid_bracket";
                            c.log_.put(diagnostic);
                            c.observe(*r.observation);
                            j["forwarded"] = true;
                            j["alpha_rad"] = r.observation->alpha;
                            j["beta_rad"] = r.observation->beta;
                        }
                        c.log_.put(j);
                    });
                    return 0;
                } catch (...) {
                    return 1;
                }
            };
        }
        // 故障清理旧观测和待发候选。已有发送或已解锁 Offboard 时锁存，等待显式恢复流程。
        void fault(const std::string &reason, bool latch_on_fault = true) {
            if (inflight_) {
                if (reason == "runtime stopping")
                    inflight_stopping_ |= inflight_generation_ == generation_ && !latched_;
                else
                    inflight_stopping_ = false;
            }
            if (latch_on_fault && (sent_any_ || (armed_ && offboard_))) {
                if (!latched_)
                    rearm_requested_ = false;
                latched_ = true;
                fault_hb_ = hb_;
            }
            if (latest_) {
                log_.put({{"type", "control_candidate"},
                          {"tx_id", latest_tx_},
                          {"cycle_id", latest_cycle_},
                          {"now_ns", last_now_},
                          {"disposition", "fault_cleared"},
                          {"reason", reason}});
                latest_tx_ = 0;
            }
            match_states_.samples.clear();
            state_.reset();
            latest_.reset();
            first_sent_.reset();
            last_sent_.reset();
            ++generation_;
            if (reason_ != reason) {
                guidance_.invalidate(reason);
                estimator_.reset(reason);
                state_.reset();
                log_.put({{"type", "control_fault"},
                          {"reason", reason},
                          {"latched", latched_},
                          {"now_ns", last_now_},
                          {"cycle_id", cycle_id_}});
                reason_ = reason;
            }
        }
        bool sitl_prearm() const {
            return sitl_resume_prearm_sync_ && !armed_ && !offboard_;
        }
        void sync_fault() {
            const bool recover = sitl_prearm();
            if (recover)
                epoch_.reset(); // Wait for odometry mapped by the recovered clock.
            fault("sync invalid", !recover);
        }
        void request_rearm() { rearm_requested_ = true; }
        // 从已识别的 PX4 心跳更新解锁和 Offboard 状态。
        void frame(const mavlink_message_t &m, bog::Time now) {
            if (m.msgid != MAVLINK_MSG_ID_HEARTBEAT || m.compid != 1)
                return;
            mavlink_heartbeat_t h{};
            mavlink_msg_heartbeat_decode(&m, &h);
            if (h.autopilot != MAV_AUTOPILOT_PX4)
                return;
            if (!system_)
                system_ = m.sysid;
            if (m.sysid != system_)
                return;
            hb_ = now;
            armed_ = h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED;
            offboard_ = (h.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) &&
                        ((h.custom_mode >> 16) & 255) == 6;
            // 解除锁存要求运行中收到恢复请求，并观察到故障之后的新鲜非 Offboard 心跳。
            if (latched_ && rearm_requested_ && !offboard_ && hb_ > fault_hb_) {
                rearm_requested_ = false;
                latched_ = false;
                sent_any_ = false;
                guidance_ = bog::Guidance(config_);
                estimator_.reset("manual Offboard exit observed");
                if (vision_)
                    vision_->reset();
                if (latest_) {
                    log_.put({{"type", "control_candidate"},
                              {"tx_id", latest_tx_},
                              {"cycle_id", latest_cycle_},
                              {"now_ns", now},
                              {"disposition", "reset"}});
                    latest_tx_ = 0;
                }
                latest_.reset();
                state_.reset();
                ++generation_;
                reason_.clear();
            }
            // Heartbeats arrive at 50 Hz; the mode record only changes at
            // transitions, so keep one row per change plus a one-second beat.
            if (armed_ != logged_armed_ || offboard_ != logged_offboard_ ||
                now - flight_mode_report_ >= 1000000000LL) {
                log_.put({{"type", "flight_mode"},
                          {"received_ns", now},
                          {"armed", armed_},
                          {"offboard", offboard_}});
                flight_mode_report_ = now;
                logged_armed_ = armed_;
                logged_offboard_ = offboard_;
            }
        }
        // 接收经过 TIMESYNC 映射的 ODOMETRY。通过检查后，把采样时刻、
        // 姿态、位置和速度写入共享估计器与制导核心。
        void sample(const onboard_timesync &sync, const onboard_odometry *o,
                    bog::Time now, const char *reason) {
            if (!o)
                return;
            last_now_ = now;
            odometry_reason_ = reason ? reason : "";
            int64_t offset = 0;
            const bool sync_valid = onboard_sync_offset(&sync, now, &offset);
            int64_t candidate = 0;
            const bool has_candidate =
                onboard_sync_map(&sync, o->value.time_usec, now, &candidate);
            const bool transient_future_skipped =
                sitl_skip_future_odometry_ && !latched_ && !o->mapped && reason &&
                std::strcmp(reason, "future_sample") == 0 && has_candidate &&
                candidate > now && candidate - now <= sitl_future_odometry_limit &&
                state_ && state_->epoch == o->epoch && now >= state_->stamp &&
                now - state_->stamp <= bog::age;
            log_.put(
                {{"type", "odometry"},
                 {"received_ns", now},
                 {"sequence", o->sequence},
                 {"sample_us_px4", o->value.time_usec},
                 {"sync_offset_ns", sync_valid ? bog::runtime::Json(offset)
                                               : bog::runtime::Json(nullptr)},
                 {"mapped_candidate_ns", has_candidate ? bog::runtime::Json(candidate)
                                                       : bog::runtime::Json(nullptr)},
                 {"candidate_age_ns", has_candidate ? bog::runtime::Json(now - candidate)
                                                    : bog::runtime::Json(nullptr)},
                 {"transient_future_skipped", transient_future_skipped},
                 {"sample_ns", o->mapped ? bog::runtime::Json(o->sample_ns)
                                         : bog::runtime::Json(nullptr)},
                 {"reason", reason ? reason : ""},
                 {"epoch", o->epoch},
                 {"quality", o->value.quality},
                 {"reset_counter", o->value.reset_counter},
                 {"sync_valid", bool(onboard_sync_valid(&sync, now))},
                 {"q",
                  {o->value.q[0], o->value.q[1], o->value.q[2], o->value.q[3]}},
                 {"position", {o->value.x, o->value.y, o->value.z}},
                 {"velocity", {o->value.vx, o->value.vy, o->value.vz}}});
            if (!onboard_sync_valid(&sync, now)) {
                sync_fault();
                return;
            }
            if (epoch_ && *epoch_ != o->epoch)
                fault("odometry continuity changed");
            if (!o->mapped) {
                // 重复或倒退的单个样本被跳过，已有状态的年龄继续增长。
                // SITL 小幅超前帧同样跳过，状态时效检查仍负责持续异常时停发。
                if (!transient_future_skipped &&
                    (!reason || std::strcmp(reason, "nonadvancing_sample") != 0))
                    fault(reason ? reason : "unmapped odometry");
                return;
            }
            epoch_ = o->epoch;
            const auto &v = o->value;
            bog::OdometryState s{o->sample_ns,
                                 {v.q[0], v.q[1], v.q[2], v.q[3]},
                                 {v.x, v.y, v.z},
                                 {v.vx, v.vy, v.vz},
                                 o->epoch};
            state_ = s;
            match_states_.add(s);
            guidance_.odometry(s);
            estimator_.odometry(s);
        }
        // 观测角度用弧度，采集和接收时刻都用运行主机的单调时钟（纳秒）。
        void observe(const bog::Observation &o) {
            if (o.run_id.empty() || o.stamp < 0 || o.receive_stamp < o.stamp)
                throw std::invalid_argument("observation time/run contract");
            has_observation_ = true;
            last_observation_ = o.receive_stamp;
            estimator_.observe(o);
        }
        // 按单调时间每 20 ms 调度。先检查心跳、同步和状态时效，
        // 再更新 LOS 估计并推进共享制导状态机。
        void cycle(const onboard_timesync &sync, bog::Time now, bool fresh) {
            if (now < hooks.next_tick_ns)
                return;
            if (!hooks.next_tick_ns)
                hooks.next_tick_ns = now;
            unsigned skipped =
                static_cast<unsigned>((now - hooks.next_tick_ns) / period);
            hooks.next_tick_ns +=
                (static_cast<bog::Time>(skipped) + 1) * period;
            ++cycle_id_;
            last_now_ = now;
            const bog::Time period_ns =
                last_period_stamp_ ? now - last_period_stamp_ : -1;
            if (period_ns > period * 3 / 2)
                ++late_cycles_;
            last_period_stamp_ = now;
            if (last_cycle_ &&
                (now < last_cycle_ || now - last_cycle_ > bog::age))
                fault("control scheduling gap");
            last_cycle_ = now;
            if (vision_ && now - vision_report_ >= 1000000000LL) {
                log_.put(vision_->summary(now));
                vision_report_ = now;
            }
            // Permission is a session-level precondition: every blocked cycle
            // reports tx_disabled while the original transport/estimator state
            // stays visible in the other fields.
            const auto block = [this](const char *why) -> const char * {
                return enabled_ ? why : "tx_disabled";
            };
            if (log_.failed) {
                fault("control log write failed");
                decision(sync, now, "log_write_failed", skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            if (!fresh || hb_ < 0 || now - hb_ > 1200000000LL) {
                fault("heartbeat stale");
                decision(sync, now, block("heartbeat_stale"), skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            if (!onboard_sync_valid(&sync, now)) {
                sync_fault();
                decision(sync, now, block("sync_invalid"), skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            if (!state_ || state_->stamp > now ||
                now - state_->stamp > bog::age) {
                fault("odometry stale", !sitl_prearm() || epoch_.has_value());
                decision(sync, now, block("odometry_stale"), skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            if (latched_) {
                decision(sync, now, block("fault_latched"), skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            reason_.clear();
            guidance_.mode({hb_, armed_, offboard_});
            // This is local enablement, not an assertion of PX4's user
            // intention.
            guidance_.intention(now, enabled_ || offboard_);
            // 先更新估计，再把估计结果交给制导核心。两次计算使用本周期同一单调时刻。
            auto estimate = estimator_.tick(now);
            const bool estimate_forwarded = has_observation_;
            if (estimate_forwarded)
                guidance_.estimate(estimate);
            auto output = guidance_.tick(now);
            if (!ready_ && output.state != "fault") {
                ready_ = true;
                log_.put({{"type", "control_ready"},
                          {"now_ns", now},
                          {"cycle_id", cycle_id_},
                          {"mode", mode_name()}});
            }
            // DDS has OffboardControlMode; MAVLink needs a real setpoint stream
            // before engagement. Send only a valid core preview, with explicit
            // TX permission, and do not acknowledge that preview as tracking
            // execution.
            // MAVLink 预热发送的是可用设定值。接管前的预热与接管后的控制分别记录。
            const bool prime = priming(output);
            const bool produce = output.send || prime;
            if (inflight_ && inflight_generation_ == generation_ &&
                (!produce || output.interface != inflight_->interface ||
                 output.engaged != inflight_->engaged))
                ++generation_;
            if (produce) {
                if (latest_) {
                    log_.put({{"type", "control_candidate"},
                              {"tx_id", latest_tx_},
                              {"cycle_id", latest_cycle_},
                              {"now_ns", now},
                              {"disposition", "overwritten"}});
                }
                ++tx_id_;
                latest_tx_ = tx_id_;
                latest_cycle_ = cycle_id_;
                latest_ = output;
            } else {
                if (latest_) {
                    log_.put({{"type", "control_candidate"},
                              {"tx_id", latest_tx_},
                              {"cycle_id", latest_cycle_},
                              {"now_ns", now},
                              {"disposition", "cleared_no_output"}});
                    latest_tx_ = 0;
                }
                latest_.reset();
            }
            const char *why;
            if (!enabled_)
                why = "tx_disabled";
            else if (output.state == "fault")
                why = "core_fault";
            else if (produce)
                why = nullptr;
            else if (!estimate_forwarded)
                why = "no_observation";
            else if (estimate.status == bog::WAITING_ATTITUDE ||
                     estimate.status == bog::WAITING_RATE)
                why = "estimator_waiting";
            else if (estimate.status == bog::TARGET_LOST ||
                     !estimate.los_valid)
                why = "target_lost";
            else if (output.state == "holding" ||
                     output.state == "holding_last_command")
                why = "holding";
            else
                why = "no_output";
            decision(sync, now, why, skipped, &output, &estimate,
                     estimate_forwarded, prime, period_ns);
            if (output.state == "fault") {
                fault(output.reason);
                return;
            }
        }
        // 串口可接收下一帧时取走最新候选，核对许可、目标系统和时效后编码。
        int take(bog::Time now, unsigned sys, uint8_t *out, int64_t &until) {
            last_take_block_.clear();
            if (!enabled_) {
                last_take_block_ = "tx_disabled";
                return 0;
            }
            if (latched_) {
                last_take_block_ = "fault_latched";
                return 0;
            }
            if (!latest_)
                return 0;
            if (!sys) {
                last_take_block_ = "no_target_system";
                return 0;
            }
            if (sys != system_) {
                // The candidate stays queued; its later disposition closes it.
                last_take_block_ = "system_mismatch";
                return 0;
            }
            auto o = *latest_;
            const auto tx = latest_tx_;
            latest_.reset();
            latest_tx_ = 0;
            const auto disposition = [&](const char *reason) {
                log_.put({{"type", "control_candidate"},
                          {"tx_id", tx},
                          {"cycle_id", latest_cycle_},
                          {"now_ns", now},
                          {"disposition", reason}});
            };
            if (now < o.stamp || now - o.stamp >= bog::age) {
                disposition("expired");
                fault("queued control expired");
                return 0;
            }
            std::vector<uint8_t> bytes;
            try {
                ControlCodec codec(sys);
                until = o.stamp + bog::age;
                if (o.interface == bog::Interface::position) {
                    bytes = codec.position(
                        now, until,
                        {o.position.x(), o.position.y(), o.position.z()},
                        o.heading);
                } else if (o.interface == bog::Interface::attitude && o.attitude) {
                    auto q = o.attitude->quaternion;
                    bytes = codec.attitude(now, until, {q.w(), q.x(), q.y(), q.z()},
                                           o.attitude->thrust);
                } else {
                    disposition("encoding_error");
                    return 0;
                }
            } catch (...) {
                disposition("encoding_error");
                throw;
            }
            ++encoded_total_;
            bog::runtime::Json encoded = {
                {"type", "control_encoded"},
                {"tx_id", tx},
                {"cycle_id", latest_cycle_},
                {"stamp_ns", now},
                {"control_stamp_ns", o.stamp},
                {"target_system", sys},
                {"msgid", o.interface == bog::Interface::position ? 84 : 82},
                {"interface", o.interface == bog::Interface::position
                                  ? "position"
                                  : "attitude"},
                {"position", {o.position.x(), o.position.y(), o.position.z()}},
                {"yaw", o.heading},
                {"type_mask",
                 o.interface == bog::Interface::position ? 2552 : 7}};
            if (o.interface == bog::Interface::position)
                encoded["coordinate_frame"] = 1; // 82 has no such field
            else if (o.attitude) {
                const auto &q = o.attitude->quaternion;
                encoded["attitude"] = {q.w(), q.x(), q.y(), q.z()};
                encoded["thrust"] = o.attitude->thrust;
            }
            log_.put(encoded);
            std::copy(bytes.begin(), bytes.end(), out);
            inflight_ = o;
            inflight_tx_ = tx;
            inflight_cycle_ = latest_cycle_;
            inflight_generation_ = generation_;
            inflight_stopping_ = false;
            take_stamp_ = now;
            post_write_.clear();
            return static_cast<int>(bytes.size());
        }
        void sent(bog::Time now) {
            // 操作系统串口接口接收整帧后才回调。先记本地写出，
            // 再核对时效、输出代次和锁存状态。PX4 采用需另查飞控侧证据。
            ++serial_total_;
            if (!inflight_) {
                post_write_.clear();
                return;
            }
            const auto o = *inflight_;
            write_output_ = o;
            write_tx_ = inflight_tx_;
            write_cycle_ = inflight_cycle_;
            write_take_stamp_ = take_stamp_;
            inflight_.reset();
            inflight_tx_ = 0;
            if (inflight_stopping_) {
                post_write_ = "rejected_stopping";
                return;
            }
            if (inflight_generation_ != generation_) {
                post_write_ = "generation_mismatch";
                return;
            }
            if (latched_) {
                post_write_ = "rejected_latched";
                return;
            }
            if (now < o.stamp || now - o.stamp >= bog::age) {
                post_write_ = "rejected_expired";
                fault("sent control expired");
                return;
            }
            post_write_ = "accepted";
            if (o.engaged && o.send)
                guidance_.published(o);
            ++sent_total_;
            if (!o.engaged)
                ++priming_total_;
            sent_any_ = true;
            if (!last_sent_ || now - *last_sent_ > bog::age)
                first_sent_ = now;
            last_sent_ = now;
            // 记录本地连续发送窗口。人工接管提示依据这个窗口，飞控模式仍由心跳确认。
            log_.put({{"type", "control_sent"},
                      {"tx_id", write_tx_},
                      {"cycle_id", write_cycle_},
                      {"sent_ns", now},
                      {"control_stamp_ns", o.stamp},
                      {"interface", o.interface == bog::Interface::position
                                        ? "position"
                                        : "attitude"},
                      {"priming_only", !o.engaged},
                      {"ready_for_manual_offboard",
                       first_sent_ && now - *first_sent_ > 1000000000LL}});
        }
        static std::string hex(const unsigned char *data, int len) {
            static const char digits[] = "0123456789abcdef";
            std::string out;
            if (!data || len <= 0)
                return out;
            out.reserve(static_cast<std::size_t>(len) * 2);
            for (int i = 0; i < len; ++i) {
                out.push_back(digits[data[i] >> 4]);
                out.push_back(digits[data[i] & 15]);
            }
            return out;
        }
        // Terminal state of one candidate that reached the serial write path.
        // 关联最终串口终态与候选编号，区分完整、部分、失败或取消，供离线核对。
        void tx_result(const onboard_tx_result &r) {
            const bool framing_error = r.reason && !std::strcmp(r.reason, "framing_error");
            if (framing_error) {
                log_.put({{"type", "control_candidate"},
                          {"tx_id", inflight_tx_},
                          {"cycle_id", inflight_cycle_},
                          {"now_ns", r.now_ns},
                          {"disposition", "framing_error"}});
                inflight_.reset();
                inflight_tx_ = 0;
                post_write_.clear();
                return;
            }
            const bool have_inflight = inflight_.has_value();
            const auto o = have_inflight ? *inflight_ : write_output_;
            const auto tx = have_inflight ? inflight_tx_ : write_tx_;
            const auto cycle = have_inflight ? inflight_cycle_ : write_cycle_;
            const auto took = have_inflight ? take_stamp_ : write_take_stamp_;
            const bool ok = r.outcome == ONBOARD_TX_COMPLETE;
            const char *result = r.outcome == ONBOARD_TX_COMPLETE
                                     ? "complete"
                                 : r.outcome == ONBOARD_TX_PARTIAL
                                     ? "partial"
                                 : r.outcome == ONBOARD_TX_ERROR ? "error"
                                                                 : "cancelled";
            bog::runtime::Json j = {
                {"type", "control_write"},
                {"tx_id", tx},
                {"cycle_id", cycle},
                {"now_ns", r.now_ns},
                {"result", result},
                {"reason", r.reason ? r.reason : ""},
                {"bytes_accepted", r.bytes >= 0 ? bog::runtime::Json(r.bytes)
                                                : bog::runtime::Json(nullptr)},
                {"err", r.err > 0 ? bog::runtime::Json(r.err)
                                  : bog::runtime::Json(nullptr)},
                {"msgid", r.msgid > 0 ? bog::runtime::Json(r.msgid)
                                      : bog::runtime::Json(nullptr)},
                {"frame_bytes", r.frame_bytes > 0
                                    ? bog::runtime::Json(r.frame_bytes)
                                    : bog::runtime::Json(nullptr)},
                {"payload_hex", r.payload && r.payload_len > 0
                                    ? bog::runtime::Json(hex(r.payload, r.payload_len))
                                    : bog::runtime::Json(nullptr)},
                {"post_write", ok && !post_write_.empty()
                                   ? bog::runtime::Json(post_write_)
                                   : bog::runtime::Json(nullptr)},
                {"latency_take_ns",
                 ok ? bog::runtime::Json(r.now_ns - took)
                    : bog::runtime::Json(nullptr)},
                {"latency_stamp_ns",
                 ok && o ? bog::runtime::Json(r.now_ns - o->stamp)
                         : bog::runtime::Json(nullptr)}};
            if (o) {
                j["interface"] = o->interface == bog::Interface::position
                                     ? "position"
                                     : "attitude";
                if (o->interface == bog::Interface::position) {
                    j["position"] = {o->position.x(), o->position.y(),
                                     o->position.z()};
                    j["yaw"] = o->heading;
                    // 84 carries an explicit coordinate frame; 82 does not.
                    j["coordinate_frame"] = 1;
                    j["type_mask"] = 2552;
                } else if (o->attitude) {
                    const auto &q = o->attitude->quaternion;
                    j["attitude"] = {q.w(), q.x(), q.y(), q.z()};
                    j["thrust"] = o->attitude->thrust;
                    j["type_mask"] = 7;
                }
            }
            log_.put(j);
            if (have_inflight) {
                inflight_.reset();
                inflight_tx_ = 0;
            }
            write_output_.reset();
            write_tx_ = 0;
            write_cycle_ = 0;
            post_write_.clear();
        }
        // 汇总整个串口的发送量与控制帧计数，并单独统计写入错误、部分写入和超时。
        void link_stats(const onboard_link_stats &s) {
            link_ = s;
            log_.put({{"type", "control_transport"},
                      {"now_ns", last_now_},
                      {"device", device_},
                      {"baud", baud_},
                      {"control_tx_frames", serial_total_},
                      {"serial_tx_frames", s.serial_tx_frames},
                      {"write_errors", s.write_errors},
                      {"partial_writes", s.partial_writes},
                      {"eagain", s.eagain},
                      {"deadline_misses", s.deadline_misses},
                      {"polls", s.polls}});
        }
        // The serial owner closes framed packets before returning. If a new
        // exit path omits that callback, record the missing result explicitly.
        // 最后清理仍留在内存的候选；若缺少应有的传输回调，日志显式标记。
        void close_pending() {
            if (latest_) {
                log_.put({{"type", "control_candidate"},
                          {"tx_id", latest_tx_},
                          {"cycle_id", latest_cycle_},
                          {"now_ns", last_now_},
                          {"disposition", "fault_cleared"},
                          {"reason", "runtime stopping"}});
                latest_tx_ = 0;
                latest_.reset();
            }
            if (inflight_) {
                onboard_tx_result missing{};
                missing.now_ns = last_now_;
                missing.outcome = ONBOARD_TX_CANCELLED;
                missing.reason = "missing_transport_result";
                missing.bytes = -1;
                tx_result(missing);
            }
        }
    };

    inline volatile std::sig_atomic_t vision_running = 1;
    inline void stop_vision(int) { vision_running = 0; }
    // 独立视觉诊断入口，共用 UDP 解码和日志。跟踪控制请从下面的 control_main() 进入。
    inline int vision_main(int argc, char **argv) {
        // vision seconds NEW_SESSION [--vision-config file]
        if (argc != 4 && argc != 6)
            throw std::invalid_argument(
                "vision seconds NEW_SESSION [--vision-config file]");
        std::string duration = argv[2];
        size_t used = 0;
        int seconds = std::stoi(duration, &used);
        if (used != duration.size() || seconds < 1 || seconds > 3600)
            throw std::invalid_argument(
                "vision duration must be 1..3600 seconds");
        VisionConfig config;
        if (argc == 6) {
            if (std::string(argv[4]) != "--vision-config")
                throw std::invalid_argument("expected --vision-config");
            config = read_vision_config(argv[5]);
        }
        VisionUdp udp(
            config,
            "vision-diagnostic"); // Exclusive bind before creating logs.
        if (!std::filesystem::create_directory(argv[3]))
            throw std::invalid_argument("new session directory required");
        const auto path = std::filesystem::path(argv[3]);
        {
            std::ofstream f(path / "vision.resolved.json");
            f << config.json().dump(2) << '\n';
            f.flush();
            if (!f)
                throw std::runtime_error("cannot save vision config");
        }
        ControlLog log(path / "vision.jsonl");
        vision_running = 1;
        auto sigint = std::signal(SIGINT, stop_vision);
        auto sigterm = std::signal(SIGTERM, stop_vision);
        const auto start = onboard_now_ns();
        auto report = start;
        int result = 0;
        std::cout << "Listening exclusively on UDP 127.0.0.1:" << config.port
                  << "; diagnostic only; no flight serial opened" << std::endl;
        try {
            while (vision_running && onboard_now_ns() - start <
                                         bog::Time(seconds) * 1000000000LL) {
                pollfd p{udp.fd(), POLLIN, 0};
                int ready = poll(&p, 1, 20);
                if (ready < 0 && errno != EINTR)
                    throw std::runtime_error("vision poll failed");
                if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
                    throw std::runtime_error("vision socket failed");
                if (p.revents & POLLIN)
                    udp.drain([&](const VisionResult &, bog::runtime::Json &j) {
                        log.put(j);
                    });
                auto now = onboard_now_ns();
                if (now - report >= 1000000000LL) {
                    auto j = udp.summary(now);
                    log.put(j);
                    std::cout << j.dump() << std::endl;
                    report = now;
                }
                if (log.failed)
                    throw std::runtime_error("vision log failed");
            }
        } catch (const std::exception &e) {
            log.put({{"type", "vision_error"}, {"reason", e.what()}});
            result = 1;
        }
        log.put(udp.summary(onboard_now_ns()));
        log.finish(result, "vision_stop");
        std::signal(SIGINT, sigint);
        std::signal(SIGTERM, sigterm);
        return log.failed ? 1 : result;
    }

    // 按顺序读取控制和通信参数、保存配置快照、注册回调、进入串口循环。
    inline int control_main(int argc, char **argv) {
        // control resolved.json device seconds baud NEW_SESSION [options]
        if (argc >= 3 && std::string(argv[2]) == "--help") {
            std::cout
                << "control config device seconds baud NEW_SESSION [options]\n"
                << "  Opens the serial port; arming and Offboard stay manual.\n"
                << "  Serial open, send permission and per-cycle send conditions\n"
                << "  are independent states; control.jsonl records the decision.\n"
                << "  --enable-control-tx   grant control setpoint permission\n"
                << "  --vision-config PATH  attach hezi UDP input\n"
                << "  Time options: --odometry-hz=100 --strict-timesync-address "
                   "--legacy-timesync\n"
                << "Sending requires --enable-control-tx.\n";
            return 0;
        }
        if (argc < 7)
            throw std::invalid_argument("control requires config device "
                                        "seconds baud session [options]");
        bool enabled = false;
        std::optional<VisionConfig> vision_config;
        std::vector<char *> arguments{argv[0]};
        // control 复用 time-telemetry 的串口循环，通过回调接入制导。
        char mode[] = "time-telemetry";
        arguments.push_back(mode);
        for (int i = 3; i <= 6; ++i)
            arguments.push_back(argv[i]);
        bool strict_timesync_address = false;
        for (int i = 7; i < argc; ++i) {
            if (std::string(argv[i]) == "--enable-control-tx")
                enabled = true;
            else if (std::string(argv[i]) == "--vision-config") {
                if (++i >= argc || vision_config)
                    throw std::invalid_argument(
                        "--vision-config requires one path");
                vision_config = read_vision_config(argv[i]);
            } else if (std::string(argv[i]) != "--sample-verified") {
                arguments.push_back(argv[i]);
                if (std::string(argv[i]) == "--strict-timesync-address")
                    strict_timesync_address = true;
            }
        }
        std::ifstream input(argv[2]);
        bog::runtime::Json j;
        if (!input || !(input >> j))
            throw std::invalid_argument("cannot read resolved config");
        auto c = bog::runtime::config(j);
        const bool ignored_hold = j["guidance"].erase("allow_unobserved_hold") != 0;
        if (ignored_hold)
            std::cerr << "deprecated guidance.allow_unobserved_hold ignored\n";
        const auto alpha =
            bog::runtime::number(j.at("los_estimator").at("alpha"));
        const auto beta =
            bog::runtime::number(j.at("los_estimator").at("beta"));
        // 先校验配置，再创建会话目录和打开串口。
        if (c.truth)
            throw std::invalid_argument("control config truth must be false");
        bog::LosEstimator validate(c.camera_tilt, alpha, beta);
        if (!std::filesystem::create_directory(argv[6]))
            throw std::invalid_argument("new session directory required");
        const auto path = std::filesystem::path(argv[6]);
        const char *sitl_skip = std::getenv("BOG_SITL_SKIP_FUTURE_ODOMETRY");
        const bool sitl_skip_future_odometry = sitl_skip && std::strcmp(sitl_skip, "1") == 0;
        const char *sitl_resume = std::getenv("BOG_SITL_RESUME_PREARM_SYNC");
        const bool sitl_resume_prearm_sync = sitl_resume && std::strcmp(sitl_resume, "1") == 0;
        j["board_runtime"] = {
            {"log_version", 2},
            {"control_hz", 50},
            {"enable_control_tx", enabled},
            {"device", argv[3]},
            {"baud", argv[5]},
            {"ignored_legacy_hold_option", ignored_hold},
            {"sample_time_source", "ODOMETRY.time_usec"},
            {"sitl_future_odometry_skip_limit_ns",
             sitl_skip_future_odometry ? BoardControl::sitl_future_odometry_limit : 0},
            {"sitl_resume_prearm_sync", sitl_resume_prearm_sync},
            {"px4_firmware_revision",
             std::getenv("PX4_FIRMWARE_REVISION") ?
                 std::getenv("PX4_FIRMWARE_REVISION") : "unknown"},
            {"strict_timesync_address", strict_timesync_address}};
        j["board_runtime"]["argv"] = bog::runtime::Json::array();
        for (int i = 1; i < argc; ++i)
            j["board_runtime"]["argv"].push_back(argv[i]);
#ifdef ONBOARD_BUILD_REVISION
        j["board_runtime"]["build_revision"] = ONBOARD_BUILD_REVISION;
#endif
        if (vision_config)
            j["board_runtime"]["vision"] = vision_config->json();
        {
            std::ofstream snapshot(path / "control.resolved.json");
            snapshot << j.dump(2) << '\n';
            snapshot.flush();
            if (!snapshot)
                throw std::runtime_error("cannot save resolved config");
        }
        ControlLog log(path / "control.jsonl");
        BoardControl controller(c, alpha, beta, enabled, log, sitl_skip_future_odometry,
                                   sitl_resume_prearm_sync);
        controller.link(argv[3], argv[5]);
        if (vision_config)
            controller.attach_vision(*vision_config, path.filename().string());
        // 注册 C 通信层回调，由事件循环驱动视觉、里程计和控制。
        onboard_control = &controller.hooks;
        onboard_sink_context = &controller;
        onboard_sink = [](const onboard_timesync *s, const onboard_odometry *o,
                          int64_t now, int, const char *reason, void *p) {
            try {
                static_cast<BoardControl *>(p)->sample(*s, o, now, reason);
                return 0;
            } catch (...) {
                static_cast<BoardControl *>(p)->fault(
                    "state adapter exception");
                return 1;
            }
        };
        arguments.push_back(nullptr);
        control_rearm_requested = 0;
        auto old_rearm = std::signal(SIGUSR1, request_control_rearm);
        const int result = onboard_mavlink_main(
            static_cast<int>(arguments.size() - 1), arguments.data());
        // 通信循环返回后，结清待发送记录，再写 control_stop 会话摘要。
        std::signal(SIGUSR1, old_rearm);
        controller.close_pending();
        onboard_control = nullptr;
        onboard_sink = nullptr;
        onboard_sink_context = nullptr;
        log.finish(result, "control_stop", controller.summary());
        return log.failed ? 1 : result;
    }
} // namespace onboard
