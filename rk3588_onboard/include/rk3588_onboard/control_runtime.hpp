#pragma once
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include "communication.h"
#include "mavlink.hpp"
#include "vision_udp.hpp"
#include <atomic>
#include <condition_variable>
#include <csignal>
#include <deque>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <thread>

namespace onboard {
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
        void put(const bog::runtime::Json &value) {
            auto line = value.dump();
            std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
            if (!lock) {
                ++dropped_contention;
                ++dropped;
                return;
            }
            if (queue_.size() >= 256) {
                ++dropped_queue_full;
                ++dropped;
                return;
            }
            queue_.push_back(std::move(line));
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

    // Single-threaded controller. observe() is an in-process extension point
    // only; visual UDP is optional and drained by the same serial event loop.
    class BoardControl {
        bog::GuidanceConfig config_;
        bog::Guidance guidance_;
        bog::LosEstimator estimator_;
        bog::StateBuffer match_states_;
        ControlLog &log_;
        bool enabled_, has_observation_ = false, latched_ = false,
                       sent_any_ = false;
        bool armed_ = false, offboard_ = false, rearm_requested_ = false;
        unsigned system_ = 0;
        bog::Time hb_ = -1, fault_hb_ = -1, last_cycle_ = 0;
        std::optional<bog::OdometryState> state_;
        std::optional<std::uint64_t> epoch_;
        std::optional<bog::ControlOutput> latest_, inflight_;
        std::uint64_t generation_ = 0, inflight_generation_ = 0;
        std::optional<bog::Time> first_sent_, last_sent_;
        std::string reason_;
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
            if (!o.engaged && o.heartbeat && o.attitude &&
                o.preview_error.empty())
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

      public:
        static constexpr bog::Time period = 20000000;
        onboard_control_hooks hooks{};
        bog::runtime::Json summary() const {
            return {{"encoded_total", encoded_total_},
                    {"serial_total", serial_total_},
                    {"sent_total", sent_total_},
                    {"priming_total", priming_total_}};
        }
        BoardControl(bog::GuidanceConfig c, double alpha, double beta,
                     bool enabled, ControlLog &log)
            : config_(board_config(c)), guidance_(config_),
              estimator_(c.camera_tilt, alpha, beta), log_(log),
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
        }
        void attach_vision(const VisionConfig &config, const std::string &run) {
            vision_ = std::make_unique<VisionUdp>(config, run);
            hooks.input_fd = vision_->fd();
            hooks.input = [](void *p) {
                auto &c = *static_cast<BoardControl *>(p);
                try {
                    c.vision_->drain([&](const VisionResult &r,
                                         bog::runtime::Json &j) {
                        if (r.observation) {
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
        void fault(const std::string &reason) {
            if (sent_any_ || (armed_ && offboard_)) {
                if (!latched_)
                    rearm_requested_ = false;
                latched_ = true;
                fault_hb_ = hb_;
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
                          {"latched", latched_}});
                reason_ = reason;
            }
        }
        void request_rearm() { rearm_requested_ = true; }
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
            if (latched_ && rearm_requested_ && !offboard_ && hb_ > fault_hb_) {
                rearm_requested_ = false;
                latched_ = false;
                sent_any_ = false;
                guidance_ = bog::Guidance(config_);
                estimator_.reset("manual Offboard exit observed");
                if (vision_)
                    vision_->reset();
                latest_.reset();
                state_.reset();
                ++generation_;
                reason_.clear();
            }
            log_.put({{"type", "flight_mode"},
                      {"received_ns", now},
                      {"armed", armed_},
                      {"offboard", offboard_}});
        }
        void sample(const onboard_timesync &sync, const onboard_odometry *o,
                    bog::Time now, const char *reason) {
            if (!o)
                return;
            log_.put(
                {{"type", "odometry"},
                 {"received_ns", now},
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
                fault("sync invalid");
                return;
            }
            if (epoch_ && *epoch_ != o->epoch)
                fault("odometry continuity changed");
            epoch_ = o->epoch;
            if (!o->mapped) {
                if (!reason || std::string(reason) != "nonadvancing_sample")
                    fault(reason ? reason : "unmapped odometry");
                return;
            }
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
        // Caller must supply RK3588 monotonic sample/receive timestamps and
        // angles.
        void observe(const bog::Observation &o) {
            if (o.run_id.empty() || o.stamp < 0 || o.receive_stamp < o.stamp)
                throw std::invalid_argument("observation time/run contract");
            has_observation_ = true;
            estimator_.observe(o);
        }
        void cycle(const onboard_timesync &sync, bog::Time now, bool fresh) {
            if (now < hooks.next_tick_ns)
                return;
            if (!hooks.next_tick_ns)
                hooks.next_tick_ns = now;
            unsigned skipped =
                static_cast<unsigned>((now - hooks.next_tick_ns) / period);
            hooks.next_tick_ns +=
                (static_cast<bog::Time>(skipped) + 1) * period;
            if (last_cycle_ &&
                (now < last_cycle_ || now - last_cycle_ > bog::age))
                fault("control scheduling gap");
            last_cycle_ = now;
            if (vision_ && now - vision_report_ >= 1000000000LL) {
                log_.put(vision_->summary(now));
                vision_report_ = now;
            }
            if (log_.failed) {
                fault("control log write failed");
                return;
            }
            if (!fresh || hb_ < 0 || now - hb_ > 1200000000LL) {
                fault("heartbeat stale");
                return;
            }
            if (!onboard_sync_valid(&sync, now)) {
                fault("sync invalid");
                return;
            }
            if (!state_ || state_->stamp > now ||
                now - state_->stamp > bog::age) {
                fault("odometry stale");
                return;
            }
            if (latched_)
                return;
            reason_.clear();
            guidance_.mode({hb_, armed_, offboard_});
            // This is local enablement, not an assertion of PX4's user
            // intention.
            guidance_.intention(now, enabled_ || offboard_);
            auto estimate = estimator_.tick(now);
            const bool estimate_forwarded = has_observation_;
            if (estimate_forwarded)
                guidance_.estimate(estimate);
            auto output = guidance_.tick(now);
            diagnostic(output, estimate, estimate_forwarded, now, skipped);
            if (output.state == "fault") {
                fault(output.reason);
                return;
            }
            // DDS has OffboardControlMode; MAVLink needs a real setpoint stream
            // before engagement. Send only a valid core preview, with explicit
            // TX permission, and do not acknowledge that preview as tracking
            // execution.
            const bool prime = !output.engaged && output.heartbeat &&
                               output.attitude && output.preview_error.empty();
            latest_ = (output.send || prime)
                          ? std::optional<bog::ControlOutput>(output)
                          : std::nullopt;
        }
        int take(bog::Time now, unsigned sys, uint8_t *out, int64_t &until) {
            if (!enabled_ || latched_ || !latest_ || !sys || sys != system_)
                return 0;
            auto o = *latest_;
            latest_.reset();
            if (now < o.stamp || now - o.stamp >= bog::age) {
                fault("queued control expired");
                return 0;
            }
            ControlCodec codec(sys);
            std::vector<uint8_t> bytes;
            until = o.stamp + bog::age;
            if (o.interface == bog::Interface::position)
                bytes = codec.position(
                    now, until,
                    {o.position.x(), o.position.y(), o.position.z()},
                    o.heading);
            else if (o.interface == bog::Interface::attitude && o.attitude) {
                auto q = o.attitude->quaternion;
                bytes = codec.attitude(now, until, {q.w(), q.x(), q.y(), q.z()},
                                       o.attitude->thrust);
            } else
                return 0;
            ++encoded_total_;
            log_.put(
                {{"type", "control_encoded"},
                 {"stamp_ns", now},
                 {"target_system", sys},
                 {"interface", o.interface == bog::Interface::position
                                   ? "position"
                                   : "attitude"},
                 {"position", {o.position.x(), o.position.y(), o.position.z()}},
                 {"yaw", o.heading},
                 {"coordinate_frame", 1},
                 {"type_mask",
                  o.interface == bog::Interface::position ? 2552 : 7}});
            std::copy(bytes.begin(), bytes.end(), out);
            inflight_ = o;
            inflight_generation_ = generation_;
            return static_cast<int>(bytes.size());
        }
        void sent(bog::Time now) {
            // The serial owner invokes this only after the OS serial interface
            // has accepted the complete frame. Count before validation so a
            // frame that is then rejected as expired, generation-mismatched,
            // or latched remains visible as a completed serial write.
            ++serial_total_;
            if (!inflight_)
                return;
            const auto o = *inflight_;
            inflight_.reset();
            if (inflight_generation_ != generation_ || latched_)
                return;
            if (now < o.stamp || now - o.stamp >= bog::age) {
                fault("sent control expired");
                return;
            }
            if (o.send)
                guidance_.published(o);
            ++sent_total_;
            if (!o.send)
                ++priming_total_;
            sent_any_ = true;
            if (!last_sent_ || now - *last_sent_ > bog::age)
                first_sent_ = now;
            last_sent_ = now;
            log_.put({{"type", "control_sent"},
                      {"sent_ns", now},
                      {"control_stamp_ns", o.stamp},
                      {"interface", o.interface == bog::Interface::position
                                        ? "position"
                                        : "attitude"},
                      {"priming_only", !o.send},
                      {"ready_for_manual_offboard",
                       first_sent_ && now - *first_sent_ > 1000000000LL}});
        }
    };

    inline volatile std::sig_atomic_t vision_running = 1;
    inline void stop_vision(int) { vision_running = 0; }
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

    inline int control_main(int argc, char **argv) {
        // control resolved.json device seconds baud NEW_SESSION [options]
        if (argc < 7)
            throw std::invalid_argument("control requires config device "
                                        "seconds baud session [options]");
        bool enabled = false;
        std::optional<VisionConfig> vision_config;
        std::vector<char *> arguments{argv[0]};
        char mode[] = "time-telemetry";
        arguments.push_back(mode);
        for (int i = 3; i <= 6; ++i)
            arguments.push_back(argv[i]);
        bool sample_verified = false;
        bool strict_timesync_address = false;
        for (int i = 7; i < argc; ++i) {
            if (std::string(argv[i]) == "--enable-control-tx")
                enabled = true;
            else if (std::string(argv[i]) == "--vision-config") {
                if (++i >= argc || vision_config)
                    throw std::invalid_argument(
                        "--vision-config requires one path");
                vision_config = read_vision_config(argv[i]);
            } else {
                arguments.push_back(argv[i]);
                if (std::string(argv[i]) == "--sample-verified")
                    sample_verified = true;
                if (std::string(argv[i]) == "--strict-timesync-address")
                    strict_timesync_address = true;
            }
        }
        if (enabled && !sample_verified)
            throw std::invalid_argument(
                "control transmission requires verified sample semantics");
        std::ifstream input(argv[2]);
        bog::runtime::Json j;
        if (!input || !(input >> j))
            throw std::invalid_argument("cannot read resolved config");
        auto c = bog::runtime::config(j);
        const auto alpha =
            bog::runtime::number(j.at("los_estimator").at("alpha"));
        const auto beta =
            bog::runtime::number(j.at("los_estimator").at("beta"));
        // Validate before creating a session or opening the serial port.
        if (c.truth)
            throw std::invalid_argument("control config truth must be false");
        bog::LosEstimator validate(c.camera_tilt, alpha, beta);
        if (!std::filesystem::create_directory(argv[6]))
            throw std::invalid_argument("new session directory required");
        const auto path = std::filesystem::path(argv[6]);
        j["board_runtime"] = {
            {"control_hz", 50},
            {"enable_control_tx", enabled},
            {"device", argv[3]},
            {"baud", argv[5]},
            {"allow_unobserved_hold", c.allow_unobserved_hold},
            {"sample_verified", sample_verified},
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
        BoardControl controller(c, alpha, beta, enabled, log);
        if (vision_config)
            controller.attach_vision(*vision_config, path.filename().string());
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
        std::signal(SIGUSR1, old_rearm);
        onboard_control = nullptr;
        onboard_sink = nullptr;
        onboard_sink_context = nullptr;
        log.finish(result, "control_stop", controller.summary());
        return log.failed ? 1 : result;
    }
} // namespace onboard
