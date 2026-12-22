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
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <memory>
#include <map>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <sys/stat.h>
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
        bool stop_ = false, active_ = false;
        std::thread writer_;

      public:
        std::atomic<unsigned long> dropped{0};
        std::atomic<unsigned long> dropped_contention{0}, dropped_queue_full{0};
        std::atomic<bool> failed{false};
        // 后台线程交换出整批待写日志，释放队列锁后再写盘。
        ControlLog() = default;
        explicit ControlLog(const std::filesystem::path &path) { open(path); }
        bool active() const { return active_; }
        void open(const std::filesystem::path &path) {
            file_.open(path);
            if (!file_)
                throw std::runtime_error("cannot open control log");
            active_ = true;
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
            if (!active())
                return;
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
            if (!active())
                return;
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

    // A blocked terminal can lose summaries but cannot delay a control cycle
    // or the restoration transaction. Keep only the newest pending update.
    class ControlConsole {
        std::mutex mutex_;
        std::condition_variable wake_;
        std::string latest_, final_;
        bool stop_ = false;
        std::thread writer_;

        static void write_output(int fd, bool socket, const std::string &line) {
            size_t written = 0;
            while (written < line.size()) {
                const auto data = line.data() + written;
                const auto length = line.size() - written;
                ssize_t n = socket ? send(fd, data, length, MSG_DONTWAIT | MSG_NOSIGNAL)
                                   : write(fd, data, length);
                if (n < 0 && errno == EINTR)
                    continue;
                if (n <= 0)
                    return;
                written += size_t(n);
            }
        }

      public:
        explicit ControlConsole(std::string startup)
            : writer_([this, startup = std::move(startup)] {
                  sigset_t signals;
                  sigemptyset(&signals);
                  sigaddset(&signals, SIGPIPE);
                  pthread_sigmask(SIG_BLOCK, &signals, nullptr);
                  struct stat info {};
                  if (fstat(STDOUT_FILENO, &info))
                      return;
                  const bool socket = S_ISSOCK(info.st_mode);
                  // Reopen pipes and terminals to avoid changing the inherited
                  // descriptor's flags. Regular files keep the existing offset.
                  int fd = socket || S_ISREG(info.st_mode) ? dup(STDOUT_FILENO)
                      : open("/proc/self/fd/1", O_WRONLY | O_NONBLOCK | O_NOCTTY | O_CLOEXEC);
                  if (fd < 0)
                      return;
                  write_output(fd, socket, startup);
                  for (;;) {
                      std::unique_lock<std::mutex> lock(mutex_);
                      wake_.wait(lock, [this] { return stop_ || !latest_.empty(); });
                      auto latest = std::move(latest_);
                      latest_.clear();
                      const bool stop = stop_;
                      lock.unlock();
                      write_output(fd, socket, latest);
                      if (stop)
                          break;
                  }
                  write_output(fd, socket, final_);
                  close(fd);
              }) {}
        void publish(std::string line) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_ = std::move(line);
            }
            wake_.notify_one();
        }
        void finish(std::string line) {
            if (!writer_.joinable())
                return;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                final_ = std::move(line);
                stop_ = true;
            }
            wake_.notify_one();
            writer_.join();
        }
        ~ControlConsole() { finish({}); }
    };

    // 串口事件循环在同一线程处理 PX4 遥测、可选的视觉 UDP 和控制周期。
    // 板载适配层把这些输入交给共享的 LosEstimator 和 Guidance。
    struct BoardHandoffConfig {
        bog::Time command_timeout = 150000000;
        unsigned matched_frames = 3;
        std::optional<double> ground_standby_thrust;

        static BoardHandoffConfig parse(bog::runtime::Json &j) {
            auto integer = [](const bog::runtime::Json &value, std::int64_t min,
                              std::int64_t max, const char *name) {
                const auto number = bog::runtime::number(value);
                if (!value.is_number_integer() || number < min || number > max)
                    throw std::invalid_argument(std::string("invalid ") + name);
                return value.get<std::int64_t>();
            };
            BoardHandoffConfig c;
            const auto timeout = integer(j.value("offboard_command_timeout_ms",
                bog::runtime::Json(150)), 1, 3600000, "offboard_command_timeout_ms");
            c.command_timeout = timeout * 1000000;
            c.matched_frames = integer(j.value("offboard_matched_frames",
                bog::runtime::Json(3)), 1, UINT32_MAX, "offboard_matched_frames");
            j["offboard_command_timeout_ms"] = timeout;
            j["offboard_matched_frames"] = c.matched_frames;
            if (j.contains("ground_standby_thrust")) {
                const auto thrust = bog::runtime::number(j.at("ground_standby_thrust"));
                if (thrust < 0 || thrust > 1)
                    throw std::invalid_argument("ground_standby_thrust must be in [0, 1]");
                c.ground_standby_thrust = thrust;
            }
            if (j.erase("auto_resume_rc"))
                std::cerr << "deprecated auto_resume_rc ignored; enter Offboard manually\n";
            return c;
        }
    };

    class BoardControl {
        friend struct BoardControlTestAccess;
        bog::GuidanceConfig config_;
        bog::Guidance guidance_;
        bog::LosEstimator estimator_;
        bog::StateBuffer match_states_; // 供视觉包到达时的诊断查询。
        const double estimator_alpha_, estimator_beta_;
        ControlLog &log_;
        ControlConsole *console_ = nullptr;
        const char *cycle_issue_ = "no_control_cycle";
        const char *block_reason_ = nullptr;
        const char *estimator_status_ = "waiting";
        std::string cycle_state_, cycle_reason_;
        bog::Time cycle_stamp_ = 0;
        unsigned cycle_skipped_ = 0;
        bool sync_valid_ = false, los_valid_ = false;
        bool cleaning_up_ = false;
        const char *bench_issue_ = "no_control_cycle";
        const bool sitl_skip_future_odometry_;
        const bool sitl_resume_prearm_sync_;
        bool enabled_, has_observation_ = false, latched_ = false,
                       sent_any_ = false;
        bool armed_ = false, offboard_ = false, rearm_requested_ = false;
        static constexpr unsigned set_mode_command = 176; // MAV_CMD_DO_SET_MODE
        enum class Handoff { idle, exiting, waiting_reentry };
        Handoff handoff_ = Handoff::idle;
        bool mode_request_inflight_ = false, mode_request_answered_ = false;
        bool link_ready_ = false;
        unsigned matched_frames_ = 0;
        std::optional<bog::Time> matched_stamp_, last_command_at_, last_tracking_at_;
        std::optional<bog::AttitudeCommand> last_tracking_;
        std::optional<bog::OdometryState> latest_pose_, hold_pose_;
        struct LandReport {
            bog::Time received;
            std::uint8_t state;
        };
        // EXTENDED_SYS_STATE has no PX4 sample timestamp.
        static constexpr bog::Time land_report_max_age = 1500000000LL;
        std::optional<LandReport> land_report_;
        bog::Time hold_started_ = 0;
        std::optional<unsigned> pose_reset_counter_;
        const BoardHandoffConfig handoff_config_;
        unsigned mode_attempts_ = 0;
        bog::Time next_mode_request_ = 0, handoff_confirmed_at_ = 0;
        unsigned system_ = 0;
        bog::Time hb_ = -1, fault_hb_ = -1, last_cycle_ = 0;
        std::optional<bog::OdometryState> state_;
        std::optional<std::uint64_t> epoch_, observed_epoch_;
        std::uint64_t previous_sample_us_ = 0;
        struct Recovery {
            unsigned long fault_cycle;
            unsigned healthy_cycles = 0;
        };
        std::map<std::string, Recovery> faults_;

        void reset_matches() {
            matched_frames_ = 0;
            matched_stamp_.reset();
        }

        bool engaged() const { return armed_ && offboard_; }

        static bool terminal_fault(const std::string &reason) {
            return reason == "runtime stopping" || reason == "control log write failed" ||
                   reason == "visual socket failure" || reason == "serial disconnect" ||
                   reason.find("exception") != std::string::npos;
        }

        bool can_send_hold(bog::Time now) const {
            if (!heartbeat_fresh(now) || log_.failed || handoff_ == Handoff::exiting ||
                std::any_of(faults_.begin(), faults_.end(), [](const auto &fault) {
                    return terminal_fault(fault.first);
                }))
                return false;
            if (engaged())
                return hold_pose_.has_value();
            return !offboard_ && !latched_ && odometry_fresh(now) && latest_pose_ &&
                   latest_pose_->stamp == state_->stamp;
        }

        bog::ControlOutput position_hold(bog::Time now) {
            bog::ControlOutput output;
            output.stamp = now;
            output.engaged = engaged();
            output.state = engaged() ? "holding" : "preview";
            output.reason = "waiting for tracking";
            if (engaged() && !hold_pose_ && latest_pose_) {
                hold_pose_ = latest_pose_;
                hold_started_ = now;
                log_.put({{"type", "control_hold"}, {"now_ns", now},
                          {"sample_ns", hold_pose_->stamp}, {"epoch", hold_pose_->epoch}});
            }
            if (!can_send_hold(now))
                return output;
            const auto &pose = engaged() ? *hold_pose_ : *latest_pose_;
            output.interface = bog::Interface::position;
            output.position = pose.position;
            output.heading = bog::yaw(pose.attitude);
            output.heartbeat = true;
            output.send = engaged();
            last_tracking_.reset();
            last_tracking_at_.reset();
            return output;
        }

        void invalidate_pose(bog::Time now) {
            latest_pose_.reset();
            hold_pose_.reset();
            last_tracking_.reset();
            last_tracking_at_.reset();
            queue({}, false);
            log_.put({{"type", "control_hold_invalidated"}, {"now_ns", now}});
        }

        bool ground_standby_available(bog::Time now) const {
            return land_report_ && land_report_->state == MAV_LANDED_STATE_ON_GROUND &&
                   land_report_->received <= now &&
                   now - land_report_->received < land_report_max_age &&
                   (!hold_pose_ || land_report_->received >= hold_started_) &&
                   (!last_tracking_at_ ||
                    land_report_->received >= *last_tracking_at_ + handoff_config_.command_timeout) &&
                   state_ && latest_pose_ && latest_pose_->stamp == state_->stamp;
        }

        static bool ground_standby_attitude(const bog::ControlOutput &output) {
            return output.interface == bog::Interface::attitude &&
                   (output.state == "ground_standby" || output.state == "ground_standby_preview");
        }

        bool can_send_attitude(const bog::ControlOutput &output, bog::Time now) const {
            const bool mode_matches = output.engaged ? engaged() : !offboard_;
            return mode_matches && heartbeat_fresh(now) && !latched_ && !log_.failed &&
                   odometry_fresh(now) && state_->position.allFinite() && state_->velocity.allFinite() &&
                   (!ground_standby_attitude(output) || ground_standby_available(now)) &&
                   (output.state != "holding_last_command" ||
                    (last_tracking_at_ && now - *last_tracking_at_ < handoff_config_.command_timeout));
        }

        void command_gap(bog::Time now) {
            if (last_command_at_ && now - *last_command_at_ >= handoff_config_.command_timeout)
                exit_offboard(now, "command_timeout");
        }

        void exit_offboard(bog::Time now, const char *reason) {
            if (!enabled_ || !armed_ || !offboard_ || handoff_ == Handoff::exiting)
                return;
            handoff_ = Handoff::exiting;
            mode_attempts_ = 0;
            mode_request_answered_ = false;
            next_mode_request_ = now;
            reset_matches();
            ++generation_;
            queue({}, false);
            std::cerr << "CONTROL offboard_exit_requested reason=" << std::quoted(reason) << '\n';
            log_.put({{"type", "control_offboard_exit"}, {"reason", reason}, {"now_ns", now},
                      {"last_command_ns", last_command_at_ ? bog::runtime::Json(*last_command_at_) : nullptr}});
        }

        void queue(const bog::ControlOutput &output, bool produce) {
            if (inflight_ && inflight_generation_ == generation_ &&
                (!produce || output.interface != inflight_->interface ||
                 output.engaged != inflight_->engaged || output.state != inflight_->state))
                ++generation_;
            if (latest_) {
                log_.put({{"type", "control_candidate"}, {"tx_id", latest_tx_},
                          {"cycle_id", latest_cycle_},
                          {"disposition", produce ? "overwritten" : "cleared_no_output"}});
            }
            latest_.reset();
            latest_tx_ = 0;
            if (produce) {
                latest_tx_ = ++tx_id_;
                latest_cycle_ = cycle_id_;
                latest_ = output;
            }
        }

        void recover(bool inputs_healthy, bool tracking_healthy) {
            if (!latched_ || faults_.empty())
                return;
            for (auto it = faults_.begin(); it != faults_.end();) {
                auto &[reason, recovery] = *it;
                const bool terminal = terminal_fault(reason);
                const bool core = reason.compare(0, 6, "core: ") == 0;
                const bool healthy = !terminal && recovery.fault_cycle != cycle_id_ &&
                    inputs_healthy && (!core || tracking_healthy);
                if (!healthy)
                    recovery.healthy_cycles = 0;
                else
                    ++recovery.healthy_cycles;
                if (recovery.healthy_cycles >= 5)
                    it = faults_.erase(it);
                else
                    ++it;
            }
            if (faults_.empty()) {
                latched_ = false;
                std::cerr << "CONTROL fault_recovered\n";
                log_.put({{"type", "control_recovered"}, {"cycle_id", cycle_id_}});
            }
        }
        // latest_ 等待取走，inflight_ 已交给串口。新周期可替换未取走的候选；已取走的由串口回报结果。
        std::optional<bog::ControlOutput> latest_, inflight_;
        std::optional<bog::ControlOutput> write_output_;
        std::uint64_t write_tx_ = 0, write_cycle_ = 0;
        struct VisionDisplay {
            VisionFrame frame;
            std::optional<bog::Observation> observation;
        };
        std::optional<VisionDisplay> vision_display_;
        bool vision_matched_ = false;
        struct ThrustFeedback {
            double value;
            bog::Time received;
        };
        std::optional<ThrustFeedback> thrust_feedback_;
        std::optional<double> current_thrust(bog::Time now) const {
            if (!thrust_feedback_ || now < thrust_feedback_->received ||
                now - thrust_feedback_->received > 1000000000LL)
                return {};
            return thrust_feedback_->value;
        }
        using Rpy = std::array<double, 3>;
        static std::optional<Rpy> rpy_degrees(bog::Quat q) {
            if (!q.coeffs().allFinite() || std::abs(q.squaredNorm() - 1.) > 0.001)
                return {};
            const auto r = q.normalized().toRotationMatrix();
            const double degrees = 180. / std::acos(-1.);
            const double horizontal = std::hypot(r(0, 0), r(1, 0));
            return Rpy{degrees * (horizontal > 1e-7 ? std::atan2(r(2, 1), r(2, 2)) : 0.),
                       degrees * std::atan2(-r(2, 0), horizontal),
                       degrees * (horizontal > 1e-7 ? std::atan2(r(1, 0), r(0, 0))
                                                     : std::atan2(-r(0, 1), r(1, 1)))};
        }
        struct WrittenSetpoint {
            mavlink_message_t message{};
            std::uint64_t tx_id;
            bog::Time stamp;
            std::optional<Rpy> current_rpy;
            std::optional<double> px4_thrust;
        };
        std::optional<WrittenSetpoint> last_written_setpoint_;
        std::uint64_t reported_setpoint_tx_ = 0;
        bog::Time write_take_stamp_ = 0;
        std::uint64_t generation_ = 0, inflight_generation_ = 0;
        bool inflight_stopping_ = false;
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
            cycle_stamp_ = now;
            cycle_skipped_ = skipped;
            cycle_state_ = o ? o->state : reason_;
            cycle_reason_ = o ? o->reason : reason_;
            block_reason_ = block;
            sync_valid_ = onboard_sync_valid(&sync, now);
            estimator_status_ = forwarded ? estimator_name(int(e->status)) : "waiting";
            los_valid_ = forwarded && e->los_valid;
            const auto *observation = vision_display_ && vision_display_->observation
                ? &*vision_display_->observation : nullptr;
            vision_matched_ = los_valid_ && observation &&
                e->stamp == observation->stamp && e->receive_stamp == observation->receive_stamp &&
                e->run_id == observation->run_id && e->epoch == observation->epoch;
            if (!log_.active())
                return;
            std::int64_t offset = 0;
            const bool have_offset = onboard_sync_offset(&sync, now, &offset);
            bog::runtime::Json j = {
                {"type", "control_cycle"},
                {"cycle_id", cycle_id_},
                {"now_ns", now},
                {"tx_block_reason",
                 block ? bog::runtime::Json(block) : bog::runtime::Json(nullptr)},
                {"state", cycle_state_},
                {"reason", cycle_reason_},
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
                {"los_valid", los_valid_},
                {"rate_valid", forwarded && e->rate_valid},
                {"velocity_valid", forwarded && e->velocity_valid},
                {"armed", armed_},
                {"offboard", offboard_},
                {"mode", mode_name()},
                {"landed_state", land_report_ ? bog::runtime::Json(land_report_->state)
                                             : bog::runtime::Json(nullptr)},
                {"landed_received_ns", land_report_ ? bog::runtime::Json(land_report_->received)
                                                   : bog::runtime::Json(nullptr)},
                {"heartbeat_age_ns",
                 hb_ < 0 ? bog::runtime::Json(nullptr)
                         : bog::runtime::Json(now - hb_)},
                {"sync_valid", sync_valid_},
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

        bool heartbeat_fresh(bog::Time now) const {
            return hb_ >= 0 && now - hb_ <= 1200000000LL;
        }
        bool odometry_fresh(bog::Time now) const {
            return state_ && state_->stamp <= now && now - state_->stamp <= bog::age;
        }
        const char *bench_issue(const onboard_timesync &sync, bog::Time now,
                                bool fresh) const {
            if (!system_)
                return "no_px4_heartbeat";
            if (!fresh || !heartbeat_fresh(now))
                return "heartbeat_stale";
            if (!onboard_sync_valid(&sync, now))
                return "timesync_invalid";
            if (!cycle_stamp_ || now - cycle_stamp_ > bog::age)
                return "control_cycle_stale";
            if (cycle_issue_)
                return cycle_issue_;
            if (!odometry_fresh(now))
                return "odometry_stale";
            if (vision_ && !vision_->valid_frame_fresh(now))
                return vision_->has_valid_frame() ? "vision_stale" : "no_valid_vision_frame";
            return nullptr;
        }
        void print_setpoint(std::ostream &out, bog::Time now,
                            const WrittenSetpoint *frame) const {
            out << "  OFFBOARD  ";
            if (!frame) {
                out << "frame=none\n";
                return;
            }
            const auto flags = out.flags();
            const auto precision = out.precision();
            const auto &message = frame->message;
            const bool attitude = message.msgid == MAVLINK_MSG_ID_SET_ATTITUDE_TARGET;
            out << "frame=" << (attitude ? "attitude" : "position")
                << " msgid=" << message.msgid << " tx_id=" << frame->tx_id
                << std::fixed << std::setprecision(2)
                << " age_ms=" << (now - frame->stamp) / 1e6 << '\n'
                << std::defaultfloat << std::setprecision(9);
            if (attitude) {
                mavlink_set_attitude_target_t value{};
                mavlink_msg_set_attitude_target_decode(&message, &value);
                const auto print_rpy = [&out](const std::optional<Rpy> &rpy) {
                    if (rpy)
                        out << '[' << (*rpy)[0] << ',' << (*rpy)[1] << ',' << (*rpy)[2] << ']';
                    else
                        out << "N/A";
                };
                out << std::fixed << std::setprecision(2) << "            desired_rpy_deg=";
                print_rpy(rpy_degrees({value.q[0], value.q[1], value.q[2], value.q[3]}));
                out << std::setprecision(3) << " desired_thrust=" << value.thrust
                    << "\n            current_rpy_deg=" << std::setprecision(2);
                print_rpy(frame->current_rpy);
                out << std::setprecision(3) << " px4_thrust_sp=";
                if (frame->px4_thrust)
                    out << *frame->px4_thrust;
                else
                    out << "N/A";
                out << '\n';
            } else {
                mavlink_set_position_target_local_ned_t value{};
                mavlink_msg_set_position_target_local_ned_decode(&message, &value);
                out << "            xyz_ned_m=["
                    << value.x << ',' << value.y << ',' << value.z
                    << "]\n            yaw_rad=" << value.yaw << '\n';
            }
            out.flags(flags);
            out.precision(precision);
        }
        void report(const onboard_link_stats &s, bog::Time now) {
            std::ostringstream line;
            line << std::fixed << std::setprecision(2)
                 << "\nCONTROL cycle=" << cycle_id_
                 << " state=" << std::quoted(cycle_state_)
                 << " health=" << (cycle_issue_ ? cycle_issue_ : "ok")
                 << "\n  LINK      px4_sys=" << system_
                 << " mode=" << mode_name()
                 << " heartbeat=" << (heartbeat_fresh(now) ? "fresh" : hb_ < 0 ? "waiting" : "stale")
                 << " hb_age_ms=" << (hb_ < 0 ? -1. : (now - hb_) / 1e6)
                 << "\n  TIMESYNC  sync=" << (sync_valid_ ? "valid" : "waiting")
                 << "\n  ODOMETRY  odometry=" << (odometry_fresh(now) ? "fresh" : state_ ? "stale" : "waiting")
                 << " odom_age_ms=" << (state_ ? (now - state_->stamp) / 1e6 : -1.)
                 << " odom_reason=" << std::quoted(odometry_reason_) << '\n';
            if (vision_) {
                const auto stats = vision_->summary(now);
                const bool fresh = vision_->valid_frame_fresh(now);
                const auto *display = fresh && vision_display_ ? &*vision_display_ : nullptr;
                const bool target = display && display->frame.target();
                const auto *observation = target && display->observation
                    ? &*display->observation : nullptr;
                const bool mapped = observation && now >= observation->stamp &&
                    now - observation->stamp <= bog::age;
                const bool matched = mapped && vision_matched_;
                line << "  VISION    rx=" << (fresh ? "fresh" : vision_->has_valid_frame() ? "stale" : "waiting")
                     << " datagrams=" << stats.at("datagrams")
                     << " protocol_valid=" << stats.at("protocol_valid")
                     << " rx_avg_hz=" << stats.at("receive_hz").get<double>()
                     << " accepted_hz=" << stats.at("eligible_observation_hz").get<double>()
                     << " expected_hz=" << stats.at("expected_rate_hz").get<double>()
                     << "\n            target_valid=" << target
                     << " observation=" << (matched ? "matched" : "waiting")
                     << " estimator=" << estimator_status_;
                if (display)
                    line << " frame_id=" << display->frame.frame_id;
                line << "\n            los_x_deg=";
                if (target)
                    line << display->frame.x_raw / 100. << " los_y_deg=" << display->frame.y_raw / 100.;
                else
                    line << "N/A los_y_deg=N/A";
                if (mapped) {
                    const double degrees = 180. / std::acos(-1.);
                    line << " alpha_deg=" << observation->alpha * degrees
                         << " beta_deg=" << observation->beta * degrees;
                } else {
                    line << " alpha_deg=N/A beta_deg=N/A";
                }
                line << '\n';
            } else {
                line << "  VISION    status=disabled\n";
            }
            line << "  DECISION  tx_block_reason=" << (block_reason_ ? block_reason_ : "none")
                 << " reason=" << std::quoted(cycle_reason_)
                 << "\n            skipped_cycles=" << cycle_skipped_
                 << " late_cycles=" << late_cycles_ << '\n';
            const auto *frame = last_written_setpoint_ &&
                                last_written_setpoint_->tx_id != reported_setpoint_tx_
                                    ? &*last_written_setpoint_ : nullptr;
            print_setpoint(line, now, frame);
            if (frame)
                reported_setpoint_tx_ = frame->tx_id;
            line << "  SERIAL    control_tx_frames=" << serial_total_
                 << " serial_tx_frames=" << s.serial_tx_frames
                 << "\n            write_errors=" << s.write_errors
                 << " partial_writes=" << s.partial_writes
                 << " eagain=" << s.eagain
                 << " deadline_misses=" << s.deadline_misses << '\n';
            console_->publish(line.str());
        }

      public:
        static constexpr bog::Time period = 20000000;
        static constexpr bog::Time sitl_future_odometry_limit = 2000000;
        onboard_control_hooks hooks{};
        void print_last_setpoint(std::ostream &out, bog::Time now) const {
            print_setpoint(out, now, last_written_setpoint_ ? &*last_written_setpoint_ : nullptr);
        }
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
        const char *diagnostic_issue() const {
            if (serial_total_)
                return "unexpected_control_write";
            if (link_.write_errors || link_.partial_writes || link_.deadline_misses)
                return "serial_write_error";
            return bench_issue_;
        }
        void console(ControlConsole &sink) { console_ = &sink; }
        void link(const std::string &device, const std::string &baud) {
            device_ = device;
            baud_ = baud;
        }
        // 构造共享核心对象，再注册 C 回调。回调通过 context 找回当前控制对象。
        BoardControl(bog::GuidanceConfig c, double alpha, double beta,
                     bool enabled, ControlLog &log, bool sitl_skip_future_odometry = false,
                     bool sitl_resume_prearm_sync = false, BoardHandoffConfig policy = {})
            : config_(board_config(c)), guidance_(config_),
              estimator_(c.camera_tilt, alpha, beta, c.direction_cutoff()), estimator_alpha_(alpha),
              estimator_beta_(beta), log_(log),
              sitl_skip_future_odometry_(sitl_skip_future_odometry),
              sitl_resume_prearm_sync_(sitl_resume_prearm_sync),
              enabled_(enabled), handoff_config_(policy) {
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
                if (c.mode_request_inflight_)
                    return int(c.handoff_ == Handoff::exiting && c.offboard_ &&
                               c.armed_ && c.heartbeat_fresh(now));
                if (c.handoff_ == Handoff::exiting || !c.inflight_ ||
                    c.inflight_generation_ != c.generation_)
                    return 0;
                return int(c.inflight_->interface == bog::Interface::position ?
                    c.can_send_hold(now) : c.can_send_attitude(*c.inflight_, now));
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
            hooks.before_cleanup = [](const onboard_timesync *s, int64_t now, int fresh,
                                      void *p) {
                auto &c = *static_cast<BoardControl *>(p);
                c.bench_issue_ = c.bench_issue(*s, now, fresh);
                c.cleaning_up_ = true;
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
                        if (r.frame.valid && r.reason != "duplicate") {
                            c.vision_display_ = VisionDisplay{r.frame, r.observation};
                            c.vision_matched_ = false;
                        }
                        if (!c.log_.active()) {
                            if (r.observation)
                                c.observe(*r.observation);
                            return;
                        }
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
                    }, c.log_.active());
                    return 0;
                } catch (...) {
                    return 1;
                }
            };
        }
        // 已发送或已解锁 Offboard 时锁存跟踪故障。冻结保持点独立保存。
        void fault(const std::string &reason, bool latch_on_fault = true,
                   const std::string &detail = {}) {
            if (inflight_) {
                if (reason == "runtime stopping")
                    inflight_stopping_ |= inflight_generation_ == generation_ && !latched_;
                else
                    inflight_stopping_ = false;
            }
            bool newly_active = false;
            if (latch_on_fault && (sent_any_ || (armed_ && offboard_))) {
                if (!latched_)
                    rearm_requested_ = false;
                latched_ = true;
                newly_active = faults_.find(reason) == faults_.end();
                faults_[reason] = {cycle_id_};
                if (newly_active) {
                    std::cerr << "CONTROL fault_latched reason=" << std::quoted(reason);
                    if (!detail.empty())
                        std::cerr << " detail=" << std::quoted(detail);
                    std::cerr << '\n';
                }
                fault_hb_ = hb_;
            }
            if (reason.compare(0, 6, "core: ") != 0)
                link_ready_ = false;
            reset_matches();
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
            ++generation_;
            if (reason != "odometry_reset_counter_changed" &&
                (newly_active || (!latched_ && reason_ != reason))) {
                guidance_ = bog::Guidance(config_);
                estimator_.reset(reason);
                has_observation_ = false;
                if (vision_)
                    vision_->reset();
                vision_display_.reset();
                vision_matched_ = false;
                log_.put({{"type", "control_fault"},
                          {"reason", reason},
                          {"detail", detail},
                          {"latched", latched_},
                          {"now_ns", last_now_},
                          {"cycle_id", cycle_id_}});
            }
            reason_ = reason;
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
        // 接收 PX4 状态。落地报告只用于位置保持诊断。
        void frame(const mavlink_message_t &m, bog::Time now) {
            if (m.msgid == MAVLINK_MSG_ID_EXTENDED_SYS_STATE) {
                if (system_ && m.sysid == system_ &&
                    m.compid == MAV_COMP_ID_AUTOPILOT1 && heartbeat_fresh(now)) {
                    mavlink_extended_sys_state_t report{};
                    mavlink_msg_extended_sys_state_decode(&m, &report);
                    land_report_ = LandReport{now, report.landed_state};
                }
                return;
            }
            if (m.msgid == MAVLINK_MSG_ID_ATTITUDE_TARGET && system_ &&
                m.sysid == system_ && m.compid == MAV_COMP_ID_AUTOPILOT1) {
                mavlink_attitude_target_t feedback{};
                mavlink_msg_attitude_target_decode(&m, &feedback);
                constexpr unsigned ignore_thrust = 1U << 6;
                if (!(feedback.type_mask & ignore_thrust) &&
                    std::isfinite(feedback.thrust) && feedback.thrust >= 0 && feedback.thrust <= 1)
                    thrust_feedback_ = ThrustFeedback{feedback.thrust, now};
                else
                    thrust_feedback_.reset();
                return;
            }
            if (m.msgid == MAVLINK_MSG_ID_COMMAND_ACK && system_ &&
                m.sysid == system_ && m.compid == MAV_COMP_ID_AUTOPILOT1 &&
                handoff_ == Handoff::exiting && mode_attempts_) {
                mavlink_command_ack_t ack{};
                mavlink_msg_command_ack_decode(&m, &ack);
                if (ack.command == set_mode_command &&
                    (!ack.target_system || ack.target_system == system_) &&
                    (!ack.target_component || ack.target_component == 191)) {
                    mode_request_answered_ = true;
                    std::cerr << "CONTROL offboard_exit_ack result=" << unsigned(ack.result) << '\n';
                    log_.put({{"type", "control_offboard_exit_ack"}, {"result", ack.result}});
                }
            }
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
            const bool was_armed = armed_;
            armed_ = h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED;
            const bool was_offboard = offboard_;
            offboard_ = (h.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) &&
                        ((h.custom_mode >> 16) & 255) == 6;
            const auto mode = (h.custom_mode >> 16) & 255;
            if (!armed_ || !offboard_) {
                if (was_armed && was_offboard)
                    land_report_.reset();
                last_command_at_.reset();
                last_tracking_.reset();
                last_tracking_at_.reset();
                hold_pose_.reset();
            }
            if (engaged() && (!was_offboard || !was_armed)) {
                last_command_at_ = now;
                handoff_ = Handoff::idle;
                queue({}, false);
                log_.put({{"type", "control_offboard_enter_confirmed"}, {"now_ns", now}});
            }
            if (was_offboard && !offboard_) {
                if (handoff_ == Handoff::exiting) {
                    log_.put({{"type", "control_offboard_exit_confirmed"},
                              {"px4_main_mode", mode}, {"now_ns", now}});
                }
                handoff_ = Handoff::waiting_reentry;
                handoff_confirmed_at_ = now;
                reset_matches();
                guidance_ = bog::Guidance(config_);
                if (state_)
                    guidance_.odometry(*state_);
                queue({}, false);
            }
            // 解除锁存要求运行中收到恢复请求，并观察到故障之后的新鲜非 Offboard 心跳。
            if (latched_ && rearm_requested_ && !offboard_ && hb_ > fault_hb_) {
                rearm_requested_ = false;
                latched_ = false;
                faults_.clear();
                sent_any_ = false;
                guidance_ = bog::Guidance(config_);
                estimator_.reset("manual Offboard exit observed");
                if (vision_)
                    vision_->reset();
                vision_display_.reset();
                vision_matched_ = false;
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
            if (log_.active())
                log_.put(
                    {{"type", "odometry"},
                 {"received_ns", now},
                 {"sequence", o->sequence},
                 {"sample_us_px4", o->value.time_usec},
                 {"previous_sample_us_px4", previous_sample_us_},
                 {"epoch_reason", sync.epoch_reason ? sync.epoch_reason : ""},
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
            if (pose_reset_counter_ && *pose_reset_counter_ != o->value.reset_counter)
                invalidate_pose(now);
            pose_reset_counter_ = o->value.reset_counter;
            previous_sample_us_ = o->value.time_usec;
            check_epoch(sync);
            if (!onboard_sync_valid(&sync, now)) {
                return;
            }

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
            if (s.position.allFinite() && s.attitude.coeffs().allFinite() &&
                std::abs(s.attitude.norm() - 1.) <= .001 &&
                (!latest_pose_ || s.epoch != latest_pose_->epoch || s.stamp > latest_pose_->stamp))
                latest_pose_ = s;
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
            if (!o.valid) {
                reset_matches();
                queue({}, false);
            }
            estimator_.observe(o);
        }
        void check_epoch(const onboard_timesync &sync) {
            const auto previous_epoch = observed_epoch_;
            observed_epoch_ = sync.epoch;
            if (!previous_epoch || *previous_epoch == sync.epoch)
                return;
            const std::string reason = sync.epoch_reason ? sync.epoch_reason :
                "timesync_reinitialized";
            const bool reset_counter = reason == "odometry_reset_counter_changed";
            const bool reversed = reason == "odometry_sample_time_reversed";
            const bool timeout = reason == "timesync_timeout";
            if (reset_counter || reversed || reason == "timesync_remote_time_reversed")
                invalidate_pose(last_now_);
            fault(reset_counter || reversed || timeout ? reason : "timesync_reinitialized",
                  !reset_counter && !sitl_prearm(), reason);
            log_.put({{"type", "control_epoch"}, {"epoch", sync.epoch},
                      {"reason", reason}});
            if (!reset_counter && !reversed)
                std::cerr << "CONTROL timesync_reinitialized detail=" << reason << '\n';
            guidance_ = bog::Guidance(config_);
            estimator_ = bog::LosEstimator(config_.camera_tilt, estimator_alpha_, estimator_beta_,
                                           config_.direction_cutoff());
            has_observation_ = false;
            if (vision_)
                vision_->reset();
            vision_display_.reset();
            vision_matched_ = false;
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
            const bool scheduling_gap = last_cycle_ &&
                (now < last_cycle_ || now - last_cycle_ > bog::age);
            if (scheduling_gap)
                fault("control scheduling gap");
            last_cycle_ = now;
            if (log_.active() && vision_ && now - vision_report_ >= 1000000000LL) {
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
                cycle_issue_ = "log_write_failed";
                fault("control log write failed");
                decision(sync, now, "log_write_failed", skipped, nullptr,
                         nullptr, false, false, period_ns);
                return;
            }
            check_epoch(sync);
            const bool heartbeat_ok = fresh && heartbeat_fresh(now);
            const bool sync_ok = onboard_sync_valid(&sync, now);
            const bool odometry_ok = odometry_fresh(now);
            if (!heartbeat_ok) {
                cycle_issue_ = "heartbeat_stale";
                fault("heartbeat stale");
            } else if (!sync_ok) {
                cycle_issue_ = "timesync_invalid";
                if (sync.last && now - sync.last >= 3000000000LL)
                    fault("timesync_timeout", !sitl_prearm());
                else if (!latched_)
                    sync_fault();
            } else if (!odometry_ok) {
                cycle_issue_ = "odometry_stale";
                fault("odometry stale", !sitl_prearm() || epoch_.has_value());
            }
            if (!heartbeat_ok || !sync_ok || !odometry_ok) {
                recover(false, false);
                auto output = engaged() && heartbeat_ok ? position_hold(now) : bog::ControlOutput{};
                command_gap(now);
                const bool send = output.send && handoff_ != Handoff::exiting;
                queue(output, send);
                decision(sync, now, send && enabled_ ? nullptr : block(cycle_issue_),
                         skipped, &output, nullptr, false, false, period_ns);
                return;
            }
            if (!link_ready_) {
                link_ready_ = true;
                log_.put({{"type", "control_link_ready"}, {"now_ns", now}});
                std::cerr << "CONTROL mavlink_ready\n";
            }
            if (handoff_ == Handoff::exiting) {
                queue({}, false);
                decision(sync, now, "offboard_exit_pending", skipped, nullptr, nullptr,
                         false, false, period_ns);
                return;
            }
            guidance_.mode({hb_, armed_, offboard_});
            guidance_.intention(now, enabled_ || offboard_);
            auto estimate = estimator_.tick(now, [&](const bog::Estimate &sample) {
                if (!sample.los_valid ||
                    (handoff_ == Handoff::waiting_reentry && sample.stamp <= handoff_confirmed_at_)) {
                    reset_matches();
                    return;
                }
                if (matched_stamp_ && sample.stamp <= *matched_stamp_)
                    return;
                if (matched_stamp_ && sample.stamp - *matched_stamp_ > bog::age)
                    reset_matches();
                matched_stamp_ = sample.stamp;
                if (matched_frames_ < handoff_config_.matched_frames &&
                    ++matched_frames_ == handoff_config_.matched_frames)
                    log_.put({{"type", "control_vision_confirmed"}, {"now_ns", now},
                              {"sample_ns", sample.stamp}, {"frames", matched_frames_}});
            });
            if (!estimate.los_valid)
                reset_matches();
            const bool visual_ready = matched_frames_ >= handoff_config_.matched_frames &&
                estimate.los_valid && (config_.visual_center()
                    ? estimate.direction_only
                    : estimate.rate_valid && estimate.velocity_valid);
            if (has_observation_ && estimate.status != bog::RESET)
                guidance_.estimate(estimate);
            auto output = guidance_.tick(now, true);
            const bool attitude = output.attitude && output.interface == bog::Interface::attitude &&
                                  output.preview_error.empty();
            const bool core_fault = output.state == "fault";
            if (core_fault)
                fault("core: " + output.reason);
            recover(!scheduling_gap && !core_fault, attitude && visual_ready);
            const bool usable = visual_ready && attitude && !latched_ && !core_fault;
            const bool tracking = usable && output.engaged && output.send && output.state == "tracking";
            // PX4 can adopt the attitude stream as soon as it switches modes,
            // before the next mode heartbeat reaches the companion.
            const bool attitude_prime = usable && !offboard_ && !output.engaged && output.heartbeat;
            if (!tracking && !attitude_prime) {
                output.state = "holding_last_command";
                if (last_tracking_ && can_send_attitude(output, now)) {
                    output.attitude = last_tracking_;
                    output.interface = bog::Interface::attitude;
                    output.heartbeat = output.engaged = output.send = true;
                    output.reason = "visual loss within attitude grace period";
                } else if (!core_fault && handoff_config_.ground_standby_thrust &&
                           ground_standby_available(now)) {
                    output = {};
                    output.stamp = now;
                    output.engaged = engaged();
                    output.state = output.engaged ? "ground_standby" : "ground_standby_preview";
                    output.reason = "PX4 reports landed: current attitude with standby thrust";
                    output.interface = bog::Interface::attitude;
                    const auto &attitude = latest_pose_->attitude;
                    const auto tilt = std::acos(std::clamp(
                        (attitude * bog::Vec::UnitZ()).z(), -1.0, 1.0));
                    output.attitude = bog::AttitudeCommand{
                        attitude, tilt,
                        *handoff_config_.ground_standby_thrust, false, false, {}, {}};
                    output.heartbeat = true;
                    output.send = output.engaged;
                    if (!can_send_attitude(output, now))
                        output = position_hold(now);
                } else {
                    output = position_hold(now);
                }
            }
            command_gap(now);
            const bool prime = !offboard_ && priming(output);
            const bool produce = handoff_ != Handoff::exiting && (output.send || prime);
            queue(output, produce);
            cycle_issue_ = latched_ ? "fault_latched" : nullptr;
            if (!ready_ && usable) {
                ready_ = true;
                log_.put({{"type", "control_ready"}, {"now_ns", now}, {"mode", mode_name()}});
            }
            const char *why = !enabled_ ? "tx_disabled" : produce ? nullptr :
                latched_ ? "fault_latched" : usable ? "mode_or_authorization" : "no_usable_command";
            decision(sync, now, why, skipped, &output,
                     &estimate, has_observation_, prime, period_ns);
        }
        // 串口可接收下一帧时取走最新候选，核对许可、目标系统和时效后编码。
        int take(bog::Time now, unsigned sys, uint8_t *out, int64_t &until) {
            last_take_block_.clear();
            if (!enabled_) {
                last_take_block_ = "tx_disabled";
                return 0;
            }
            if (handoff_ == Handoff::exiting) {
                if (!mode_request_answered_ && mode_attempts_ == 3 && now >= next_mode_request_) {
                    mode_request_answered_ = true;
                    std::cerr << "CONTROL offboard_exit_ack_timeout\n";
                    log_.put({{"type", "control_offboard_exit_ack_timeout"}, {"now_ns", now}});
                }
                if (mode_request_answered_ || mode_attempts_ >= 3 || now < next_mode_request_ ||
                    !sys || sys != system_ || !armed_ || !offboard_ || !heartbeat_fresh(now))
                    return 0;
                mavlink_message_t request{};
                constexpr float position_main_mode = 3;
                mavlink_msg_command_long_pack(sys, 191, &request, sys, MAV_COMP_ID_AUTOPILOT1,
                    set_mode_command, mode_attempts_, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                    position_main_mode, 0, 0, 0, 0, 0);
                ++mode_attempts_;
                next_mode_request_ = now + 250000000;
                until = now + bog::age;
                mode_request_inflight_ = true;
                return mavlink_msg_to_send_buffer(out, &request);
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
            if (o.interface == bog::Interface::position ?
                !can_send_hold(now) : !can_send_attitude(o, now)) {
                last_take_block_ = "unsafe_setpoint";
                disposition("unsafe_setpoint");
                return 0;
            }
            std::vector<uint8_t> bytes;
            try {
                ControlCodec codec(sys);
                until = o.stamp + bog::age;
                if (o.state == "holding_last_command")
                    until = std::min(until, *last_tracking_at_ + handoff_config_.command_timeout);
                if (ground_standby_attitude(o))
                    until = std::min(until, land_report_->received + land_report_max_age);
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
            if (mode_request_inflight_)
                return;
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
            if (o.interface == bog::Interface::position ?
                !can_send_hold(now) : !can_send_attitude(o, now)) {
                post_write_ = "rejected_invalid_state";
                return;
            }
            if (now < o.stamp || now - o.stamp >= bog::age) {
                post_write_ = "rejected_expired";
                fault("sent control expired");
                return;
            }
            post_write_ = "accepted";
            if (o.engaged)
                last_command_at_ = now;
            if (o.state == "tracking") {
                guidance_.published(o);
                last_tracking_ = o.attitude;
                last_tracking_at_ = now;
                hold_pose_.reset();
            } else if (o.engaged && ground_standby_attitude(o)) {
                hold_pose_.reset();
                last_tracking_.reset();
                last_tracking_at_.reset();
            }
            ++sent_total_;
            if (!o.engaged)
                ++priming_total_;
            sent_any_ = true;
            log_.put({{"type", "control_sent"},
                      {"tx_id", write_tx_},
                      {"cycle_id", write_cycle_},
                      {"sent_ns", now},
                      {"control_stamp_ns", o.stamp},
                      {"interface", o.interface == bog::Interface::position
                                        ? "position"
                                        : "attitude"},
                      {"priming_only", !o.engaged},
                      {"frozen_hold", o.engaged && o.interface == bog::Interface::position},
                      {"attitude_grace", o.state == "holding_last_command"},
                      {"ready_for_manual_offboard", !o.engaged}});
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
            if (mode_request_inflight_) {
                mode_request_inflight_ = false;
                log_.put({{"type", "control_offboard_exit_write"}, {"attempt", mode_attempts_},
                          {"complete", r.outcome == ONBOARD_TX_COMPLETE}});
                return;
            }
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
            if (ok && tx && r.payload && r.payload_len > 0 &&
                r.payload_len <= MAVLINK_MAX_PAYLOAD_LEN &&
                (r.msgid == MAVLINK_MSG_ID_SET_ATTITUDE_TARGET ||
                 r.msgid == MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED)) {
                auto &frame = last_written_setpoint_.emplace();
                frame.tx_id = tx;
                frame.stamp = r.now_ns;
                frame.message.msgid = r.msgid;
                frame.message.len = r.payload_len;
                if (r.msgid == MAVLINK_MSG_ID_SET_ATTITUDE_TARGET) {
                    if (odometry_fresh(r.now_ns))
                        frame.current_rpy = rpy_degrees(state_->attitude);
                    frame.px4_thrust = current_thrust(r.now_ns);
                }
                std::memcpy(_MAV_PAYLOAD_NON_CONST(&frame.message), r.payload, r.payload_len);
            }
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
            if (console_ && !cleaning_up_)
                report(s, onboard_now_ns());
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

    inline constexpr auto board_vision_config = "/root/rk3588_onboard/configs/flight-vision.json";
    inline volatile std::sig_atomic_t vision_running = 1;
    inline void stop_vision(int) { vision_running = 0; }
    // 独立诊断与 control 共用 UDP 解码，按需保存原有会话日志。
    inline int vision_main(int argc, char **argv) {
        constexpr auto usage =
            "vision <seconds> [new_session] [--vision-config file]";
        if (argc == 3 && std::string(argv[2]) == "--help") {
            std::cout << usage << "\nOmit new_session for terminal output only.\n"
                      << "Default vision config: " << board_vision_config << '\n';
            return 0;
        }
        auto finish = [](const char *status, const std::string &reason, int code) {
            std::cout << "\nVISION_RESULT status=" << status << " reason="
                      << reason << " exit=" << code << std::endl;
            return code;
        };
        int seconds;
        const char *session = nullptr;
        const char *config_path = board_vision_config;
        VisionConfig config;
        try {
            if (argc < 3)
                throw std::invalid_argument(usage);
            std::string duration = argv[2];
            size_t used = 0;
            seconds = std::stoi(duration, &used);
            if (used != duration.size() || seconds < 1 || seconds > 3600)
                throw std::invalid_argument("vision duration must be 1..3600 seconds");

            int option = 3;
            if (option < argc && argv[option][0] != '-')
                session = argv[option++];
            if (option < argc) {
                if (argc - option != 2 || std::string(argv[option]) != "--vision-config")
                    throw std::invalid_argument(usage);
                config_path = argv[option + 1];
            }
            config = read_vision_config(config_path);
        } catch (const std::exception &e) {
            std::cerr << e.what() << '\n';
            return finish("FAIL", "invalid_arguments", 2);
        }

        std::unique_ptr<VisionUdp> udp;
        std::unique_ptr<ControlLog> log;
        try {
            udp = std::make_unique<VisionUdp>(config, "vision-diagnostic");
        } catch (const std::exception &e) {
            std::cerr << e.what() << '\n';
            return finish("FAIL", "udp_open_error", 1);
        }
        if (session) {
            try {
                if (!std::filesystem::create_directory(session))
                    return finish("FAIL", "session_exists", 2);
                const auto path = std::filesystem::path(session);
                std::ofstream file(path / "vision.resolved.json");
                file << config.json().dump(2) << '\n';
                file.close();
                if (!file)
                    throw std::runtime_error("cannot save vision config");
                log = std::make_unique<ControlLog>(path / "vision.jsonl");
            } catch (const std::exception &e) {
                std::cerr << e.what() << '\n';
                return finish("FAIL", "log_error", 1);
            }
        }

        vision_running = 1;
        auto sigint = std::signal(SIGINT, stop_vision);
        auto sigterm = std::signal(SIGTERM, stop_vision);
        constexpr bog::Time second_ns = 1000000000LL;
        const auto start = onboard_now_ns();
        auto report = start;
        std::optional<bog::Time> last_rx, last_valid_rx, max_gap;
        std::optional<bog::Time> session_max_gap;
        VisionFrame last_frame;
        std::optional<std::array<double, 2>> last_mapped_angles;
        std::string last_protocol_error;
        uint64_t window_rx = 0, window_invalid = 0;
        std::string reason = "none";
        int result = 0;
        std::cout << "VISION status=WAITING listen=127.0.0.1:" << config.port
                  << " duration_s=" << seconds << " session="
                  << (session ? session : "none") << "\n  CONFIG  file="
                  << config_path << " units="
                  << (config.units.empty() ? "unspecified" : config.units)
                  << " mapping_verified=" << config.mapping_verified;
        if (config.mapping_verified)
            std::cout << " alpha_from=" << (config.alpha_sign > 0 ? '+' : '-')
                      << config.alpha_source
                      << " beta_from=" << (config.beta_sign > 0 ? '+' : '-')
                      << config.beta_source;
        std::cout << std::endl;
        try {
            while (vision_running && onboard_now_ns() - start <
                                         bog::Time(seconds) * second_ns) {
                pollfd p{udp->fd(), POLLIN, 0};
                int ready = poll(&p, 1, 20);
                if (ready < 0 && errno != EINTR)
                    throw std::runtime_error("vision poll failed");
                if (p.revents & (POLLERR | POLLHUP | POLLNVAL))
                    throw std::runtime_error("vision socket failed");
                if (p.revents & POLLIN)
                    udp->drain([&](const VisionResult &sample, bog::runtime::Json &j) {
                        const auto received = j.at("received_ns").get<bog::Time>();
                        if (last_rx) {
                            const auto gap = received - *last_rx;
                            max_gap = std::max(max_gap.value_or(0), gap);
                            session_max_gap = std::max(session_max_gap.value_or(0), gap);
                        }
                        last_rx = received;
                        ++window_rx;
                        if (sample.frame.valid) {
                            last_valid_rx = received;
                            last_frame = sample.frame;
                            last_mapped_angles.reset();
                            if (sample.frame.target() && sample.observation)
                                last_mapped_angles = std::array{
                                    sample.observation->alpha, sample.observation->beta};
                        } else {
                            ++window_invalid;
                            last_protocol_error = sample.reason;
                        }
                        if (log)
                            log->put(j);
                    });

                const auto now = onboard_now_ns();
                if (now - report >= second_ns) {
                    const auto j = udp->summary(now);
                    if (log)
                        log->put(j);
                    const bool fresh = last_valid_rx && now - *last_valid_rx < second_ns;
                    const auto status = !last_rx ? "WAITING" :
                                        fresh && !window_invalid ? "OK" : "DEGRADED";
                    const std::string summary_reason =
                        window_invalid ? last_protocol_error :
                        !last_rx ? "no_datagrams" :
                        !fresh ? "no_recent_valid_frame" : "none";
                    std::cout << std::fixed << std::setprecision(2)
                              << "\nVISION status=" << status
                              << " elapsed_s=" << double(now - start) / second_ns
                              << " reason=" << summary_reason
                              << "\n  UDP    rx_hz=" << double(window_rx) * second_ns / (now - report)
                              << " gap_max_ms=" << (max_gap ? *max_gap / 1e6 : -1.)
                              << " age_ms=" << (last_rx ? (now - *last_rx) / 1e6 : -1.)
                              << "\n  CHECK  datagrams=" << j.at("datagrams")
                              << " protocol_valid=" << j.at("protocol_valid")
                              << " protocol_invalid="
                              << j.at("datagrams").get<uint64_t>() -
                                     j.at("protocol_valid").get<uint64_t>()
                              << "\n  FRAME  ";
                    if (!fresh)
                        std::cout << "status=" << (last_valid_rx ? "stale" : "unavailable")
                                  << " los_x=N/A los_y=N/A";
                    else {
                        const auto &f = last_frame;
                        std::cout << "id=" << f.frame_id
                                  << " version=" << unsigned(f.version)
                                  << " mode=0x" << std::hex << std::setw(2)
                                  << std::setfill('0') << unsigned(f.mode) << std::dec
                                  << std::setfill(' ')
                                  << " capture_time="
                                  << (!(f.flags & 2) ? "invalid" :
                                      f.approximate() ? "approximate" : "exact")
                                  << "\n         target_valid=" << f.target();
                        if (f.target())
                            std::cout << " los_x=" << f.x_raw / 100.
                                      << " los_y=" << f.y_raw / 100.;
                        else
                            std::cout << " los_x=N/A los_y=N/A";
                        std::cout << " units=" << (config.units.empty() ? "unspecified" : config.units);
                    }
                    if (fresh && last_mapped_angles)
                        std::cout << "\n  POLARITY alpha_rad=" << std::setprecision(4)
                                  << (*last_mapped_angles)[0]
                                  << " beta_rad=" << (*last_mapped_angles)[1];
                    else
                        std::cout << "\n  POLARITY alpha_rad=N/A beta_rad=N/A";
                    std::cout << std::endl;
                    window_rx = window_invalid = 0;
                    max_gap.reset();
                    report = now;
                }
                if (log && log->failed)
                    break;
            }
        } catch (const std::exception &e) {
            std::cerr << e.what() << '\n';
            if (log)
                log->put({{"type", "vision_error"}, {"reason", e.what()}});
            reason = "udp_io_error";
            result = 1;
        }

        const auto end = onboard_now_ns();
        const auto summary = udp->summary(end);
        const auto received = summary.at("datagrams").get<uint64_t>();
        const auto valid = summary.at("protocol_valid").get<uint64_t>();
        bool interrupted = !vision_running;
        if (!result) {
            if (interrupted) {
                result = 1;
                reason = "interrupted";
            } else if (!last_rx) {
                result = 3;
                reason = "no_datagrams";
            } else if (!last_protocol_error.empty()) {
                result = 1;
                reason = last_protocol_error;
            } else if (!last_valid_rx || end - *last_valid_rx >= second_ns) {
                result = 1;
                reason = "no_recent_valid_frame";
            }
        }
        if (log) {
            log->put(summary);
            log->close();
            if (log->failed || log->dropped) {
                result = 1;
                reason = "log_error";
            }
            log->finish(result, "vision_stop");
            if (log->failed) {
                result = 1;
                reason = "log_error";
            }
        }
        std::signal(SIGINT, sigint);
        std::signal(SIGTERM, sigterm);
        finish(!result ? "PASS" :
               interrupted && reason == "interrupted" ? "INCOMPLETE" : "FAIL",
               reason, result);
        const double duration = double(end - start) / second_ns;
        std::cout << std::fixed << std::setprecision(2)
                  << "  TOTAL  datagrams=" << received
                  << " protocol_invalid=" << received - valid
                  << " rx_avg_hz=" << (duration > 0 ? received / duration : 0.)
                  << " gap_max_ms=" << (session_max_gap ? *session_max_gap / 1e6 : -1.)
                  << std::endl;
        return result;
    }

    // Validate both configs before reserving UDP or creating any audit files.
    inline int control_main(int argc, char **argv) {
        constexpr auto usage = "control <device> <seconds|continuous> <baud> [new_session] [options]";
        constexpr auto default_config = "/root/rk3588_onboard/configs/flight-control.json";
        if (argc == 3 && std::string(argv[2]) == "--help") {
            std::cout << usage << '\n'
                      << "  Legacy: control <config> <device> <seconds|continuous> <baud> <new_session> [options]\n"
                      << "  Duration: 1..3600 seconds or continuous until stopped.\n"
                      << "  --config PATH         Core config (default " << default_config << ")\n"
                      << "  --vision-config PATH  hezi config (default " << board_vision_config << ")\n"
                      << "  --no-vision           Skip visual input\n"
                      << "  --enable-control-tx   Allow setpoints; new_session is optional\n"
                      << "  Time options: --odometry-hz=100 --strict-timesync-address --legacy-timesync\n"
                      << "  Without send permission, CONTROL_RESULT reports terminal diagnostics. "
                         "Arming and Offboard stay manual.\n";
            return 0;
        }
        const char *failure = "invalid_arguments";
        try {
            int option = 2;
            while (option < argc && argv[option][0] != '-')
                ++option;
            const int positional = option - 2;
            if (positional < 3 || positional > 5)
                throw std::invalid_argument(usage);
            const bool legacy = positional == 5;
            const int serial = legacy ? 3 : 2;
            const auto device = argv[serial];
            const auto baud = argv[serial + 2];
            const std::filesystem::path path = positional >= 4 ? argv[serial + 3] : "";
            const char *core_path = legacy ? argv[2] : default_config;
            const char *vision_path = board_vision_config;
            bool enabled = false, has_core_override = legacy, has_vision_override = false;
            bool no_vision = false, strict_timesync_address = false;
            int odometry_hz = 20;
            std::vector<char *> arguments{argv[0], device, argv[serial + 1], baud};
            for (int i = option; i < argc; ++i) {
                const std::string arg = argv[i];
                if (arg == "--enable-control-tx") {
                    enabled = true;
                } else if (arg == "--no-vision") {
                    no_vision = true;
                } else if (arg == "--config" || arg == "--vision-config") {
                    auto &present = arg == "--config" ? has_core_override : has_vision_override;
                    auto &file = arg == "--config" ? core_path : vision_path;
                    if (present || ++i >= argc || !argv[i][0] || argv[i][0] == '-')
                        throw std::invalid_argument(arg + " requires one path");
                    present = true;
                    file = argv[i];
                } else if (arg == "--odometry-hz=100" ||
                           arg == "--strict-timesync-address" ||
                           arg == "--legacy-timesync") {
                    arguments.push_back(argv[i]);
                    strict_timesync_address |= arg == "--strict-timesync-address";
                    if (arg == "--odometry-hz=100")
                        odometry_hz = 100;
                } else if (arg != "--sample-verified") {
                    throw std::invalid_argument("unknown control option: " + arg);
                }
            }
            if (no_vision && has_vision_override)
                throw std::invalid_argument("--no-vision conflicts with --vision-config");
            const auto serial_argc = static_cast<int>(arguments.size());
            arguments.push_back(nullptr);
            if (onboard_validate_control_args(serial_argc, arguments.data()))
                throw std::invalid_argument("invalid device, duration, baud or TIMESYNC options");

            failure = "invalid_control_config";
            bog::runtime::Json j;
            bog::GuidanceConfig c;
            double alpha, beta;
            bool ignored_hold;
            BoardHandoffConfig policy;
            try {
                std::ifstream input(core_path);
                if (!input || !(input >> j))
                    throw std::invalid_argument("cannot read config");
                policy = BoardHandoffConfig::parse(j);
                j.at("guidance").erase("target_loss_hold_timeout_s");
                auto shared = j;
                shared["guidance"]["target_loss_hold_timeout_s"] = policy.command_timeout / 1e9;
                c = bog::runtime::config(shared);
                if (policy.ground_standby_thrust && *policy.ground_standby_thrust >= c.thrust.hover)
                    throw std::invalid_argument("ground_standby_thrust must be below hover thrust");
                ignored_hold = j.at("guidance").erase("allow_unobserved_hold") != 0;
                alpha = bog::runtime::number(j.at("los_estimator").at("alpha"));
                beta = bog::runtime::number(j.at("los_estimator").at("beta"));
                c.validate();
                if (c.truth)
                    throw std::invalid_argument("control config truth must be false");
                bog::LosEstimator validate(c.camera_tilt, alpha, beta, c.direction_cutoff());
                if (c.visual_center())
                    j["los_estimator"]["center_los_cutoff_hz"] = c.center_los_cutoff_hz;
            } catch (const std::exception &e) {
                throw std::invalid_argument(std::string(core_path) + ": " + e.what());
            }
            if (ignored_hold)
                std::cerr << "deprecated guidance.allow_unobserved_hold ignored\n";

            std::optional<VisionConfig> vision_config;
            if (!no_vision) {
                failure = "invalid_vision_config";
                try {
                    vision_config = read_vision_config(vision_path);
                } catch (const std::exception &e) {
                    throw std::invalid_argument(std::string(vision_path) + ": " + e.what());
                }
            }

            const char *sitl_skip = std::getenv("BOG_SITL_SKIP_FUTURE_ODOMETRY");
            const bool sitl_skip_future_odometry = sitl_skip && std::strcmp(sitl_skip, "1") == 0;
            const char *sitl_resume = std::getenv("BOG_SITL_RESUME_PREARM_SYNC");
            const bool sitl_resume_prearm_sync = sitl_resume && std::strcmp(sitl_resume, "1") == 0;
            ControlLog log;
            BoardControl controller(c, alpha, beta, enabled, log, sitl_skip_future_odometry,
                                    sitl_resume_prearm_sync, policy);
            controller.link(device, baud);
            if (vision_config) {
                failure = "vision_open_error";
                controller.attach_vision(*vision_config, path.empty() ?
                                         "control-diagnostic" : path.filename().string());
            }

            if (!path.empty()) {
                failure = "session_directory";
                if (!std::filesystem::create_directory(path))
                    throw std::invalid_argument("new session directory required: " + path.string());
                failure = "log_error";
                j["board_runtime"] = {
                    {"log_version", 2},
                    {"control_hz", 50},
                    {"enable_control_tx", enabled},
                    {"device", device},
                    {"baud", baud},
                    {"config_path", core_path},
                    {"vision_config_path", vision_config ? bog::runtime::Json(vision_path) : nullptr},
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
                std::ofstream snapshot(path / "control.resolved.json");
                snapshot << j.dump(2) << '\n';
                snapshot.close();
                if (!snapshot)
                    throw std::runtime_error("cannot save resolved config");
                log.open(path / "control.jsonl");
            }

            std::ostringstream startup;
            startup << "CONTROL status=START\n"
                    << "  CONFIG    config=" << std::quoted(core_path)
                    << "\n            vision_config=" << std::quoted(vision_config ? vision_path : "disabled")
                    << "\n  SERIAL    device=" << std::quoted(device) << " baud=" << baud
                    << " odometry_request_hz=" << odometry_hz
                    << "\n  SESSION   duration_s=" << argv[serial + 1] << " tx_enabled=" << enabled
                    << "\n            session=" << std::quoted(path.empty() ? "none" : path.string()) << '\n';
            if (c.visual_center())
                startup << "  CONFIG    center_los_cutoff_hz=" << c.center_los_cutoff_hz << '\n';
            failure = "runtime_error";
            ControlConsole console(startup.str());
            controller.console(console);
            onboard_run_status transport{nullptr, "NOT_NEEDED", "NOT_STARTED", 0, 0};
            controller.hooks.run_status = &transport;
            onboard_control = &controller.hooks;
            onboard_sink_context = &controller;
            onboard_sink = [](const onboard_timesync *s, const onboard_odometry *o,
                              int64_t now, int, const char *reason, void *p) {
                try {
                    static_cast<BoardControl *>(p)->sample(*s, o, now, reason);
                    return 0;
                } catch (...) {
                    static_cast<BoardControl *>(p)->fault("state adapter exception");
                    return 1;
                }
            };
            control_rearm_requested = 0;
            const auto old_rearm = std::signal(SIGUSR1, request_control_rearm);
            int result = onboard_mavlink_main(serial_argc, arguments.data());
            std::signal(SIGUSR1, old_rearm);
            onboard_control = nullptr;
            onboard_sink = nullptr;
            onboard_sink_context = nullptr;
            controller.close_pending();
            log.close();

            const char *reason = transport.reason;
            const bool incomplete = transport.interrupted && !reason;
            if (incomplete) {
                reason = "interrupted";
                if (!enabled)
                    result = 1;
            } else if (!reason && !enabled) {
                reason = controller.diagnostic_issue();
                if (reason && !result)
                    result = 1;
            } else if (!reason && result) {
                reason = "no_px4_heartbeat";
            }
            if (log.failed || (!enabled && log.dropped)) {
                result = 1;
                reason = "log_error";
            }
            auto totals = controller.summary();
            totals["restore"] = transport.restore;
            totals["interval"] = transport.interval;
            totals["original_interval_us"] = transport.original_interval_us;
            totals["interrupted"] = bool(transport.interrupted);
            totals["reason"] = reason ? reason : "none";
            log.finish(result, "control_stop", totals);
            if (log.failed) {
                result = 1;
                reason = "log_error";
            }
            std::ostringstream output;
            output << "\nCONTROL_RESULT status="
                   << (incomplete && !log.failed && (enabled || !log.dropped) ? "INCOMPLETE" :
                       result ? "FAIL" : enabled ? "COMPLETE" : "PASS")
                   << " reason=" << (reason ? reason : "none")
                   << " exit=" << result << " restore=" << transport.restore << '\n'
                   << "  TOTAL     cycles=" << totals.at("cycle_id") << '\n';
            controller.print_last_setpoint(output, onboard_now_ns());
            output << "  SERIAL    control_tx_frames=" << totals.at("control_tx_frames")
                   << " serial_tx_frames=" << totals.at("serial_tx_frames")
                   << "\n            write_errors=" << totals.at("write_errors")
                   << " partial_writes=" << totals.at("partial_writes")
                   << " eagain=" << totals.at("eagain")
                   << " deadline_misses=" << totals.at("deadline_misses")
                   << "\n  INTERVAL  interval=" << transport.interval
                   << " original_interval_us=" << transport.original_interval_us << '\n';
            console.finish(output.str());
            return result;
        } catch (const std::exception &e) {
            const int result = std::strcmp(failure, "invalid_arguments") == 0 ||
                                       std::strncmp(failure, "invalid_", 8) == 0 ||
                                       std::strcmp(failure, "session_directory") == 0 ? 2 : 1;
            std::cerr << e.what() << '\n';
            std::cout << "CONTROL_RESULT status=FAIL reason=" << failure
                      << " exit=" << result << " restore=NOT_NEEDED" << std::endl;
            return result;
        }
    }
} // namespace onboard
