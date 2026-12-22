#include "bearing_only_guidance_core/guidance.hpp"
#include <cmath>
#include <stdexcept>
namespace bog {
namespace {
// 有界缓存按到达顺序保存，不排序。
template <class T>
void push(std::deque<T> &q, const T &v, std::size_t size = 100) {
  if (q.size() == size)
    q.pop_front();
  q.push_back(v);
}
// 反向选择最后到达且满足条件的样本。
template <class T, class F>
std::optional<T> latest(const std::deque<T> &q, F predicate) {
  for (auto i = q.rbegin(); i != q.rend(); ++i)
    if (predicate(*i))
      return *i;
  return {};
}
} // namespace
void GuidanceConfig::validate() const {
  pn.validate();
  thrust.validate();
  if ((attitude_mode != "pn" && attitude_mode != "center" &&
       attitude_mode != "blend") ||
      !std::isfinite(blend_weight) || blend_weight < 0 || blend_weight > 1 ||
      !std::isfinite(camera_tilt) || !std::isfinite(center_los_cutoff_hz) ||
      center_los_cutoff_hz <= 0 || (loss_timeout && *loss_timeout <= 0))
    throw std::invalid_argument("invalid tracking config");
}
Guidance::Guidance(const GuidanceConfig &config) : config_(config) {
  config_.validate();
}
void Guidance::clear_execution() {
  last_command_.reset();
  last_publish_.reset();
  hold_.reset();
  last_valid_los_.reset();
  first_recovery_sample_.reset();
  last_recovery_sample_.reset();
}
void Guidance::invalidate(const std::string &reason) {
  // 执行期间失效会锁存故障；真值模式也覆盖尚未首次发布的接管阶段。
  locked_ = locked_ || active_ || previous_engaged_ ||
            (config_.truth && !modes_.empty() && modes_.back().armed &&
             modes_.back().offboard);
  truths_.clear();
  estimates_.clear();
  clear_execution();
  truth_time_.reset();
  tracking_.clear();
  holds_.clear();
  modes_.clear();
  since_.reset();
  position_preview_ = false;
  fixed_heading_.reset();
  nominal_heading_.reset();
  active_ = false;
  fault_ = reason;
  truth_gap_.reset();
}
void Guidance::odometry(const OdometryState &s) {
  if (odometry_epoch_ && *odometry_epoch_ != s.epoch)
    invalidate("odometry continuity changed");
  odometry_epoch_ = s.epoch;
  if (!s.attitude.coeffs().allFinite() ||
      std::abs(s.attitude.norm() - 1.0) > 0.001) {
    invalidate("invalid odometry attitude");
    return;
  }
  attitude(s.stamp, s.attitude);
  const auto r = s.attitude.toRotationMatrix();
  const double heading = std::atan2(r(1, 0), r(0, 0));
  // An unavailable velocity must not discard an otherwise usable position hold.
  if (s.velocity.allFinite())
    tracking({s.stamp, s.velocity, heading, true, {}});
  else
    push(tracking_, TrackingState{s.stamp, s.velocity, heading, false, {}});
  hold_position({s.stamp, s.position, heading, s.position.allFinite(), {}});
}
void Guidance::position(const LocalState &v) {
  tracking({v.stamp, v.velocity, v.heading, v.velocity_valid, v.resets});
  hold_position({v.stamp, v.position, v.heading, v.position_valid, v.resets});
}
void Guidance::tracking(const TrackingState &v) {
  if (tracking_reset_ && *tracking_reset_ != v.resets)
    invalidate("local estimator reset");
  tracking_reset_ = v.resets;
  if (!tracking_.empty() && v.stamp < tracking_.back().stamp)
    invalidate("velocity time moved backward");
  auto sample = v;
  sample.valid = v.valid && v.velocity.allFinite() && std::isfinite(v.heading);
  push(tracking_, sample);
}
void Guidance::hold_position(const HoldState &v) {
  if (hold_reset_ && *hold_reset_ != v.resets)
    invalidate("local estimator reset");
  hold_reset_ = v.resets;
  if (!holds_.empty() && v.stamp < holds_.back().stamp)
    invalidate("position time moved backward");
  // Retain invalid samples so an older valid position cannot mask invalidity.
  push(holds_, v);
}
void Guidance::intention(Time stamp, bool offboard) {
  push(intentions_, std::make_pair(stamp, offboard), 10);
}
void Guidance::mode(const FlightMode &v) {
  if (!modes_.empty() && v.stamp < modes_.back().stamp)
    invalidate("control mode time moved backward");
  push(modes_, v, 10);
}
void Guidance::attitude(Time stamp, const Quat &q, int counter) {
  if (attitude_reset_ && counter != *attitude_reset_)
    invalidate("attitude estimator reset");
  attitude_reset_ = counter;
  if (!attitudes_.empty() && stamp < attitudes_.back().first)
    invalidate("attitude time moved backward");
  push(attitudes_, std::make_pair(stamp, q));
}
void Guidance::estimate(const Estimate &v) {
  auto segment = std::make_pair(v.run_id, v.epoch);
  if (!v.run_id.empty()) {
    if (estimate_segment_ && segment.first != estimate_segment_->first)
      invalidate("LOS observation source changed");
    else if (estimate_segment_ && segment.second != estimate_segment_->second) {
      estimates_.clear();
      first_recovery_sample_.reset();
      last_recovery_sample_.reset();
    }
    estimate_segment_ = segment;
  }
  push(estimates_, v);
}
void Guidance::truth(const GuidanceInput &v) {
  if (!config_.truth)
    return;
  auto segment = std::make_pair(v.run_id, v.epoch);
  if (truth_segment_ && segment != *truth_segment_)
    invalidate("truth segment changed");
  else if (truth_time_ && v.stamp < *truth_time_)
    invalidate("truth time moved backward");
  truth_segment_ = segment;
  truth_time_ = v.stamp;
  push(truths_, v);
}
std::optional<Quat> Guidance::actual(Time now) const {
  auto v = latest(attitudes_, [&](auto &x) {
    return x.first <= now && now - x.first <= age;
  });
  if (v)
    return v->second;
  return {};
}
ControlOutput Guidance::tick(Time now, bool external_handoff) {
  if (last_now_ && now < *last_now_) {
    last_estimate_publication_.reset();
    invalidate("simulation time moved backward");
  } else if (last_now_ && now - *last_now_ > 500000000)
    invalidate("control cycle gap exceeded 0.5 s");
  last_now_ = now;
  auto local = latest(tracking_, [&](auto &v) { return v.stamp <= now; });
  auto hold = latest(holds_, [&](auto &v) { return v.stamp <= now; });
  auto flight = latest(modes_, [&](auto &v) { return v.stamp <= now; });
  // 接管以飞控实际报告为准；与后续的时效和发布检查分开。
  bool engaged = flight && flight->armed && flight->offboard;
  const bool was_engaged = previous_engaged_;
  if (previous_engaged_ && !engaged)
    since_.reset();
  previous_engaged_ = engaged;
  auto intention = latest(intentions_, [&](auto &v) { return v.first <= now; });
  // 只有实际离开且用户不再请求 Offboard，才解除故障锁存。
  if (flight && !flight->offboard && !(intention && intention->second))
    locked_ = false;
  if (flight && !engaged) {
    active_ = false;
    fixed_heading_.reset();
    if (was_engaged || config_.truth)
      clear_execution();
  } else {
    position_preview_ = false;
    if (!was_engaged) {
      first_recovery_sample_.reset();
      last_recovery_sample_.reset();
    }
  }
  ControlOutput out;
  out.stamp = now;
  out.engaged = engaged;
  if (engaged && !config_.align_yaw && !fixed_heading_ && local &&
      now - local->stamp <= age &&
      std::isfinite(local->heading))
    fixed_heading_ = local->heading;
  std::optional<GuidanceInput> input;
  std::optional<std::string> wait;
  const bool visual_center = config_.visual_center();
  const auto actual_attitude = visual_center ? actual(now) : std::optional<Quat>{};
  // 真值短时缺口允许转位置保持；估计器模式另有目标丢失宽限。
  if (config_.truth) {
    input = latest(truths_, [&](auto &v) {
      return v.stamp <= now && now - v.stamp <= age;
    });
    if (input)
      truth_gap_.reset();
    else if (active_) {
      if (!truth_gap_)
        truth_gap_ = truths_.empty() ? now : truths_.back().stamp;
      if (now - *truth_gap_ <= 500000000)
        wait = "waiting for fresh truth snapshot";
    }
  } else {
    auto m =
        latest(estimates_, [&](auto &v) { return v.publish_stamp <= now; });
    if (m)
      last_estimate_publication_ = m->publish_stamp;
    if (last_estimate_publication_ && now - *last_estimate_publication_ > age)
      invalidate("LOS estimator publication timeout");
    else if (m && m->status == RESET)
      invalidate("LOS estimator: " + m->reason);
    else if (engaged && hold && now - hold->stamp > age)
      invalidate("local odometry timeout");
    else if (!m)
      wait = "waiting for visual observation";
    else if (m->status != OK || !m->los_valid)
      wait = m->reason;
    else if (m->direction_only != visual_center)
      wait = "LOS source does not match attitude guidance mode";
    else if (!visual_center && !m->rate_valid)
      wait = m->reason;
    else if (m->stamp > now || now - m->stamp > age)
      wait = "stale LOS observation";
    else if (visual_center) {
      if (!actual_attitude || !actual_attitude->coeffs().allFinite() ||
          std::abs(actual_attitude->norm() - 1) > .001)
        wait = "missing or stale actual attitude for centering";
      else if (!m->los.allFinite() || std::abs(m->los.norm() - 1) > 1e-6)
        wait = "invalid LOS direction";
      else {
        input = GuidanceInput{m->stamp, {m->los, Vec::Constant(nan()), nan()},
                              yaw(*actual_attitude), Vec::Constant(nan()),
                              *actual_attitude, nan(), m->run_id, m->epoch,
                              m->receive_stamp};
        last_valid_los_ = m->stamp;
      }
    }
    else if (!local || now - local->stamp > age || !local->valid ||
             !local->velocity.allFinite())
      wait = "current tracking velocity unavailable";
    else if (!m->velocity_valid || m->velocity_stamp > m->stamp ||
             m->stamp - m->velocity_stamp > age || !m->velocity.allFinite())
      wait = "missing observation-time velocity";
    else if (!m->los.allFinite() || !m->rate.allFinite() ||
             std::abs(m->los.norm() - 1) > 1e-6)
      wait = "invalid LOS estimate fields";
    else {
      // LOS 模式不需要目标距离；接近速度采用本机沿 LOS 的速度近似。
      input = GuidanceInput{
          m->stamp,         {m->los, m->rate, m->velocity.dot(m->los)},
          local->heading,   local->velocity,
          Quat::Identity(), nan(),
          m->run_id,        m->epoch,
          m->receive_stamp};
      last_valid_los_ = m->stamp;
    }
    if (!input) {
      first_recovery_sample_.reset();
      last_recovery_sample_.reset();
    } else if (hold_ || position_preview_) {
      if (!last_recovery_sample_ || input->stamp > *last_recovery_sample_) {
        if (!first_recovery_sample_)
          first_recovery_sample_ = input->stamp;
        last_recovery_sample_ = input->stamp;
      }
      if (*last_recovery_sample_ - *first_recovery_sample_ < age) {
        input.reset();
        wait = "confirming visual recovery";
      } else {
        first_recovery_sample_.reset();
        last_recovery_sample_.reset();
      }
    }
  }
  out.input = input;
  double heading = nan();
  if (input && !visual_center) {
    try {
      out.allocation = acceleration(input->geo, input->velocity, config_.pn);
    } catch (const std::exception &e) {
      invalidate(std::string("PN acceleration: ") + e.what());
      out.state = "fault";
      out.reason = fault_;
      return out;
    }
    if (config_.align_yaw) {
      heading = nominal_heading_.value_or(input->heading);
      const double horizontal_min = config_.truth ? 1e-6 : los_horizontal_min;
      if (std::hypot(input->geo.los.x(), input->geo.los.y()) > horizontal_min)
        heading = std::atan2(input->geo.los.y(), input->geo.los.x());
    } else
      heading = fixed_heading_.value_or(input->heading);
    nominal_heading_ = heading;
  } else if (input)
    heading = input->heading;
  out.heading = heading;
  std::optional<std::string> reason;
  if (engaged && !visual_center && !config_.align_yaw && !fixed_heading_ &&
      (config_.truth || input))
    reason = "missing or stale local heading for yaw hold";
  else if ((!input && !wait) || !flight || now - flight->stamp > 1200000000)
    reason = (locked_ || (!config_.truth && !input && !wait))
                 ? fault_
                 : "missing or stale truth/control mode";
  else if (!external_handoff && last_publish_ && now - *last_publish_ > age)
    reason = "control publication gap exceeded 100 ms";
  if (reason) {
    bool established = active_ || since_ || locked_;
    // Before any visual estimate exists, a recovered startup fault is history,
    // not the reason we are still waiting. Keep fault and send decisions intact.
    if (!engaged && !established && !config_.truth && estimates_.empty() && !input &&
        !wait && flight && now - flight->stamp <= 1200000000)
      reason = "waiting for visual observation";
    if (active_ || since_)
      invalidate(*reason);
    out.state = established ? "fault" : "preview";
    out.reason = *reason;
    since_.reset();
    return out;
  }
  if (locked_) {
    out.state = "fault";
    out.reason = "fault latched: manually leave Offboard before re-entry";
    since_.reset();
    return out;
  }
  // 有效输入启动心跳预热；ready 仅表示本地预热时间满足要求。
  if (!since_)
    since_ = now;
  out.ready = now - *since_ > 1000000000;
  out.heartbeat = true;
  out.interface = Interface::attitude;
  out.reason = out.ready ? "ready: switch to Offboard using the mode switch"
                         : "priming heartbeat (>1 s)";
  if (external_handoff && wait) {
    out.state = "preview";
    out.reason = *wait;
    out.heartbeat = false;
    out.interface = Interface::none;
    return out;
  }
  bool grace =
      !config_.loss_timeout ||
      (last_valid_los_ && now - *last_valid_los_ < *config_.loss_timeout);
  // 仅目标暂不可用且仍在宽限内时，重复最后已成功发布的姿态/推力。
  if (engaged && !config_.truth && wait && last_command_ && grace &&
      local && local->valid && now - local->stamp <= age &&
      local->velocity.allFinite() && actual(now)) {
    out.attitude = last_command_;
    out.send = true;
    out.state = "holding_last_command";
    out.reason =
        "target unavailable: repeating last published attitude and thrust";
    return out;
  }
  const bool hold_available = hold && now - hold->stamp <= age && hold->valid &&
                              hold->position.allFinite() && std::isfinite(hold->heading);
  if (wait && (engaged || !config_.truth)) {
    last_command_.reset();
    if (!hold_available) {
      if (config_.truth) {
        invalidate("missing or stale local position for hold");
        out.state = "fault";
        out.reason = fault_;
      } else {
        clear_execution();
        since_.reset();
        position_preview_ = false;
        out.state = engaged ? "hold_unavailable" : "preview";
        out.reason = "missing or invalid local position/heading for hold";
      }
      out.ready = false;
      out.heartbeat = false;
      out.interface = Interface::none;
      return out;
    }
    // 进入保持时仅锁存一次位置，避免目标随本机移动。
    if (engaged && !hold_)
      hold_ = std::make_pair(hold->position, hold->heading);
    position_preview_ = !engaged;
    out.interface = Interface::position;
    out.state = engaged ? "holding" : "preview";
    out.reason = *wait;
    out.position = engaged ? hold_->first : hold->position;
    out.heading = engaged ? (config_.align_yaw ? hold_->second :
                             fixed_heading_.value_or(hold_->second)) :
                            hold->heading;
    out.send = engaged && (!last_publish_ || *last_publish_ != now);
  } else if (input && !wait) {
    position_preview_ = false;
    try {
      auto previous = last_command_
                          ? std::optional<Quat>(last_command_->quaternion)
                          : std::optional<Quat>{};
      // 首次执行必须取得新鲜实际姿态，不能从占位四元数初始化。
      if (engaged && !previous && !visual_center) {
        previous = actual(now);
        if (!previous)
          throw std::invalid_argument("missing or stale actual attitude for "
                                      "initialization or fallback");
      }
      const Vec optical_axis = camera_axes(config_.camera_tilt).row(0).transpose();
      if (visual_center) {
        const AttitudeCommand reference{*actual_attitude, 0, config_.thrust.upper,
                                        false, false, {}, {}};
        out.attitude = apply_attitude_guidance(
            reference, optical_axis, input->geo.los, "center", config_.blend_weight,
            config_.thrust, previous);
        out.attitude->pn.reset();
      } else {
        // 转换函数仅在退化分支需要实际姿态。
        auto command =
            convert_acceleration(out.allocation->command, heading, config_.thrust,
                                 previous, actual(now));
        out.attitude = apply_attitude_guidance(
            command, optical_axis, input->geo.los, config_.attitude_mode,
            config_.blend_weight, config_.thrust, previous);
      }
      if (engaged) {
        hold_.reset();
        out.state = "tracking";
        out.reason = visual_center ? "attitude Offboard active (center)"
                                   : "attitude Offboard active (pn)";
        out.send = !last_publish_ || *last_publish_ != now;
      }
    } catch (const std::exception &e) {
      if (!engaged) {
        out.preview_error = e.what();
        out.attitude.reset();
        if (!config_.truth) {
          out.reason = "attitude preview unavailable";
          position_preview_ = hold_available;
          if (hold_available) {
            out.interface = Interface::position;
            out.position = hold->position;
            out.heading = hold->heading;
          } else {
            since_.reset();
            out.ready = out.heartbeat = false;
            out.interface = Interface::none;
          }
        }
      }
      if (engaged) {
        invalidate(e.what());
        out.state = "fault";
        out.reason = e.what();
        out.heartbeat = false;
        out.interface = Interface::none;
        since_.reset();
      }
    }
  }
  return out;
}
void Guidance::published(const ControlOutput &o) {
  if (!o.engaged || !o.send || !o.heartbeat || o.interface == Interface::none)
    throw std::invalid_argument("cannot acknowledge absent command");
  // 仅成功发布更新看门狗；重复旧指令不刷新有效 LOS 时间。
  last_publish_ = o.stamp;
  if (o.interface == Interface::attitude) {
    if (!o.attitude)
      throw std::invalid_argument("missing attitude command");
    if (o.state != "holding_last_command") {
      last_command_ = o.attitude;
      active_ = true;
    }
  } else
    active_ = true;
}
} // namespace bog
