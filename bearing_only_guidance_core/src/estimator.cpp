#include "bearing_only_guidance_core/estimator.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace bog {
namespace {
// 保留能改变单位视线方向的切向分量。
Vec tangent(const Vec &u, const Vec &v) { return v - u.dot(v) * u; }
// 按到达顺序保留最近 200 项，限制缓存大小。
template <class T> void bounded_push(std::deque<T> &q, const T &v) {
  if (q.size() == 200)
    q.pop_front();
  q.push_back(v);
}
} // namespace
LosEstimator::LosEstimator(double tilt, double alpha, double beta,
                           std::optional<double> direction_cutoff_hz)
    : tilt_(tilt), alpha_(alpha), beta_(beta),
      direction_cutoff_hz_(direction_cutoff_hz) {
  for (double v : {alpha, beta})
    if (!std::isfinite(v) || v <= 0 || v > 1)
      throw std::invalid_argument("alpha and beta must be finite in (0,1]");
  if (!std::isfinite(tilt))
    throw std::invalid_argument("invalid tilt");
  if (direction_cutoff_hz_ &&
      (!std::isfinite(*direction_cutoff_hz_) || *direction_cutoff_hz_ <= 0))
    throw std::invalid_argument("center_los_cutoff_hz must be finite and positive");
}
void LosEstimator::reset(const std::string &reason) {
  attitudes_.samples.clear();
  states_.samples.clear();
  velocities_.clear();
  pending_.clear();
  filter_.reset();
  result_.reset();
  observation_time_.reset();
  last_due_.reset();
  first_due_.reset();
  seen_.clear();
  event_ = {{RESET, reason}};
}
void LosEstimator::odometry(const OdometryState &s) {
  if (odometry_epoch_ && *odometry_epoch_ != s.epoch)
    reset("odometry continuity changed");
  odometry_epoch_ = s.epoch;
  if (!s.attitude.coeffs().allFinite() ||
      std::abs(s.attitude.norm() - 1.0) > 0.001) {
    reset("invalid odometry attitude");
    return;
  }
  attitude(s.stamp, s.attitude);
  velocity(s.stamp, s.velocity, s.velocity.allFinite());
  states_.add(s);
}
void LosEstimator::attitude(Time stamp, const Quat &q, int counter) {
  if (attitude_reset_ && counter != *attitude_reset_)
    reset("attitude estimator reset");
  attitude_reset_ = counter;
  try {
    attitudes_.add(stamp, q);
  } catch (const std::invalid_argument &e) {
    reset(e.what());
  }
}
void LosEstimator::velocity(Time stamp, const Vec &v, bool valid,
                            const std::vector<int> &counter) {
  if (position_reset_ && counter != *position_reset_)
    reset("local estimator reset");
  position_reset_ = counter;
  if (!velocities_.empty() && stamp < velocities_.back().stamp)
    reset("velocity time moved backward");
  bounded_push(velocities_, Velocity{stamp, v, valid && v.allFinite()});
}
void LosEstimator::observe(const Observation &o) {
  auto segment = std::make_pair(o.run_id, o.epoch);
  if (segment_ && segment == *segment_ &&
      std::find(seen_.begin(), seen_.end(), o.stamp) != seen_.end())
    return;
  if ((segment_ && segment != *segment_) ||
      (observation_time_ && o.stamp < *observation_time_)) {
    pending_.clear();
    filter_.reset();
    result_.reset();
    observation_time_.reset();
    last_due_.reset();
    first_due_.reset();
    seen_.clear();
    if (!event_ || event_->first != RESET)
      event_ = {{WAITING_ATTITUDE, "observation continuity changed"}};
  }
  segment_ = segment;
  if (observation_time_ && o.stamp == *observation_time_)
    return;
  observation_time_ = o.stamp;
  bounded_push(seen_, o.stamp);
  bounded_push(pending_, o);
}
Estimate LosEstimator::update(const Observation &o, const Quat &q) {
  Vec u = los_ned(o.alpha, o.beta, q, tilt_);
  Estimate r;
  r.stamp = o.stamp;
  r.receive_stamp = o.receive_stamp;
  r.run_id = o.run_id;
  r.epoch = o.epoch;
  r.los = u;
  r.los_valid = true;
  if (direction_cutoff_hz_) {
    if (filter_ && o.stamp > filter_->stamp && o.stamp - filter_->stamp <= age &&
        filter_->los.dot(u) > -1.0 + 1e-9) {
      const double dt = double(o.stamp - filter_->stamp) / 1e9;
      const double weight =
          -std::expm1(-2 * std::acos(-1.) * *direction_cutoff_hz_ * dt);
      r.los = unit(Vec((1 - weight) * filter_->los + weight * u));
    }
    filter_ = Filter{o.stamp, r.los, {}};
    r.direction_only = true;
    r.status = OK;
    r.reason = "ok";
    const double horizontal = std::hypot(r.los.x(), r.los.y());
    r.elevation = std::atan2(-r.los.z(), horizontal);
    if (horizontal > los_horizontal_min)
      r.azimuth = std::atan2(r.los.y(), r.los.x());
    return r;
  }
  r.status = WAITING_RATE;
  r.reason = "initializing angular rate";
  for (auto i = velocities_.rbegin(); i != velocities_.rend(); ++i)
    if (o.stamp >= i->stamp && o.stamp - i->stamp <= age) {
      if (i->valid) {
        r.velocity_stamp = i->stamp;
        r.velocity = i->value;
        r.velocity_valid = true;
      }
      break;
    }
  if (!states_.samples.empty()) {
    r.velocity_valid = false;
    if (auto match = states_.at(o.stamp, now_.value_or(o.stamp))) {
      r.velocity = match->state.velocity;
      r.velocity_stamp = o.stamp;
      r.velocity_valid = r.velocity.allFinite();
    }
  }
  if (filter_ && o.stamp > filter_->stamp &&
      o.stamp - filter_->stamp <= age) {
    const auto &f = *filter_;
    const double dt = double(o.stamp - f.stamp) / 1e9;
    Vec predicted = f.los;
    if (f.rate)
      predicted = (f.los + dt * *f.rate).normalized();
    // 近乎反向的样本无法确定转动方向，从当前观测重新初始化。
    if (predicted.dot(u) > -1.0 + 1e-9) {
      const Vec residual = u - predicted;
      if (f.rate) {
        r.los = (predicted + alpha_ * residual).normalized();
        r.rate = tangent(r.los, tangent(predicted, *f.rate) + beta_ * residual / dt);
      } else {
        r.rate = tangent(u, residual / dt);
      }
      r.rate_valid = true;
      r.status = OK;
      r.reason = "ok";
    }
  }
  filter_ = Filter{o.stamp, r.los,
                   r.rate_valid ? std::optional<Vec>(r.rate) : std::nullopt};
  const double horizontal = std::hypot(r.los.x(), r.los.y());
  r.elevation = std::atan2(-r.los.z(), horizontal);
  if (horizontal > los_horizontal_min) {
    r.azimuth = std::atan2(r.los.y(), r.los.x());
    if (r.rate_valid) {
      r.azimuth_rate = (r.los.x() * r.rate.y() - r.los.y() * r.rate.x()) /
                       (horizontal * horizontal);
      r.elevation_rate = -r.rate.z() / horizontal;
    }
  }
  return r;
}
Estimate LosEstimator::state(Time now, Status status,
                             const std::string &reason) const {
  Estimate r;
  r.stamp = last_due_.value_or(0);
  r.publish_stamp = now;
  if (segment_) {
    r.run_id = segment_->first;
    r.epoch = segment_->second;
  }
  r.status = status;
  r.reason = reason;
  return r;
}
Estimate LosEstimator::tick(Time now, const std::function<void(const Estimate &)> &processed) {
  if (now_ && now < *now_)
    reset("simulation time moved backward");
  now_ = now;
  // 重置事件优先返回一次，避免将断段后的结果当作连续估计。
  if (event_) {
    auto e = *event_;
    event_.reset();
    return state(now, e.first, e.second);
  }
  bool waiting = false, expired = false;
  while (!pending_.empty() && pending_.front().stamp <= now) {
    auto o = pending_.front();
    last_due_ = o.stamp;
    if (!first_due_)
      first_due_ = o.stamp;
    if (now - o.stamp > age) {
      expired = true;
      if (direction_cutoff_hz_)
        filter_.reset();
      if (processed)
        processed(state(now, INPUT_TIMEOUT, "observation expired"));
      pending_.pop_front();
      continue;
    }
    if (!o.valid || !std::isfinite(o.alpha) || !std::isfinite(o.beta)) {
      pending_.pop_front();
      filter_.reset();
      Estimate r;
      r.stamp = o.stamp;
      r.receive_stamp = o.receive_stamp;
      r.run_id = o.run_id;
      r.epoch = o.epoch;
      r.status = !o.valid && (!o.status || *o.status == 3 ||
                              o.reason == "OUTSIDE_IMAGE" ||
                              o.reason == "BEHIND_CAMERA")
                     ? TARGET_LOST
                     : INVALID_INPUT;
      r.reason = o.reason.empty()
                     ? (!o.valid ? "target lost" : "non-finite observation")
                     : o.reason;
      result_ = r;
      if (processed)
        processed(*result_);
      continue;
    }
    // 必须已有不晚于 now 的右侧姿态样本；不向观测时刻外推姿态。
    bool eligible = std::any_of(
        attitudes_.samples.begin(), attitudes_.samples.end(),
        [&](const auto &x) { return o.stamp <= x.first && x.first <= now; });
    auto q = eligible ? attitudes_.at(o.stamp) : std::optional<Quat>{};
    if (!states_.samples.empty()) {
      auto match = states_.at(o.stamp, now);
      q = match ? std::optional<Quat>{match->state.attitude} : std::optional<Quat>{};
    }
    if (!q) {
      waiting = true;
      break;
    }
    pending_.pop_front();
    result_ = update(o, *q);
    if (processed)
      processed(*result_);
  }
  std::optional<Time> at, vt;
  for (auto i = attitudes_.samples.rbegin(); i != attitudes_.samples.rend();
       ++i)
    if (i->first <= now) {
      at = i->first;
      break;
    }
  for (auto i = velocities_.rbegin(); i != velocities_.rend(); ++i)
    if (i->stamp <= now) {
      vt = i->stamp;
      break;
    }
  // 分别检查观测、姿态和速度是否超龄，发布旧结果不能刷新观测年龄。
  if (direction_cutoff_hz_)
    vt.reset();
  bool timeout = first_due_ && now - *first_due_ > age &&
                 (!at || (!direction_cutoff_hz_ && !vt));
  for (auto t : {last_due_, at, vt})
    if (t && now - *t > age)
      timeout = true;
  if (timeout) {
    filter_.reset();
    result_.reset();
    return state(now, INPUT_TIMEOUT, "input older than 100 ms");
  }
  if (result_ && now - result_->stamp <= age) {
    auto r = *result_;
    r.publish_stamp = now;
    return r;
  }
  if (expired) {
    filter_.reset();
    return state(now, INPUT_TIMEOUT,
                 "observation could not be matched within 100 ms");
  }
  bool startup = !last_due_;
  bool wait = waiting || !at || startup;
  return state(now, wait ? WAITING_ATTITUDE : INPUT_TIMEOUT,
               wait ? "waiting for inputs or attitude bracket"
                    : "no fresh matched observation");
}
} // namespace bog
