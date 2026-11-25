#include "bearing_only_guidance_core/estimator.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace bog {
namespace {
// 将方位角或方位残差折回 [-pi, pi]，避免跨周跳变。
double wrap(double x) { return std::atan2(std::sin(x), std::cos(x)); }
// 按到达顺序保留最近 200 项，限制缓存大小。
template <class T> void bounded_push(std::deque<T> &q, const T &v) {
  if (q.size() == 200)
    q.pop_front();
  q.push_back(v);
}
} // namespace
LosEstimator::LosEstimator(double tilt, double alpha, double beta)
    : tilt_(tilt), alpha_(alpha), beta_(beta) {
  for (double v : {alpha, beta})
    if (!std::isfinite(v) || v <= 0 || v > 1)
      throw std::invalid_argument("alpha and beta must be finite in (0,1]");
  if (!std::isfinite(tilt))
    throw std::invalid_argument("invalid tilt");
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
  double a = std::atan2(u.y(), u.x()),
         e = std::atan2(-u.z(), std::hypot(u.x(), u.y()));
  Estimate r;
  r.stamp = o.stamp;
  r.receive_stamp = o.receive_stamp;
  r.run_id = o.run_id;
  r.epoch = o.epoch;
  r.los = u;
  r.azimuth = a;
  r.elevation = e;
  r.los_valid = true;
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
  // 近竖直视线的方位角不稳定，保留方向但重新初始化导数。
  if (std::hypot(u.x(), u.y()) <= 1e-3) {
    filter_.reset();
    r.reason = "near vertical LOS; angular rate unavailable";
    return r;
  }
  if (!filter_ || o.stamp - filter_->stamp <= 0 ||
      o.stamp - filter_->stamp > age) {
    filter_ = Filter{o.stamp, a, e, {}, {}};
    return r;
  }
  auto f = *filter_;
  double dt = double(o.stamp - f.stamp) / 1e9, da, de;
  // 第二帧用差分；之后按预测、残差校正执行 α-β 滤波。
  if (!f.da) {
    da = wrap(a - f.a) / dt;
    de = (e - f.e) / dt;
  } else {
    double pa = wrap(f.a + *f.da * dt), pe = f.e + *f.de * dt,
           ra = wrap(a - pa), re = e - pe;
    a = wrap(pa + alpha_ * ra);
    e = pe + alpha_ * re;
    da = *f.da + beta_ * ra / dt;
    de = *f.de + beta_ * re / dt;
  }
  filter_ = Filter{o.stamp, a, e, da, de};
  double c = std::cos(e), s = std::sin(e), ca = std::cos(a), sa = std::sin(a);
  r.los = Vec(c * ca, c * sa, -s);
  // 将滤波后的方位/仰角导数转换为 NED 单位视线导数。
  r.rate = Vec(-c * sa * da - s * ca * de, c * ca * da - s * sa * de, -c * de);
  r.azimuth = a;
  r.elevation = e;
  r.azimuth_rate = da;
  r.elevation_rate = de;
  r.rate_valid = true;
  r.status = OK;
  r.reason = "ok";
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
Estimate LosEstimator::tick(Time now) {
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
  bool timeout = first_due_ && now - *first_due_ > age && (!at || !vt);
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
