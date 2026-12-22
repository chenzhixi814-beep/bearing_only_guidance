#include "bearing_only_guidance_core/guidance.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace bog;
void check(bool value, const char *reason) {
  if (!value)
    throw std::runtime_error(reason);
}
GuidanceConfig config() {
  return {{3, 60},
          {1. / 6, .03, 1},
          false,
          true,
          "pn",
          .5,
          0,
          3000000000};
}
Estimate sample(Time t, Status status = OK) {
  Estimate e;
  e.stamp = e.publish_stamp = e.velocity_stamp = t;
  e.run_id = "test";
  e.los = Vec(1, 0, 0);
  e.rate = Vec(0, .1, 0);
  e.velocity = Vec(5, 0, 0);
  e.los_valid = status == OK;
  e.rate_valid = e.velocity_valid = true;
  e.status = status;
  e.reason = "test";
  return e;
}
void feed(Guidance &g, Time t, Status status = OK, double x = 0,
          bool offboard = true, unsigned epoch = 0, bool direction_only = false) {
  g.position({t, {x, 0, -10}, {2, 0, 0}, .4, true, true, {0, 0, 0, 0, 0}});
  g.mode({t, true, offboard});
  g.attitude(t, Quat::Identity());
  auto estimate = sample(t, status);
  estimate.epoch = epoch;
  estimate.direction_only = direction_only;
  g.estimate(estimate);
}
void visual_center_test() {
  const Time start = 1000000000;
  for (double tilt : {0., std::acos(-1.) / 18, -std::acos(-1.) / 18}) {
    auto c = config();
    c.attitude_mode = "center";
    c.camera_tilt = tilt;
    c.align_yaw = false;
    LosEstimator estimator(tilt, .85, .18, c.direction_cutoff());
    estimator.attitude(start, Quat::Identity());
    estimator.observe({start, 0, 0, true, "center", 0, {}, ""});
    auto e = estimator.tick(start);
    const Vec axis(std::sin(tilt), 0, -std::cos(tilt));
    check(e.direction_only && e.los_valid && e.status == OK && !e.rate_valid &&
              !e.velocity_valid && (e.los - axis).norm() < 1e-12,
          "first centered observation follows the configured optical axis");
    Guidance guidance(c);
    guidance.mode({start, true, true});
    guidance.attitude(start, Quat::Identity());
    guidance.estimate(e);
    auto centered = guidance.tick(start);
    check(centered.send && !centered.allocation && !centered.attitude->pn &&
              centered.attitude->quaternion.angularDistance(Quat::Identity()) < 1e-12,
          "a centered target needs no correction at nonzero installation tilt");
    const auto control = start + 20000000;
    const Quat actual(Eigen::AngleAxisd(.2, Vec::UnitY()));
    guidance.attitude(control, actual);
    const auto command = guidance.tick(control);
    check(command.attitude &&
              (command.attitude->quaternion * axis - axis).norm() < 1e-12 &&
              command.attitude->thrust == c.thrust.upper,
          "center corrects from the current body attitude at the configured thrust");
    e.rate = {1e8, -1e8, 1e8};
    e.rate_valid = true;
    guidance.estimate(e);
    const auto noisy_rate = guidance.tick(control);
    check(noisy_rate.attitude && noisy_rate.attitude->quaternion.angularDistance(
              command.attitude->quaternion) < 1e-12,
          "rate noise never enters the center attitude");
    e.direction_only = false;
    guidance.estimate(e);
    check(!guidance.tick(control).attitude, "legacy LOS is rejected for visual center");
  }
  LosEstimator a(0, .85, .18, 5.), b(0, .2, .9, 5.);
  Vec filtered(0, 0, -1);
  Time previous = start;
  for (const auto& [t, angle] : {std::pair{start, 0.}, {start + 17000000, .3},
                                {start + 53000000, -.15}}) {
    const Vec observed(-std::sin(angle), 0, -std::cos(angle));
    const double w = -std::expm1(-2 * std::acos(-1.) * 5. * double(t - previous) / 1e9);
    filtered = ((1 - w) * filtered + w * observed).normalized();
    for (auto* estimator : {&a, &b}) {
      estimator->attitude(t, Quat::Identity());
      estimator->observe({t, angle, 0, true, "center", 0, {}, ""});
      auto estimate = estimator->tick(t);
      check(estimate.direction_only && (estimate.los - filtered).norm() < 1e-12,
            "direction low-pass uses sample interval and ignores alpha and beta");
    }
    previous = t;
  }
  a.observe({previous, .9, 0, true, "center", 0, {}, ""});
  check((a.tick(previous).los - filtered).norm() < 1e-12, "duplicate frame ignored");
  const Time lost = previous + 20000000;
  a.observe({lost, 0, 0, false, "center", 0, 3, ""});
  check(a.tick(lost).status == TARGET_LOST, "center reports target loss");
  const Time recovered = lost + 20000000;
  a.attitude(recovered, Quat::Identity());
  a.observe({recovered, 0, 0, true, "center", 0, {}, ""});
  check((a.tick(recovered).los + Vec::UnitZ()).norm() < 1e-12,
        "reacquisition initializes the direction filter");
}
void visual_zenith_heading_test() {
  auto c = config();
  c.align_yaw = true;
  Guidance g(c);
  const Time start = 1000000000;
  const double small = 0.0001;
  for (int i = 0; i < 3; ++i) {
    const Time t = start + i * 20000000;
    g.position({t, {0, 0, -10}, {0, 0, 0}, .4, true, true, {0, 0, 0, 0, 0}});
    g.mode({t, true, true});
    g.attitude(t, Quat::Identity());
    auto e = sample(t);
    e.los = Vec(i == 0 ? -small : small, 0, -1).normalized();
    e.rate = Vec::Zero();
    e.velocity = Vec::Zero();
    g.estimate(e);
    const auto out = g.tick(t);
    check(out.send && out.state == "tracking" && out.heading == .4,
          "near-vertical visual tracking uses the current or last heading");
    g.published(out);
  }
}
void loss_test(const std::string &mode) {
  auto c = config();
  c.attitude_mode = mode;
  Guidance g(c);
  Time start = 1000000000;
  const auto feed_mode = [&](Time t, Status status = OK, double x = 0) {
    feed(g, t, status, x, true, 0, c.visual_center());
  };
  feed_mode(start);
  auto initial = g.tick(start);
  check(initial.send && initial.state == "tracking", "initial tracking");
  g.published(initial);
  std::cout << "mode=" << mode << " initial_tilt_rad=" << initial.attitude->tilt
            << " initial_thrust=" << initial.attitude->thrust
            << " position_interface_at_ns=" << start + 3000000000LL << "\n";
  for (int i = 1; i <= 170; ++i) {
    Time t = start + i * 20000000LL;
    feed_mode(t, TARGET_LOST, i);
    auto o = g.tick(t);
    check(!g.locked(), "loss is not a fault");
    if (i < 150) {
      check(o.state == "holding_last_command" &&
                o.interface == Interface::attitude && o.send,
            "exclusive 3 s grace");
      check(o.attitude->quaternion.angularDistance(
                initial.attitude->quaternion) < 1e-12,
            "repeat published attitude");
      check(o.attitude->thrust == initial.attitude->thrust,
            "repeat published thrust");
    } else {
      check(o.state == "holding" && o.interface == Interface::position &&
                o.send && !o.attitude,
            "position hold after boundary");
      check(o.position.x() == 150 && o.heading == .4, "hold latch");
    }
    g.published(o);
  }
  ControlOutput o;
  for (int i = 171; i <= 176; ++i) {
    Time t = start + i * 20000000LL;
    feed_mode(t);
    o = g.tick(t);
    check(o.state == (i < 176 ? "holding" : "tracking"),
          "automatic recovery needs 100 ms of distinct matches");
    g.published(o);
  }
  for (int i = 177; i <= 326; ++i) {
    Time t = start + i * 20000000LL;
    feed_mode(t, TARGET_LOST);
    o = g.tick(t);
    check(o.state == (i < 326 ? "holding_last_command" : "holding"),
          "new loss interval starts at recovered sample");
    g.published(o);
  }
}
void split_state_tests() {
  check(!TrackingState{}.valid && !HoldState{}.valid, "new states default invalid");
  const Time start = 1000000000;
  const std::vector<int> resets{0,0,0,0,0};
  // No position samples at all: tracking and the complete inclusive grace work.
  {
    Guidance g(config());
    for (int i=0;i<=151;++i) {
      Time t=start+i*20000000LL;
      g.tracking({t,{2,0,0},.4,true,resets});
      g.mode({t,true,true}); g.attitude(t,Quat::Identity());
      g.estimate(sample(t,i==0?OK:TARGET_LOST));
      auto o=g.tick(t);
      if(i>=150) check(o.state=="hold_unavailable" && !o.send && !o.heartbeat && !g.locked(),
                       "loss without hold position suspends after grace");
      else {
        check(o.state==(i==0?"tracking":"holding_last_command"),
              "position-free tracking and grace");
        g.published(o);
      }
    }
  }
  {
    Guidance g(config());
    g.hold_position({start,{1,2,-3},.4,true,resets});
    g.mode({start,true,true});g.attitude(start,Quat::Identity());g.estimate(sample(start));
    check(g.tick(start).interface == Interface::position, "position holds without velocity");
  }
  {
    Guidance g(config());feed(g,start);g.published(g.tick(start));
    Time t=start+20000000;feed(g,t);auto e=sample(t);e.velocity_valid=false;g.estimate(e);
    check(g.tick(t).state == "holding_last_command" && !g.locked(),
          "missing matched velocity does not authorize a new attitude");
  }
  // Hold is independent of motion freshness, but its own position must remain fresh.
  {
    Guidance g(config());
    g.hold_position({start,{1,2,-3},.4,true,resets});
    for(int i=0;i<=6;++i){
      Time t=start+i*20000000LL;
      g.mode({t,true,true}); g.estimate(sample(t,TARGET_LOST));
      auto o=g.tick(t);
      if(i<6){check(o.state=="holding" && o.position.x()==1,
                   "hold only needs fresh hold state");g.published(o);}
      else check(o.state=="fault" && g.locked(),"stale hold position faults");
    }
  }
  {
    Guidance g(config());feed(g,start);g.published(g.tick(start));
    g.tracking({start+20000000,{2,0,0},.4,false,resets});
    check(g.tick(start+20000000).interface == Interface::position && !g.locked(),
          "invalid velocity allows position hold");
  }
  for(bool backward : {false,true}){
    Guidance g(config());feed(g,start);g.published(g.tick(start));
    auto changed=resets;if(!backward)changed[0]=1;
    g.hold_position({start+(backward?-1:20000000),{0,0,0},.4,true,changed});
    check(!g.tick(start+20000000).send && g.locked(),
          "hold continuity faults even during tracking");
  }
}
void offboard_position_recovery() {
  auto cfg = config();
  cfg.loss_timeout = 1000000000;
  Guidance g(cfg);
  const Time start = 1000000000;
  const Time step = 20000000;
  feed(g, start, TARGET_LOST, 1, false);
  auto out = g.tick(start);
  check(out.interface == Interface::position && !out.send && out.position.x() == 1,
        "position prewarm is a candidate");
  feed(g, start + step, TARGET_LOST, 2, false);
  check(g.tick(start + step).position.x() == 2, "prewarm follows latest position");
  feed(g, start + 2 * step, TARGET_LOST, 3);
  out = g.tick(start + 2 * step);
  check(out.send && out.position.x() == 3, "engagement captures current position");
  g.published(out);
  for (int i = 3; i <= 8; ++i) {
    const auto t = start + i * step;
    feed(g, t, OK, i, true, 1);
    out = g.tick(t);
    if (i != 8)
      check(out.interface == Interface::position && out.position.x() == 3,
            "keep the anchor while confirming recovery");
    else
      check(out.state == "tracking", "track at 100 ms of recovered matches");
    g.published(out);
  }
  for (int i = 9; i <= 58; ++i) {
    const auto t = start + i * step;
    feed(g, t, INPUT_TIMEOUT, i, true, 1);
    out = g.tick(t);
    check(out.state == (i < 58 ? "holding_last_command" : "holding"),
          "visual timeout uses the precise one-second boundary");
    g.published(out);
  }
  auto t = start + 59 * step;
  feed(g, t, INVALID_INPUT, 0, true, 1);
  g.hold_position({t, {0, 0, 0}, nan(), false, {0, 0, 0, 0, 0}});
  out = g.tick(t);
  check(!out.heartbeat && !out.send && !g.locked(), "temporary hold invalidity");
  t += step;
  feed(g, t, INVALID_INPUT, 60, true, 1);
  out = g.tick(t);
  check(out.send && out.position.x() == 60, "relatch after valid position returns");
  g.published(out);
  for (int i = 1; i <= 6; ++i) {
    g.mode({t + i * step, true, true});
    g.position({t + i * step, {60, 0, -10}, {2, 0, 0}, .4, true, true, {0, 0, 0, 0, 0}});
    out = g.tick(t + i * step);
    if (out.send)
      g.published(out);
  }
  check(!out.send && g.locked(), "silent estimator is a latched fault");
}
void pn_and_attitude_math() {
  const PnConfig config{6., 30.};
  auto allocate = [&](const Vec &relative_velocity, const Vec &own_velocity) {
    return acceleration(geometry({10., 0., 0.}, relative_velocity), own_velocity, config);
  };
  auto result = allocate({-5., 4., 0.}, {5., -4., 0.});
  check(result.command.isApprox(Vec(std::sqrt(30. * 30. - 12. * 12.), 12., 0.)),
        "the forward allocation fills the lateral remainder");
  result = allocate({-5., 200., 0.}, {5., -200., 0.});
  check(result.command.isApprox(Vec(0., 30., 0.)), "lateral demand consumes budget");
  result = allocate({5., 4., 0.}, {5., 4., 0.});
  check(result.command.isApprox(Vec(30., 0., 0.)), "nonclosing geometry keeps forward command");
  result = allocate({-100., 0., 0.}, {100., 0., 0.});
  check(result.command.isApprox(Vec(30., 0., 0.)), "rapid closure keeps the full forward remainder");
  result = acceleration({{1., 0., 0.}, {0., 2., 0.}, 5.}, Vec::Zero(), config);
  check(result.command.isApprox(Vec(0., 30., 0.)), "lateral priority also applies at low own speed");

  const auto projected = acceleration({{1., 0., 0.}, {1e-5, .2, 0.}, 5.},
                                      {5., 0., 0.}, config);
  const auto tangent = acceleration({{1., 0., 0.}, {0., .2, 0.}, 5.},
                                    {5., 0., 0.}, config);
  check(projected.command.isApprox(tangent.command) &&
            std::abs(projected.rate_radial - 1e-5) < 1e-12,
        "small radial rate is projected and reported");
  for (const auto &invalid : {Geometry{{2., 0., 0.}, {0., .2, 0.}, 5.},
                             Geometry{{1., 0., 0.}, {.01, .2, 0.}, 5.}}) {
    bool rejected = false;
    try {
      acceleration(invalid, {5., 0., 0.}, config);
    } catch (const std::invalid_argument &) {
      rejected = true;
    }
    check(rejected, "non-unit LOS and gross radial rate are rejected");
  }
  const ThrustConfig thrust{1. / 6., .03, 1.};
  const double pi = std::acos(-1.);
  for (double angle : {0., pi / 4., pi / 2., 3. * pi / 4., pi}) {
    const Vec down(std::sin(angle), 0., std::cos(angle));
    const auto command = convert_acceleration(gravity * (Vec::UnitZ() - down), 0., thrust);
    check((command.quaternion * Vec::UnitZ()).isApprox(down), "attitude covers the full sphere");
    check(std::abs(command.tilt - angle) < 1e-7 &&
              std::abs(command.thrust - thrust.hover) < 1e-12,
          "tilt and thrust follow the commanded force");
  }
}

void estimator_bandwidth_and_camera_geometry() {
  const Quat attitude(Eigen::AngleAxisd(.5, Vec::UnitX()));
  for (double tilt : {-0.6, 0., .5, 1.6}) {
    for (const auto &sight : {Vec(1., 2., -3.), Vec(-2., 1., 4.), Vec(0., 0., -1.)}) {
      const auto angles = bearing(sight, attitude, tilt);
      check(los_ned(angles.y(), angles.x(), attitude, tilt).isApprox(sight.normalized()),
            "camera angles reconstruct NED LOS");
    }
  }

  constexpr double amplitude = .001;
  constexpr double dt = .02;
  constexpr int measured = 2000;
  constexpr int warmup = 500;
  const double reference = std::sqrt(.5);
  for (double frequency : {.5, 2., 4.}) {
    LosEstimator estimator(0., .85, .182144335206);
    const double omega = 2. * std::acos(-1.) * frequency;
    double cosine = 0., sine = 0.;
    for (int i = 0; i < warmup + measured; ++i) {
      const Time stamp = 1000000000 + i * 20000000LL;
      const double phase = omega * i * dt;
      const double az = amplitude * std::sin(phase);
      const Vec sight(std::cos(.2) * std::cos(az), std::cos(.2) * std::sin(az), -std::sin(.2));
      const auto angles = bearing(sight, Quat::Identity(), 0.);
      estimator.odometry({stamp, Quat::Identity(), Vec::Zero(), Vec(3., 1., -2.), 0});
      estimator.observe({stamp, angles.y(), angles.x(), true, "bandwidth", 0, 0, "", stamp});
      const auto estimate = estimator.tick(stamp);
      if (i >= warmup) {
        check(estimate.rate_valid, "sinusoidal LOS rate is valid after startup");
        cosine += estimate.azimuth_rate * std::cos(phase);
        sine += estimate.azimuth_rate * std::sin(phase);
      }
    }
    const double gain = 2. * std::hypot(cosine, sine) / (measured * amplitude * omega);
    check((frequency == 2. && std::abs(gain - reference) < .002) ||
              (frequency < 2. && gain > reference) || (frequency > 2. && gain < reference),
          "native LOS estimator meets the fixed 2 Hz bandwidth fixture");
  }
}

int main() {
  try {
    pn_and_attitude_math();
    estimator_bandwidth_and_camera_geometry();
    visual_center_test();
    split_state_tests();
    visual_zenith_heading_test();
    offboard_position_recovery();
    for (auto mode : {"pn", "center", "blend"})
      loss_test(mode);
    {
      LosEstimator e(0, .85, .182144335206);
      e.attitude(1000000000, Quat::Identity());
      e.velocity(1000000000, {1, 0, 0});
      e.observe({1000000000, .2, .3, true, "receipt", 0, 0, "", 1000000003});
      auto r = e.tick(1000000005);
      check(r.stamp == 1000000000 && r.receive_stamp == 1000000003 &&
                r.publish_stamp == 1000000005,
            "sample, receipt and compute/publication times stay separate");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      for (int i = 0; i <= 51; ++i) {
        Time n = t + i * 20000000LL;
        feed(g, n, OK, 0, false);
        auto o = g.tick(n);
        check(o.ready == (i > 50),
              "ready requires strictly more than one simulation second");
        check(!o.send, "unengaged preview cannot send a control setpoint");
      }
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      g.mode({t + 40000000, true, false});
      g.intention(t + 40000000, true);
      auto o = g.tick(t + 20000000);
      check(o.engaged && o.state == "tracking",
            "future mode is not current mode");
    }
    // Explicit estimator faults never receive a target-loss grace period.
    {
      const auto status = RESET;
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      feed(g, t + 20000000LL, status);
      auto o = g.tick(t + 20000000LL);
      check(!o.heartbeat && !o.send && g.locked(), "fault latch");
      feed(g, t + 40000000);
      check(!g.tick(t + 40000000).heartbeat, "fault remains latched");
      feed(g, t + 60000000, OK, 0, false);
      check(g.tick(t + 60000000).heartbeat && !g.locked(),
            "manual exit clears latch");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t, TARGET_LOST);
      auto o = g.tick(t);
      check(o.state == "holding" && o.interface == Interface::position,
            "no historical attitude holds immediately");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      for (int i = 1; i <= 6; ++i) {
        feed(g, t + i * 20000000LL);
        auto o = g.tick(t + i * 20000000LL);
        if (i == 6)
          check(!o.heartbeat && g.locked(),
                "failed publication must not advance published time");
      }
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      feed(g, t - 20000000LL);
      check(!g.tick(t - 20000000LL).heartbeat && g.locked(), "time reversal");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      feed(g, t + 20000000LL);
      g.attitude(t + 20000000LL, Quat::Identity(), 1);
      check(!g.tick(t + 20000000LL).heartbeat && g.locked(),
            "attitude reset faults immediately");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      feed(g, t + 20000000LL);
      g.position({t + 20000000LL,
                  {0, 0, 0},
                  {0, 0, 0},
                  0,
                  false,
                  true,
                  {0, 0, 0, 0, 0}});
      check(g.tick(t + 20000000LL).state == "tracking" && !g.locked(),
            "invalid position does not block tracking");
    }
    // Republished old samples retain their source timestamp; do not refresh
    // loss timer.
    {
      Guidance g(config());
      Time t = 1000000000;
      feed(g, t);
      g.published(g.tick(t));
      for (int i = 1; i <= 5; ++i) {
        Time n = t + i * 20000000LL;
        feed(g, n);
        auto e = sample(t);
        e.publish_stamp = n;
        g.estimate(e);
        auto o = g.tick(n);
        check(o.state == "tracking", "old sample still fresh");
        g.published(o);
      }
      for (int i = 6; i <= 151; ++i) {
        Time n = t + i * 20000000LL;
        feed(g, n, TARGET_LOST);
        auto o = g.tick(n);
        check(o.state == (i < 150 ? "holding_last_command" : "holding"),
              "loss age uses source sample");
        g.published(o);
      }
    }
    {
      auto c = config(); c.truth = true;
      c.pn.maximum = 9.80665;
      Guidance g(c);
      Time t = 1000000000;
      g.mode({t, false, false});
      g.truth({t, geometry(Vec(0,0,10), Vec::Zero()), 0,
               Vec::Zero(), Quat::Identity(), 10, "test", 0});
      auto o = g.tick(t);
      check(!o.engaged && !o.preview_error.empty() && !o.attitude,
            "failed preview must not provide an attitude command");
      c.truth = false;
      Guidance los(c);
      los.mode({t, false, false});
      los.tracking({t, Vec::Zero(), 0., true, {}});
      los.hold_position({t, {2., 3., -4.}, 0., true, {}});
      auto observation = sample(t);
      observation.los = Vec::UnitZ();
      observation.rate = observation.velocity = Vec::Zero();
      los.estimate(observation);
      o = los.tick(t);
      check(!o.preview_error.empty() && o.interface == Interface::position &&
                o.heartbeat && !o.send && o.position.x() == 2.,
            "unusable attitude preview falls back to current position prewarm");
    }
    // Unified telemetry must not require unavailable PX4 validity/axis counters.
    {
      Guidance g(config());
      Time t = 1000000000;
      OdometryState o{t, Quat::Identity(), {0,0,-10}, {2,0,0}, 0};
      g.odometry(o); g.mode({t,true,true}); g.estimate(sample(t));
      auto first = g.tick(t);
      check(first.send && first.state == "tracking", "odometry starts tracking");
      g.published(first);
      o.stamp += 20000000; o.epoch++;
      g.odometry(o); g.mode({o.stamp,true,true}); g.estimate(sample(o.stamp));
      check(g.locked() && !g.tick(o.stamp).send, "epoch resets and latches active guidance");
    }
    {
      Guidance g(config());
      Time t = 1000000000;
      g.odometry({t, Quat::Identity(), Vec::Constant(nan()), {2,0,0}, 0});
      g.mode({t,true,true}); g.estimate(sample(t));
      auto first = g.tick(t);
      check(first.send && first.state == "tracking", "unknown position permits tracking");
      g.published(first);
      const auto n = t + 100000001;
      g.mode({n,true,true}); g.estimate(sample(n));
      check(!g.tick(n).send, "stale odometry prevents control");
    }
    {
      LosEstimator e(0,.85,.18);
      Time t = 1000000000;
      e.odometry({t, Quat::Identity(), Vec::Zero(), {2,0,0}, 0});
      e.observe({t,.1,.1,true,"fixture",0}); e.tick(t);
      e.odometry({t+10000000, Quat::Identity(), Vec::Zero(), {2,0,0}, 1});
      check(e.tick(t+10000000).status == RESET, "epoch clears LOS state");
    }
    std::cout << "loss boundary, latch, recovery, faults and publication "
                 "acknowledgement passed\n";
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
