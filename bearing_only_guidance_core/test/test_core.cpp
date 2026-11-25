#include "bearing_only_guidance_core/guidance.hpp"
#include <iostream>
#include <stdexcept>
using namespace bog;
void check(bool value, const char *reason) {
  if (!value)
    throw std::runtime_error(reason);
}
GuidanceConfig config() {
  return {{3, 30, 1, 2, 2, 60},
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
          bool offboard = true, unsigned epoch = 0) {
  g.position({t, {x, 0, -10}, {2, 0, 0}, .4, true, true, {0, 0, 0, 0, 0}});
  g.mode({t, true, offboard});
  g.attitude(t, Quat::Identity());
  auto estimate = sample(t, status);
  estimate.epoch = epoch;
  g.estimate(estimate);
}
void loss_test(const std::string &mode) {
  auto c = config();
  c.attitude_mode = mode;
  Guidance g(c);
  Time start = 1000000000;
  feed(g, start);
  auto initial = g.tick(start);
  check(initial.send && initial.state == "tracking", "initial tracking");
  g.published(initial);
  std::cout << "mode=" << mode << " initial_tilt_rad=" << initial.attitude->tilt
            << " initial_thrust=" << initial.attitude->thrust
            << " position_interface_at_ns=" << start + 3000000000LL << "\n";
  for (int i = 1; i <= 170; ++i) {
    Time t = start + i * 20000000LL;
    feed(g, t, TARGET_LOST, i);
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
    feed(g, t);
    o = g.tick(t);
    check(o.state == (i < 176 ? "holding" : "tracking"),
          "automatic recovery needs 100 ms of distinct matches");
    g.published(o);
  }
  for (int i = 177; i <= 326; ++i) {
    Time t = start + i * 20000000LL;
    feed(g, t, TARGET_LOST);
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
int main() {
  try {
    split_state_tests();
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
      c.pn.closing_speed = 9.80665; c.pn.maximum = 9.80665;
      c.pn.forward_accel_min = 0;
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
