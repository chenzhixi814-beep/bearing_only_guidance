#pragma once
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include <iostream>
#include <functional>
// 离线 JSONL 回放入口：按到达顺序执行事件，无 ROS 或飞控通信。
namespace bog::runtime {
inline int run_events(int argc, char **argv, std::istream &input, std::ostream &output_stream, std::ostream &errors, const std::function<void(const ControlOutput &)> &observer = {}) {
  try {
    if (argc < 2 || argc > 3)
      throw std::invalid_argument(
          "usage: bog_replay resolved.json [--test-reference]");
    bool reference = argc == 3 && std::string(argv[2]) == "--test-reference";
    if (argc == 3 && !reference)
      throw std::invalid_argument("unknown argument");
    using namespace bog;
    using namespace bog::runtime;
    auto j = read(argv[1]);
    auto c = config(j, reference);
    std::optional<LosEstimator> estimator;
    if (j.contains("los_estimator")) {
      const auto &l = j.at("los_estimator");
      estimator.emplace(c.camera_tilt, number(l.at("alpha")), number(l.at("beta")),
                        c.direction_cutoff());
    }
    Guidance guidance(c);
    // 保存最近一次 tick 结果，仅匹配的 published 事件可确认发布。
    std::optional<ControlOutput> pending;
    std::string line;
    std::size_t index = 0;
    // 逐行执行；错误携带一基事件序号并终止回放。
    while (std::getline(input, line)) {
      ++index;
      try {
        auto e = Json::parse(line);
        std::string type = e.at("type");
        Json result;
        if (!estimator && (type == "velocity" || type == "observation" || type == "estimator_tick"))
          throw std::invalid_argument("estimator event requires los_estimator configuration");
        if (type == "attitude") {
          auto t = time(e.at("stamp"));
          auto q = quat(e.at("q"));
          int reset = e.at("reset_counter");
          if (estimator) estimator->attitude(t, q, reset);
          guidance.attitude(t, q, reset);
        } else if (type == "velocity")
          estimator->velocity(time(e.at("stamp")), vec(e.at("value")),
                             boolean(e.at("valid")),
                             e.at("reset_counters").get<std::vector<int>>());
        else if (type == "observation")
          estimator->observe(
              {time(e.at("stamp")), number(e.at("alpha")), number(e.at("beta")),
               boolean(e.at("valid")), e.at("run_id"), e.at("epoch"),
               e.at("status").is_null()
                   ? std::optional<int>{}
                   : std::optional<int>(e.at("status").get<int>()),
               e.at("reason"),
               e.contains("receive_stamp") ? time(e.at("receive_stamp")) : 0});
        else if (type == "estimator_tick") {
          // forward 决定是否将估计结果送入跟踪控制。
          auto r = estimator->tick(time(e.at("now")));
          result = output(r);
          if (e.value("forward", false))
            guidance.estimate(r);
        } else if (type == "estimate")
          guidance.estimate(estimate(e));
        else if (type == "tracking")
          guidance.tracking({time(e.at("stamp")), vec(e.at("velocity")),
                             number(e.at("heading")), boolean(e.at("valid")),
                             e.at("reset_counters").get<std::vector<int>>()});
        else if (type == "hold_position")
          guidance.hold_position({time(e.at("stamp")), vec(e.at("position")),
                                  number(e.at("heading")), boolean(e.at("valid")),
                                  e.at("reset_counters").get<std::vector<int>>()});
        else if (type == "local")
          guidance.position({time(e.at("stamp")), vec(e.at("position")),
                             vec(e.at("velocity")), number(e.at("heading")),
                             boolean(e.at("position_valid")),
                             boolean(e.at("velocity_valid")),
                             e.at("reset_counters").get<std::vector<int>>()});
        else if (type == "mode")
          guidance.mode({time(e.at("stamp")), boolean(e.at("armed")),
                         boolean(e.at("offboard"))});
        else if (type == "intention")
          guidance.intention(time(e.at("stamp")), boolean(e.at("offboard")));
        else if (type == "truth") {
          auto r = vec(e.at("relative_position")),
               v = vec(e.at("relative_velocity"));
          auto q = quat(e.at("q"));
          const auto stamp = time(e.at("stamp"));
          const auto own = vec(e.at("own_velocity"));
          const auto run = e.at("run_id").get<std::string>();
          const auto epoch = e.at("epoch").get<std::uint64_t>();
          const auto heading = yaw(q);
          if (!(r.allFinite() && v.allFinite() && r.norm() <= 1e-6))
            guidance.truth({stamp, geometry(r, v), heading, own, q, r.norm(), run, epoch});
        } else if (type == "tick") {
          pending = guidance.tick(time(e.at("now")));
          if (observer) observer(*pending);
          result = output(*pending);
        } else if (type == "published") {
          if (!pending || time(e.at("stamp")) != pending->stamp)
            throw std::invalid_argument("ack does not match pending output");
          // 模拟传输成功；省略此事件即可模拟发布失败。
          guidance.published(*pending);
          pending.reset();
        } else if (type == "los")
          result = array(los_ned(number(e.at("alpha")), number(e.at("beta")),
                                 quat(e.at("q")), c.camera_tilt));
        else if (type == "interpolate") {
          AttitudeBuffer b;
          for (auto s : e.at("samples"))
            b.add(time(s.at("stamp")), quat(s.at("q")));
          auto q = b.at(time(e.at("stamp")));
          result = q ? array(*q) : Json(nullptr);
        } else if (type == "pn") {
          auto geo = geometry(vec(e.at("r")), vec(e.at("v")));
          result = output(acceleration(geo, vec(e.at("own_velocity")), c.pn));
        } else if (type == "convert") {
          std::optional<Quat> previous, actual;
          if (!e.at("previous").is_null())
            previous = quat(e.at("previous"));
          if (!e.at("actual").is_null())
            actual = quat(e.at("actual"));
          auto command = convert_acceleration(vec(e.at("acceleration")),
                                              number(e.at("heading")), c.thrust,
                                              previous, actual);
          result = output(apply_attitude_guidance(
              command, vec(e.at("axis")), vec(e.at("los")), e.at("mode"),
              number(e.at("weight")), c.thrust, previous));
        } else
          throw std::invalid_argument("unknown event type: " + type);
        output_stream << Json(
                         {{"event", index}, {"type", type}, {"result", result}})
                         .dump()
                  << '\n';
      } catch (const std::exception &e) {
        throw std::runtime_error("event " + std::to_string(index) + ": " +
                                 e.what());
      }
    }
    return 0;
  } catch (const std::exception &e) {
    errors << e.what() << '\n';
    return 1;
  }
}

} // namespace bog::runtime
