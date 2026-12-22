#pragma once
#include "bearing_only_guidance_core/guidance.hpp"
#include <fstream>
#include <nlohmann/json.hpp>
// JSON 适配工具供回放和 ROS 适配层使用，通过 runtime component 导出；算法接口不依赖 JSON。
namespace bog::runtime {
using Json = nlohmann::json;
// 严格读取有限数值，不接受布尔值冒充数值。
inline double number(const Json &j) {
  if (!j.is_number() || j.is_boolean())
    throw std::invalid_argument("expected number");
  double v = j.get<double>();
  if (!std::isfinite(v))
    throw std::invalid_argument("non-finite config number");
  return v;
}
// 严格读取布尔值。
inline bool boolean(const Json &j) {
  if (!j.is_boolean())
    throw std::invalid_argument("expected boolean");
  return j.get<bool>();
}
// 时间戳只接受整数纳秒，避免浮点时间损失。
inline Time time(const Json &j) {
  if (!j.is_number_integer())
    throw std::invalid_argument("expected integer nanoseconds");
  return j.get<Time>();
}
// 读取三元素向量。
inline Vec vec(const Json &j) {
  if (!j.is_array() || j.size() != 3)
    throw std::invalid_argument("expected vector3");
  return {number(j.at(0)), number(j.at(1)), number(j.at(2))};
}
// 读取 wxyz 四元数；此处仅检查形状和数值，不归一化。
inline Quat quat(const Json &j) {
  if (!j.is_array() || j.size() != 4)
    throw std::invalid_argument("expected wxyz");
  return {number(j.at(0)), number(j.at(1)), number(j.at(2)), number(j.at(3))};
}
// 诊断序列化；非有限浮点数由 JSON 库输出为 null。
inline Json array(const Vec &v) { return Json::array({v.x(), v.y(), v.z()}); }
// 显式按 wxyz 输出，避免误用 Eigen 内部 xyzw 存储顺序。
inline Json array(const Quat &q) {
  return Json::array({q.w(), q.x(), q.y(), q.z()});
}
// 解析 schema_version=1 的已解析配置；生产模式禁止空丢失超时。
inline void schema(const Json &j) {
  if (!j.at("schema_version").is_number_integer() ||
      j.at("schema_version") != 1)
    throw std::invalid_argument("unsupported resolved config version");
}
inline double camera_tilt(const Json &j) {
  if (!j.contains("camera_tilt_deg") || j.contains("camera_tilt_rad"))
    throw std::invalid_argument("camera tilt configuration requires camera_tilt_deg in degrees");
  return number(j.at("camera_tilt_deg")) * (std::acos(-1.0) / 180.0);
}
inline GuidanceConfig config(const Json &j, bool reference = false) {
  schema(j);
  const auto &g = j.at("guidance");
  const auto &p = g.at("methods").at("pn");
  const auto &a = g.at("attitude_guidance");
  GuidanceConfig c;
  c.pn = {number(p.at("gain")), number(g.at("accel_max"))};
  c.thrust = {number(g.at("hover_thrust")), number(g.at("thrust_min")),
              number(g.at("thrust_max"))};
  c.truth = boolean(p.at("truth"));
  if (g.contains("allow_unobserved_hold"))
    boolean(g.at("allow_unobserved_hold"));
  c.align_yaw = boolean(g.at("align_yaw_to_target"));
  c.attitude_mode = a.at("mode").get<std::string>();
  c.blend_weight = number(a.at("blend_weight"));
  c.camera_tilt = camera_tilt(j);
  if (j.contains("los_estimator") &&
      j.at("los_estimator").contains("center_los_cutoff_hz"))
    c.center_los_cutoff_hz = number(j.at("los_estimator").at("center_los_cutoff_hz"));
  const auto &timeout = g.at("target_loss_hold_timeout_s");
  if (timeout.is_null()) {
    if (!reference)
      throw std::invalid_argument("null timeout requires test reference mode");
    c.loss_timeout.reset();
  } else {
    double s = number(timeout);
    if (s <= 0 || s > 3600)
      throw std::invalid_argument("invalid target loss timeout");
    c.loss_timeout = Time(std::llround(s * 1e9));
  }
  // 旧夹具和仿真报告仍可携带这两个字段。仅校验显式值。
  if (g.contains("speed_max") && number(g.at("speed_max")) <= 0)
    throw std::invalid_argument("invalid speed_max");
  if (g.contains("tilt_max_deg")) {
    const double tilt = number(g.at("tilt_max_deg"));
    if (tilt <= 0 || tilt >= 89)
      throw std::invalid_argument("invalid tilt_max_deg");
  }
  c.validate();
  return c;
}
// 按有效标志读取估计字段，保留无效字段的 NaN 占位。
inline Estimate estimate(const Json &j) {
  Estimate e;
  e.stamp = time(j.at("stamp"));
  e.publish_stamp = time(j.at("publish_stamp"));
  if (j.contains("receive_stamp"))
    e.receive_stamp = time(j.at("receive_stamp"));
  e.run_id = j.at("run_id");
  e.epoch = j.at("epoch");
  const auto &status = j.at("status");
  if (!status.is_number_integer() || status < 0 || status > 6)
    throw std::invalid_argument("invalid LOS status");
  e.status = static_cast<Status>(status.get<int>());
  e.reason = j.at("reason");
  e.los_valid = boolean(j.at("los_valid"));
  e.rate_valid = boolean(j.at("rate_valid"));
  e.velocity_valid = boolean(j.at("velocity_valid"));
  if (j.contains("direction_only"))
    e.direction_only = boolean(j.at("direction_only"));
  if (e.los_valid)
    e.los = vec(j.at("los_ned"));
  if (e.rate_valid)
    e.rate = vec(j.at("los_rate_ned"));
  if (e.velocity_valid) {
    e.velocity = vec(j.at("velocity_at_observation"));
    e.velocity_stamp = time(j.at("velocity_stamp"));
  }
  return e;
}
// 估计结果及有效标志的 JSON 诊断格式。
inline Json output(const Estimate &e) {
  Json result = {{"receive_stamp", e.receive_stamp},
          {"stamp", e.stamp},
          {"publish_stamp", e.publish_stamp},
          {"run_id", e.run_id},
          {"epoch", e.epoch},
          {"status", e.status},
          {"reason", e.reason},
          {"los_ned", array(e.los)},
          {"los_rate_ned", array(e.rate)},
          {"velocity_at_observation", array(e.velocity)},
          {"velocity_stamp", e.velocity_stamp},
          {"los_valid", e.los_valid},
          {"rate_valid", e.rate_valid},
          {"velocity_valid", e.velocity_valid},
          {"azimuth", e.azimuth},
          {"elevation", e.elevation},
          {"azimuth_rate", e.azimuth_rate},
          {"elevation_rate", e.elevation_rate}};
  if (e.direction_only)
    result["direction_only"] = true;
  return result;
}
// 输出最终姿态、PN/对准姿态及推力诊断。
inline Json output(const AttitudeCommand &a) {
  return {{"quaternion", array(a.quaternion)},
          {"pn_quaternion", a.pn ? array(*a.pn) : Json(nullptr)},
          {"center_quaternion", a.center ? array(*a.center) : Json(nullptr)},
          {"tilt", a.tilt},
          {"thrust", a.thrust},
          {"limited", a.limited},
          {"degenerate", a.degenerate},
          {"optical_error_rad", a.optical_error},
          {"centering_correction_rad", a.correction}};
}
// 输出加速度分配各阶段结果，供回归比较与诊断。
inline Json output(const Allocation &a) {
  return {{"formula", "priority_allocation"},
          {"gain", a.gain}, {"accel_max", a.maximum},
          {"closing_speed", a.closing},
          {"saturation_ratio", nullptr},
          {"command", array(a.command)},
          {"unsaturated", array(a.unsaturated)},
          {"lateral_raw", array(a.lateral_raw)},
          {"lateral_allocated", array(a.lateral)},
          {"rate_radial", a.rate_radial},
          {"own_speed", a.own_speed},
          {"lateral_limit", a.lateral_limit},
          {"forward_available", a.forward},
          {"forward_allocated", a.forward},
          {"allocation_limited", a.limited}};
}
// 输出发布决策与诊断；不直接执行传输，也不序列化 input。
inline Json output(const ControlOutput &o) {
  return {{"stamp", o.stamp},
          {"state", o.state},
          {"reason", o.reason},
          {"engaged", o.engaged},
          {"ready", o.ready},
          {"heartbeat", o.heartbeat},
          {"interface", o.interface == Interface::attitude   ? "attitude"
                        : o.interface == Interface::position ? "position"
                                                             : "none"},
          {"send", o.send},
          {"attitude", o.attitude ? output(*o.attitude) : Json(nullptr)},
          {"position", array(o.position)},
          {"heading", o.heading},
          {"allocation", o.allocation ? output(*o.allocation) : Json(nullptr)}};
}
// 读取配置文件；打开或解析失败时抛异常。
inline Json read(const std::string &path) {
  std::ifstream f(path);
  if (!f)
    throw std::runtime_error("cannot read " + path);
  Json j;
  f >> j;
  return j;
}
} // namespace bog::runtime
