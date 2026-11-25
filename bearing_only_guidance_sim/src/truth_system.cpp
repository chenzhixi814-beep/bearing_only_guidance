// One per-step motion producer and PostUpdate sampler. No PX4 DDS dependency.
#include <chrono>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <random>
#include <iostream>
#include <time.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <bearing_only_guidance_msgs/msg/truth_snapshot.hpp>

namespace bearing_only_guidance {
class TruthSystem : public gz::sim::System, public gz::sim::ISystemConfigure,
                    public gz::sim::ISystemPreUpdate, public gz::sim::ISystemPostUpdate,
                    public gz::sim::ISystemReset {
  using Snapshot = bearing_only_guidance_msgs::msg::TruthSnapshot;
  using State = simulation_interfaces::msg::EntityState;
  using Vec = gz::math::Vector3d;
  using Pose = gz::math::Pose3d;
  gz::sim::Entity target{}, world{};
  std::shared_ptr<rclcpp::Context> context;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Publisher<Snapshot>::SharedPtr publisher;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostic;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr release_subscription;
  std::string mode, run_id, last_reason, tracked_target, vehicle_entity;
  bool release_gate{false}, released{false};
  double amplitude{}, wavelength{};
  std::vector<double> arc;
  Vec start, center, direction, velocity;
  Pose applied;
  double speed{}, length{}, radius{};
  int64_t start_ns{-1}, previous_ns{-1}, next_ns{-1}, applied_ns{-1};
  uint64_t epoch{};

  void Report(const std::string &reason) {
    if (reason == last_reason) return;
    last_reason = reason;
    std_msgs::msg::String msg; msg.data = reason;
    diagnostic->publish(msg);
    RCLCPP_INFO(node->get_logger(), "%s", reason.c_str());
  }
  gz::sim::Entity Find(const gz::sim::EntityComponentManager &ecm,
                       const std::string &name) const {
    return ecm.EntityByComponents(gz::sim::components::Model(),
        gz::sim::components::Name(name), gz::sim::components::ParentEntity(world));
  }
  static State Convert(int64_t ns, const Pose &pose, const Vec &v) {
    if (!pose.IsFinite() || !v.IsFinite()) throw std::runtime_error("non-finite state");
    State result;
    result.header.stamp = rclcpp::Time(ns);
    result.header.frame_id = "gazebo_world_ned";
    result.pose.position.x = pose.Y(); result.pose.position.y = pose.X();
    result.pose.position.z = -pose.Z();
    const double h = std::sqrt(0.5);
    auto q = gz::math::Quaterniond(0, h, h, 0) * pose.Rot() *
             gz::math::Quaterniond(0, 1, 0, 0);
    result.pose.orientation.x = q.X(); result.pose.orientation.y = q.Y();
    result.pose.orientation.z = q.Z(); result.pose.orientation.w = q.W();
    result.twist.linear.x = v.Y(); result.twist.linear.y = v.X(); result.twist.linear.z = -v.Z();
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    result.twist.angular.x = result.twist.angular.y = result.twist.angular.z = nan;
    result.acceleration.linear.x = result.acceleration.linear.y = result.acceleration.linear.z = nan;
    result.acceleration.angular.x = result.acceleration.angular.y = result.acceleration.angular.z = nan;
    return result;
  }
  static State Missing(int64_t ns) {
    State state;
    state.header.stamp = rclcpp::Time(ns); state.header.frame_id = "gazebo_world_ned";
    const double nan = std::numeric_limits<double>::quiet_NaN();
    state.pose.position.x = state.pose.position.y = state.pose.position.z = nan;
    state.pose.orientation.x = state.pose.orientation.y = state.pose.orientation.z = state.pose.orientation.w = nan;
    state.twist.linear.x = state.twist.linear.y = state.twist.linear.z = nan;
    state.twist.angular.x = state.twist.angular.y = state.twist.angular.z = nan;
    state.acceleration.linear.x = state.acceleration.linear.y = state.acceleration.linear.z = nan;
    state.acceleration.angular.x = state.acceleration.angular.y = state.acceleration.angular.z = nan;
    return state;
  }
 public:
  ~TruthSystem() override {
    // Configure can fail partway through; never propagate an exception from cleanup.
    try { if (executor && node) executor->remove_node(node); } catch (...) {}
    executor.reset();
    release_subscription.reset();
    publisher.reset(); clock.reset(); diagnostic.reset();
    node.reset();
    try {
      if (context && context->is_valid()) context->shutdown("Gazebo system destroyed");
    } catch (...) {}
  }
  void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
    if (!ecm.Component<gz::sim::components::World>(entity)) {
      const auto name = ecm.Component<gz::sim::components::Name>(entity);
      std::cerr << "TruthSystem rejected non-world entity id=" << entity
                << " name=" << (name ? name->Data() : "<none>")
                << "; actual world id=" << ecm.EntityByComponents(gz::sim::components::World())
                << std::endl;
      return;  // Reject the attachment without aborting the Gazebo server.
    }
    world = entity;
    vehicle_entity = sdf->Get<std::string>("vehicle_entity", "custom_drone_0").first;
    mode = sdf->Get<std::string>("mode");
    tracked_target = sdf->Get<std::string>("tracked_target");
    amplitude = sdf->Get<double>("amplitude"); wavelength = sdf->Get<double>("wavelength");
    if (!std::isfinite(amplitude) || amplitude < 0 || !std::isfinite(wavelength) || wavelength <= 0 ||
        (tracked_target != "target_point" && tracked_target != "target_drone"))
      throw std::runtime_error("invalid scenario configuration");
    // Periodic arc-length lookup, matching target_drone_trajectory.py.
    arc.push_back(0.);
    const double step = wavelength / 4096, k = 2 * GZ_PI / wavelength;
    double previous = std::hypot(1., amplitude*k);
    for (int i = 1; i <= 4096; ++i) {
      const double current = std::hypot(1., amplitude*k*std::cos(k*i*step));
      arc.push_back(arc.back() + (previous+current)*step/2);
      previous = current;
    }
    start = Vec(sdf->Get<double>("start_x"), sdf->Get<double>("start_y"), sdf->Get<double>("start_z"));
    center = Vec(sdf->Get<double>("center_x"), sdf->Get<double>("center_y"), start.Z());
    direction = Vec(sdf->Get<double>("line_dir_x"), sdf->Get<double>("line_dir_y"), 0);
    speed = sdf->Get<double>("speed"); length = sdf->Get<double>("line_length");
    radius = sdf->Get<double>("circle_radius");
    if (!start.IsFinite() || !center.IsFinite() || !direction.IsFinite() ||
        direction.Length() == 0 || !std::isfinite(speed) || speed <= 0 ||
        !std::isfinite(length) || length <= 0 || !std::isfinite(radius) || radius <= 0 ||
        ((mode == "straight" || mode == "sine") && start.X() <= 0) ||
        (mode != "hover" && mode != "line" && mode != "circle" && mode != "straight" && mode != "sine"))
      throw std::runtime_error("invalid trajectory configuration");
    direction.Normalize();
    context = std::make_shared<rclcpp::Context>(); context->init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("gazebo_truth_system", rclcpp::NodeOptions().context(context)
        .parameter_overrides({rclcpp::Parameter("use_sim_time", true)}));
    rclcpp::ExecutorOptions options;
    options.context = context;
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(options);
    executor->add_node(node);
    auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    publisher = node->create_publisher<Snapshot>("/sim/truth/snapshot", qos);
    clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    diagnostic = node->create_publisher<std_msgs::msg::String>("/sim/truth/status", rclcpp::QoS(1).transient_local());
    release_gate = sdf->HasElement("release_gate") && sdf->Get<bool>("release_gate");
    if (release_gate) {
      release_subscription = node->create_subscription<std_msgs::msg::Bool>(
          "/sim/target/release", rclcpp::QoS(10).reliable(),
          [this](const std_msgs::msg::Bool::SharedPtr msg) { if (msg->data) released = true; });
    }
    std::random_device random;
    run_id = std::to_string(random()) + "-" + std::to_string(random());
    Report("INITIALIZED: motion and PostUpdate sampler");
  }
  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override {
    if (!node) return;
    ++epoch; start_ns = previous_ns = next_ns = applied_ns = -1; released = false;
    Report("RESET: rediscovering entities");
  }
  void PreUpdate(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &ecm) override {
    if (!node) return;
    executor->spin_some();
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    if (previous_ns >= 0 && ns < previous_ns) Reset(info, ecm);
    previous_ns = ns;
    auto vehicle = Find(ecm, vehicle_entity);
    if (vehicle) {
      auto link = gz::sim::Model(vehicle).LinkByName(ecm, "base_link");
      // x500 uses a merged include; resolve its canonical physical link as fallback.
      if (!link) link = gz::sim::Model(vehicle).CanonicalLink(ecm);
      if (link) {
        gz::sim::Link(link).EnableVelocityChecks(ecm);
        gz::sim::Link(link).EnableAccelerationChecks(ecm);
      }
    }
    if (info.paused) return;
    target = tracked_target == "target_drone" ? Find(ecm, "target_drone") : gz::sim::kNullEntity;
    if (!target) { applied_ns = -1; return; }
    if (release_gate && !released) {
      // Hold phase 0 with zero velocity; start_ns is set on the first released step.
      velocity = Vec::Zero;
      applied = Pose(start, gz::math::Quaterniond(0, 0, 0));
      gz::sim::Model(target).SetWorldPoseCmd(ecm, applied);
      applied_ns = ns;
      return;
    }
    if (release_gate && start_ns < 0) Report("RELEASED: target motion started at phase 0");
    if (start_ns < 0) start_ns = ns;
    const double elapsed = (ns - start_ns) * 1e-9;
    Vec position = start; double yaw = 0; velocity = Vec::Zero;
    if (mode == "straight") {
      const double span = 2 * start.X();
      const double phase = std::fmod(speed * elapsed, 2 * span);
      const bool westbound = phase < span;
      position.X(start.X() - (westbound ? phase : 2 * span - phase));
      velocity = Vec(westbound ? -speed : speed, 0., 0.);
      yaw = westbound ? GZ_PI : 0.;
    } else if (mode == "sine") {
      const double span_periods = std::floor(2*start.X()/wavelength);
      const double index = (2*start.X()-span_periods*wavelength)*4096/wavelength;
      const int span_i = std::clamp(int(index), 0, 4095);
      const double span = span_periods*arc.back() + arc[span_i] +
          (index-span_i)*(arc[span_i+1]-arc[span_i]);
      const double phase = std::fmod(speed*elapsed, 2*span);
      const bool westbound = phase < span;
      double progress = westbound ? phase : 2*span-phase;
      {
        const double periods = std::floor(progress / arc.back());
        const double remainder = progress - periods * arc.back();
        const int i = std::clamp(int(std::upper_bound(arc.begin(), arc.end(), remainder)-arc.begin())-1, 0, 4095);
        progress = (periods*4096 + i + (remainder-arc[i])/(arc[i+1]-arc[i]))*wavelength/4096;
      }
      const double k = 2*GZ_PI/wavelength;
      const double slope = amplitude*k*std::cos(k*progress);
      position += Vec(-progress, amplitude*std::sin(k*progress), 0.);
      velocity = Vec(-1., slope, 0.) * ((westbound ? speed : -speed)/std::hypot(1., slope));
      yaw = std::atan2(velocity.Y(), velocity.X());
    } else if (mode == "line") {
      const double phase = std::fmod(speed * elapsed, 2 * length);
      const bool forward = phase < length;
      position += direction * (forward ? phase : 2 * length - phase);
      velocity = direction * (forward ? speed : -speed);
      yaw = std::atan2(velocity.Y(), velocity.X());
    } else if (mode == "circle") {
      const double angle = GZ_PI + speed * elapsed / radius;
      position = center + Vec(radius * std::cos(angle), radius * std::sin(angle), 0);
      velocity = Vec(-speed * std::sin(angle), speed * std::cos(angle), 0);
      yaw = std::atan2(velocity.Y(), velocity.X());
    }
    applied = Pose(position, gz::math::Quaterniond(0, 0, yaw));
    gz::sim::Model(target).SetWorldPoseCmd(ecm, applied);
    applied_ns = ns;
  }
  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override {
    if (!node || info.paused) return;
    const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    rosgraph_msgs::msg::Clock tick; tick.clock = rclcpp::Time(ns); clock->publish(tick);
    if (next_ns >= 0 && ns < next_ns) return;
    // Anchor deadlines to simulated time; never synthesize missed samples.
    if (next_ns < 0) next_ns = ns;
    do { next_ns += 20000000; } while (next_ns <= ns);
    Snapshot msg; msg.header.stamp = tick.clock; msg.header.frame_id = "gazebo_world_ned";
    timespec capture{};
    if (clock_gettime(CLOCK_MONOTONIC, &capture) == 0) {
      msg.capture_monotonic_ns =
          static_cast<uint64_t>(capture.tv_sec) * 1000000000ULL + capture.tv_nsec;
    }
    msg.run_id = run_id; msg.epoch = epoch;
    msg.custom_drone = Missing(ns); msg.target_point = Missing(ns); msg.target_drone = Missing(ns);
    auto vehicle = Find(ecm, vehicle_entity), point = Find(ecm, "target_point");
    std::string reasons;
    try {
      if (!vehicle) throw std::runtime_error("missing vehicle");
      auto link_id = gz::sim::Model(vehicle).LinkByName(ecm, "base_link");
      if (!link_id) link_id = gz::sim::Model(vehicle).CanonicalLink(ecm);
      if (!link_id) throw std::runtime_error("missing physical link");
      gz::sim::Link link(link_id);
      auto pose = link.WorldPose(ecm);
      auto inertial = ecm.Component<gz::sim::components::Inertial>(link_id);
      if (!pose || !inertial) throw std::runtime_error("missing physical link pose/inertia");
      const auto offset = inertial->Data().Pose().Pos();
      auto v = link.WorldLinearVelocity(ecm, offset);
      if (!v) throw std::runtime_error("missing physical link velocity");
      pose->Pos() += pose->Rot().RotateVector(offset);
      msg.custom_drone = Convert(ns, *pose, *v);
      // Link acceleration is at the link origin. Shift to the inertial COM,
      // matching position/velocity, including angular and centripetal terms.
      auto a = link.WorldLinearAcceleration(ecm);
      auto alpha = link.WorldAngularAcceleration(ecm);
      auto omega = link.WorldAngularVelocity(ecm);
      // EntityState twist uses the header's world NED frame, not body axes.
      if (omega && omega->IsFinite()) {
        msg.custom_drone.twist.angular.x = omega->Y();
        msg.custom_drone.twist.angular.y = omega->X();
        msg.custom_drone.twist.angular.z = -omega->Z();
      }
      if (a && alpha && omega) {
        const auto r = pose->Rot().RotateVector(offset);
        const auto com_a = *a + alpha->Cross(r) + omega->Cross(omega->Cross(r));
        if (com_a.IsFinite()) {
          msg.custom_drone.acceleration.linear.x = com_a.Y();
          msg.custom_drone.acceleration.linear.y = com_a.X();
          msg.custom_drone.acceleration.linear.z = -com_a.Z();
        }
      }
      msg.custom_drone_valid = true;
    } catch (const std::exception &e) { reasons += " vehicle: " + std::string(e.what()); }
    try {
      if (tracked_target == "target_point") {
        if (!point) throw std::runtime_error("missing model");
        msg.target_point = Convert(ns, gz::sim::worldPose(point, ecm), Vec::Zero);
        msg.target_point_valid = true;
      }
    } catch (const std::exception &e) { reasons += " target_point: " + std::string(e.what()); }
    try {
      const auto current_target = tracked_target == "target_drone" ? Find(ecm, "target_drone") : gz::sim::kNullEntity;
      if (tracked_target == "target_drone") {
        if (!current_target) throw std::runtime_error("missing model");
        if (current_target != target || applied_ns != ns) throw std::runtime_error("pose command unavailable for current step");
        const auto actual = gz::sim::worldPose(current_target, ecm);
        if (!actual.IsFinite()) throw std::runtime_error("non-finite state");
        if ((actual.Pos() - applied.Pos()).Length() > 1e-6 ||
            std::abs(std::abs(actual.Rot().Dot(applied.Rot())) - 1.0) > 1e-6)
          throw std::runtime_error("trajectory command not applied in current step");
        msg.target_drone = Convert(ns, actual, velocity);
        msg.target_drone_valid = true;
      }
    } catch (const std::exception &e) { reasons += " target_drone: " + std::string(e.what()); }
    publisher->publish(msg);
    Report(msg.custom_drone_valid && (tracked_target == "target_point" ? msg.target_point_valid : msg.target_drone_valid)
      ? "VALID: complete synchronous snapshot"
      : "PARTIAL: custom_drone=" + std::to_string(msg.custom_drone_valid) +
        " target_point=" + std::to_string(msg.target_point_valid) +
        " target_drone=" + std::to_string(msg.target_drone_valid) + reasons);
  }
};
}
GZ_ADD_PLUGIN(bearing_only_guidance::TruthSystem, gz::sim::System,
              bearing_only_guidance::TruthSystem::ISystemConfigure,
              bearing_only_guidance::TruthSystem::ISystemPreUpdate,
              bearing_only_guidance::TruthSystem::ISystemPostUpdate,
              bearing_only_guidance::TruthSystem::ISystemReset)
