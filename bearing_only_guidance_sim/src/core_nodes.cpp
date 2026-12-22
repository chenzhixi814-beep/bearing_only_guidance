#include <functional>
#include <px4_msgs/msg/vehicle_odometry.hpp>
// 仿真 ROS 适配层：负责配置接入、消息转换、定时调度和 PX4 指令发布。
// 视线估计、跟踪控制算法及执行状态机由 bog 核心库负责。
// 启动方式：core_nodes estimator|guidance core.resolved.json
// 本文件固定使用 ROS 仿真时钟；真机宿主需另行处理时钟同步与设备通信。
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include <bearing_only_guidance_msgs/msg/bearing_observation.hpp>
#include <bearing_only_guidance_msgs/msg/guidance_status.hpp>
#include <bearing_only_guidance_msgs/msg/los_estimate.hpp>
#include <bearing_only_guidance_msgs/msg/los_rate_ned.hpp>
#include <bearing_only_guidance_msgs/msg/truth_snapshot.hpp>
#include <cmath>
#include <cstdlib>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
namespace {
    using namespace bog;
    namespace msgs = bearing_only_guidance_msgs::msg;
    namespace px = px4_msgs::msg;
    // ROS 时间与核心时间均以纳秒表示；PX4 消息中的微秒在回调处单独转换。
    // 输入：ROS 消息的 sec/nanosec 时间戳。
    // 调用方：estimate()、相机观测回调和真值快照回调。
    // 处理/输出：合成为核心 Time（ns），返回给核心输入结构。
    Time stamp(const builtin_interfaces::msg::Time &t) {
        return Time(t.sec) * 1000000000 + t.nanosec;
    }
    // 输入：核心或 ROS 时钟产生的纳秒时间。
    // 调用方：vector()、EstimatorNode::cycle()、GuidanceNode::cycle()。
    // 处理/输出：拆为 ROS sec/nanosec，返回给待发布消息的时间字段。
    builtin_interfaces::msg::Time stamp(Time t) {
        builtin_interfaces::msg::Time r;
        r.sec = t / 1000000000;
        r.nanosec = t % 1000000000;
        return r;
    }
    // 输入：LosEstimate 消息中的三元素数组；由 estimate() 调用。
    // 处理/输出：按原顺序复制为核心 Vec，返回给估计输入；不改变坐标系。
    template <class T> Vec vec(const T &a) { return {a[0], a[1], a[2]}; }
    // 输入：真值消息的位置或线速度对象；由 GuidanceNode 的真值回调调用。
    // 处理/输出：提取 x/y/z 为 Vec，供相对几何计算和 core_.truth() 使用。
    template <class T> Vec xyz(const T &a) { return {a.x, a.y, a.z}; }
    // 输入：核心 LOS 估计的 Vec；由 EstimatorNode::cycle() 调用。
    // 处理/输出：转换为三元素数组，填入发布给 GuidanceNode 等订阅者的消息。
    std::array<double, 3> array(const Vec &v) { return {v.x(), v.y(), v.z()}; }
    // 仅转换消息表示，不重算估计值；未知状态码按无效输入处理。
    // 输入：/sim/guidance/los_estimate 消息（由 EstimatorNode 发布）。
    // 调用方：GuidanceNode 的 LOS 订阅回调。
    // 处理：复制时间、向量、有效位和状态；未知状态码使输入失效。
    // 输出：返回核心 Estimate，由回调交给 core_.estimate()，本函数不发布消息。
    Estimate estimate(const msgs::LosEstimate &m) {
        Estimate e;
        e.stamp = stamp(m.header.stamp);
        e.publish_stamp = stamp(m.publish_stamp);
        e.receive_stamp = stamp(m.receive_stamp);
        e.velocity_stamp = stamp(m.velocity_stamp);
        e.run_id = m.run_id;
        e.epoch = m.epoch;
        e.los = vec(m.los_ned);
        e.rate = vec(m.los_rate_ned);
        e.velocity = vec(m.velocity_at_observation);
        e.los_valid = m.los_valid;
        e.rate_valid = m.rate_valid;
        e.velocity_valid = m.velocity_valid;
        e.direction_only = m.direction_only;
        if (m.status <= INVALID_INPUT)
            e.status = static_cast<Status>(m.status);
        else {
            e.status = RESET;
            e.los_valid = e.rate_valid = e.velocity_valid = false;
        }
        e.reason = m.status <= INVALID_INPUT ? m.reason : "invalid LOS status";
        e.azimuth = m.azimuth;
        e.elevation = m.elevation;
        e.azimuth_rate = m.azimuth_rate;
        e.elevation_rate = m.elevation_rate;
        return e;
    }
    // 输入：GuidanceNode::cycle() 提供的时间、向量及坐标系名称。
    // 调用方：GuidanceNode::cycle() 的 LOS、加速度预览和指令诊断发布分支。
    // 处理/输出：构造 Vector3Stamped 返回调用方，再由对应 publisher
    // 发给可视化订阅者。 本函数只封装消息，不旋转向量，也不直接发布。
    geometry_msgs::msg::Vector3Stamped
    vector(Time t, const Vec &v, const std::string &frame = "local_ned") {
        geometry_msgs::msg::Vector3Stamped m;
        m.header.stamp = stamp(t);
        m.header.frame_id = frame;
        m.vector.x = v.x();
        m.vector.y = v.y();
        m.vector.z = v.z();
        return m;
    }
    // 观测链路：相机角度 + PX4 姿态/速度 -> 核心 LOS 估计 -> ROS 消息。
    class EstimatorNode : public rclcpp::Node {
        bool test_visible_ = true;
        LosEstimator core_;
        rclcpp::Publisher<msgs::LosEstimate>::SharedPtr output_;
        std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
        rclcpp::TimerBase::SharedPtr timer_;

      public:
        // 输入：main() 从 core.resolved.json 读取并检查 schema 的 JSON。
        // 调用方：main() 的 estimator 分支通过 make_shared 创建节点。
        // 处理：构造 LosEstimator，注册相机/PX4 订阅以及 20 ms 定时器。
        // 输出：一个可被 ROS executor 调度的节点；估计结果由 cycle() 异步发布。
        EstimatorNode(const runtime::Json &config, std::optional<double> direction_cutoff)
            : Node("los_estimator",
                   rclcpp::NodeOptions().parameter_overrides(
                       {rclcpp::Parameter("use_sim_time", true)})),
              // 从已解析配置取安装角（rad）和滤波增益，不在节点内维护算法默认值。
              core_(runtime::camera_tilt(config),
                    runtime::number(config.at("los_estimator").at("alpha")),
                    runtime::number(config.at("los_estimator").at("beta")), direction_cutoff) {
            if (direction_cutoff)
                RCLCPP_INFO(get_logger(), "center_los_cutoff_hz=%g", *direction_cutoff);
            // 仅供测试注入失视；正常运行仍以相机消息的有效位和状态为准。
            if (const char *gate = std::getenv("BOG_TEST_OBSERVATION_GATE");
                gate && std::string(gate) == "1") {
                subscriptions_.push_back(
                    create_subscription<std_msgs::msg::Bool>(
                        "/sim/test/target_visible", 10,
                        // ROS executor 收到测试开关后调用；更新
                        // test_visible_，供相机回调读取。
                        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
                            test_visible_ = m->data;
                        }));
                RCLCPP_WARN(get_logger(), "Test-only observation gate enabled");
            }
            output_ = create_publisher<msgs::LosEstimate>(
                "/sim/guidance/los_estimate", 10);
            // 保留观测采样时间，并额外记录接收时间；两者不可互相替代。
            subscriptions_.push_back(
                create_subscription<msgs::BearingObservation>(
                    "/seeker/observation", rclcpp::SensorDataQoS(),
                    // executor 收到相机观测后调用；转换角度/有效位/时间，交给
                    // core_.observe()。
                    [this](msgs::BearingObservation::ConstSharedPtr m) {
                        core_.observe(
                            {stamp(m->header.stamp), m->q_alpha, m->q_beta,
                             test_visible_ && m->valid &&
                                 m->status == msgs::BearingObservation::VALID,
                             m->run_id, m->epoch, test_visible_ ? m->status : 3,
                             test_visible_ ? m->reason : "OUTSIDE_IMAGE",
                             now().nanoseconds()});
                    }));
            subscriptions_.push_back(create_subscription<px::VehicleOdometry>(
                "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(),
                std::function<void(px::VehicleOdometry::ConstSharedPtr)>(
                    [this, previous = std::optional<unsigned>{},
                     epoch = std::uint64_t{0}, last = Time{0}](
                        px::VehicleOdometry::ConstSharedPtr m) mutable {
                        const auto t = Time(m->timestamp_sample * 1000);
                        if ((previous && *previous != m->reset_counter) ||
                            (last && t < last))
                            ++epoch;
                        previous = m->reset_counter;
                        last = t;
                        if (m->pose_frame !=
                                px::VehicleOdometry::POSE_FRAME_NED ||
                            m->velocity_frame !=
                                px::VehicleOdometry::VELOCITY_FRAME_NED)
                            return;
                        core_.odometry(
                            {t,
                             {m->q[0], m->q[1], m->q[2], m->q[3]},
                             {m->position[0], m->position[1], m->position[2]},
                             {m->velocity[0], m->velocity[1], m->velocity[2]},
                             epoch});
                    })));
            // 20 ms 是仿真时钟下的调度周期（50
            // Hz），不代表传感器采样或接收频率。
            timer_ = rclcpp::create_timer(this, get_clock(),
                                          std::chrono::milliseconds(20),
                                          [this] { cycle(); });
        }
        // 输入：订阅回调已写入 core_ 的观测、姿态和速度，以及当前 ROS
        // 仿真时间。 调用方：构造函数注册的 ROS 定时器，由 executor 每 20 ms
        // 仿真时间调度。 处理：调用
        // LosEstimator::tick()，将结果转换为包含有效位和时间戳的 ROS 消息。
        // 输出：/sim/guidance/los_estimate，供视觉模式 GuidanceNode
        // 及诊断订阅者消费。
        void cycle() {
            // 核心负责时间对齐及有效性判断，适配层完整转发状态和各阶段时间戳。
            auto r = core_.tick(now().nanoseconds());
            msgs::LosEstimate m;
            m.header.stamp = stamp(r.stamp);
            m.header.frame_id = "local_ned";
            m.publish_stamp = stamp(r.publish_stamp);
            m.receive_stamp = stamp(r.receive_stamp);
            m.velocity_stamp = stamp(r.velocity_stamp);
            m.run_id = r.run_id;
            m.epoch = r.epoch;
            m.los_ned = array(r.los);
            m.los_rate_ned = array(r.rate);
            m.velocity_at_observation = array(r.velocity);
            m.los_valid = r.los_valid;
            m.rate_valid = r.rate_valid;
            m.velocity_valid = r.velocity_valid;
            m.direction_only = r.direction_only;
            m.status = r.status;
            m.reason = r.reason;
            m.azimuth = r.azimuth;
            m.elevation = r.elevation;
            m.azimuth_rate = r.azimuth_rate;
            m.elevation_rate = r.elevation_rate;
            output_->publish(m);
        }
    };
    // 控制链路：飞控状态 + 真值或 LOS 估计 -> 核心状态机 -> PX4 设定值。
    class GuidanceNode : public rclcpp::Node {
        // 原始解析配置用于诊断；config_ 是核心配置，core_
        // 在构造时复制并校验它。
        bog::runtime::Json resolved_;
        GuidanceConfig config_;
        Guidance core_;
        Interface previous_interface_ = Interface::none;
        std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
        rclcpp::Publisher<msgs::GuidanceStatus>::SharedPtr status_;
        rclcpp::Publisher<px::OffboardControlMode>::SharedPtr heartbeat_;
        rclcpp::Publisher<px::TrajectorySetpoint>::SharedPtr position_;
        rclcpp::Publisher<px::VehicleAttitudeSetpoint>::SharedPtr attitude_;
        rclcpp::Publisher<msgs::LosRateNed>::SharedPtr rate_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diagnostics_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr los_,
            preview_, preview_body_, command_, command_body_;
        rclcpp::TimerBase::SharedPtr timer_;
        // 仅为 FRD 诊断向量保留姿态历史；跟踪控制自身的姿态输入由 core_ 管理。
        std::deque<std::pair<Time, Quat>> attitudes_;

      public:
        // 输入：main() 加载的解析配置，以及命令行指定的目标名称。
        // 调用方：main() 的 guidance 分支通过 make_shared 创建节点。
        // 处理：映射并校验核心配置，构造 Guidance，注册输入、输出和控制定时器。
        // 输出：可调度的节点及启动配置日志；飞控指令与诊断由 cycle() 异步发布。
        GuidanceNode(const runtime::Json &j)
            : Node("guidance_node",
                   rclcpp::NodeOptions().parameter_overrides(
                       {rclcpp::Parameter("use_sim_time", true)})),
              // runtime::config 显式映射 JSON 字段到 GuidanceConfig；此处不解析
              // YAML。
              resolved_(j), config_(runtime::config(j)), core_(config_) {
            // /fmu/in 发布给飞控；/sim/guidance 发布状态和分析数据。
            status_ = create_publisher<msgs::GuidanceStatus>(
                "/sim/guidance/status", 10);
            heartbeat_ = create_publisher<px::OffboardControlMode>(
                "/fmu/in/offboard_control_mode", 10);
            position_ = create_publisher<px::TrajectorySetpoint>(
                "/fmu/in/trajectory_setpoint", 10);
            attitude_ = create_publisher<px::VehicleAttitudeSetpoint>(
                "/fmu/in/vehicle_attitude_setpoint_v1", 10);
            los_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
                "/sim/guidance/los_ned", 10);
            preview_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
                "/sim/guidance/acceleration_setpoint", 10);
            preview_body_ =
                create_publisher<geometry_msgs::msg::Vector3Stamped>(
                    "/sim/guidance/acceleration_setpoint_frd", 10);
            command_ = create_publisher<geometry_msgs::msg::Vector3Stamped>(
                "/sim/guidance/acceleration_command_ned", 10);
            command_body_ =
                create_publisher<geometry_msgs::msg::Vector3Stamped>(
                    "/sim/guidance/acceleration_command_frd", 10);
            rate_ = create_publisher<msgs::LosRateNed>(
                "/sim/guidance/los_rate_ned", 10);
            diagnostics_ = create_publisher<std_msgs::msg::String>(
                "/sim/guidance/constraints", 10);
            subscriptions_.push_back(create_subscription<px::VehicleOdometry>(
                "/fmu/out/vehicle_odometry", rclcpp::SensorDataQoS(),
                std::function<void(px::VehicleOdometry::ConstSharedPtr)>(
                    [this, previous = std::optional<unsigned>{},
                     epoch = std::uint64_t{0}, last = Time{0}](
                        px::VehicleOdometry::ConstSharedPtr m) mutable {
                        const auto t = Time(m->timestamp_sample * 1000);
                        if ((previous && *previous != m->reset_counter) ||
                            (last && t < last)) {
                            ++epoch;
                            attitudes_.clear();
                        }
                        previous = m->reset_counter;
                        last = t;
                        if (m->pose_frame !=
                                px::VehicleOdometry::POSE_FRAME_NED ||
                            m->velocity_frame !=
                                px::VehicleOdometry::VELOCITY_FRAME_NED)
                            return;
                        // Retain the existing FRD diagnostic vectors after
                        // switching source.
                        if (attitudes_.size() >= 100)
                            attitudes_.pop_front();
                        attitudes_.emplace_back(
                            t, Quat(m->q[0], m->q[1], m->q[2], m->q[3]));
                        core_.odometry(
                            {t,
                             {m->q[0], m->q[1], m->q[2], m->q[3]},
                             {m->position[0], m->position[1], m->position[2]},
                             {m->velocity[0], m->velocity[1], m->velocity[2]},
                             epoch});
                    })));
            // 实际解锁/Offboard
            // 状态与用户模式意图分别输入，交由核心判断控制接管。
            subscriptions_.push_back(
                create_subscription<px::VehicleControlMode>(
                    "/fmu/out/vehicle_control_mode", rclcpp::SensorDataQoS(),
                    // executor 收到 PX4 控制模式后调用；将实际解锁和 Offboard
                    // 状态交给 core_.mode()。
                    [this](px::VehicleControlMode::ConstSharedPtr m) {
                        core_.mode({Time(m->timestamp * 1000), m->flag_armed,
                                    m->flag_control_offboard_enabled});
                    }));
            subscriptions_.push_back(create_subscription<px::VehicleStatus>(
                "/fmu/out/vehicle_status_v4", rclcpp::SensorDataQoS(),
                // executor 收到 PX4 状态后调用；提取用户 Offboard 意图交给
                // core_.intention()。
                [this](px::VehicleStatus::ConstSharedPtr m) {
                    core_.intention(
                        m->timestamp * 1000,
                        m->nav_state_user_intention ==
                            px::VehicleStatus::NAVIGATION_STATE_OFFBOARD);
                }));
            // 两种观测来源互斥：仿真真值直接构造几何量；视觉路径消费估计器输出。
            if (config_.truth)
                subscriptions_.push_back(
                    create_subscription<msgs::TruthSnapshot>(
                        "/sim/truth/snapshot", 10,
                        // executor
                        // 收到仿真同步快照后调用；验证目标并生成几何输入交给
                        // core_.truth()。
                        [this](msgs::TruthSnapshot::ConstSharedPtr m) {
                            if (!m->custom_drone_valid ||
                                !m->target_drone_valid) {
                                core_.invalidate("invalid truth snapshot");
                                return;
                            }
                            auto &own = m->custom_drone;
                            const auto &target = m->target_drone;
                            // 同一真值快照中的目标减本机，得到相对位置与相对速度。
                            Vec r = xyz(target.pose.position) -
                                    xyz(own.pose.position),
                                v = xyz(target.twist.linear) -
                                    xyz(own.twist.linear);
                            auto a = own.pose.orientation;
                            Quat q(a.w, a.x, a.y, a.z);
                            try {
                                core_.truth({stamp(m->header.stamp),
                                             geometry(r, v), yaw(q),
                                             xyz(own.twist.linear), q, r.norm(),
                                             m->run_id, m->epoch});
                            } catch (const std::exception &e) {
                                if (!(r.allFinite() && v.allFinite() &&
                                      r.norm() <= 1e-6))
                                    core_.invalidate(e.what());
                            }
                        }));
            else
                subscriptions_.push_back(create_subscription<msgs::LosEstimate>(
                    "/sim/guidance/los_estimate", 10,
                    // executor 收到估计器消息后调用；经 estimate() 转换后交给
                    // core_.estimate()。
                    [this](msgs::LosEstimate::ConstSharedPtr m) {
                        core_.estimate(estimate(*m));
                    }));
            // 20 ms 是仿真时钟下的调度周期（50
            // Hz），不代表传感器采样或接收频率。
            timer_ = rclcpp::create_timer(this, get_clock(),
                                          std::chrono::milliseconds(20),
                                          [this] { cycle(); });
            RCLCPP_INFO(get_logger(),
                        "C++ core config: pn.source=%s "
                        "attitude_guidance.mode=%s gain=%g "
                        "accel_max=%gm/s^2 hover=%.4f thrust=[%g,%g] "
                        "camera_tilt=%gdeg -> core.resolved.json",
                        config_.truth ? "truth" : "los",
                        config_.attitude_mode.c_str(), config_.pn.gain,
                        config_.pn.maximum,
                        config_.thrust.hover, config_.thrust.lower,
                        config_.thrust.upper,
                        config_.camera_tilt * 180.0 / std::acos(-1.0));
        }
        // 输入：订阅回调写入 core_ 的飞控状态、姿态及真值/LOS
        // 输入，还有当前仿真时间。 调用方：构造函数注册的 ROS 定时器，由
        // executor 每 20 ms 仿真时间调度。 处理：Guidance::tick()
        // 推进状态机并计算输出；按其许可发布心跳和设定值。 输出给 PX4：/fmu/in
        // 的 OffboardControlMode、姿态或位置设定值。
        // 输出给监测端：/sim/guidance 下的状态、LOS、加速度参考及 JSON
        // 约束诊断。 发布后调用 core_.published()
        // 回报本地发布动作，不表示飞控已经执行。
        void cycle() {
            // 控制时间使用仿真时钟；计算耗时使用单调墙钟，避免仿真暂停影响计时。
            Time t = now().nanoseconds();
            auto start = std::chrono::steady_clock::now();
            auto o = core_.tick(t);
            if (o.interface != previous_interface_) {
                const char *name =
                    o.interface == Interface::position   ? "position"
                    : o.interface == Interface::attitude ? "attitude"
                                                         : "none";
                RCLCPP_INFO(get_logger(),
                            "guidance_interface=%s engaged=%d reason=%s", name,
                            o.engaged, o.reason.c_str());
                previous_interface_ = o.interface;
            }
            msgs::GuidanceStatus s;
            s.header.stamp = stamp(t);
            s.header.frame_id = "local_ned";
            s.state = o.state;
            s.reason = o.reason;
            s.ready = o.ready;
            s.offboard_active = o.engaged;
            s.observation_age =
                o.input ? double(t - o.input->stamp) / 1e9 : nan();
            // 心跳与设定值是否发送均由核心状态机决定，不能由 ROS 层自行放行。
            if (o.heartbeat) {
                px::OffboardControlMode m;
                m.timestamp = t / 1000;
                m.attitude = o.interface == Interface::attitude;
                m.position = o.interface == Interface::position;
                heartbeat_->publish(m);
                s.heartbeat_published = true;
            }
            if (o.send) {
                if (o.interface == Interface::attitude) {
                    auto &c = *o.attitude;
                    px::VehicleAttitudeSetpoint m;
                    m.timestamp = t / 1000;
                    m.q_d = {float(c.quaternion.w()), float(c.quaternion.x()),
                             float(c.quaternion.y()), float(c.quaternion.z())};
                    // PX4 的 FRD 机体系 z 轴向下，向上的归一化推力因此写为负
                    // z。
                    m.thrust_body = {0, 0, float(-c.thrust)};
                    m.yaw_sp_move_rate = 0;
                    attitude_->publish(m);
                } else {
                    px::TrajectorySetpoint m;
                    m.timestamp = t / 1000;
                    m.position = {float(o.position.x()), float(o.position.y()),
                                  float(o.position.z())};
                    // 位置接口下未使用的前馈字段设
                    // NaN，避免被解释为零速度/加速度约束。
                    m.velocity = m.acceleration =
                        m.jerk = {float(nan()), float(nan()), float(nan())};
                    m.yaw = o.heading;
                    m.yawspeed = nan();
                    position_->publish(m);
                }
                // 表示已调用 ROS 发布接口，并非飞控接收确认或实际执行反馈。
                core_.published(o);
                s.setpoint_published = true;
            }
            status_->publish(s);
            // 以下为可视化与诊断输出，不参与飞控控制输入。
            if (o.input) {
                std::string frame =
                    config_.truth ? "gazebo_world_ned" : "local_ned";
                los_->publish(vector(o.input->stamp, o.input->geo.los, frame));
                if (config_.truth) {
                    msgs::LosRateNed m;
                    m.header.stamp = stamp(o.input->stamp);
                    m.header.frame_id = frame;
                    auto u = o.input->geo.los, du = o.input->geo.rate;
                    double rho = std::hypot(u.x(), u.y());
                    m.azimuth = std::atan2(u.y(), u.x());
                    m.elevation = std::atan2(-u.z(), rho);
                    // 视线接近竖直时方位角奇异，角速率标无效；向量形式仍单独保留。
                    m.angle_rates_valid = rho > 1e-6;
                    m.azimuth_rate =
                        m.angle_rates_valid
                            ? (u.x() * du.y() - u.y() * du.x()) / (rho * rho)
                            : nan();
                    m.elevation_rate =
                        m.angle_rates_valid ? -du.z() / rho : nan();
                    rate_->publish(m);
                }
            }
            if (o.allocation && o.input) {
                // allocation.command
                // 是分配后的净加速度参考（m/s²），不是实测加速度。
                Vec reference = o.allocation->command;
                preview_->publish(vector(t, reference));
                std::optional<Quat> q;
                if (config_.truth)
                    q = o.input->attitude;
                else
                    for (auto i = attitudes_.rbegin(); i != attitudes_.rend();
                         ++i)
                        if (i->first <= t && t - i->first <= age) {
                            q = i->second;
                            break;
                        }
                // tracking
                // 且本周期发布设定值才标为执行；未接管时可输出开环预览。
                bool executed = s.setpoint_published && o.state == "tracking";
                bool command =
                    executed || (!o.engaged && o.attitude.has_value() &&
                                 o.preview_error.empty());
                if (command)
                    command_->publish(vector(t, reference));
                if (q) {
                    try {
                        // 姿态四元数将 FRD 转到 NED；用其共轭把 NED 参考转回
                        // FRD。
                        Vec body = unit(*q).conjugate() * reference;
                        preview_body_->publish(
                            vector(t, body, "base_link_frd"));
                        if (command)
                            command_body_->publish(
                                vector(t, body, "base_link_frd"));
                    } catch (const std::exception &) {
                    }
                }
                // 归档输入来源、时间、分配限制和姿态结果，区分预览与已发布指令。
                auto d = runtime::output(o);
                d["preview_error"] = o.preview_error.empty()
                                         ? runtime::Json(nullptr)
                                         : runtime::Json(o.preview_error);
                d["interface"] = "attitude";
                d["method"] = "pn";
                d["source"] =
                    config_.truth ? "synchronous_gazebo_truth" : "los_estimate";
                d["closing_speed_source"] =
                    config_.truth ? "synchronous_truth" : "v_own_dot_u";
                d["run_id"] = o.input->run_id;
                d["epoch"] = o.input->epoch;
                d["stamp_ns"] = o.input->stamp;
                d["source_stamp_ns"] = o.input->stamp;
                d["observation_receive_stamp_ns"] = o.input->receive_stamp;
                d["control_stamp_ns"] = t;
                d["range_m"] = o.input->distance;
                d["speed_m_s"] = o.input->velocity.norm();
                d["pn_law"] = "priority_allocation";
                d["method_parameters"] =
                    resolved_.at("guidance").at("methods").at("pn");
                d["nominal_yaw"] = o.heading;
                d["nominal"] = runtime::array(reference);
                d["unsaturated"] = runtime::array(o.allocation->unsaturated);
                d["guidance_reference"] = runtime::array(reference);
                d["pn_allocation"] = runtime::output(*o.allocation);
                d["allocation_limited"] = o.allocation->limited;
                d["saturation_ratio"] = nullptr;
                d["acceleration_semantics"] =
                    "PN reference, not achieved acceleration";
                d["attitude_mode"] = config_.attitude_mode;
                d["blend_weight"] = config_.blend_weight;
                d["blend_weight_effective"] =
                    config_.attitude_mode == "pn"       ? 0
                    : config_.attitude_mode == "center" ? 1
                                                        : config_.blend_weight;
                d["thrust_policy"] =
                    config_.attitude_mode == "center" ? "max" : "pn";
                d["command_source"] = executed  ? "attitude_execution"
                                      : command ? "open_loop_preview"
                                                : "unavailable";
                d["execution_reason"] = o.reason;
                d["executed"] = executed ? runtime::output(*o.attitude)
                                         : runtime::Json(nullptr);
                if (executed)
                    d["executed"]["interface"] = "attitude_tracking";
                if (o.attitude) {
                    d["desired_tilt_rad"] = o.attitude->tilt;
                    d["desired_thrust"] = o.attitude->thrust;
                    d["q_pn"] = o.attitude->pn ? runtime::array(*o.attitude->pn)
                                               : runtime::Json(nullptr);
                    d["q_center"] = o.attitude->center
                                        ? runtime::array(*o.attitude->center)
                                        : runtime::Json(nullptr);
                    d["limited"] = o.attitude->limited;
                    d["degenerate"] = o.attitude->degenerate;
                    d["optical_error_rad"] = o.attitude->optical_error;
                    d["centering_correction_rad"] = o.attitude->correction;
                }
                d["cycle_compute_ms"] =
                    std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - start)
                        .count();
                std_msgs::msg::String m;
                m.data = d.dump();
                diagnostics_->publish(m);
            } else if (config_.visual_center() && o.attitude && o.input) {
                auto d = runtime::output(o);
                d["method"] = "center";
                d["attitude_mode"] = "center";
                d["source"] = "direction_low_pass";
                d["center_los_cutoff_hz"] = config_.center_los_cutoff_hz;
                d["source_stamp_ns"] = o.input->stamp;
                d["control_stamp_ns"] = t;
                d["executed"] = s.setpoint_published && o.state == "tracking"
                                    ? runtime::output(*o.attitude) : runtime::Json(nullptr);
                if (!d["executed"].is_null())
                    d["executed"]["interface"] = "attitude_tracking";
                std_msgs::msg::String m;
                m.data = d.dump();
                diagnostics_->publish(m);
            }
        }
    };
} // namespace
// 输入：操作系统传入的命令行参数（节点类型、配置路径、可选目标名）。
// 调用方：进程启动入口，通常由 launch 启动本可执行程序。
// 处理：读取/校验配置，初始化 ROS，创建指定节点并交给 spin
// 调度，退出时释放资源。 输出：正常返回 0；异常写入标准错误并返回
// 1。业务数据由所创建节点发布。
int main(int argc, char **argv) {
    try {
        if (argc != 3)
            throw std::invalid_argument("usage: core_nodes estimator|guidance "
                                        "core.resolved.json");
        std::string kind = argv[1];
        // 唯一文件入口：读取上游汇总的 core.resolved.json，先检查 schema。
        // guidance 分支还在初始化 ROS
        // 前检查核心配置；节点构造时再取得配置对象。
        auto config = bog::runtime::read(argv[2]);
        bog::runtime::schema(config);
        if (kind == "guidance")
            bog::runtime::config(config);
        rclcpp::init(argc, argv);
        std::shared_ptr<rclcpp::Node> node;
        if (kind == "estimator")
            node = std::make_shared<EstimatorNode>(config, runtime::config(config).direction_cutoff());
        else if (kind == "guidance")
            node = std::make_shared<GuidanceNode>(config);
        else
            throw std::invalid_argument("unknown node kind");
        // 默认单线程执行订阅回调与定时器；节点成员无需额外并发同步层。
        rclcpp::spin(node);
        node.reset();
        rclcpp::shutdown();
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        if (rclcpp::ok())
            rclcpp::shutdown();
        return 1;
    }
}
