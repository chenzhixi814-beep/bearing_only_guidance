#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <deque>
#include <optional>
#include <limits>
#include <string>

namespace bog {
    // 统一时间单位为整数纳秒；时钟同步由调用方负责。
    using Time = std::int64_t;
    using Vec = Eigen::Vector3d;
    using Quat =
        Eigen::Quaterniond; // Hamilton 四元数，构造及交换顺序 wxyz；FRD → NED。
    // One sampled state: FRD->NED attitude, NED position/velocity, ns.
    // epoch is a local continuity segment, not a fabricated per-axis counter.
    struct OdometryState {
        Time stamp = 0;
        Quat attitude = Quat::Identity();
        Vec position = Vec::Constant(std::numeric_limits<double>::quiet_NaN());
        Vec velocity = Vec::Constant(std::numeric_limits<double>::quiet_NaN());
        std::uint64_t epoch = 0;
    };
    struct StateMatch {
        OdometryState state;
        Time left = 0, right = 0;
        double fraction = 0;
    };
    // Same bracket and fraction for all fields; no extrapolation or epoch crossing.
    class StateBuffer {
      public:
        std::deque<OdometryState> samples;
        void add(const OdometryState &s) {
            if (!samples.empty() && (samples.back().epoch != s.epoch || s.stamp < samples.back().stamp))
                samples.clear();
            if (!samples.empty() && samples.back().stamp == s.stamp) samples.back() = s;
            else samples.push_back(s);
            while (!samples.empty() && s.stamp - samples.front().stamp > 2000000000LL) samples.pop_front();
        }
        std::optional<StateMatch> at(Time stamp, Time now) const {
            const OdometryState *left = nullptr;
            for (const auto &right : samples) {
                if (right.stamp > now) break;
                if (right.stamp == stamp) {
                    if (!right.attitude.coeffs().allFinite() || std::abs(right.attitude.norm()-1)>0.001) return {};
                    return StateMatch{right, stamp, stamp, 0};
                }
                if (right.stamp > stamp) {
                    if (!left || right.stamp-left->stamp > 100000000 || left->epoch != right.epoch) return {};
                    if (!left->attitude.coeffs().allFinite() || !right.attitude.coeffs().allFinite() ||
                        std::abs(left->attitude.norm()-1)>0.001 || std::abs(right.attitude.norm()-1)>0.001) return {};
                    double f = double(stamp-left->stamp)/double(right.stamp-left->stamp);
                    OdometryState out{stamp, left->attitude.slerp(f,right.attitude).normalized(),
                        left->position + f*(right.position-left->position),
                        left->velocity + f*(right.velocity-left->velocity),right.epoch};
                    return StateMatch{out,left->stamp,right.stamp,f};
                }
                left=&right;
            }
            return {};
        }
    };
    // 观测、姿态匹配与控制发布采用的公共时效阈值：100 ms。
    constexpr Time age = 100000000;
    // 重力加速度，NED 中沿 +Z，单位为米/秒²。
    constexpr double gravity = 9.80665;
    // 归一化；非有限值或近零向量抛出 std::invalid_argument。
    Vec unit(const Vec &v);
    // 归一化四元数；非有限值或零模长抛出 std::invalid_argument。
    Quat unit(const Quat &q);
    // 机体 FRD → 跟踪控制相机坐标的旋转矩阵；tilt 为安装倾角（弧度）。
    Eigen::Matrix3d camera_axes(double tilt);
    // 将相机角 alpha、beta（弧度）与采样时刻姿态转换为 NED 单位视线。
    Vec los_ned(double alpha, double beta, const Quat &attitude, double tilt);
    // 由 NED 相对位置求相机角；返回顺序为 beta、alpha（弧度）。
    Eigen::Vector2d bearing(const Vec &relative, const Quat &attitude,
                            double tilt);
    // 从 FRD → NED 姿态提取航向（弧度，0 指北，正向转东）。
    double yaw(const Quat &q);
    // 保存最近 2 秒姿态；仅插值，不外推。
    class AttitudeBuffer {
      public:
        std::deque<std::pair<Time, Quat>> samples;
        // 按时间递增加入并归一化；同时间替换，时间倒退抛异常。
        void add(Time stamp, const Quat &q);
        // 精确匹配或在间隔不超过 age 的两样本间插值，否则返回空。
        std::optional<Quat> at(Time stamp) const;
    };
    struct Geometry {
        // NED 单位视线及其时间导数（1/秒），两者应正交。
        Vec los, rate;
        // 接近速度（米/秒），距离缩短为正。
        double closing;
    };
    // 由目标减本机的位置（米）和速度（米/秒）求几何量；距离须大于 1e-6 米。
    Geometry geometry(const Vec &relative, const Vec &relative_velocity);
    struct PnConfig {
        // 依次为 PN 系数、期望接近速度（米/秒）、速度误差增益（1/秒）、
        // 启动前向预留（米/秒²）、启动速度阈值（米/秒）、加速度模长上限（米/秒²）。
        double gain, closing_speed, closing_speed_gain, forward_accel_min,
            startup_speed, maximum;
        // 除前向预留允许为零外均须为正有限值；预留不得超过 maximum。
        void validate() const;
    };
    struct Allocation {
        // NED 加速度（米/秒²）：最终值、未限幅值、原始横向值、分配后横向值。
        Vec command, unsaturated, lateral_raw, lateral;
        // 依次为径向导数残差（1/秒）、本机速率与接近速度误差（米/秒）；
        // 其余为横向上限、期望/预留/可用/分配的前向加速度（米/秒²）。
        double gain, maximum, closing, desired_closing;
        double rate_radial, own_speed, error, lateral_limit, desired, reserve,
            available, forward;
        // 是否启用启动预留、是否触发加速度分配限幅。
        bool startup, limited;
    };
    // 分配不含重力的 NED 净加速度；输入无效或不满足几何约束时抛异常。
    Allocation acceleration(const Geometry &geo, const Vec &velocity,
                            const PnConfig &config);
    struct ThrustConfig {
        // 归一化推力标定，须满足 0 < lower < hover < upper <= 1。
        double hover, lower, upper;
        void validate() const;
    };
    struct AttitudeCommand {
        // 最终 FRD → NED 目标姿态。
        Quat quaternion;
        // 倾角（弧度）与归一化推力。
        double tilt, thrust;
        // 推力是否限幅、合力是否退化；limited 不表示倾角受限。
        bool limited, degenerate;
        // 光轴修正前的 PN 姿态。
        Quat pn;
        // 完全对准光轴的姿态；pn 模式为空。
        std::optional<Quat> center;
        // 最终光轴误差与修正前所需对准角（弧度）。
        double optical_error = 0, correction = 0;
    };
    // 净加速度 + 偏航 → 姿态/推力；内部扣除 NED 重力。
    // previous 用于连续性，actual 用于退化回退；缺少必要回退姿态时抛异常。
    AttitudeCommand
    convert_acceleration(const Vec &acceleration, double heading,
                         const ThrustConfig &limits,
                         const std::optional<Quat> &previous = {},
                         const std::optional<Quat> &actual = {});
    // 按 pn/center/blend 修正姿态；optical_axis 为机体系光轴，los 为 NED 视线。
    AttitudeCommand apply_attitude_guidance(
        const AttitudeCommand &command, const Vec &optical_axis, const Vec &los,
        const std::string &mode, double weight, const ThrustConfig &limits,
        const std::optional<Quat> &previous = {});
} // namespace bog
