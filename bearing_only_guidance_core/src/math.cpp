#include "bearing_only_guidance_core/math.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
namespace bog {
    namespace {
        // 统一数学前置条件检查，失败时抛异常。
        void require(bool ok, const char *reason) {
            if (!ok)
                throw std::invalid_argument(reason);
        }
        // 几何计算额外拒绝近零四元数，随后归一化。
        Quat geometry_quaternion(const Quat &q) {
            require(q.coeffs().allFinite(), "non-finite geometry");
            require(q.coeffs().stableNorm() >= 1e-12, "zero geometry");
            return unit(q);
        }
        double clip(double v) { return std::clamp(v, -1., 1.); }
        // q 与 -q 表示同一姿态；选择与上次指令同半球的符号以保持连续。
        Quat signed_q(Quat q, const std::optional<Quat> &previous) {
            q = unit(q);
            if (previous && q.coeffs().dot(unit(*previous).coeffs()) < 0)
                q.coeffs() *= -1;
            return q;
        }
    } // namespace
    Vec unit(const Vec &v) {
        double n = v.stableNorm();
        require(v.allFinite() && std::isfinite(n) && n >= 1e-12,
                "invalid vector");
        return v / n;
    }
    Quat unit(const Quat &q) {
        double n = q.coeffs().stableNorm();
        require(q.coeffs().allFinite() && std::isfinite(n) && n > 0,
                "invalid quaternion");
        return Quat(q.coeffs() / n);
    }
    Eigen::Matrix3d camera_axes(double tilt) {
        require(std::isfinite(tilt), "invalid camera tilt");
        double s = std::sin(tilt), c = std::cos(tilt);
        Eigen::Matrix3d m;
        // 每行依次为相机光轴、相机第二轴、相机第三轴在机体 FRD 中的方向。
        m << s, 0, -c, -c, 0, -s, 0, 1, 0;
        return m;
    }
    Vec los_ned(double a, double b, const Quat &q, double tilt) {
        require(std::isfinite(a) && std::isfinite(b), "non-finite angles");
        return unit(Vec(geometry_quaternion(q) *
                        (camera_axes(tilt).transpose() *
                         Vec(std::cos(a) * std::cos(b), std::sin(a),
                             -std::cos(a) * std::sin(b)))));
    }
    Eigen::Vector2d bearing(const Vec &r, const Quat &q, double tilt) {
        Vec c =
            camera_axes(tilt) * (geometry_quaternion(q).conjugate() * unit(r));
        return {std::atan2(-c.z(), c.x()),
                std::atan2(c.y(), std::hypot(c.x(), c.z()))};
    }
    double yaw(const Quat &value) {
        auto q = geometry_quaternion(value);
        return std::atan2(2 * (q.w() * q.z() + q.x() * q.y()),
                          1 - 2 * (q.y() * q.y() + q.z() * q.z()));
    }
    void AttitudeBuffer::add(Time stamp, const Quat &value) {
        auto q = geometry_quaternion(value);
        require(samples.empty() || stamp >= samples.back().first,
                "attitude time moved backward");
        if (!samples.empty() && stamp == samples.back().first)
            samples.pop_back();
        samples.emplace_back(stamp, q);
        while (!samples.empty() && stamp - samples.front().first > 2000000000)
            samples.pop_front();
    }
    std::optional<Quat> AttitudeBuffer::at(Time stamp) const {
        for (std::size_t i = 0; i < samples.size(); ++i) {
            auto [t, q] = samples[i];
            if (t == stamp)
                return q;
            if (t > stamp) {
                if (i == 0 || t - samples[i - 1].first > age)
                    return {};
                auto [before, p] = samples[i - 1];
                double f = double(stamp - before) / double(t - before),
                       dot = p.coeffs().dot(q.coeffs());
                // 沿四元数球面的短弧插值；近共线时改用归一化线性插值。
                if (dot < 0) {
                    q.coeffs() *= -1;
                    dot = -dot;
                }
                dot = std::min(1., dot);
                if (dot > .9995)
                    return unit(Quat(
                        (p.coeffs() + f * (q.coeffs() - p.coeffs())).eval()));
                double angle = std::acos(dot);
                return Quat(((std::sin((1 - f) * angle) * p.coeffs() +
                              std::sin(f * angle) * q.coeffs()) /
                             std::sin(angle))
                                .eval());
            }
        }
        return {};
    }
    Geometry geometry(const Vec &r, const Vec &v) {
        double d = r.stableNorm();
        require(r.allFinite() && v.allFinite() && d > 1e-6 && std::isfinite(d),
                "invalid truth geometry");
        // 视线方向单位矢量
        Vec u = r / d;
        // 计算沿视线方向的相对速度分量，即相对速度的径向分量。redial speed =
        // -closing speed
        double radial = u.dot(v);
        // du/dt 为相对速度的横向分量除以距离；接近速度为负径向速度。
        return {u, (v - u * radial) / d, -radial};
    }
    void PnConfig::validate() const {
        for (double x :
             {gain, closing_speed, closing_speed_gain, startup_speed, maximum})
            require(std::isfinite(x) && x > 0, "invalid PN positive bound");
        require(std::isfinite(forward_accel_min) && forward_accel_min >= 0 &&
                    forward_accel_min <= maximum,
                "invalid PN reserve");
    }
    Allocation acceleration(const Geometry &g, const Vec &velocity,
                            const PnConfig &p) {
        p.validate();
        require(g.los.allFinite() && g.rate.allFinite() &&
                    velocity.allFinite() && std::isfinite(g.closing),
                "invalid PN vectors");
        require(std::abs(g.los.stableNorm() - 1) <= 1e-6,
                "PN LOS must be unit");
        Allocation r;
        r.gain = p.gain;
        r.maximum = p.maximum;
        r.closing = g.closing;
        r.desired_closing = p.closing_speed;
        r.rate_radial = g.los.dot(g.rate);
        require(std::abs(r.rate_radial) <=
                    1e-3 * std::max(1., g.rate.stableNorm()),
                "PN rate not orthogonal");
        // 去除容差内的径向残差，保证横向与前向加速度正交。
        Vec rate = g.rate - r.rate_radial * g.los;
        r.own_speed = velocity.stableNorm();
        r.error = p.closing_speed - g.closing;
        r.startup = r.own_speed < p.startup_speed && r.error > 0;
        // 低速且接近速度不足时，先为前向启动保留预算。
        r.reserve = r.startup ? p.forward_accel_min : 0;
        r.desired =
            std::min(p.maximum, std::max(r.reserve, p.closing_speed_gain *
                                                        std::max(r.error, 0.)));
        r.lateral_raw = p.gain * std::max(g.closing, 0.) * rate;
        // 分配规则：先保护前向启动预留量，再优先满足横向跟踪控制，最后把剩余
        // 预算分给前向。以下加速度标量及向量分量的单位均为 m/s²，平方为 m²/s⁴。
        // p.maximum 是调用方配置的净加速度模长上限，不是推力或倾角上限。
        // 横向与沿 LOS 的前向正交，因此总模长² = 横向模长² + 前向大小²。

        // 1. 为前向保留 reserve 后，用勾股关系求横向最多能用多少预算。
        //    非启动阶段 reserve=0，横向可用全部
        //    maximum；启动阶段则给前向留空间。 max(0, ...)
        //    防止浮点舍入导致根号内出现微小负数。
        r.lateral_limit = std::sqrt(
            std::max(0., p.maximum * p.maximum - r.reserve * r.reserve));

        // 2. 求未限幅横向指令的模长 n；只缩放大小，保持其方向不变。
        //    n <= lateral_limit：比例为 1，原样保留；否则按 lateral_limit/n
        //    缩小。 三元表达式 n ? ... : 1. 在 n=0 时使用比例 1，避免除零。
        double n = r.lateral_raw.stableNorm();
        r.lateral =
            r.lateral_raw * (n ? std::min(1., r.lateral_limit / n) : 1.);

        // 3. 横向指令确定后，用实际占用的横向预算计算剩余前向容量。
        //    横向没用满时，前向可获得超过 reserve 的预算；reserve 是预留量，
        //    不是前向上限。理论上 available >= reserve。
        r.available = std::sqrt(
            std::max(0., p.maximum * p.maximum - r.lateral.squaredNorm()));

        // 4. 前向实际分配量取“期望量”和“剩余容量”的较小值。
        //    desired 在上游已限制到 [reserve, maximum]，此处再受横向占用约束。
        r.forward = std::min(r.desired, r.available);

        // 5. 沿单位 LOS 构造前向向量，与限幅后的横向向量相加，形成 NED
        // 净加速度。
        r.command = r.lateral + r.forward * g.los;

        // 6.
        // 保留本轮横向/前向预算分配前的请求，供诊断对比，不作为最终控制指令。
        //    注意 desired 已经过上游限幅，所以 unsaturated 不是完全原始的请求。
        r.unsaturated = r.lateral_raw + r.desired * g.los;

        // 7. 任一方向的请求超过本轮容量，就标记发生了预算限幅。
        //    此标志只描述这里的两次限幅，不包含上游 desired
        //    的限幅，也不是推力限幅。
        r.limited = n > r.lateral_limit || r.desired > r.available;

        // 8. 检查输出有限，且最终净加速度模长未超过
        // maximum（允许微小数值容差）。
        //    检查失败就抛异常；这里不会再做一次缩放来掩盖异常结果。
        require(r.command.allFinite() && r.unsaturated.allFinite() &&
                    r.command.stableNorm() <=
                        p.maximum + 1e-9 * std::max(1., p.maximum),
                "invalid PN result");
        return r;
    }
    void ThrustConfig::validate() const {
        require(std::isfinite(lower) && std::isfinite(hover) &&
                    std::isfinite(upper) && 0 < lower && lower < hover &&
                    hover < upper && upper <= 1,
                "invalid thrust calibration");
    }
    /**
     * 功能：把期望净加速度和航向转换为姿态、归一化推力指令。
     * 假设推力沿机体 FRD 的 -Z 方向，以悬停推力标定线性换算推力大小；
     * 姿态由推力方向和航向参考共同确定。本函数只限制推力，不限制倾角。
     *
     * 输入（均为控制量或控制回退参考，不是显示参数）：
     * - a：NED（北、东、地）系净加速度，单位 m/s²；包含重力作用后的
     *   运动加速度，例如悬停为零。调用方不要预先扣除重力。
     * - heading：航向参考，单位 rad；从北向东为正，不要求预先折返到特定区间。
     * - p：调用方传入的唯一推力标定来源，hover/lower/upper 均无量纲，
     *   必须满足 0 < lower < hover < upper <= 1。
     * - previous：可选的上次指令姿态（FRD → NED）；用于退化回退和四元数
     *   符号连续性，也可在航向构造退化时提供机体 X 轴参考。
     * - actual：可选的实际姿态（FRD → NED）；只有进入需要它的回退分支才读取。
     *   没有历史姿态且比力近零，或历史 X 轴无法解除航向退化时，必须提供。
     * 两个姿态输入都会在使用时归一化，向量加速度不涉及位置参考点转换。
     *
     * 输出 AttitudeCommand（返回值）：
     * - quaternion/pn：相同的目标姿态，表示 FRD → NED 的旋转。
     * - tilt：机体 +Z 轴与 NED +Z 轴夹角，单位 rad，范围 [0, π]。
     * - thrust：裁剪到 [p.lower, p.upper] 的归一化推力；limited 标记是否裁剪。
     * - degenerate：比力模长是否小于 0.1 m/s²，此时沿用回退姿态。
     * - center 为空，optical_error/correction 为零；此处尚未计算光轴修正。
     * 输入无效、标定不合法或缺少必要回退姿态时抛出 std::invalid_argument。
     */
    AttitudeCommand convert_acceleration(const Vec &a, double heading,
                                         const ThrustConfig &p,
                                         const std::optional<Quat> &previous,
                                         const std::optional<Quat> &actual) {
        require(a.allFinite() && std::isfinite(heading),
                "invalid acceleration or heading");
        p.validate();
        // 历史指令先归一化；实际姿态延迟到回退分支再检查。
        std::optional<Quat> prior;
        if (previous)
            prior = unit(*previous);
        auto current = [&]() {
            require(actual.has_value(),
                    "actual attitude required for initialization or fallback");
            return unit(*actual);
        };
        // NED 重力为 (0, 0, +g)。由 a = force + gravity 求推力比力，
        // force 的单位为 m/s²（力除以质量），不是单位为 N 的力。
        Vec force = a - Vec(0, 0, gravity);
        double n = force.stableNorm();
        require(std::isfinite(n), "invalid force magnitude");
        // |force| = g 时对应悬停推力；限幅只改变推力大小，不重算姿态。
        double unbounded = p.hover * n / gravity,
               thrust = std::clamp(unbounded, p.lower, p.upper);
        bool degenerate = n < .1;
        Quat q;
        Eigen::Matrix3d m;
        // 近零比力无法确定姿态，沿用上次指令或实际姿态。
        if (degenerate) {
            q = prior ? *prior : current();
            m = q.toRotationMatrix();
        } else {
            // down 是机体 +Z 轴在 NED 中的方向，与推力相反。水平航向侧向
            // 参考 (-sinψ, cosψ, 0) 与 down 叉乘，构造机体 +X 方向。
            Vec down = -force / n,
                x = Vec(-std::sin(heading), std::cos(heading), 0).cross(down);
            // 将候选轴投影到垂直于 down 的平面，保持推力轴不变。
            auto project = [&](const Vec &candidate) {
                return Vec(candidate - candidate.dot(down) * down);
            };
            // 叉积近零说明航向侧向参考与 down 近似平行，无法确定机体 X 轴。
            // 依次投影历史 X 轴、实际 X 轴、与 down 最不平行的 NED 坐标轴。
            // 注意：走到实际姿态这一步时，缺少 actual 会直接抛异常。
            if (x.norm() < 1e-6) {
                if (prior)
                    x = project(prior->toRotationMatrix().col(0));
                if (x.norm() < 1e-6)
                    x = project(current().toRotationMatrix().col(0));
                if (x.norm() < 1e-6) {
                    Eigen::Index i;
                    down.cwiseAbs().minCoeff(&i);
                    x = project(Vec::Unit(i));
                }
            }
            // 三列分别是机体 X/Y/Z 轴在 NED 中的表示，构成右手正交旋转矩阵。
            x.normalize();
            m.col(0) = x;
            m.col(1) = down.cross(x);
            m.col(2) = down;
            q = unit(Quat(m));
        }
        // q 和 -q 对应同一姿态；统一到历史指令所在半球，避免数值符号跳变。
        q = signed_q(q, prior);
        // m(2,2) 是两个 +Z 轴夹角的余弦；clip 防止舍入误差使 acos 越界。
        return {q,          std::acos(clip(m(2, 2))),
                thrust,     thrust != unbounded,
                degenerate, q,
                {},         0,
                0};
    }
    /**
     * 功能：在加速度转换得到的姿态上施加光轴对准修正。
     * 从原姿态计算使光轴对准目标视线的最小旋转，再按模式选择或插值。
     * 修正姿态可能改变推力方向，因此修正后不保证仍实现原净加速度。
     *
     * 输入：
     * - c：基础控制指令，通常来自 convert_acceleration；使用其中的姿态、
     *   推力及 limited/degenerate 标志。quaternion 表示 FRD → NED。
     * - axis_value：机体 FRD 系中从相机指向场景的光轴方向，无量纲。
     * - los_value：NED 系中从观察者指向目标的视线方向，无量纲。
     *   两个方向均须有限且非零，内部归一化；此处只处理方向，不变换位置原点。
     * - mode：控制策略：pn 保留基础姿态与推力；center 完全对准光轴并使用
     *   p.upper 推力；blend 对基础姿态和对准姿态做球面插值，保留基础推力。
     * - weight：blend 的插值权重，无量纲，[0,1]；0 为基础姿态，1 为完全
     *   对准姿态。pn/center 不使用该权重，但仍检查其合法性。
     * - p：调用方传入的唯一推力标定来源，约束同 convert_acceleration；
     *   此处只有 center 使用其 upper，不对 c.thrust 重新限幅。
     * - previous：可选上次指令姿态（FRD → NED），用于四元数符号连续性，
     *   以及光轴与视线反向时选择旋转轴；它不是实际测量姿态。
     *
     * 输出 AttitudeCommand（返回值）：
     * - quaternion/tilt：最终姿态及其倾角（rad）；pn 保存输入 c.quaternion。
     * - thrust/limited：pn、blend 沿用 c；center 使用 p.upper 且
     * limited=false， 此处 false 表示未执行推力裁剪，不表示推力没有达到上限。
     * - degenerate：沿用 c.degenerate，不代表本函数的光轴反向情形。
     * - center：完全对准的姿态，pn 模式为空（即使 blend 权重为零也会计算）。
     * - optical_error：最终光轴与视线夹角；correction：修正前的夹角，均为 rad。
     * 非法模式、权重、标定、方向或所使用的四元数会抛 std::invalid_argument。
     */
    AttitudeCommand
    apply_attitude_guidance(const AttitudeCommand &c, const Vec &axis_value,
                            const Vec &los_value, const std::string &mode,
                            double weight, const ThrustConfig &p,
                            const std::optional<Quat> &previous) {
        require(mode == "pn" || mode == "center" || mode == "blend",
                "invalid attitude mode");
        require(std::isfinite(weight) && weight >= 0 && weight <= 1,
                "invalid blend weight");
        p.validate();
        // 将机体系光轴旋转到 NED，随后与同坐标系的目标视线比较。
        Vec axis = unit(axis_value), los = unit(los_value),
            pointing = unit(c.quaternion) * axis, cross = pointing.cross(los);
        // 对单位方向，叉积模长为 sinθ，点积为 cosθ；atan2 得到 [0, π]
        // 的修正角，在近同向和近反向时也可保留叉积提供的信息。
        double dot = clip(pointing.dot(los)), length = cross.norm(),
               angle = std::atan2(length, dot);
        Quat q = unit(c.quaternion);
        std::optional<Quat> center;
        if (mode != "pn") {
            // 一般情况下，pointing × los 给出 NED 系旋转轴。若已同向，
            // angle 为零，默认轴的选择不会影响姿态。
            Vec rotation_axis = Vec::UnitX();
            if (length > 1e-12)
                rotation_axis = cross / length;
            // 反向时需旋转 π，但叉积近零，旋转轴不唯一。依次将历史机体
            // X/Y 轴投影到光轴法平面；最后使用与光轴最不平行的 NED 坐标轴。
            else if (dot < 0) {
                std::vector<Vec> candidates;
                if (previous) {
                    auto m = unit(*previous).toRotationMatrix();
                    candidates.push_back(m.col(0));
                    candidates.push_back(m.col(1));
                }
                Eigen::Index i;
                pointing.cwiseAbs().minCoeff(&i);
                candidates.push_back(Vec::Unit(i));
                for (const Vec &candidate : candidates) {
                    Vec v = candidate - candidate.dot(pointing) * pointing;
                    if (v.norm() > 1e-12) {
                        rotation_axis = v.normalized();
                        break;
                    }
                }
            }
            // 修正在 NED 系中定义，所以左乘原 FRD → NED 姿态。该最小旋转
            // 对准光轴，不额外指定绕光轴的滚转自由度。
            center = unit(Quat(Eigen::AngleAxisd(angle, rotation_axis)) * q);
            // center 直接取终点；blend 沿四元数球面的短弧插值。
            double effective = mode == "center" ? 1 : weight;
            if (effective == 1)
                q = *center;
            else if (effective != 0)
                q = unit(q.slerp(effective, *center));
        }
        // 统一输出四元数符号，再由最终姿态计算倾角和残余光轴误差。
        q = signed_q(q, previous);
        auto m = q.toRotationMatrix();
        return {q,
                std::acos(clip(m(2, 2))),
                mode == "center" ? p.upper : c.thrust,
                mode == "center" ? false : c.limited,
                c.degenerate,
                c.quaternion,
                center,
                std::acos(clip((m * axis).dot(los))),
                angle};
    }
} // namespace bog
