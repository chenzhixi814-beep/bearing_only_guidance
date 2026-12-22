#pragma once
#include "estimator.hpp"
namespace bog {
    struct GuidanceConfig {
        // 比例导引（PN）与加速度分配参数；调用方须初始化全部字段。
        PnConfig pn;

        // 归一化悬停推力及推力上下限；调用方须初始化全部字段。
        ThrustConfig thrust;

        // false：视线（LOS）估计器与局部状态；true：同步真值快照。
        bool truth = false;

        // true：偏航对准 NED 视线方位，视线近竖直时沿用上次参考。
        // false：在已解锁且处于 Offboard 时锁存航向。均为光轴修正前的参考。
        bool align_yaw = true;

        // 姿态策略：pn 使用 PN 姿态/推力；center 对准光轴并使用推力上限；
        // blend 按 blend_weight 插值姿态，保留 PN 推力。
        std::string attitude_mode = "pn";

        // 姿态插值权重，须为 [0, 1] 内有限值：0 为 PN，1 为完全对准光轴。
        double blend_weight = .5;

        // 相机安装倾角（弧度，有限值）。机体 FRD 光轴为
        // (sin(camera_tilt), 0, -cos(camera_tilt))：0 向上，pi/2 向前。
        double camera_tilt = 0;

        // 估计器模式重复上次指令的观测年龄上限（纳秒，须为正数）。
        // 超时且局部位置新鲜时转入位置保持；nullopt 仅禁用此超时。
        std::optional<Time> loss_timeout = 3000000000;

        double center_los_cutoff_hz = default_center_los_cutoff_hz;
        bool visual_center() const { return !truth && attitude_mode == "center"; }
        std::optional<double> direction_cutoff() const {
            if (visual_center()) return center_los_cutoff_hz;
            return {};
        }

        // 校验配置；无效时抛出 std::invalid_argument，构造 Guidance 时调用。
        void validate() const;
    };
    struct LocalState {
        // 状态采样时间（纳秒），由适配层转换到 tick(now) 的时间域。
        Time stamp;

        // 本机位置（米），相对于局部 NED（北、东、地）原点，用于位置保持。
        Vec position;

        // 当前本机 NED 速度（米/秒）；观测时刻速度由 Estimate 单独提供。
        Vec velocity;

        // 本机航向（弧度）：0 指北，+pi/2 指东。
        double heading;

        // 位置有效标志（xy_valid && z_valid），须由适配层设置。
        // 进入及维持位置保持时还要求位置和航向有限，真值模式同样适用。
        bool position_valid = true;

        // 速度有效标志（v_xy_valid && v_z_valid），须由适配层设置。
        // 视线模式还要求速度有限；真值模式使用快照速度。
        bool velocity_valid = true;

        // 重置计数器顺序：xy、z、vxy、vz、heading；任一变化使跟踪控制失效。
        // 顺序和长度须固定；空向量表示未提供重置信息。
        std::vector<int> resets;
    };
    // Tracking and hold have independent freshness and validity contracts.
    // stamp: ns in tick time domain; heading: rad NED; velocity: m/s NED.
    // resets: known estimator continuity counters; empty means unavailable.
    struct TrackingState {
        Time stamp = 0;
        Vec velocity = Vec::Constant(nan());
        double heading = nan();
        bool valid = false;
        std::vector<int> resets;
    };
    // position: m from local NED estimator origin. Required only during hold.
    struct HoldState {
        Time stamp = 0;
        Vec position = Vec::Constant(nan());
        double heading = nan();
        bool valid = false;
        std::vector<int> resets;
    };
    struct FlightMode {
        // 飞控模式报告时间（纳秒），与 tick(now) 同一时间域。
        Time stamp;

        // 飞控报告的解锁/Offboard 状态；均须初始化，两者为真才视为已接管。
        bool armed, offboard;
    };

    // 单次跟踪控制输入：真值模式使用同步快照，估计器模式组合观测与当前状态。
    struct GuidanceInput {
        // 真值快照或 LOS 观测时间（纳秒），与 tick() 同一时间域。
        // 估计器模式的 heading、velocity 使用当前局部状态，不对应此时间。
        Time stamp;

        // NED 视线单位方向、方向导数（1/秒）、接近速度（米/秒，接近为正）。
        // 真值使用相对运动；估计器用观测时刻本机速度与 LOS 的点积近似接近速度。
        Geometry geo;

        // 本机航向（弧度，0 指北、+pi/2 指东），用于初始或回退偏航参考。
        double heading;

        // 本机 NED 速度（米/秒）：真值取快照，估计器取当前局部状态。
        Vec velocity;

        // 本机 FRD → NED 的 Hamilton 四元数（构造顺序 w、x、y、z）。
        // 估计器模式填单位四元数；指令初始化使用另行缓存的实际姿态。
        Quat attitude;

        // 目标距离（米），仅供诊断；估计器模式为 NaN，PN 不使用。
        double distance = nan();

        // 运行标识与连续性分段编号；任一变化使输入流失效并清除执行历史。
        std::string run_id;
        std::uint64_t epoch = 0;

        // 观测接收时间（纳秒），仅供诊断；0 表示未记录，不用于时效性检查。
        Time receive_stamp = 0;
    };

    // 心跳声明的接口：无、姿态/推力、局部位置/偏航；是否发布由 send 决定。
    enum class Interface { none, attitude, position };

    // 单次 tick() 的发布决策与诊断结果。
    struct ControlOutput {
        // 本次 tick(now) 的时间（纳秒）。
        Time stamp = 0;

        // 执行状态与原因，仅供诊断；发布依据 heartbeat、interface、send。
        std::string state = "preview", reason = "waiting for inputs";
        std::string preview_error;

        // engaged：飞控报告已解锁且处于 Offboard。
        // ready：有效心跳预热严格超过 1 秒，不代表飞控已接受。
        // heartbeat：请求发布 Offboard 心跳，预览时也可发布。
        bool engaged = false, ready = false, heartbeat = false;

        // 心跳声明及设定值使用的接口。
        Interface interface = Interface::none;

        // 请求发布设定值；预览结果有值也可不发布，成功后调用 published()。
        bool send = false;

        // 姿态/归一化推力及诊断，可为预览、新指令或视线丢失时重复的上次指令。
        std::optional<AttitudeCommand> attitude;

        // 锁存的 NED 位置保持目标（米）；仅 position 接口使用，否则为 NaN。
        Vec position = Vec::Constant(nan());

        // 偏航参考（弧度，0 指北、+pi/2 指东），不可用时为 NaN。
        // 用于姿态生成或位置保持；光轴修正可能改变最终姿态的偏航角。
        double heading = nan();

        // 本周期输入与 PN 加速度分配诊断；可为空，不决定是否发布。
        std::optional<GuidanceInput> input;
        std::optional<Allocation> allocation;
    };
    // 跟踪控制状态机；不负责时钟、线程、通信、解锁或模式切换，所有方法须串行调用。
    class Guidance {
      public:
        void odometry(const OdometryState &state);
        // 校验并复制配置；修改配置须重建实例。
        explicit Guidance(const GuidanceConfig &config);
        // 兼容入口：分发运动和保持状态；无效位置仅阻止位置保持。
        void position(const LocalState &value);
        void tracking(const TrackingState &value);
        void hold_position(const HoldState &value);
        // 接收实际飞控控制模式；不能用用户请求替代。
        void mode(const FlightMode &value);
        // 缓存实际 FRD → NED 姿态，供首次执行或退化回退。
        void attitude(Time stamp, const Quat &q, int reset_counter = 0);
        // 接收用户是否仍请求 Offboard，用于防止故障锁存被自动模式回退解除。
        void intention(Time stamp, bool offboard);
        // 接收 LOS 估计结果；保留原始时间戳和有效标志。
        void estimate(const Estimate &value);
        // 仅 truth 模式接受同步几何快照；用于仿真或有同步真值的数据源。
        void truth(const GuidanceInput &value);
        // 清除执行状态；已接管时锁存故障，须手动离开 Offboard 后重入。
        void invalidate(const std::string &reason);
        // 按 now 选择输入并生成发布决策；调用本身不发送消息。
        ControlOutput tick(Time now, bool external_handoff = false);
        // 仅在传输层发布成功后调用；不代表飞控已接受指令。
        void published(const ControlOutput &output);
        // 查询故障是否锁存。
        bool locked() const { return locked_; }

      private:
        std::optional<std::uint64_t> odometry_epoch_;
        // 跟踪控制参数
        GuidanceConfig config_;
        // 独立缓存运动与保持状态及各自有效性/时间。
        std::deque<TrackingState> tracking_;
        std::deque<HoldState> holds_;
        // 飞控的时间戳 解锁 Offboard
        std::deque<FlightMode> modes_;
        // 用户在什么时间是否仍请求offboard
        std::deque<std::pair<Time, bool>> intentions_;
        // 实现LOS估计器的输出
        std::deque<Estimate> estimates_;
        std::optional<Time> last_estimate_publication_;
        // 真值模式使用的同步输入快照
        std::deque<GuidanceInput> truths_;
        // 机体的实际姿态以及对应时间
        std::deque<std::pair<Time, Quat>> attitudes_;
        // 局部估计器上次报告的重置计数
        std::optional<std::vector<int>> tracking_reset_, hold_reset_;
        // 
        std::optional<int> attitude_reset_;
        // 
        std::optional<std::pair<std::string, std::uint64_t>> estimate_segment_,
            truth_segment_;
        // last_now_：上次 tick() 的 now；since_：上次有效输入的时间；last_publish_：上次发布的时间；
        // last_valid_los_：上次有效 LOS 观测时间；truth_time_：上次真值快照时间；truth_gap_：上次真值缺口
        std::optional<Time> last_now_, since_, last_publish_, last_valid_los_,
            truth_time_, truth_gap_;
        // fixed_heading_ ：锁存的航向参考；nominal_heading_：光轴修正前的航向参考
        std::optional<double> fixed_heading_, nominal_heading_;
        // last_command_ : 上次已确认发布的姿态/推力指令
        std::optional<AttitudeCommand> last_command_;
        std::optional<Time> first_recovery_sample_, last_recovery_sample_;
        bool position_preview_ = false;
        // 
        std::optional<std::pair<Vec, double>> hold_;
        bool locked_ = false, active_ = false, previous_engaged_ = false;
        // 
        std::string fault_ = "waiting for inputs";
        // 清除已发布指令、发布时刻、位置保持目标及最后有效 LOS 时间。
        void clear_execution();
        // 查找不晚于 now 且年龄不超过 age 的实际姿态。
        std::optional<Quat> actual(Time now) const;
    };
} // namespace bog
