#pragma once

#include <functional>
#include "math.hpp"
#include <limits>
#include <tuple>
#include <vector>
namespace bog {
    // 估计状态，按声明顺序对应 0～6；下游须同时检查各有效标志。
    enum Status {
        OK,
        TARGET_LOST,
        WAITING_ATTITUDE,
        WAITING_RATE,
        INPUT_TIMEOUT,
        RESET,
        INVALID_INPUT
    };
    // 无效诊断量的占位值；不得作为有效控制输入。
    inline double nan() { return std::numeric_limits<double>::quiet_NaN(); }
    // 水平投影过小时，方位及其派生诊断量不可用。
    inline constexpr double los_horizontal_min = 1e-3;
    inline constexpr double default_center_los_cutoff_hz = 5.0;
    // 估计结果；位置方向统一为 NED，角度为弧度。
    struct Estimate {
        // 依次为观测、结果发布、匹配速度采样、观测接收时间（纳秒）。
        Time stamp = 0, publish_stamp = 0, velocity_stamp = 0,
             receive_stamp = 0;
        // 数据连续性标识；运行或分段变化会触发重置。
        std::string run_id;
        std::uint64_t epoch = 0;
        // 单位视线、视线导数（1/秒）、观测时刻本机速度（米/秒）。
        Vec los = Vec::Constant(nan()), rate = Vec::Constant(nan()),
            velocity = Vec::Constant(nan());
        // NED 方位角（北向东为正）、仰角（向上为正）及角速度（弧度/秒）。
        double azimuth = nan(), elevation = nan(), azimuth_rate = nan(),
               elevation_rate = nan();
        // 分别标记方向、导数、匹配速度是否可用；status == OK 不保证速度有效。
        bool los_valid = false, rate_valid = false, velocity_valid = false;
        Status status = WAITING_ATTITUDE;
        std::string reason = "waiting for inputs";
        bool direction_only = false;
    };
    // 相机观测；stamp 为采样时间，alpha/beta 为相机角（弧度），不是滤波增益。
    struct Observation {
        // 采样时间（纳秒），与姿态、速度和 tick() 同一时间域。
        Time stamp;
        double alpha, beta;
        bool valid;
        std::string run_id;
        std::uint64_t epoch = 0;
        // 可选上游状态：3 表示目标丢失；无效观测还结合 reason 分类。
        std::optional<int> status;
        std::string reason;
        Time receive_stamp = 0; // 0 表示未记录。
    };
    // LOS 估计器使用 α-β 或独立的方向低通；所有方法须串行调用。
    class LosEstimator {
      public:
        void odometry(const OdometryState &state);
        // tilt 为相机安装角（弧度）；alpha、beta 是 (0,1] 内的有限滤波增益。
        explicit LosEstimator(double tilt, double alpha, double beta,
                              std::optional<double> direction_cutoff_hz = {});
        // 清空匹配缓存与滤波状态，下次 tick 返回一次 RESET。
        void reset(const std::string &reason);
        // 输入 FRD → NED 姿态及 PX4 姿态重置计数；计数变化触发重置。
        void attitude(Time stamp, const Quat &q, int reset_counter = 0);
        // 输入 NED 速度（米/秒）、有效标志和固定顺序的局部重置计数器。
        void velocity(Time stamp, const Vec &values, bool valid = true,
                      const std::vector<int> &reset_counter = {});
        // 排队观测；分段变化或时间倒退触发重置，同分段已见时间戳去重。
        void observe(const Observation &obs);
        // 处理不晚于 now 的观测并输出状态；等待姿态包围样本，不使用未来遥测。
        Estimate tick(Time now, const std::function<void(const Estimate &)> &processed = {});

      private:
        std::optional<std::uint64_t> odometry_epoch_;
        struct Velocity {
            Time stamp;
            Vec value;
            bool valid;
        };
        // NED 单位视线及切向导数；第二个样本以差分初始化。
        struct Filter {
            Time stamp;
            Vec los;
            std::optional<Vec> rate;
        };
        double tilt_, alpha_, beta_;
        std::optional<double> direction_cutoff_hz_;
        AttitudeBuffer attitudes_;
        StateBuffer states_;
        std::deque<Velocity> velocities_;
        std::deque<Observation> pending_;
        std::optional<std::pair<std::string, std::uint64_t>> segment_;
        std::optional<Time> observation_time_, now_, last_due_, first_due_;
        std::optional<int> attitude_reset_;
        std::optional<std::vector<int>> position_reset_;
        std::optional<Estimate> result_;
        std::optional<Filter> filter_;
        std::optional<std::pair<Status, std::string>> event_;
        std::deque<Time> seen_;
        // 匹配观测时刻速度，更新单位视线及切向导数。
        Estimate update(const Observation &obs, const Quat &q);
        // 生成无有效几何量的状态结果，并保留分段及发布时间。
        Estimate state(Time now, Status status,
                       const std::string &reason) const;
    };
} // namespace bog
