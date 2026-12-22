// hezi v1 视觉协议和观测转换。读代码时分三步看：32 字节解包、配置校验、帧级检查及坐标转换。
// 协议有效、出现新帧和得到可转发的观测由不同字段表示。

#pragma once
#include "bearing_only_guidance_core/runtime/json_runtime.hpp"
#include <algorithm>
#include <array>
#include <cstring>
#include <limits>

namespace onboard {
    // 保存原始帧与解码字段，供诊断区分帧格式错误、失视和时间错误。
    struct VisionFrame {
        std::array<uint8_t, 32> raw{};
        bool valid = false;
        std::string error = "bad_length";
        uint8_t version = 0, info1 = 0, info2 = 0, mode = 0, flags = 0;
        int x_raw = 0, y_raw = 0;
        uint32_t frame_id = 0;
        uint64_t capture_ns = 0, result_ns = 0;
        bool target() const { return flags & 1; }
        bool approximate() const { return flags & 4; }
        // 按小端顺序组装无符号整数，低地址字节对应最低有效位。
        static uint64_t le(const uint8_t *p, unsigned n) {
            uint64_t v = 0;
            for (unsigned i = 0; i < n; ++i)
                v |= uint64_t(p[i]) << (i * 8);
            return v;
        }
        static VisionFrame decode(const uint8_t *data, size_t size) {
            VisionFrame f;
            if (size != 32)
                return f;
            std::copy(data, data + 32, f.raw.begin());
            f.info1 = data[2];
            f.info2 = data[3];
            f.version = data[4];
            f.mode = data[5];
            f.flags = data[30];
            // X、Y 是以百分之一配置单位编码的有符号 16 位数。先解释补码，再由适配层除以 100。
            auto signed16 = [](uint64_t u) {
                return u >= 32768 ? int(u) - 65536 : int(u);
            };
            f.x_raw = signed16(le(data + 6, 2));
            f.y_raw = signed16(le(data + 8, 2));
            f.frame_id = uint32_t(le(data + 10, 4));
            f.capture_ns = le(data + 14, 8);
            f.result_ns = le(data + 22, 8);
            // 前 31 字节求和取低 8 位，与最后一字节比较。
            unsigned sum = 0;
            for (unsigned i = 0; i < 31; ++i)
                sum += data[i];
            if (data[0] != 0xee || data[1] != 0x16)
                f.error = "bad_header";
            else if ((sum & 255) != data[31])
                f.error = "bad_checksum";
            else if (f.version != 1)
                f.error =
                    f.version == 0 ? "legacy_version" : "unsupported_version";
            else if ((f.info1 & ~0x84) || (f.info2 & ~0x20) || (f.flags & 0xf0))
                f.error = "reserved_bits";
            else if (f.mode != 0 && f.mode != 0x20 && f.mode != 0xa0 &&
                     f.mode != 0x80)
                f.error = "unknown_video_mode";
            else if (bool(f.info1 & 0x80) != (f.mode == 0xa0 || f.mode == 0x80))
                f.error = "mode_flag_inconsistent";
            else {
                f.valid = true;
                f.error = "ok";
            }
            return f;
        }
    };
    // 映射参数指定 alpha、beta 分别取 X 或 Y、各自符号和输入单位。video_mode=-1 表示未要求固定配置值。
    struct VisionConfig {
        unsigned port = 12345;
        double expected_rate_hz = 50.;
        bool mapping_verified = false;
        std::string units, alpha_source, beta_source;
        int alpha_sign = 1, beta_sign = 1, video_mode = -1;
        static VisionConfig parse(const bog::runtime::Json &j) {
            if (!j.is_object())
                throw std::invalid_argument("vision config must be an object");
            VisionConfig c;
            for (auto it = j.begin(); it != j.end(); ++it) {
                const auto &k = it.key();
                if (k != "bind_address" && k != "port" &&
                    k != "mapping_verified" && k != "allow_approximate_time" &&
                    k != "units" && k != "alpha_source" && k != "beta_source" &&
                    k != "alpha_sign" && k != "beta_sign" && k != "video_mode" &&
                    k != "expected_rate_hz")
                    throw std::invalid_argument("unknown vision config key: " +
                                                k);
            }
            auto integer = [&](const char *k, int fallback) {
                if (!j.contains(k))
                    return fallback;
                if (!j.at(k).is_number_integer())
                    throw std::invalid_argument(std::string(k) +
                                                " must be integer");
                return j.at(k).get<int>();
            };
            if (j.value("bind_address", std::string("127.0.0.1")) !=
                "127.0.0.1")
                throw std::invalid_argument(
                    "vision bind_address must be 127.0.0.1");
            int port = integer("port", int(c.port));
            if (port < 1 || port > 65535)
                throw std::invalid_argument("invalid vision port");
            c.port = unsigned(port);
            if (j.contains("expected_rate_hz"))
                c.expected_rate_hz = bog::runtime::number(j.at("expected_rate_hz"));
            if (c.expected_rate_hz <= 0)
                throw std::invalid_argument("expected_rate_hz must be positive");
            if (j.contains("mapping_verified"))
                c.mapping_verified =
                    bog::runtime::boolean(j.at("mapping_verified"));
            // Preserve compatibility with existing configs and session snapshots.
            if (j.contains("allow_approximate_time"))
                bog::runtime::boolean(j.at("allow_approximate_time"));
            c.units = j.value("units", std::string{});
            c.alpha_source = j.value("alpha_source", std::string{});
            c.beta_source = j.value("beta_source", std::string{});
            c.alpha_sign = integer("alpha_sign", 1);
            c.beta_sign = integer("beta_sign", 1);
            c.video_mode = integer("video_mode", -1);
            if ((c.alpha_sign != 1 && c.alpha_sign != -1) ||
                (c.beta_sign != 1 && c.beta_sign != -1))
                throw std::invalid_argument("vision signs must be -1 or 1");
            if (c.mapping_verified &&
                ((c.units != "deg" && c.units != "rad") ||
                 (c.alpha_source != "x" && c.alpha_source != "y") ||
                 (c.beta_source != "x" && c.beta_source != "y") ||
                 c.alpha_source == c.beta_source ||
                 (c.video_mode != -1 && c.video_mode != 0 &&
                  c.video_mode != 32 && c.video_mode != 160 &&
                  c.video_mode != 128)))
                throw std::invalid_argument(
                    "verified vision mapping requires units deg/rad, distinct "
                    "x/y axes and optional valid video_mode");
            return c;
        }
        bog::runtime::Json json() const {
            return {{"bind_address", "127.0.0.1"},
                    {"port", port},
                    {"expected_rate_hz", expected_rate_hz},
                    {"mapping_verified", mapping_verified},
                    {"units", units},
                    {"alpha_source", alpha_source},
                    {"beta_source", beta_source},
                    {"alpha_sign", alpha_sign},
                    {"beta_sign", beta_sign},
                    {"video_mode", video_mode}};
        }
    };
    // frame 保留协议数据，reason 记录处理结论。observation 为空时，上层只记诊断。
    struct VisionResult {
        VisionFrame frame;
        std::string reason;
        bool new_frame = false;
        std::optional<bog::Observation> observation;
    };
    class VisionAdapter {
        VisionConfig config_;
        std::string run_id_;
        uint64_t epoch_ = 0;
        std::optional<VisionFrame> last_;
        std::optional<uint8_t> mode_;

      public:
        explicit VisionAdapter(VisionConfig config, std::string run)
            : config_(std::move(config)), run_id_(std::move(run)) {}
        // 清除帧号和视频模式连续性，并增加 epoch，让观测使用新的时间连续段。
        void reset() {
            last_.reset();
            mode_.reset();
            ++epoch_;
        }
        VisionResult ingest(const uint8_t *data, size_t size,
                            bog::Time received) {
            VisionResult r;
            r.frame = VisionFrame::decode(data, size);
            auto &f = r.frame;
            auto reject = [&](const char *why) {
                r.reason = why;
                return r;
            };
            if (!f.valid)
                return reject(f.error.c_str());
            // bit1 表示唯一的采集时刻有效，bit2 标注该时刻是否近似。
            // 先检查时间是否能用，再比较帧号、时间顺序和样本年龄。
            if (!(f.flags & 2))
                return reject("capture_time_invalid");
            const uint64_t limit =
                uint64_t(std::numeric_limits<bog::Time>::max());
            if (f.capture_ns > limit || ((f.flags & 8) && f.result_ns > limit))
                return reject("timestamp_overflow");
            if (received < 0 || f.capture_ns > uint64_t(received))
                return reject("future_capture");
            if ((f.flags & 8) && (f.result_ns < f.capture_ns ||
                                  f.result_ns > uint64_t(received)))
                return reject("result_time_order");
            if (last_) {
                // 用无符号差值允许帧号从最大值回绕到 0。差值为 0 代表同帧，跨度过半则视为倒序或重启。
                uint32_t delta = f.frame_id - last_->frame_id;
                const bool restarted = (delta == 0 || delta >= 0x80000000u) &&
                    f.capture_ns > last_->capture_ns &&
                    f.capture_ns - last_->capture_ns > uint64_t(bog::age) &&
                    uint64_t(received) - f.capture_ns <= uint64_t(bog::age) &&
                    config_.mapping_verified &&
                    (config_.video_mode < 0 || f.mode == config_.video_mode);
                if (restarted) {
                    reset();
                } else if (!delta) {
                    return reject(f.raw == last_->raw ? "duplicate"
                                                      : "same_frame_conflict");
                } else if (delta >= 0x80000000u)
                    return reject("out_of_order_or_restart");
                else if (f.capture_ns <= last_->capture_ns)
                    return reject("nonadvancing_capture");
            }
            // 先记住通过顺序检查的新帧，再检查是否过期、映射是否已确认。
            last_ = f;
            r.new_frame = true;
            if (uint64_t(received) - f.capture_ns > uint64_t(bog::age))
                return reject("capture_expired");
            if (!config_.mapping_verified)
                return reject("mapping_unverified");
            if (config_.video_mode >= 0 && f.mode != config_.video_mode)
                return reject("video_mode_mismatch");
            if (!mode_)
                mode_ = f.mode;
            if (f.mode != *mode_)
                return reject("video_mode_changed");
            // 统一转换到共享核心使用的弧度。明确失视也会生成 observation，但不作为有效角度参与估计。
            const double scale =
                config_.units == "deg" ? std::acos(-1.) / 180. : 1.;
            const double x = f.x_raw / 100., y = f.y_raw / 100.;
            double alpha = (config_.alpha_source == "x" ? x : y) *
                           config_.alpha_sign * scale;
            double beta = (config_.beta_source == "x" ? x : y) *
                          config_.beta_sign * scale;
            r.observation = bog::Observation{
                bog::Time(f.capture_ns),
                alpha,
                beta,
                f.target(),
                run_id_,
                epoch_,
                f.target() ? std::optional<int>{} : std::optional<int>{3},
                f.target() ? "vendor_valid" : "vendor_target_lost",
                received};
            r.reason = f.target() ? "accepted" : "target_lost";
            return r;
        }
    };
} // namespace onboard
