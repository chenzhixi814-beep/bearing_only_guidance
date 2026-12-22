// 视觉 UDP 的设备侧入口。监听本机回环端口，将每个数据报交给 vision.hpp，并生成原始数据与处理结果日志。
// 在线控制和独立视觉诊断共用这个类。

#pragma once
#include "clock.h"
#include "vision.hpp"
#include <arpa/inet.h>
#include <cerrno>
#include <sys/socket.h>
#include <unistd.h>

namespace onboard {
    // Independent socket, but drained on the serial owner's thread. No sharing
    // of UDP ports, and bounded work so a sender cannot starve the 50 Hz core
    // cycle.
    class VisionUdp {
        int fd_ = -1;
        VisionAdapter adapter_;
        const double expected_rate_hz_;
        uint64_t rx_ = 0, valid_ = 0, unique_ = 0, accepted_ = 0,
                 duplicates_ = 0;
        std::optional<bog::Time> first_, last_, last_valid_, last_capture_;

      public:
        VisionUdp(const VisionConfig &config, const std::string &run)
            : adapter_(config, run), expected_rate_hz_(config.expected_rate_hz) {
            // 设置非阻塞和执行其他程序时关闭描述符；构造成功后由本对象负责关闭套接字。
            fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
            if (fd_ < 0)
                throw std::runtime_error("vision socket: " +
                                         std::string(strerror(errno)));
            sockaddr_in local{};
            local.sin_family = AF_INET;
            local.sin_port = htons(uint16_t(config.port));
            local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
            if (bind(fd_, reinterpret_cast<sockaddr *>(&local),
                     sizeof(local))) {
                auto why = std::string(strerror(errno));
                close(fd_);
                fd_ = -1;
                throw std::runtime_error("vision exclusive bind 127.0.0.1:" +
                                         std::to_string(config.port) + ": " +
                                         why);
            }
        }
        ~VisionUdp() {
            if (fd_ >= 0)
                close(fd_);
        }
        VisionUdp(const VisionUdp &) = delete;
        VisionUdp &operator=(const VisionUdp &) = delete;
        int fd() const { return fd_; }
        void reset() { adapter_.reset(); }
        // 每次最多读 16 个包或使用约 2 ms，避免视觉数据占满串口事件循环。
        bool has_valid_frame() const { return last_valid_.has_value(); }
        bool valid_frame_fresh(bog::Time now) const {
            return last_valid_ && now - *last_valid_ < 1000000000LL;
        }
        template <class Handler> void drain(Handler handler, bool audit = true) {
            const auto start = onboard_now_ns();
            for (unsigned count = 0;
                 count < 16 && onboard_now_ns() - start < 2000000; ++count) {
                std::array<uint8_t, 2048> data{};
                sockaddr_in peer{};
                socklen_t length = sizeof(peer);
                // MSG_TRUNC 让返回值保留原数据报长度；记录原始十六进制时只遍历接收缓冲区已有的字节。
                ssize_t n = recvfrom(
                    fd_, data.data(), data.size(), MSG_DONTWAIT | MSG_TRUNC,
                    reinterpret_cast<sockaddr *>(&peer), &length);
                if (n < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK)
                        return;
                    if (errno == EINTR)
                        continue;
                    throw std::runtime_error("vision receive: " +
                                             std::string(strerror(errno)));
                }
                auto now = onboard_now_ns();
                ++rx_;
                if (!first_)
                    first_ = now;
                last_ = now;
                // 此处刚读取数据报，now 是本机接收时刻。采集和结果时刻仍从包内字段读取。
                auto result = adapter_.ingest(data.data(), size_t(n), now);
                if (result.frame.valid) {
                    ++valid_;
                    last_valid_ = now;
                }
                if (result.new_frame) {
                    ++unique_;
                    last_capture_ = bog::Time(result.frame.capture_ns);
                }
                if (result.observation)
                    ++accepted_;
                if (result.reason == "duplicate")
                    ++duplicates_;
                bog::runtime::Json j;
                if (!audit) {
                    handler(result, j);
                    continue;
                }
                auto &f = result.frame;
                char address[INET_ADDRSTRLEN]{};
                inet_ntop(AF_INET, &peer.sin_addr, address, sizeof(address));
                static const char hex[] = "0123456789abcdef";
                std::string raw;
                for (size_t i = 0; i < std::min(size_t(n), data.size()); ++i) {
                    raw += hex[data[i] >> 4];
                    raw += hex[data[i] & 15];
                }
                j = {
                    {"type", "vision_frame"},
                    {"received_ns", now},
                    {"source_ip", address},
                    {"source_port", ntohs(peer.sin_port)},
                    {"length", n},
                    {"raw_hex", raw},
                    {"raw_truncated", size_t(n) > data.size()},
                    {"protocol_valid", f.valid},
                    {"reason", result.reason},
                    {"new_frame", result.new_frame},
                    {"forwarded", false}};
                if (n == 32) {
                    j.update({{"version", f.version},
                              {"flags", f.flags},
                              {"video_mode", f.mode},
                              {"info1", f.info1},
                              {"info2", f.info2},
                              {"frame_id", f.frame_id},
                              {"x_raw", f.x_raw},
                              {"y_raw", f.y_raw},
                              {"x", f.x_raw / 100.},
                              {"y", f.y_raw / 100.},
                              {"capture_time_ns", f.capture_ns},
                              {"result_time_ns", f.result_ns},
                              {"target_valid", f.target()},
                              {"capture_approximate", f.approximate()}});
                    if (f.valid && (f.flags & 2) &&
                        f.capture_ns <= uint64_t(now))
                        j["capture_age_ns"] = uint64_t(now) - f.capture_ns;
                    if (f.valid && (f.flags & 0xa) == 0xa &&
                        f.result_ns >= f.capture_ns &&
                        f.result_ns <= uint64_t(now)) {
                        j["capture_to_result_ns"] = f.result_ns - f.capture_ns;
                        j["result_to_receive_ns"] = uint64_t(now) - f.result_ns;
                    }
                }
                // 在线调用方可在转发观测后更新 forwarded，再将同一条 JSON 写入会话日志。
                handler(result, j);
            }
        }
        // 按主机单调时间累计速率；接收包数、新帧数和可交给估计器的观测数分别统计。
        bog::runtime::Json summary(bog::Time now) const {
            double elapsed = first_ ? double(now - *first_) / 1e9 : 0;
            return {
                {"type", "vision_summary"},
                {"now_ns", now},
                {"datagrams", rx_},
                {"protocol_valid", valid_},
                {"new_frames", unique_},
                {"eligible_observations", accepted_},
                {"expected_rate_hz", expected_rate_hz_},
                {"eligible_observation_hz", elapsed > 0 ? double(accepted_) / elapsed : 0},
                {"duplicates", duplicates_},
                {"receive_hz", elapsed > 0 ? double(rx_) / elapsed : 0},
                {"new_frame_hz", elapsed > 0 ? double(unique_) / elapsed : 0},
                {"receive_age_ms",
                 last_ ? bog::runtime::Json(double(now - *last_) / 1e6)
                       : bog::runtime::Json(nullptr)},
                {"capture_age_ms",
                 last_capture_
                     ? bog::runtime::Json(double(now - *last_capture_) / 1e6)
                     : bog::runtime::Json(nullptr)}};
        }
    };
    inline VisionConfig read_vision_config(const std::string &path) {
        std::ifstream input(path);
        bog::runtime::Json j;
        if (!input || !(input >> j))
            throw std::invalid_argument("cannot read vision config: " + path);
        return VisionConfig::parse(j);
    }
} // namespace onboard
