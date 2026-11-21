// 板载运行入口（不依赖 ROS）：
//   replay  resolved.json < events.jsonl  离线运行核心，并记录测试控制消息。
//   inspect resolved.json < rx.bin       统计原始 MAVLink 文件中的有效帧。
//   preview resolved.json rx.bin         跟随探针日志，持续输出未就绪诊断。
// resolved.json 是从现有配置导出的完整快照；当前仿真参数不代表实机标定。
// mavlink/run打开串口；没有向飞控发送控制设定值的传输接口。

#include "bearing_only_guidance_core/runtime/event_runner.hpp"
#include "rk3588_onboard/clock.h"
#include "rk3588_onboard/communication.h"
#include "rk3588_onboard/control_runtime.hpp"
#include "rk3588_onboard/mavlink.hpp"
#include "rk3588_onboard/time_match.hpp"
#include <chrono>
#include <csignal>
#include <iomanip>
#include <thread>
// 信号处理器只修改退出标志，主循环随后自行结束；不在处理器内执行 I/O。
static volatile std::sig_atomic_t running = 1;
static void stop(int) { running = 0; }
// 统一退出码：参数数量不足为 2；下方捕获的异常为 1；正常结束为 0。
static int live_event(const onboard_timesync *sync, const onboard_odometry *o,
                      int64_t received, int accepted, const char *reason,
                      void *context) {
    try {
        auto &matcher = *static_cast<onboard::TimeMatcher *>(context);
        bog::runtime::Json j = {
            {"type", o ? "odometry" : "sync"},
            {"epoch", sync->epoch},
            {"received_ns", received},
            {"sync_valid", bool(onboard_sync_valid(sync, received))}};
        if (o) {
            j["reason"] = reason;
            j["sample_ns"] = o->mapped ? bog::runtime::Json(o->sample_ns)
                                       : bog::runtime::Json(nullptr);
            j["q"] = {o->value.q[0], o->value.q[1], o->value.q[2],
                      o->value.q[3]};
            j["velocity"] = {o->value.vx, o->value.vy, o->value.vz};
        } else
            j["accepted"] = bool(accepted);
        matcher.ingest(j);
        static int64_t report = 0;
        if (received - report >= 1000000000LL) {
            auto r = matcher.match(received, received);
            r["type"] = "live_diagnostic";
            r["seeker_connected"] = false;
            r["control_connected"] = false;
            std::cout << r.dump() << std::endl;
            report = received;
        }
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "live event failed: " << e.what() << std::endl;
        return 1;
    }
}
// replay 直接返回共享回放器的退出码，由回放器报告事件错误。
int main(int argc, char **argv) {
    if (argc > 1 && (std::string(argv[1]) == "control" ||
                     std::string(argv[1]) == "vision")) {
        try {
            return std::string(argv[1]) == "vision"
                       ? onboard::vision_main(argc, argv)
                       : onboard::control_main(argc, argv);
        } catch (const std::exception &e) {
            std::cerr << e.what() << std::endl;
            return 2;
        }
    }
    if (argc > 1 && std::string(argv[1]) == "--help") {
        std::cout << "vision seconds session [--vision-config file] | control "
                     "config device seconds baud session [--enable-control-tx] "
                     "[--vision-config file] [time options] | control --help | "
                     "mavlink <original probe arguments> | run device seconds "
                     "baud session [time options] | replay config | inspect "
                     "config | preview config rx.bin | time-inspect - | "
                     "time-preview timing.jsonl\n"
                     "control opens the serial port, but sending control "
                     "setpoints needs --enable-control-tx and --sample-verified;"
                     " arming and Offboard stay manual.\n"
                     "Time options: --sample-verified --odometry-hz=100 "
                     "--strict-timesync-address\n"
                     "TIMESYNC target-address check defaults OFF; "
                     "--legacy-timesync is a compatibility alias.\n";
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "mavlink")
        return onboard_mavlink_main(argc - 1, argv + 1);
    if (argc > 1 && std::string(argv[1]) == "run") {
        onboard::TimeMatcher matcher;
        onboard_sink = live_event;
        onboard_sink_context = &matcher;
        std::vector<char *> args;
        args.push_back(argv[0]);
        char mode[] = "time-telemetry";
        args.push_back(mode);
        for (int i = 2; i < argc; i++)
            args.push_back(argv[i]);
        args.push_back(nullptr);
        int result = onboard_mavlink_main(static_cast<int>(args.size() - 1),
                                          args.data());
        onboard_sink = nullptr;
        onboard_sink_context = nullptr;
        return result;
    }
    if (argc < 3) {
        std::cerr << "usage: onboard_runtime replay|inspect resolved.json; "
                     "preview resolved.json rx.bin; time-inspect -; "
                     "time-preview timing.jsonl\n"
                     "Time options: --sample-verified --odometry-hz=100 "
                     "--strict-timesync-address\n"
                     "TIMESYNC target-address check defaults OFF; "
                     "--legacy-timesync is a compatibility alias.\n";
        return 2;
    }
    try {
        std::string mode = argv[1];
        // 时间链路离线诊断：输入 timing.jsonl；可追加 type=observation
        // 的合成匹配请求。 跟随模式只消费完整 JSON 行，避免读到尚未写完的记录。
        if (mode == "time-inspect" || mode == "time-preview") {
            // 这里不打开串口或重算TIMESYNC，只消费探针已记录的接收时间、动态映射及质量状态。
            onboard::TimeMatcher matcher;
            std::uint64_t records = 0;
            std::string pending;
            std::ifstream file;
            std::istream *input = &std::cin;
            if (mode == "time-preview") {
                file.open(argv[2]);
                if (!file)
                    throw std::runtime_error("cannot open timing log");
                input = &file;
                std::signal(SIGINT, stop);
                std::signal(SIGTERM, stop);
            }
            auto process = [&](const std::string &line) {
                if (line.empty())
                    return;
                auto j = bog::runtime::Json::parse(line);
                // 合成或未来视觉的观测请求触发一次时间匹配；其他sync/odometry记录只更新缓存。
                // 这条路径没有调用LosEstimator或Guidance，不等于已经接通完整跟踪控制核心。
                if (j.at("type") == "observation")
                    std::cout << matcher
                                     .match(j.at("sample_ns").get<bog::Time>(),
                                            j.at("now_ns").get<bog::Time>())
                                     .dump()
                              << std::endl;
                else {
                    matcher.ingest(j);
                    records++;
                }
            };
            onboard::Time report = 0;
            std::streamoff offset = 0;
            while (running) {
                char b;
                while (input->get(b)) {
                    offset++;
                    if (b == '\n') {
                        process(pending);
                        pending.clear();
                    } else
                        pending += b;
                    if (pending.size() > 65536)
                        throw std::runtime_error("timing record too large");
                }
                if (mode == "time-inspect") {
                    if (!pending.empty())
                        throw std::runtime_error("truncated timing record");
                    break;
                }
                if (input->bad())
                    throw std::runtime_error("timing read failed");
                // 清除EOF并回到已消费字节位置，下一轮继续跟随新增记录；半行JSON保存在pending中。
                input->clear();
                file.seekg(offset);
                auto now = onboard_now_ns();
                // 预览每秒以当前时刻查询，常因尚无右侧样本而等待；这不是在伪造真实相机曝光数据。
                if (now - report >= 1000000000LL) {
                    auto r = matcher.match(now, now);
                    r["type"] = "time_preview";
                    r["records"] = records;
                    std::cout << r.dump() << std::endl;
                    report = now;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            if (mode == "time-inspect")
                std::cout << bog::runtime::Json({{"type", "summary"},
                                                 {"records", records},
                                                 {"physical_control_tx", 0}})
                                 .dump()
                          << std::endl;
            return 0;
        }
        // 一、离线回放：事件解析、LOS 估计与跟踪控制状态机均复用核心 event_runner。
        if (mode == "replay") {
            // 测试目标 system=1，component 使用编码器默认值
            // 1；不是在线发现的身份。
            onboard::ControlCodec codec(1);
            // 去掉 mode 参数后，回放器将 argv[1] 视为配置路径。
            // stdin 读事件，stdout 保持原核心 JSONL，stderr
            // 单独记录编码测试结果。 lambda 是每次核心 tick
            // 后的观察回调，捕获上面的 codec 供编码使用。
            return bog::runtime::run_events(
                argc - 1, argv + 1, std::cin, std::cout, std::cerr,
                [&](const bog::ControlOutput &o) {
                    // send 表示核心本次希望发布；这里只编码，不进行物理发送。
                    if (!o.send)
                        return;
                    // stamp 和有效期均为 ns，沿用事件时间域；100000000 ns = 100
                    // ms。
                    // 这里以事件时刻检查编码有效期，不是对真实链路延迟的验收。
                    // 姿态接口使用 Hamilton wxyz
                    // 四元数及归一化推力；位置接口使用 NED m/rad。
                    std::vector<std::uint8_t> b;
                    if (o.interface == bog::Interface::attitude && o.attitude) {
                        auto &q = o.attitude->quaternion;
                        b = codec.attitude(o.stamp, o.stamp + 100000000,
                                           {q.w(), q.x(), q.y(), q.z()},
                                           o.attitude->thrust);
                    } else if (o.interface == bog::Interface::position)
                        b = codec.position(
                            o.stamp, o.stamp + 100000000,
                            {o.position.x(), o.position.y(), o.position.z()},
                            o.heading);
                    // 每个字节输出两位十六进制；最后切回十进制，避免影响后续时间戳。
                    // physical_control_tx 固定为
                    // 0，明确区分“编码成功”和“发给飞控”。
                    std::cerr << "{\"stamp\":" << o.stamp
                              << ",\"test_packet_hex\":\"";
                    for (auto v : b)
                        std::cerr << std::hex << std::setw(2)
                                  << std::setfill('0') << unsigned(v);
                    std::cerr << std::dec << "\",\"physical_control_tx\":0}\n";
                });
        }
        // 二、在线日志预览：串口仍由探针独占，本分支仅跟随它写出的 rx.bin。
        if (mode == "preview") {
            if (argc != 4)
                throw std::invalid_argument("preview resolved.json rx.bin");
            // false
            // 表示不启用测试参考模式。这里只创建跟踪控制实例，未创建视觉估计器。
            auto j = bog::runtime::read(argv[2]);
            bog::Guidance core(bog::runtime::config(j, false));
            std::ifstream raw(argv[3], std::ios::binary);
            if (!raw)
                throw std::runtime_error("cannot open raw stream");
            // Receiver 保存解析状态、PX4 身份和遥测缓存，不会自动向核心喂数据。
            // report 是上次显示时间（ns），offset 是已消费的文件字节数。
            onboard::Receiver rx;
            std::signal(SIGINT, stop);
            std::signal(SIGTERM, stop);
            onboard::Time report = 0;
            std::streamoff offset = 0;
            while (running) {
                // CLOCK_MONOTONIC 为本机单调时钟。now 是本轮文件读取时间，
                // 不是探针原始接收时间，更不是相机曝光或飞控采样时间。
                auto now = onboard_now_ns();
                // 消费当前可读字节；同一轮字节都带本轮 now，仅供读取活动诊断。
                // 到 EOF 后 clear 清除流状态，seekg
                // 回到已消费位置，下一轮才能继续读新增内容。
                char b;
                while (raw.get(b)) {
                    rx.byte(static_cast<std::uint8_t>(b), now);
                    offset++;
                }
                raw.clear();
                raw.seekg(offset);
                // 真实输入尚缺采样时间、重置、估计有效性和视觉契约，因此不调用核心输入接口。
                // 只推进核心 tick，保留 preview/不发送状态；rx.armed
                // 也仅用于下面的显示。
                auto out = core.tick(now);
                // 最多约每秒输出一次 JSON 诊断。reader_activity_fresh
                // 只检查最近读取的心跳，
                // 不能作为原始消息或传感器的新鲜度依据；core_input_ready
                // 当前明确固定为 false。
                if (now - report >= 1000000000LL) {
                    auto record = bog::runtime::output(out);
                    record["core_input_ready"] = false;
                    record["contract_reason"] =
                        "missing verified sample time, reset, estimator "
                        "validity and visual input";
                    record["physical_control_tx"] = 0;
                    record["timestamp_semantics"] =
                        "raw reader time, not original receive or sample time";
                    record["px4_system"] = rx.system;
                    record["reader_activity_fresh"] = rx.fresh(now);
                    record["armed"] = rx.armed;
                    std::cout << record.dump() << std::endl;
                    report = now;
                }
                // 每轮工作后休眠 20 ms，目标约 50
                // Hz；这不是严格定周期，实际还包含读取耗时。 核心 tick、1 Hz
                // 显示与遥测/视觉采样频率是不同概念。
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            return 0;
        }
        // 三、离线诊断：除上述两种模式外，仅接受 inspect。
        if (mode != "inspect")
            throw std::invalid_argument("unknown mode");
        // 读取并构造核心配置以检查配置合法性；此分支不运行跟踪控制 tick。
        auto j = bog::runtime::read(argv[2]);
        auto c = bog::runtime::config(j, false);
        bog::Guidance guidance(c);
        onboard::Receiver receiver;
        char b;
        std::uint64_t count = 0;
        // 每解析出一个 CRC 有效的完整帧就计数（包含非 PX4
        // 来源），不是按字节计数。 离线文件没有原始接收时刻，传 0
        // 占位，不用于时间同步或新鲜度判断。
        while (std::cin.get(b))
            if (receiver.byte(static_cast<std::uint8_t>(b), 0))
                count++;
        std::cout << "{\"frames\":" << count
                  << ",\"px4_system\":" << receiver.system
                  << ",\"core_input_ready\":false,\"reason\":\"missing sample "
                     "time validity reset and visual "
                     "contracts\",\"physical_control_tx\":0}\n";
        return 0;
        // 配置、文件打开、模式或编码等异常统一输出到 stderr，并返回失败。
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
