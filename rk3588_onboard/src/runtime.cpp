// 统一可执行文件的入口。先读文件下部 main() 的子命令分发，再回来看对应函数。
// inspect、time-inspect 和 replay 读取日志或事件。run、mavlink、vision、control 分别进入在线诊断或控制。

#include "bearing_only_guidance_core/runtime/event_runner.hpp"
#include "rk3588_onboard/communication.h"
#include "rk3588_onboard/control_runtime.hpp"
#include "rk3588_onboard/mavlink.hpp"
#include "rk3588_onboard/time_match.hpp"
#include <algorithm>
#include <charconv>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string_view>

using bog::runtime::Json;

static constexpr char inspect_usage[] = "inspect <rx.bin|->";
static constexpr char time_inspect_usage[] =
    "time-inspect <timing.jsonl|-> [--sample-ns N --now-ns N] [--assert]";

static bool input_path(const char *arg) {
    return arg[0] != '\0' && (arg[0] != '-' || arg[1] == '\0');
}

// 用 from_chars 解析十进制整数并检查整段输入，避免把带尾随字符的时间值当成有效。
static bool parse_time(const char *arg, bog::Time &value) {
    auto end = arg + std::strlen(arg);
    auto result = std::from_chars(arg, end, value);
    return *arg != '-' && result.ec == std::errc{} && result.ptr == end;
}

// 返回要读的输入流；“-”使用 stdin，其余路径由调用方传入的 ifstream 持有。
static std::istream &offline_input(const char *path, std::ifstream &file) {
    if (std::string_view(path) == "-")
        return std::cin;
    file.open(path, std::ios::binary);
    if (!file)
        throw std::runtime_error(std::string("cannot open ") + path);
    return file;
}

static void check_read(const std::istream &input, const char *path) {
    if (input.bad() || !input.eof())
        throw std::runtime_error(std::string("read failed: ") + path);
}

// 逐字节扫描记录的 MAVLink 数据并汇总消息。它与在线通信共用协议解析器。
static int inspect(int argc, char **argv) {
    if (argc != 3 || !input_path(argv[2])) {
        std::cerr << inspect_usage << '\n';
        return 2;
    }

    std::ifstream file;
    auto &input = offline_input(argv[2], file);
    onboard::Receiver receiver;
    std::uint64_t count = 0;
    char byte;
    // 原始帧文件没有接收时刻。0 只用于解析器的元数据占位。
    while (input.get(byte))
        if (receiver.byte(static_cast<std::uint8_t>(byte), 0))
            ++count;
    check_read(input, argv[2]);

    std::cout << Json({{"frames", count},
                       {"px4_system", receiver.system},
                       {"core_input_ready", false},
                       {"reason", "missing sample time validity reset and "
                                  "visual contracts"},
                       {"physical_control_tx", 0}})
                     .dump()
              << '\n';
    return count == 0 ? 1 : 0;
}

// 不指定查询时刻时按输入里的 observation 记录批量查询。指定时刻时重放单点历史窗口。
struct TimeInspectOptions {
    std::optional<bog::Time> sample_ns;
    std::optional<bog::Time> now_ns;
    bool assert_matches = false;
};

static bool parse_time_options(int argc, char **argv, TimeInspectOptions &options) {
    if (argc < 3 || !input_path(argv[2]))
        return false;
    for (int i = 3; i < argc; ++i) {
        std::string_view option = argv[i];
        if (option == "--assert" && !options.assert_matches) {
            options.assert_matches = true;
            continue;
        }
        auto *value = option == "--sample-ns" ? &options.sample_ns
                      : option == "--now-ns"  ? &options.now_ns
                                              : nullptr;
        bog::Time time;
        if (!value || value->has_value() || ++i == argc ||
            !parse_time(argv[i], time))
            return false;
        *value = time;
    }
    return options.sample_ns.has_value() == options.now_ns.has_value();
}

// 接受能在核心时间类型中精确表示的 JSON 整数，便于离线重放保留纳秒精度。
static bog::Time record_time(const Json &value) {
    if (!value.is_number_integer() ||
        (value.is_number_unsigned() &&
         value.get<std::uint64_t>() >
             std::uint64_t(std::numeric_limits<bog::Time>::max())))
        throw std::runtime_error("invalid timing timestamp");
    return value.get<bog::Time>();
}

// 检查被时间窗口排除的行也符合 TimeMatcher 消费的记录格式。
// 检查每类时间记录至少包含匹配器需要的字段，再交给 TimeMatcher。
static void validate_timing_record(const Json &record, const std::string &type) {
    const auto &epoch = record.at("epoch");
    if (!epoch.is_number_integer() ||
        (!epoch.is_number_unsigned() && epoch.get<std::int64_t>() < 0))
        throw std::runtime_error("invalid timing epoch");
    bool sync_valid = record.at("sync_valid").get<bool>();
    if (type == "sync") {
        if (sync_valid)
            (void)record.value("accepted", false);
        return;
    }
    if (!sync_valid)
        return;
    const auto reason = record.at("reason").get<std::string>();
    if (reason != "ready" || record.at("sample_ns").is_null())
        return;

    (void)record_time(record.at("sample_ns"));
    for (auto [field, size] : {std::pair{"q", 4u}, std::pair{"velocity", 3u}}) {
        const auto &array = record.at(field);
        if (!array.is_array() || array.size() != size ||
            !std::all_of(array.begin(), array.end(),
                         [](const Json &v) { return v.is_number(); }))
            throw std::runtime_error(std::string("invalid timing ") + field);
    }
}

static int time_inspect(int argc, char **argv) {
    TimeInspectOptions options;
    if (!parse_time_options(argc, argv, options)) {
        std::cerr << time_inspect_usage << '\n';
        return 2;
    }

    std::ifstream file;
    auto &input = offline_input(argv[2], file);
    onboard::TimeMatcher matcher;
    std::uint64_t records = 0, queries = 0, matched = 0, skipped = 0;
    auto query = [&](bog::Time sample, bog::Time now) {
        auto result = matcher.match(sample, now);
        ++queries;
        if (result.at("matched").get<bool>())
            ++matched;
        std::cout << result.dump() << '\n';
    };

    // 批量模式沿用文件行序。单点模式先收集历史窗口，再按接收时间重放。
    std::vector<std::pair<bog::Time, Json>> history;
    std::string line;
    while (std::getline(input, line)) {
        if (input.eof())
            throw std::runtime_error("truncated timing record");
        if (line.size() > 65536)
            throw std::runtime_error("timing record too large");
        if (line.empty())
            continue;
        auto record = Json::parse(line);
        auto type = record.at("type").get<std::string>();
        if (type == "observation") {
            if (!options.now_ns)
                query(record_time(record.at("sample_ns")),
                      record_time(record.at("now_ns")));
            continue;
        }
        if (type != "sync" && type != "odometry")
            throw std::runtime_error("unknown timing record type: " + type);
        if (options.now_ns &&
            (!record.contains("received_ns") || record.at("received_ns").is_null())) {
            ++skipped;
            continue;
        }
        auto received = record_time(record.at("received_ns"));
        if (received < 0)
            throw std::runtime_error("invalid received_ns");
        validate_timing_record(record, type);
        if (!options.now_ns) {
            matcher.ingest(record);
            ++records;
        } else if (received <= *options.now_ns) {
            history.emplace_back(received, std::move(record));
        }
    }
    check_read(input, argv[2]);

    // 把可见历史按接收时间稳定排序，确保同一接收时刻仍按日志原顺序处理。
    if (options.now_ns) {
        std::stable_sort(history.begin(), history.end(),
                         [](const auto &a, const auto &b) { return a.first < b.first; });
        for (const auto &entry : history)
            matcher.ingest(entry.second);
        records = history.size();
        query(*options.sample_ns, *options.now_ns);
    }
    std::cout << Json({{"type", "summary"},
                       {"records", records},
                       {"physical_control_tx", 0},
                       {"queries", queries},
                       {"matched", matched},
                       {"unmatched", queries - matched},
                       {"skipped_missing_received_ns", skipped}})
                     .dump()
              << '\n';
    return options.assert_matches && (queries == 0 || queries != matched) ? 1 : 0;
}

// run 的在线回调将同步记录和里程计转换为 TimeMatcher 输入，并节流输出诊断。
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
// 根据子命令进入在线控制、视觉诊断或离线工具。
int main(int argc, char **argv) {
    if (argc > 1 && (std::string(argv[1]) == "control" ||
                     std::string(argv[1]) == "vision")) {
        try {
            // control 通过参数指定串口设备，实机用物理串口，SITL 用 PTY。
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
                     "baud session [time options] | replay config | "
                  << inspect_usage << " | " << time_inspect_usage << "\n"
                     "control opens the serial port, but sending control "
                     "setpoints needs --enable-control-tx;"
                     " arming and Offboard stay manual.\n"
                     "Time options: --odometry-hz=100 "
                     "--strict-timesync-address\n"
                     "TIMESYNC target-address check defaults OFF; "
                     "--legacy-timesync is a compatibility alias.\n";
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "mavlink")
        return onboard_mavlink_main(argc - 1, argv + 1);
    // run 注册临时诊断回调，复用 time-telemetry 收包。通信返回后清除指向栈对象的回调上下文。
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
    if (argc < 2) {
        std::cerr << "usage: onboard_runtime <command> (see --help)\n";
        return 2;
    }
    try {
        std::string_view mode = argv[1];
        if (mode == "inspect")
            return inspect(argc, argv);
        if (mode == "time-inspect")
            return time_inspect(argc, argv);
        // 一、离线回放：事件解析、LOS 估计与跟踪控制状态机均复用核心 event_runner。
        if (mode == "replay") {
            if (argc < 3) {
                std::cerr << "replay resolved.json\n";
                return 2;
            }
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
        std::cerr << "unknown mode: " << mode << " (see --help)\n";
        return 2;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
