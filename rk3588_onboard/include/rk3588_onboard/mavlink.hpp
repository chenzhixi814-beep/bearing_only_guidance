// 板端 C++ 数据类型、MAVLink 接收缓存与控制编码。
// 此文件不打开串口；Receiver 只解析，ControlCodec 只生成字节。
#pragma once
#include "parser.h"
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
namespace onboard {
    // 本机单调时间，ns；采样、接收、计算时刻必须区分，不能直接混用。
    using Time = std::int64_t;
    // 帧的通信元数据；收到一帧不等于其中的观测已具备核心所需契约。
    // 来源：Receiver::byte 根据解码后的 MAVLink 帧头和调用方传入的 now 构造。
    struct Metadata {
        // 串口路径中应由接收方提供；文件模式中仅为读取时间。
        // 具体来源：Receiver::byte(b, now) 的 now；不是飞控报文字段。
        Time received_ns = 0;
        // 原始 time_boot_ms（ms），不是已同步的采样时间；没有该字段时为空。
        // 当前只从 ATTITUDE_QUATERNION(31) 或 LOCAL_POSITION_NED(32) 的 time_boot_ms 填入。
        std::optional<std::uint64_t> producer_ms;
        // 发送源 system/component、包序号及协议版本；包序号不是视觉生产帧号。
        // 对应帧头 m.sysid / m.compid / m.seq；version 根据 m.magic 判为 MAVLink 1 或 2。
        std::uint8_t system = 0, component = 0, sequence = 0, version = 0;
    };
    // 姿态观测：wxyz 为 Hamilton FRD→NED 四元数，rates 为机体系角速度 rad/s。
    // sample_ns 与 reset_counter 当前不能从基础姿态消息中直接取得，须另行核实。
    // 来源：已识别 PX4 的 ATTITUDE_QUATERNION（消息 ID 31），由 Receiver::byte 解码填充。
    // 这是飞控报告的姿态状态，不是板端制导算法计算出的目标姿态。
    struct Attitude {
        Metadata meta;
        // 飞控消息 q1 / q2 / q3 / q4，按 w / x / y / z 原样保存。
        std::array<double, 4> wxyz{};
        // 飞控消息 rollspeed / pitchspeed / yawspeed，按 x / y / z 保存。
        std::array<double, 3> rates{};
        // ID 31 没有可直接使用的核实采样时间；当前留空，不能用 meta.received_ns 代替。
        std::optional<Time> sample_ns;
        // ID 31 未提供姿态重置计数；当前 Receiver 留空，需经核实的外部状态适配补齐。
        std::optional<unsigned> reset_counter;
    };
    // 局部位置/速度：NED 坐标，单位 m 与 m/s，位置参考 PX4 局部估计器原点。
    // 有效性与重置计数不是数值有限性或 SYS_STATUS 健康位图，未知时保持为空。
    // 来源：已识别 PX4 的 LOCAL_POSITION_NED（消息 ID 32），由 Receiver::byte 解码填充。
    // 数据是飞控估计的位置/速度，不是视觉目标位置，也不是制导位置设定值。
    struct LocalState {
        Metadata meta;
        // 分别来自飞控消息 x / y / z 和 vx / vy / vz。
        std::array<double, 3> position{}, velocity{};
        // ID 32 的 time_boot_ms 未在此核实为采样时刻；当前留空，需外部时间适配补齐。
        std::optional<Time> sample_ns;
        // ID 32 不提供这两个有效标志；当前留空，尚无已接入的补齐来源。
        std::optional<bool> position_valid, velocity_valid;
        // 计数顺序为 xy、z、vxy、vz、heading，用于识别估计器状态跳变。
        // ID 32 不提供这些计数；须由后续经核实的 PX4 状态接口提供，当前留空。
        std::optional<std::array<unsigned, 5>> resets;
    };
    // unknown 尚不能判断，valid 明确有效，lost 明确失视。
    enum class VisualStatus { unknown, valid, lost };
    // 视觉侧待接入的数据契约：角度单位 rad、位于核心相机坐标系。
    // 默认状态 unknown，不会因为 alpha/beta 默认是 0 就被当成有效目标。
    // 预期来源：视觉生产端 + 板端视觉适配模块；当前 Receiver 不构造此结构体。
    // 厂家 UDP 尚未接入这里；现阶段测试也可直接构造，但不代表真实视觉已接通。
    struct Observation {
        // run_id 区分生产运行，epoch 区分连续性段；reason 保留状态原因。
        // 来源应为生产端或有明确规则的视觉适配器；现有厂家帧没有完整的对应契约。
        std::string run_id, reason;
        // 来源应为生产端/适配器确认的连续性段；默认 0 不是已核实的连续性证据。
        std::uint64_t epoch = 0;
        // 可选的生产帧号，不能由接收包计数冒充。
        // 来源应为视觉生产端；现有厂家协议尚未确认可靠帧号。
        std::optional<std::uint64_t> frame_id;
        // 来源应为视觉曝光/采样时间，经核实的时钟映射转换；当前厂家契约尚未补齐。
        std::optional<Time> sample_ns;
        // 接收时刻与曝光/采样时刻分别保存；sample_ns 必须转换到主机单调域。
        // 来源应为视觉接收回调读取的本机单调时钟；当前尚未接入该回调。
        Time receive_ns = 0;
        // 来源应为视觉结果经单位、轴向、安装关系转换后的角度。
        // 厂家 errx/erry 不能直接照填：其物理单位与参考关系尚待确认。
        double alpha = 0, beta = 0;
        // 来源应为生产端明确的有效/失视状态，经视觉适配器映射；不是 UDP 校验结果。
        VisualStatus status = VisualStatus::unknown;
        // Angles are radians in the core camera frame; sample_ns must be host
        // monotonic.
    };
    // 来源：PX4 ODOMETRY(331)；time_usec 是否为 timestamp_sample 需核实具体固件。
    // 时间转换与可匹配性由 odometry.h / time_match.hpp 管理，不默认填入核心输入。
    struct Odometry { Metadata meta; mavlink_odometry_t value{}; };
    // 逐字节解析并保存最新消息；实例各自拥有独立解析状态。
    // 缓存不自动过期或喂给核心，调用方必须另行核对每类观测的时效与有效性。
    class Receiver {
        onboard_parser parser_{};

      public:
        // 首次识别的 PX4 system ID；0 表示尚未识别，实例不会自动切换到其他飞机。
        unsigned system = 0;
        // 来自匹配 PX4 HEARTBEAT(0) 时传入的 now；是接收/读取时间，不是报文采样时间。
        Time heartbeat_ns = -1;
        // 来自 HEARTBEAT(0).base_mode 的 SAFETY_ARMED 位。
        bool armed = false;
        // 以下模式和状态值来自 HEARTBEAT(0) 的同名字段，保留原始值。
        std::uint32_t custom_mode = 0;
        std::uint8_t base_mode = 0, system_status = 0;
        // health 顺序为 present/enabled/health；landed_vtol 为落地/VTOL 原始枚举。
        // 来源：SYS_STATUS(1).onboard_control_sensors_present/enabled/health。
        std::optional<std::array<std::uint32_t, 3>> health;
        // 来源：EXTENDED_SYS_STATE(245).landed_state / vtol_state。
        std::optional<std::array<std::uint8_t, 2>> landed_vtol;
        // 分别缓存消息 31 和 32 的最近一次解码结果；字段来源见上方结构体。
        std::optional<Attitude> attitude;
        std::optional<LocalState> local;
        std::optional<Odometry> odometry;
        // 这里只判断 PX4 心跳是否在 3 秒内，不保证姿态、位置或视觉也新鲜。
        bool fresh(Time now) const {
            return heartbeat_ns >= 0 && now >= heartbeat_ns &&
                   now - heartbeat_ns < 3000000000LL;
        }
        // 输入一个字节及其接收/读取时刻；未组成有效帧时返回空。
        // 完整帧均可返回给调用方，但只有匹配 PX4 来源的消息才更新飞控缓存。
        std::optional<mavlink_message_t> byte(std::uint8_t b, Time now) {
            mavlink_message_t m{};
            if (!onboard_parse(&parser_, b, &m))
                return {};
            if (m.msgid == 0) {
                mavlink_heartbeat_t h{};
                mavlink_msg_heartbeat_decode(&m, &h);
                // 只用 PX4 autopilot、compid=1 的心跳建立身份；转发的 GCS 心跳不作为飞控。
                if (h.autopilot == MAV_AUTOPILOT_PX4 && m.compid == 1) {
                    if (!system)
                        system = m.sysid;
                    if (system == m.sysid) {
                        heartbeat_ns = now;
                        armed = h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED;
                        custom_mode = h.custom_mode;
                        base_mode = h.base_mode;
                        system_status = h.system_status;
                    }
                }
            }
            // 保留原始来源与版本；producer_ms 在下方对应消息内单独填充。
            Metadata meta{now,
                          {},
                          static_cast<std::uint8_t>(m.sysid),
                          m.compid,
                          m.seq,
                          static_cast<std::uint8_t>(m.magic == 253 ? 2 : 1)};
            // 识别身份之后才更新该飞机 compid=1 的缓存，其他来源只返回原帧。
            if (system && m.sysid == system && m.compid == 1) {
                if(m.msgid==331){Odometry o;o.meta=meta;mavlink_msg_odometry_decode(&m,&o.value);odometry=o;}
                if (m.msgid == 1) {
                    mavlink_sys_status_t a{};
                    mavlink_msg_sys_status_decode(&m, &a);
                    health = std::array<std::uint32_t, 3>{
                        a.onboard_control_sensors_present,
                        a.onboard_control_sensors_enabled,
                        a.onboard_control_sensors_health};
                }
                if (m.msgid == 245) {
                    mavlink_extended_sys_state_t a{};
                    mavlink_msg_extended_sys_state_decode(&m, &a);
                    landed_vtol = std::array<std::uint8_t, 2>{a.landed_state,
                                                              a.vtol_state};
                }
                // 31：姿态四元数。末尾两个空 optional 保留采样时间与重置计数未知。
                if (m.msgid == 31) {
                    mavlink_attitude_quaternion_t a{};
                    mavlink_msg_attitude_quaternion_decode(&m, &a);
                    meta.producer_ms = a.time_boot_ms;
                    attitude = Attitude{meta,
                                        {a.q1, a.q2, a.q3, a.q4},
                                        {a.rollspeed, a.pitchspeed, a.yawspeed},
                                        {},
                                        {}};
                }
                // 32：局部位置速度。不从有限数值推导有效性，也不补造采样时间和重置计数。
                if (m.msgid == 32) {
                    mavlink_local_position_ned_t a{};
                    mavlink_msg_local_position_ned_decode(&m, &a);
                    meta.producer_ms = a.time_boot_ms;
                    local = LocalState{
                        meta, {a.x, a.y, a.z}, {a.vx, a.vy, a.vz}, {}, {}, {},
                        {}};
                }
            }
            return m;
        }
    };
    // 把已编码 MAVLink 消息序列化为线上的字节帧；此函数不执行任何发送。
    inline std::vector<std::uint8_t> packet(const mavlink_message_t &m) {
        std::vector<std::uint8_t> b(MAVLINK_MAX_PACKET_LEN);
        b.resize(mavlink_msg_to_send_buffer(b.data(), &m));
        return b;
    }
    // 控制消息编码器：输入检查通过后返回字节数组，供回放验证或未来传输层使用。
    // 与上述接收状态不同：输入来自调用方，输出为待发送的设定值消息。
    // 当前 runtime.cpp 的 replay 回调使用核心 ControlOutput 的姿态/推力或位置/航向调用它。
    struct ControlCodec {
        // 目标飞控身份；当前编码同时使用相同 system 作为发送源、191 作为板端 component。
        std::uint8_t system, component;
        // 身份由构造参数提供，不会自动读取 Receiver；replay 当前显式使用 system=1。
        explicit ControlCodec(unsigned s, unsigned c = 1)
            : system(s), component(c) {
            if (s < 1 || s > 255 || c < 1 || c > 255)
                throw std::invalid_argument("target identity");
        }
        // now 与 until 使用同一 ns 时间域；编码当下必须尚未过期。
        // 这里只在编码时检查，无法保证未来排队或发送后仍在有效期内。
        static void deadline(Time now, Time until) {
            if (now < 0 || now >= until)
                throw std::invalid_argument("expired control");
        }
        // 姿态目标：q 为 wxyz，thrust 为四旋翼归一化正推力 [0,1]。
        // 拒绝异常值而非自动归一化或裁剪，避免掩盖上层计算问题。
        std::vector<std::uint8_t> attitude(Time now, Time until,
                                           const std::array<double, 4> &q,
                                           double thrust) const {
            deadline(now, until);
            double n = 0;
            float f[4];
            for (unsigned i = 0; i < 4; i++) {
                if (!std::isfinite(q[i]))
                    throw std::invalid_argument("quaternion");
                n += q[i] * q[i];
                f[i] = q[i];
            }
            if (std::abs(n - 1) > 0.001 || !std::isfinite(thrust) ||
                thrust < 0 || thrust > 1)
                throw std::invalid_argument("attitude/thrust range");
            // mask=7 忽略三个机体系角速度目标，保留姿态和标量推力。
            // ns 转为消息 time_boot_ms 的 ms 字段；最终为协议的 uint32 时间表示。
            float body[3] = {0, 0, 0};
            mavlink_message_t m{};
            mavlink_msg_set_attitude_target_pack(system, 191, &m, now / 1000000,
                                                 system, component, 7, f, 0, 0,
                                                 0, thrust, body);
            return packet(m);
        }
        // 位置目标：p 为 NED 米，yaw 为 NED 航向 rad；先检查 double 转 float 不溢出。
        std::vector<std::uint8_t> position(Time now, Time until,
                                           const std::array<double, 3> &p,
                                           double yaw) const {
            deadline(now, until);
            for (auto v : p)
                if (!std::isfinite(v) ||
                    std::abs(v) > std::numeric_limits<float>::max())
                    throw std::invalid_argument("position");
            if (!std::isfinite(yaw) ||
                std::abs(yaw) > std::numeric_limits<float>::max())
                throw std::invalid_argument("yaw");
            mavlink_message_t m{};
            // mask=2552：采用 x/y/z 与 yaw，忽略速度、加速度及 yaw_rate。
            // 参考系为 LOCAL_NED；被忽略字段填写 0，不表示要求这些量实际为 0。
            mavlink_msg_set_position_target_local_ned_pack(
                system, 191, &m, now / 1000000, system, component,
                MAV_FRAME_LOCAL_NED, 2552, p[0], p[1], p[2], 0, 0, 0, 0, 0, 0,
                yaw, 0);
            return packet(m);
        }
    };
} // namespace onboard
