#pragma once
/// @file mavlink_emulator.h
/// @brief Bidirectional MAVLink v2 SITL interface over UDP.
///
/// Outbound: Streams telemetry (HEARTBEAT, GLOBAL_POSITION_INT, ATTITUDE,
///   SYS_STATUS, VFR_HUD, GPS_RAW_INT) to a GCS or external autopilot.
/// Inbound:  Accepts commands (COMMAND_LONG for arm/disarm/takeoff/land,
///   SET_POSITION_TARGET_LOCAL_NED for position/velocity control) and
///   queues them for the sim loop to consume.
///
/// The emulator binds a UDP socket for both send and receive, enabling
/// external autopilots (PX4 SITL, ArduPilot SITL, custom) to close
/// the loop against the simulator's physics model.

#include "visualizer.h"  // TelemetryFrame

#include <arpa/inet.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <mutex>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

namespace mavlink {

// ── Coordinate conversion (same base as GPX/KML) ────────────────────────────
constexpr double kBaseLat =  37.7749;
constexpr double kBaseLon = -122.4194;
constexpr double kMetersPerDegreeLat = 110540.0;
constexpr double kMetersPerDegreeLon = 111320.0;

inline int32_t sim_to_lat_e7(double y) {
    return static_cast<int32_t>((kBaseLat + y / kMetersPerDegreeLat) * 1e7);
}
inline int32_t sim_to_lon_e7(double x) {
    return static_cast<int32_t>((kBaseLon + x / kMetersPerDegreeLon) * 1e7);
}
inline double lat_e7_to_sim_y(int32_t lat_e7) {
    return (static_cast<double>(lat_e7) / 1e7 - kBaseLat) * kMetersPerDegreeLat;
}
inline double lon_e7_to_sim_x(int32_t lon_e7) {
    return (static_cast<double>(lon_e7) / 1e7 - kBaseLon) * kMetersPerDegreeLon;
}

// ── CRC-16/MCRF4XX (MAVLink CRC) ────────────────────────────────────────────

inline uint16_t crc_accumulate(uint8_t data, uint16_t crc) {
    uint8_t tmp = data ^ static_cast<uint8_t>(crc & 0xFF);
    tmp ^= static_cast<uint8_t>(tmp << 4);
    crc = static_cast<uint16_t>(
        (static_cast<uint16_t>(crc) >> 8) ^
        (static_cast<uint16_t>(tmp) << 8) ^
        (static_cast<uint16_t>(tmp) << 3) ^
        (static_cast<uint16_t>(tmp) >> 4));
    return crc;
}

inline uint16_t crc_calculate(const uint8_t* buf, std::size_t len) {
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; ++i)
        crc = crc_accumulate(buf[i], crc);
    return crc;
}

// CRC_EXTRA bytes per message ID (from MAVLink common.xml).
inline uint8_t crc_extra(uint8_t msg_id) {
    switch (msg_id) {
        case   0: return 50;   // HEARTBEAT
        case   1: return 124;  // SYS_STATUS
        case  24: return 24;   // GPS_RAW_INT
        case  30: return 39;   // ATTITUDE
        case  33: return 104;  // GLOBAL_POSITION_INT
        case  74: return 20;   // VFR_HUD
        case  76: return 152;  // COMMAND_LONG
        case  77: return 143;  // COMMAND_ACK
        case  84: return 143;  // SET_POSITION_TARGET_LOCAL_NED
        default:  return 0;
    }
}

// ── MAVLink v2 frame packing ─────────────────────────────────────────────────

/// Build a MAVLink v2 frame.  Returns the serialized bytes.
inline std::vector<uint8_t> pack_frame(uint8_t msg_id,
                                        const uint8_t* payload,
                                        uint8_t payload_len,
                                        uint8_t sys_id,
                                        uint8_t comp_id,
                                        uint8_t& seq) {
    constexpr std::size_t header_len = 10;
    std::vector<uint8_t> frame(header_len + payload_len + 2);

    frame[0] = 0xFD;  // MAVLink v2 magic
    frame[1] = payload_len;
    frame[2] = 0;     // incompat_flags
    frame[3] = 0;     // compat_flags
    frame[4] = seq++;
    frame[5] = sys_id;
    frame[6] = comp_id;
    frame[7] = msg_id;        // msg_id low byte
    frame[8] = 0;             // msg_id mid byte
    frame[9] = 0;             // msg_id high byte

    std::memcpy(&frame[header_len], payload, payload_len);

    uint16_t crc = crc_calculate(&frame[1], header_len - 1 + payload_len);
    crc = crc_accumulate(crc_extra(msg_id), crc);
    frame[header_len + payload_len]     = static_cast<uint8_t>(crc & 0xFF);
    frame[header_len + payload_len + 1] = static_cast<uint8_t>(crc >> 8);

    return frame;
}

// ── Outbound message payloads ───────────────────────────────────────────────

#pragma pack(push, 1)

struct MsgHeartbeat {
    uint32_t custom_mode   = 0;
    uint8_t  type          = 2;   // MAV_TYPE_QUADROTOR
    uint8_t  autopilot     = 8;   // MAV_AUTOPILOT_INVALID (sim)
    uint8_t  base_mode     = 0x80; // MAV_MODE_FLAG_SAFETY_ARMED
    uint8_t  system_status = 4;   // MAV_STATE_ACTIVE
    uint8_t  mavlink_version = 3;
};

struct MsgSysStatus {
    uint32_t onboard_control_sensors_present = 0;
    uint32_t onboard_control_sensors_enabled = 0;
    uint32_t onboard_control_sensors_health  = 0;
    uint16_t load = 0;
    uint16_t voltage_battery = 0;  // mV
    int16_t  current_battery = 0;  // cA (10 * Amps)
    int8_t   battery_remaining = 0; // %
};

struct MsgGlobalPositionInt {
    uint32_t time_boot_ms = 0;
    int32_t  lat = 0;          // degE7
    int32_t  lon = 0;          // degE7
    int32_t  alt = 0;          // mm MSL
    int32_t  relative_alt = 0; // mm AGL
    int16_t  vx = 0;          // cm/s
    int16_t  vy = 0;
    int16_t  vz = 0;
    uint16_t hdg = 0;         // cdeg
};

struct MsgAttitude {
    uint32_t time_boot_ms = 0;
    float roll      = 0.f;
    float pitch     = 0.f;
    float yaw       = 0.f;
    float rollspeed = 0.f;
    float pitchspeed = 0.f;
    float yawspeed  = 0.f;
};

struct MsgVfrHud {
    float    airspeed    = 0.f;
    float    groundspeed = 0.f;
    int16_t  heading     = 0;
    uint16_t throttle    = 0;
    float    alt         = 0.f;
    float    climb       = 0.f;
};

// ── Inbound message payloads ────────────────────────────────────────────────

/// COMMAND_LONG (msg_id 76) — used for arm, disarm, takeoff, land, etc.
struct MsgCommandLong {
    uint8_t  target_system    = 0;
    uint8_t  target_component = 0;
    uint16_t command          = 0;
    uint8_t  confirmation     = 0;
    float    param1 = 0.f;
    float    param2 = 0.f;
    float    param3 = 0.f;
    float    param4 = 0.f;
    float    param5 = 0.f;
    float    param6 = 0.f;
    float    param7 = 0.f;
};

/// COMMAND_ACK (msg_id 77) — response to COMMAND_LONG.
struct MsgCommandAck {
    uint16_t command = 0;
    uint8_t  result  = 0;  // MAV_RESULT
};

/// SET_POSITION_TARGET_LOCAL_NED (msg_id 84) — position/velocity setpoint.
struct MsgSetPositionTargetLocalNed {
    uint32_t time_boot_ms    = 0;
    uint8_t  target_system   = 0;
    uint8_t  target_component = 0;
    uint8_t  coordinate_frame = 1;  // MAV_FRAME_LOCAL_NED
    uint16_t type_mask       = 0;   // Bitmask: 0=use field, 1=ignore
    float    x   = 0.f;  // m (NED: North)
    float    y   = 0.f;  // m (NED: East)
    float    z   = 0.f;  // m (NED: Down — negative = up!)
    float    vx  = 0.f;  // m/s
    float    vy  = 0.f;
    float    vz  = 0.f;
    float    afx = 0.f;  // m/s²
    float    afy = 0.f;
    float    afz = 0.f;
    float    yaw     = 0.f;  // rad
    float    yaw_rate = 0.f; // rad/s
};

#pragma pack(pop)

// ── MAVLink command IDs ─────────────────────────────────────────────────────
constexpr uint16_t MAV_CMD_COMPONENT_ARM_DISARM = 400;
constexpr uint16_t MAV_CMD_NAV_TAKEOFF          = 22;
constexpr uint16_t MAV_CMD_NAV_LAND             = 21;
constexpr uint16_t MAV_CMD_NAV_RETURN_TO_LAUNCH = 20;
constexpr uint16_t MAV_CMD_DO_SET_MODE          = 176;

// MAV_RESULT values
constexpr uint8_t MAV_RESULT_ACCEPTED             = 0;
constexpr uint8_t MAV_RESULT_TEMPORARILY_REJECTED  = 1;
constexpr uint8_t MAV_RESULT_UNSUPPORTED           = 3;

// ── Parsed command (sim-friendly) ───────────────────────────────────────────

/// High-level command extracted from incoming MAVLink messages.
/// The sim loop polls these from the emulator's command queue.
struct SitlCommand {
    enum class Type {
        kArm,
        kDisarm,
        kTakeoff,       ///< param: altitude_m
        kLand,
        kReturnToLaunch,
        kGoTo,          ///< param: x, y, z (sim-frame ENU)
        kSetVelocity,   ///< param: vx, vy, vz (sim-frame ENU)
    };
    Type  type    = Type::kArm;
    float x = 0.f, y = 0.f, z = 0.f;    ///< Position or velocity (ENU).
    float altitude_m = 10.f;              ///< For takeoff.
};

// ── Emulator class ───────────────────────────────────────────────────────────

class MavlinkEmulator {
public:
    explicit MavlinkEmulator(int port = 14550, uint8_t sys_id = 1)
        : port_(port), sys_id_(sys_id) {}

    ~MavlinkEmulator() { stop(); }

    MavlinkEmulator(const MavlinkEmulator&) = delete;
    MavlinkEmulator& operator=(const MavlinkEmulator&) = delete;

    /// Start the UDP socket. Binds for both send and receive.
    bool start() {
        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) return false;

        // Bind to receive incoming commands on the same port
        struct sockaddr_in bind_addr{};
        bind_addr.sin_family = AF_INET;
        bind_addr.sin_port = htons(static_cast<uint16_t>(port_));
        bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);

        if (::bind(sock_, reinterpret_cast<struct sockaddr*>(&bind_addr),
                   sizeof(bind_addr)) < 0) {
            // Bind failed — fall back to send-only (port may be in use)
            // Try an ephemeral port for sending
            bind_addr.sin_port = 0;
            (void)::bind(sock_, reinterpret_cast<struct sockaddr*>(&bind_addr),
                         sizeof(bind_addr));
        }

        // Set non-blocking so recv doesn't stall the sim loop
        int flags = fcntl(sock_, F_GETFL, 0);
        if (flags >= 0) fcntl(sock_, F_SETFL, flags | O_NONBLOCK);

        std::memset(&dest_, 0, sizeof(dest_));
        dest_.sin_family = AF_INET;
        dest_.sin_port = htons(static_cast<uint16_t>(port_));
        inet_aton("127.0.0.1", &dest_.sin_addr);

        running_ = true;
        return true;
    }

    void stop() {
        if (running_ && sock_ >= 0) {
            ::close(sock_);
            sock_ = -1;
            running_ = false;
        }
    }

    // ── Outbound telemetry ──────────────────────────────────────────────

    /// Convert a TelemetryFrame and send MAVLink messages.
    void send_telemetry(const TelemetryFrame& f, double sim_time) {
        if (!running_ || sock_ < 0) return;

        auto time_ms = static_cast<uint32_t>(sim_time * 1000.0);

        // HEARTBEAT
        {
            MsgHeartbeat msg;
            msg.base_mode = (f.drone_state != drone::DroneState::kDisarmed)
                            ? static_cast<uint8_t>(0x80) : static_cast<uint8_t>(0);
            send_msg(0, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
        }

        // GLOBAL_POSITION_INT
        {
            MsgGlobalPositionInt msg;
            msg.time_boot_ms = time_ms;
            msg.lat = sim_to_lat_e7(f.position.y);
            msg.lon = sim_to_lon_e7(f.position.x);
            msg.alt = static_cast<int32_t>(f.position.z * 1000.0);
            msg.relative_alt = msg.alt;
            msg.vx = static_cast<int16_t>(f.velocity.x * 100.0);
            msg.vy = static_cast<int16_t>(f.velocity.y * 100.0);
            msg.vz = static_cast<int16_t>(f.velocity.z * 100.0);
            send_msg(33, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
        }

        // ATTITUDE
        {
            MsgAttitude msg;
            msg.time_boot_ms = time_ms;
            double speed = std::sqrt(f.velocity.x * f.velocity.x +
                                     f.velocity.y * f.velocity.y);
            msg.pitch = static_cast<float>(-speed * 0.02);
            msg.yaw = static_cast<float>(std::atan2(f.velocity.y, f.velocity.x));
            send_msg(30, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
        }

        // SYS_STATUS
        {
            MsgSysStatus msg;
            msg.voltage_battery = static_cast<uint16_t>(f.battery_voltage * 1000.f);
            msg.current_battery = static_cast<int16_t>(f.battery_current_a * 10.f);
            msg.battery_remaining = static_cast<int8_t>(f.battery_pct);
            send_msg(1, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
        }

        // VFR_HUD
        {
            MsgVfrHud msg;
            double gspd = std::sqrt(f.velocity.x * f.velocity.x +
                                    f.velocity.y * f.velocity.y);
            msg.groundspeed = static_cast<float>(gspd);
            msg.airspeed = static_cast<float>(gspd);
            msg.alt = static_cast<float>(f.position.z);
            msg.climb = static_cast<float>(f.velocity.z);
            msg.heading = static_cast<int16_t>(
                std::atan2(f.velocity.y, f.velocity.x) * 180.0 / 3.14159265);
            send_msg(74, reinterpret_cast<const uint8_t*>(&msg), sizeof(msg));
        }
    }

    // ── Inbound command processing ──────────────────────────────────────

    /// Non-blocking receive and parse of incoming MAVLink frames.
    /// Call from the sim loop each tick (or at telemetry rate).
    void poll_incoming() {
        if (!running_ || sock_ < 0) return;

        uint8_t buf[300];
        struct sockaddr_in sender{};
        socklen_t sender_len = sizeof(sender);

        for (;;) {
            auto n = ::recvfrom(sock_, buf, sizeof(buf), 0,
                                reinterpret_cast<struct sockaddr*>(&sender),
                                &sender_len);
            if (n <= 0) break;  // No more data (EAGAIN/EWOULDBLOCK)

            // Remember sender address for replies
            last_sender_ = sender;
            has_sender_ = true;

            parse_frame(buf, static_cast<std::size_t>(n));
        }
    }

    /// Pop the next command from the queue (returns false if empty).
    bool pop_command(SitlCommand& cmd) {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        if (cmd_queue_.empty()) return false;
        cmd = cmd_queue_.front();
        cmd_queue_.pop_front();
        return true;
    }

    /// Check if there are pending commands without popping.
    [[nodiscard]] bool has_commands() const {
        std::lock_guard<std::mutex> lk(cmd_mtx_);
        return !cmd_queue_.empty();
    }

    /// Whether an external autopilot has sent us at least one heartbeat.
    [[nodiscard]] bool external_connected() const { return external_connected_; }

    [[nodiscard]] bool is_running() const { return running_; }

private:
    // ── Frame parsing ───────────────────────────────────────────────────

    void parse_frame(const uint8_t* data, std::size_t len) {
        // A buffer might contain multiple concatenated frames
        std::size_t offset = 0;
        while (offset < len) {
            // Find MAVLink v2 magic
            if (data[offset] != 0xFD) {
                // Try MAVLink v1 magic (0xFE) — skip it
                offset++;
                continue;
            }

            if (offset + 10 > len) break;  // Incomplete header

            uint8_t payload_len = data[offset + 1];
            std::size_t frame_len = 10 + static_cast<std::size_t>(payload_len) + 2;
            if (offset + frame_len > len) break;  // Incomplete frame

            uint8_t msg_id = data[offset + 7];
            // msg_id is 3 bytes in v2, but we only handle IDs < 256
            const uint8_t* payload = &data[offset + 10];

            // Verify CRC
            uint16_t computed_crc = crc_calculate(&data[offset + 1],
                                                  9 + payload_len);
            computed_crc = crc_accumulate(crc_extra(msg_id), computed_crc);
            uint16_t wire_crc = static_cast<uint16_t>(data[offset + 10 + payload_len]) |
                                (static_cast<uint16_t>(data[offset + 11 + payload_len]) << 8);
            if (computed_crc != wire_crc) {
                offset += frame_len;
                continue;  // CRC mismatch — skip
            }

            handle_message(msg_id, payload, payload_len);
            offset += frame_len;
        }
    }

    void handle_message(uint8_t msg_id, const uint8_t* payload, uint8_t len) {
        switch (msg_id) {
            case 0:  // HEARTBEAT from external autopilot
                external_connected_ = true;
                break;

            case 76:  // COMMAND_LONG
                if (len >= sizeof(MsgCommandLong))
                    handle_command_long(payload);
                break;

            case 84:  // SET_POSITION_TARGET_LOCAL_NED
                if (len >= sizeof(MsgSetPositionTargetLocalNed))
                    handle_set_position_target(payload);
                break;

            default:
                break;  // Ignore unknown messages
        }
    }

    void handle_command_long(const uint8_t* payload) {
        MsgCommandLong msg;
        std::memcpy(&msg, payload, sizeof(msg));

        SitlCommand cmd;
        uint8_t result = MAV_RESULT_ACCEPTED;

        switch (msg.command) {
            case MAV_CMD_COMPONENT_ARM_DISARM:
                if (msg.param1 > 0.5f) {
                    cmd.type = SitlCommand::Type::kArm;
                } else {
                    cmd.type = SitlCommand::Type::kDisarm;
                }
                break;

            case MAV_CMD_NAV_TAKEOFF:
                cmd.type = SitlCommand::Type::kTakeoff;
                cmd.altitude_m = (msg.param7 > 0.f) ? msg.param7 : 10.f;
                break;

            case MAV_CMD_NAV_LAND:
                cmd.type = SitlCommand::Type::kLand;
                break;

            case MAV_CMD_NAV_RETURN_TO_LAUNCH:
                cmd.type = SitlCommand::Type::kReturnToLaunch;
                break;

            default:
                result = MAV_RESULT_UNSUPPORTED;
                break;
        }

        // Send COMMAND_ACK
        send_command_ack(msg.command, result);

        if (result == MAV_RESULT_ACCEPTED) {
            std::lock_guard<std::mutex> lk(cmd_mtx_);
            cmd_queue_.push_back(cmd);
        }
    }

    void handle_set_position_target(const uint8_t* payload) {
        MsgSetPositionTargetLocalNed msg;
        std::memcpy(&msg, payload, sizeof(msg));

        // type_mask bits: 0=x, 1=y, 2=z, 3=vx, 4=vy, 5=vz (0=use, 1=ignore)
        bool use_pos = (msg.type_mask & 0x07) == 0;   // bits 0-2 all clear
        bool use_vel = (msg.type_mask & 0x38) == 0;    // bits 3-5 all clear

        SitlCommand cmd;

        if (use_pos) {
            cmd.type = SitlCommand::Type::kGoTo;
            // MAVLink NED → sim ENU: x_enu = y_ned, y_enu = x_ned, z_enu = -z_ned
            cmd.x = msg.y;     // NED East → ENU X
            cmd.y = msg.x;     // NED North → ENU Y
            cmd.z = -msg.z;    // NED Down → ENU Up
        } else if (use_vel) {
            cmd.type = SitlCommand::Type::kSetVelocity;
            cmd.x = msg.vy;    // NED East → ENU X
            cmd.y = msg.vx;    // NED North → ENU Y
            cmd.z = -msg.vz;   // NED Down → ENU Up
        } else {
            return;  // Nothing useful in this message
        }

        std::lock_guard<std::mutex> lk(cmd_mtx_);
        cmd_queue_.push_back(cmd);
    }

    void send_command_ack(uint16_t command, uint8_t result) {
        MsgCommandAck ack;
        ack.command = command;
        ack.result = result;

        if (has_sender_) {
            // Send back to whoever sent the command
            auto frame = pack_frame(77, reinterpret_cast<const uint8_t*>(&ack),
                                    sizeof(ack), sys_id_, 1, seq_);
            sendto(sock_, frame.data(), frame.size(), 0,
                   reinterpret_cast<const struct sockaddr*>(&last_sender_),
                   sizeof(last_sender_));
        } else {
            send_msg(77, reinterpret_cast<const uint8_t*>(&ack), sizeof(ack));
        }
    }

    // ── Send helper ─────────────────────────────────────────────────────

    void send_msg(uint8_t msg_id, const uint8_t* payload, std::size_t len) {
        auto frame = pack_frame(msg_id, payload, static_cast<uint8_t>(len),
                                sys_id_, 1, seq_);
        sendto(sock_, frame.data(), frame.size(), 0,
               reinterpret_cast<const struct sockaddr*>(&dest_),
               sizeof(dest_));
    }

    int port_;
    uint8_t sys_id_;
    int sock_ = -1;
    bool running_ = false;
    uint8_t seq_ = 0;
    struct sockaddr_in dest_{};

    // Inbound state
    struct sockaddr_in last_sender_{};
    bool has_sender_ = false;
    bool external_connected_ = false;
    mutable std::mutex cmd_mtx_;
    std::deque<SitlCommand> cmd_queue_;
};

} // namespace mavlink
