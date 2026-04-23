#pragma once
/// @file mavlink_emulator.h
/// @brief Simplified MAVLink v2 telemetry emulator over UDP.
///
/// Serializes simulation telemetry into MAVLink-like binary frames and
/// broadcasts them via UDP to 127.0.0.1:<port> (default 14550).  External
/// ground control stations (QGroundControl, Mission Planner) can connect
/// to receive live telemetry.

#include "visualizer.h"  // TelemetryFrame

#include <arpa/inet.h>
#include <cmath>
#include <cstdint>
#include <cstring>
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

// CRC_EXTRA bytes per message ID (from MAVLink spec).
inline uint8_t crc_extra(uint8_t msg_id) {
    switch (msg_id) {
        case   0: return 50;   // HEARTBEAT
        case   1: return 124;  // SYS_STATUS
        case  24: return 24;   // GPS_RAW_INT
        case  30: return 39;   // ATTITUDE
        case  33: return 104;  // GLOBAL_POSITION_INT
        case  74: return 20;   // VFR_HUD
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
    // MAVLink v2 header: magic(1) + len(1) + incompat_flags(1) +
    //   compat_flags(1) + seq(1) + sysid(1) + compid(1) + msgid(3)
    constexpr std::size_t header_len = 10;
    std::vector<uint8_t> frame(header_len + payload_len + 2);  // +2 for CRC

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

    // CRC covers bytes 1..end of payload, then CRC_EXTRA
    uint16_t crc = crc_calculate(&frame[1], header_len - 1 + payload_len);
    crc = crc_accumulate(crc_extra(msg_id), crc);
    frame[header_len + payload_len]     = static_cast<uint8_t>(crc & 0xFF);
    frame[header_len + payload_len + 1] = static_cast<uint8_t>(crc >> 8);

    return frame;
}

// ── Message payloads ─────────────────────────────────────────────────────────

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

#pragma pack(pop)

// ── Emulator class ───────────────────────────────────────────────────────────

class MavlinkEmulator {
public:
    explicit MavlinkEmulator(int port = 14550, uint8_t sys_id = 1)
        : port_(port), sys_id_(sys_id) {}

    ~MavlinkEmulator() { stop(); }

    MavlinkEmulator(const MavlinkEmulator&) = delete;
    MavlinkEmulator& operator=(const MavlinkEmulator&) = delete;

    bool start() {
        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) return false;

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

    /// Convert a TelemetryFrame and send MAVLink messages.
    /// Call from the sim loop at the telemetry push rate (~10 Hz).
    void send_telemetry(const TelemetryFrame& f, double sim_time) {
        if (!running_ || sock_ < 0) return;

        auto time_ms = static_cast<uint32_t>(sim_time * 1000.0);

        // HEARTBEAT (every call — in practice caller should throttle to 1 Hz)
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
            // Derive approximate pitch/roll from velocity
            double speed = std::sqrt(f.velocity.x * f.velocity.x +
                                     f.velocity.y * f.velocity.y);
            msg.pitch = static_cast<float>(-speed * 0.02);  // tilt forward when moving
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

    [[nodiscard]] bool is_running() const { return running_; }

private:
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
};

} // namespace mavlink
