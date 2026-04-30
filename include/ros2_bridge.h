#pragma once
/// @file ros2_bridge.h
/// @brief Lightweight ROS 2 bridge for publishing simulation data.
///
/// Publishes telemetry as JSON-encoded UDP packets that a companion ROS 2 node
/// can subscribe to and republish as native ROS 2 messages.  This design avoids
/// requiring a full ROS 2 / colcon build dependency in the simulator itself.
///
/// Protocol:
///   - UDP unicast to configurable address:port (default 127.0.0.1:9090)
///   - Each packet is a JSON object with a "topic" field and a "msg" field
///   - The companion node (provided as a Python script) deserializes and
///     publishes to the appropriate ROS 2 topic
///
/// Topics published:
///   - /drone/pose        (geometry_msgs/PoseStamped)
///   - /drone/twist       (geometry_msgs/TwistStamped)
///   - /drone/battery     (sensor_msgs/BatteryState)
///   - /drone/imu         (sensor_msgs/Imu)
///   - /drone/gps         (sensor_msgs/NavSatFix — simplified)
///   - /drone/state       (std_msgs/String)

#include "vec3.h"

#ifdef _WIN32
#  include <winsock2.h>
#  pragma comment(lib, "ws2_32.lib")
#else
#  include <arpa/inet.h>
#  include <sys/socket.h>
#  include <unistd.h>
#endif

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

namespace ros2_bridge {

/// Pose data for /drone/pose.
struct PoseData {
    double x = 0, y = 0, z = 0;
    double roll = 0, pitch = 0, yaw = 0;
};

/// Twist data for /drone/twist.
struct TwistData {
    double vx = 0, vy = 0, vz = 0;
    double wx = 0, wy = 0, wz = 0;
};

/// Battery data for /drone/battery.
struct BatteryData {
    double voltage = 0;
    double current = 0;
    double percentage = 0;
    double temperature = 0;
};

/// IMU data for /drone/imu.
struct ImuData {
    drone::Vec3 linear_acceleration;
    drone::Vec3 angular_velocity;
};

/// GPS data for /drone/gps.
struct GpsData {
    double latitude = 0;
    double longitude = 0;
    double altitude = 0;
    int num_sats = 0;
    double hdop = 1.0;
};

/// Lightweight UDP bridge to ROS 2.
class Ros2Bridge {
public:
    explicit Ros2Bridge(const std::string& host = "127.0.0.1",
                        int port = 9090)
        : host_(host), port_(port) {}

    ~Ros2Bridge() { stop(); }

    Ros2Bridge(const Ros2Bridge&) = delete;
    Ros2Bridge& operator=(const Ros2Bridge&) = delete;

    bool start() {
        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) {
            std::fputs("[ros2] Failed to create UDP socket.\n", stderr);
            return false;
        }

        std::memset(&dest_, 0, sizeof(dest_));
        dest_.sin_family = AF_INET;
        dest_.sin_port = htons(static_cast<uint16_t>(port_));
        inet_pton(AF_INET, host_.c_str(), &dest_.sin_addr);

        std::printf("[ros2] Bridge started → %s:%d\n", host_.c_str(), port_);
        active_ = true;
        return true;
    }

    void stop() {
        if (sock_ >= 0) {
#ifdef _WIN32
            closesocket(sock_);
#else
            close(sock_);
#endif
            sock_ = -1;
        }
        active_ = false;
    }

    [[nodiscard]] bool active() const { return active_; }

    // ── Topic publishers ────────────────────────────────────────────────

    void publish_pose(double sim_time, const PoseData& p) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/pose","stamp":%.3f,"msg":{)"
            R"("x":%.4f,"y":%.4f,"z":%.4f,)"
            R"("roll":%.4f,"pitch":%.4f,"yaw":%.4f}})",
            sim_time, p.x, p.y, p.z, p.roll, p.pitch, p.yaw);
        send_packet(buf, n);
    }

    void publish_twist(double sim_time, const TwistData& t) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/twist","stamp":%.3f,"msg":{)"
            R"("vx":%.4f,"vy":%.4f,"vz":%.4f,)"
            R"("wx":%.4f,"wy":%.4f,"wz":%.4f}})",
            sim_time, t.vx, t.vy, t.vz, t.wx, t.wy, t.wz);
        send_packet(buf, n);
    }

    void publish_battery(double sim_time, const BatteryData& b) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/battery","stamp":%.3f,"msg":{)"
            R"("voltage":%.2f,"current":%.2f,)"
            R"("percentage":%.1f,"temperature":%.1f}})",
            sim_time, b.voltage, b.current, b.percentage, b.temperature);
        send_packet(buf, n);
    }

    void publish_imu(double sim_time, const ImuData& imu) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/imu","stamp":%.3f,"msg":{)"
            R"("ax":%.4f,"ay":%.4f,"az":%.4f,)"
            R"("gx":%.4f,"gy":%.4f,"gz":%.4f}})",
            sim_time,
            imu.linear_acceleration.x, imu.linear_acceleration.y,
            imu.linear_acceleration.z,
            imu.angular_velocity.x, imu.angular_velocity.y,
            imu.angular_velocity.z);
        send_packet(buf, n);
    }

    void publish_gps(double sim_time, const GpsData& g) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/gps","stamp":%.3f,"msg":{)"
            R"("lat":%.8f,"lon":%.8f,"alt":%.4f,)"
            R"("sats":%d,"hdop":%.2f}})",
            sim_time, g.latitude, g.longitude, g.altitude,
            g.num_sats, g.hdop);
        send_packet(buf, n);
    }

    void publish_state(double sim_time, const std::string& drone_state,
                       const std::string& mission_state) {
        char buf[512];
        int n = std::snprintf(buf, sizeof(buf),
            R"({"topic":"/drone/state","stamp":%.3f,"msg":{)"
            R"("drone_state":"%s","mission_state":"%s"}})",
            sim_time, drone_state.c_str(), mission_state.c_str());
        send_packet(buf, n);
    }

private:
    std::string host_;
    int port_;
    int sock_ = -1;
    bool active_ = false;
    struct sockaddr_in dest_{};

    void send_packet(const char* data, int len) {
        if (sock_ < 0 || len <= 0) return;
        sendto(sock_, data, static_cast<size_t>(len), 0,
               reinterpret_cast<const struct sockaddr*>(&dest_),
               sizeof(dest_));
    }
};

} // namespace ros2_bridge
