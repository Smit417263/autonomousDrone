/// @file test_ros2_bridge.cpp
/// @brief Tests for the ROS 2 bridge UDP publishing.

#include "ros2_bridge.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>

#ifdef _WIN32
#  include <winsock2.h>
#else
#  include <arpa/inet.h>
#  include <fcntl.h>
#  include <sys/socket.h>
#  include <unistd.h>
#endif

/// Helper: create a UDP receiver socket on the given port.
static int create_receiver(int port) {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) return -1;

    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

    if (bind(sock, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        close(sock);
        return -1;
    }

    // Non-blocking
    fcntl(sock, F_SETFL, O_NONBLOCK);
    return sock;
}

/// Try to read a packet from the socket (non-blocking).
static std::string recv_packet(int sock) {
    char buf[4096];
    auto n = recvfrom(sock, buf, sizeof(buf) - 1, 0, nullptr, nullptr);
    if (n > 0) {
        buf[n] = '\0';
        return std::string(buf);
    }
    return "";
}

int main() {
    std::puts("=== ROS 2 Bridge Tests ===\n");

    constexpr int TEST_PORT = 19090;  // Use a non-standard port for tests

    // Test 1: Bridge starts and stops cleanly
    {
        ros2_bridge::Ros2Bridge bridge("127.0.0.1", TEST_PORT);
        assert(!bridge.active());
        assert(bridge.start());
        assert(bridge.active());
        bridge.stop();
        assert(!bridge.active());
        std::puts("  PASS: Bridge starts and stops cleanly");
    }

    // Test 2: Published pose arrives as JSON via UDP
    {
        int rx = create_receiver(TEST_PORT);
        assert(rx >= 0);

        ros2_bridge::Ros2Bridge bridge("127.0.0.1", TEST_PORT);
        assert(bridge.start());

        ros2_bridge::PoseData pose{1.0, 2.0, 3.0, 0.1, 0.2, 0.3};
        bridge.publish_pose(1.234, pose);

        // Give the loopback a moment
        auto pkt = recv_packet(rx);
        assert(!pkt.empty());
        assert(pkt.find("/drone/pose") != std::string::npos);
        assert(pkt.find("1.234") != std::string::npos);
        assert(pkt.find("1.0000") != std::string::npos);
        std::printf("  Received: %s\n", pkt.c_str());
        std::puts("  PASS: Pose published and received via UDP");

        bridge.stop();
        close(rx);
    }

    // Test 3: Battery message format
    {
        int rx = create_receiver(TEST_PORT + 1);
        assert(rx >= 0);

        ros2_bridge::Ros2Bridge bridge("127.0.0.1", TEST_PORT + 1);
        assert(bridge.start());

        ros2_bridge::BatteryData bat{16.5, 12.3, 87.5, 32.0};
        bridge.publish_battery(5.0, bat);

        auto pkt = recv_packet(rx);
        assert(!pkt.empty());
        assert(pkt.find("/drone/battery") != std::string::npos);
        assert(pkt.find("16.50") != std::string::npos);
        assert(pkt.find("87.5") != std::string::npos);
        std::puts("  PASS: Battery message format correct");

        bridge.stop();
        close(rx);
    }

    // Test 4: State message
    {
        int rx = create_receiver(TEST_PORT + 2);
        assert(rx >= 0);

        ros2_bridge::Ros2Bridge bridge("127.0.0.1", TEST_PORT + 2);
        assert(bridge.start());

        bridge.publish_state(10.0, "Navigating", "InProgress");

        auto pkt = recv_packet(rx);
        assert(!pkt.empty());
        assert(pkt.find("/drone/state") != std::string::npos);
        assert(pkt.find("Navigating") != std::string::npos);
        assert(pkt.find("InProgress") != std::string::npos);
        std::puts("  PASS: State message format correct");

        bridge.stop();
        close(rx);
    }

    // Test 5: IMU message
    {
        int rx = create_receiver(TEST_PORT + 3);
        assert(rx >= 0);

        ros2_bridge::Ros2Bridge bridge("127.0.0.1", TEST_PORT + 3);
        assert(bridge.start());

        ros2_bridge::ImuData imu;
        imu.linear_acceleration = {0.1, 0.2, 9.81};
        imu.angular_velocity = {0.01, 0.02, 0.03};
        bridge.publish_imu(2.5, imu);

        auto pkt = recv_packet(rx);
        assert(!pkt.empty());
        assert(pkt.find("/drone/imu") != std::string::npos);
        assert(pkt.find("9.8100") != std::string::npos);
        std::puts("  PASS: IMU message format correct");

        bridge.stop();
        close(rx);
    }

    std::puts("\nAll ROS 2 bridge tests passed.");
    return 0;
}
