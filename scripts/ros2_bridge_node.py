#!/usr/bin/env python3
"""
ROS 2 bridge node for the Autonomous Drone Simulator.

Receives JSON-encoded UDP packets from the simulator and republishes
them as native ROS 2 messages.

Usage:
    ros2 run <your_package> ros2_bridge_node.py
    # or simply:
    python3 ros2_bridge_node.py

Requires: rclpy, geometry_msgs, sensor_msgs, std_msgs

The simulator sends UDP packets to 127.0.0.1:9090 (configurable).
Each packet is a JSON object:
    {"topic": "/drone/pose", "stamp": 1.234, "msg": {...}}
"""

import json
import socket
import sys
import threading

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from sensor_msgs.msg import BatteryState, Imu, NavSatFix
    from std_msgs.msg import String
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    print("[ros2_bridge] ROS 2 not found. Running in standalone print mode.")


UDP_PORT = 9090
UDP_HOST = "0.0.0.0"


def stamp_from_sim_time(sim_time, clock=None):
    """Convert simulator time (float seconds) to a ROS 2 Time."""
    if HAS_ROS2 and clock:
        from builtin_interfaces.msg import Time
        t = Time()
        t.sec = int(sim_time)
        t.nanosec = int((sim_time - int(sim_time)) * 1e9)
        return t
    return None


class BridgeNode(Node if HAS_ROS2 else object):
    def __init__(self):
        if HAS_ROS2:
            super().__init__("drone_sim_bridge")
            self.pose_pub = self.create_publisher(PoseStamped, "/drone/pose", 10)
            self.twist_pub = self.create_publisher(TwistStamped, "/drone/twist", 10)
            self.battery_pub = self.create_publisher(BatteryState, "/drone/battery", 10)
            self.imu_pub = self.create_publisher(Imu, "/drone/imu", 10)
            self.gps_pub = self.create_publisher(NavSatFix, "/drone/gps", 10)
            self.state_pub = self.create_publisher(String, "/drone/state", 10)
            self.get_logger().info(f"Listening on UDP {UDP_HOST}:{UDP_PORT}")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_HOST, UDP_PORT))
        self.sock.settimeout(1.0)
        self.running = True

    def run(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
                pkt = json.loads(data.decode("utf-8"))
                self.dispatch(pkt)
            except socket.timeout:
                continue
            except json.JSONDecodeError:
                continue
            except KeyboardInterrupt:
                break

    def dispatch(self, pkt):
        topic = pkt.get("topic", "")
        stamp = pkt.get("stamp", 0.0)
        msg = pkt.get("msg", {})

        if topic == "/drone/pose":
            self.handle_pose(stamp, msg)
        elif topic == "/drone/twist":
            self.handle_twist(stamp, msg)
        elif topic == "/drone/battery":
            self.handle_battery(stamp, msg)
        elif topic == "/drone/imu":
            self.handle_imu(stamp, msg)
        elif topic == "/drone/gps":
            self.handle_gps(stamp, msg)
        elif topic == "/drone/state":
            self.handle_state(stamp, msg)

    def handle_pose(self, stamp, msg):
        if HAS_ROS2:
            from tf_transformations import quaternion_from_euler
            m = PoseStamped()
            m.header.stamp = stamp_from_sim_time(stamp, self.get_clock())
            m.header.frame_id = "world"
            m.pose.position.x = msg["x"]
            m.pose.position.y = msg["y"]
            m.pose.position.z = msg["z"]
            q = quaternion_from_euler(msg["roll"], msg["pitch"], msg["yaw"])
            m.pose.orientation.x = q[0]
            m.pose.orientation.y = q[1]
            m.pose.orientation.z = q[2]
            m.pose.orientation.w = q[3]
            self.pose_pub.publish(m)
        else:
            print(f"[pose] x={msg['x']:.2f} y={msg['y']:.2f} z={msg['z']:.2f}")

    def handle_twist(self, stamp, msg):
        if HAS_ROS2:
            m = TwistStamped()
            m.header.stamp = stamp_from_sim_time(stamp, self.get_clock())
            m.header.frame_id = "body"
            m.twist.linear.x = msg["vx"]
            m.twist.linear.y = msg["vy"]
            m.twist.linear.z = msg["vz"]
            m.twist.angular.x = msg["wx"]
            m.twist.angular.y = msg["wy"]
            m.twist.angular.z = msg["wz"]
            self.twist_pub.publish(m)

    def handle_battery(self, stamp, msg):
        if HAS_ROS2:
            m = BatteryState()
            m.header.stamp = stamp_from_sim_time(stamp, self.get_clock())
            m.voltage = msg["voltage"]
            m.current = msg["current"]
            m.percentage = msg["percentage"] / 100.0
            m.temperature = msg["temperature"]
            self.battery_pub.publish(m)

    def handle_imu(self, stamp, msg):
        if HAS_ROS2:
            m = Imu()
            m.header.stamp = stamp_from_sim_time(stamp, self.get_clock())
            m.header.frame_id = "body"
            m.linear_acceleration.x = msg["ax"]
            m.linear_acceleration.y = msg["ay"]
            m.linear_acceleration.z = msg["az"]
            m.angular_velocity.x = msg["gx"]
            m.angular_velocity.y = msg["gy"]
            m.angular_velocity.z = msg["gz"]
            self.imu_pub.publish(m)

    def handle_gps(self, stamp, msg):
        if HAS_ROS2:
            m = NavSatFix()
            m.header.stamp = stamp_from_sim_time(stamp, self.get_clock())
            m.header.frame_id = "gps"
            m.latitude = msg["lat"]
            m.longitude = msg["lon"]
            m.altitude = msg["alt"]
            self.gps_pub.publish(m)
        else:
            print(f"[gps] lat={msg['lat']:.6f} lon={msg['lon']:.6f} "
                  f"alt={msg['alt']:.1f} sats={msg['sats']}")

    def handle_state(self, stamp, msg):
        if HAS_ROS2:
            m = String()
            m.data = json.dumps(msg)
            self.state_pub.publish(m)

    def shutdown(self):
        self.running = False
        self.sock.close()


def main():
    node = BridgeNode()
    try:
        if HAS_ROS2:
            # Run UDP receiver in a thread, spin ROS 2 in main thread
            udp_thread = threading.Thread(target=node.run, daemon=True)
            udp_thread.start()
            rclpy.init()
            rclpy.spin(node)
        else:
            print(f"[ros2_bridge] Listening on UDP {UDP_HOST}:{UDP_PORT}")
            print("[ros2_bridge] Press Ctrl+C to stop.")
            node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        if HAS_ROS2:
            rclpy.shutdown()


if __name__ == "__main__":
    main()
