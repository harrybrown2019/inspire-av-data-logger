#!/usr/bin/env python3
"""TEST ONLY: publish a fake /ouster/imu (sensor_msgs/Imu, ~100 Hz) while the
Ouster lidar is not connected, so ros_20hz_logger.py / record_bag.sh can be
tested end to end. Values are smooth, recognisable sine waves, not real data:
    angular_velocity    x,y,z = 0.1*sin(t), 0.2*sin(t), 0.3*sin(t)  rad/s
    linear_acceleration x,y,z = sin(t), cos(t), 9.81                m/s^2
    orientation         yaw rotating at 0.1 rad/s (unit quaternion)

    python3 fake_ouster_imu.py                     # stamps from the PC clock
    python3 fake_ouster_imu.py --sim-time          # stamps from /clock (bag replay with --clock)
"""
import argparse
import math
import sys

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu


class FakeOusterImu(Node):
    def __init__(self, sim_time, rate):
        super().__init__("fake_ouster_imu",
                         parameter_overrides=[Parameter("use_sim_time", value=sim_time)])
        self.pub = self.create_publisher(Imu, "/ouster/imu", 50)
        self.create_timer(1.0 / rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().warn("publishing FAKE /ouster/imu (test data, not a real sensor)")

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:          # sim time, no /clock yet
            return
        t = now.nanoseconds / 1e9
        m = Imu()
        m.header.stamp = now.to_msg()
        m.header.frame_id = "os_imu"
        m.angular_velocity.x = 0.1 * math.sin(t)
        m.angular_velocity.y = 0.2 * math.sin(t)
        m.angular_velocity.z = 0.3 * math.sin(t)
        m.linear_acceleration.x = math.sin(t)
        m.linear_acceleration.y = math.cos(t)
        m.linear_acceleration.z = 9.81
        yaw = 0.1 * t
        m.orientation.z = math.sin(yaw / 2)
        m.orientation.w = math.cos(yaw / 2)
        self.pub.publish(m)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim-time", action="store_true", help="stamp with /clock (bag replay)")
    ap.add_argument("--rate", type=float, default=100.0)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = FakeOusterImu(args.sim_time, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
