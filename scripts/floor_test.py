#!/usr/bin/env python3
"""
Drive a fixed move and report what the wheel odometry measured.

Used to calibrate the diff_drive_controller on the floor: compare the result
with a tape measure. 'straight' checks wheel_radius, 'turn' checks
wheel_separation_multiplier (see config/robotone_controllers.yaml).
The robot moves on its own: clear the area first and keep the joystick idle.
Like everywhere, it never drives without the LiDAR: it starts it first and stops if it goes quiet.

Usage:  ros2 run robotone_hardware floor_test.py straight <speed m/s> <seconds>
        ros2 run robotone_hardware floor_test.py turn <rate rad/s> <seconds>
e.g.    floor_test.py straight 0.2 5      (about 1 m)
        floor_test.py turn 0.5 25.13      (2 turns)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger


class FloorTest:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 10)
        node.create_subscription(Odometry, '/diff_drive_controller/odom', self.on_odom, 50)
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.lidar_on = node.create_client(Trigger, '/idle_manager/activate')
        self.scans = 0
        self.last_scan = -math.inf
        self.x = self.y = None
        self.yaw_unwrapped = 0.0
        self.last_yaw = None

    def on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.last_yaw is not None:
            d = yaw - self.last_yaw
            d = (d + math.pi) % (2 * math.pi) - math.pi
            self.yaw_unwrapped += d
        self.last_yaw = yaw
        self.x, self.y = p.position.x, p.position.y

    def on_scan(self, _):
        self.scans += 1
        self.last_scan = time.monotonic()

    def wait_for_lidar(self):
        if self.lidar_on.wait_for_service(timeout_sec=3.0):
            self.lidar_on.call_async(Trigger.Request())
        self.scans, deadline = 0, time.monotonic() + 15
        while self.scans < 5 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.scans >= 5

    def spin_for(self, seconds, vx=0.0, wz=0.0):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if (vx or wz) and time.monotonic() - self.last_scan > 1.0:
                print('STOPPED: no data from the LiDAR', flush=True)
                return
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = vx
            msg.twist.angular.z = wz
            self.pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.05)


def main():
    if len(sys.argv) != 4 or sys.argv[1] not in ('straight', 'turn'):
        sys.exit(__doc__)
    mode, value, seconds = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    rclpy.init()
    node = rclpy.create_node('floor_test')
    t = FloorTest(node)
    deadline = time.monotonic() + 5
    while t.x is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if t.x is None:
        sys.exit('No odometry on /diff_drive_controller/odom - is the robot stack running?')
    if not t.wait_for_lidar():
        sys.exit('Not driving: no data from the LiDAR on /scan')
    t.spin_for(0.5)  # settle, zero command
    x0, y0, yaw0 = t.x, t.y, t.yaw_unwrapped
    print(f'Driving {mode} {value} for {seconds} s ...', flush=True)
    try:
        if mode == 'straight':
            t.spin_for(seconds, vx=value)
        else:
            t.spin_for(seconds, wz=value)
    finally:
        t.spin_for(1.5)  # command zero and let it stop
    dist = math.hypot(t.x - x0, t.y - y0)
    dyaw = t.yaw_unwrapped - yaw0
    print(f'Odometry: distance {dist:.3f} m, rotation {math.degrees(dyaw):.1f} deg '
          f'({dyaw / (2 * math.pi):.3f} turns)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
