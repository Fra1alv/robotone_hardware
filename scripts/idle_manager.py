#!/usr/bin/env python3
"""
Save battery while the robot has nothing to do.

After idle_after seconds without activity the LiDAR is switched off (motor and laser) and the
processor may slow down. The motor controller, the odometry and the network stay on, so the robot
keeps its position and wakes up by itself on any of these:

- a gamepad button, a motion command, a navigation goal or a new initial pose
- the service /idle_manager/wake (there is also /idle_manager/sleep, to sleep at once)

Without scans Nav2 does not know where the robot is and rejects goals, so a goal that arrives
while idle is sent again once the LiDAR is back. Nav2's collision_monitor holds the robot until
then. The current state is on /robot_idle (std_msgs/Bool, latched).
"""

import glob
import subprocess

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty, Trigger

GOAL_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def is_moving(twist):
    return abs(twist.linear.x) > 1e-2 or abs(twist.angular.z) > 1e-2


class IdleManager(Node):

    def __init__(self):
        super().__init__('idle_manager')
        self.idle_after = self.declare_parameter('idle_after', 180.0).value
        # Seconds to wait for scans after a start before trying again.
        self.start_timeout = self.declare_parameter('start_timeout', 8.0).value
        # Processor governors, '' to leave the processor alone. Changing them needs sudo.
        self.idle_governor = self.declare_parameter('idle_governor', 'schedutil').value
        self.awake_governor = self.declare_parameter('awake_governor', 'performance').value

        self.idle = False
        self.navigating = False
        self.pending_goal = None
        self.resent_goal = None
        self.starts = 0
        self.scans_since_start = 0
        now = self.now()
        self.last_activity = now
        self.last_scan = now
        self.last_command = now  # last start or stop request to the LiDAR

        self.state_pub = self.create_publisher(Bool, '/robot_idle', LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.start_scan = self.create_client(Empty, '/start_scan')
        self.stop_scan = self.create_client(Empty, '/stop_scan')
        self.create_service(Trigger, '~/wake', self.on_wake)
        self.create_service(Trigger, '~/sleep', self.on_sleep)

        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Joy, '/robotone_joystick', self.on_joy, 10)
        self.create_subscription(
            TwistStamped, '/diff_drive_controller/cmd_vel',
            lambda msg: self.activity('motion command') if is_moving(msg.twist) else None, 10)
        self.create_subscription(
            Odometry, '/diff_drive_controller/odom',
            lambda msg: self.activity('wheels moving') if is_moving(msg.twist.twist) else None,
            10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            lambda msg: self.activity('initial pose'), 10)
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints'):
            self.create_subscription(
                GoalStatusArray, f'/{action}/_action/status', self.on_goal_status, 10)
        self.create_timer(0.5, self.tick)
        self.set_governor(self.awake_governor)
        self.publish_state()
        self.get_logger().info(f'Going idle after {self.idle_after:.0f} s without activity')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_state(self):
        self.state_pub.publish(Bool(data=self.idle))

    def set_governor(self, governor):
        paths = glob.glob('/sys/devices/system/cpu/cpufreq/policy*/scaling_governor')
        if not governor or not paths:
            return
        try:
            subprocess.run(
                ['sudo', '-n', 'tee', *paths], input=governor, text=True, timeout=3.0,
                check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except (OSError, subprocess.SubprocessError) as error:
            self.get_logger().warn(f'Cannot set the processor governor: {error}')

    def command_lidar(self, client):
        self.last_command = self.now()
        self.scans_since_start = 0
        if client.service_is_ready():
            client.call_async(Empty.Request())

    def activity(self, reason):
        self.last_activity = self.now()
        if self.idle:
            self.wake(reason)

    def wake(self, reason):
        self.get_logger().info(f'Waking up: {reason}')
        self.idle = False
        self.last_activity = self.now()
        self.starts = 1
        self.command_lidar(self.start_scan)
        self.set_governor(self.awake_governor)
        self.publish_state()

    def sleep(self):
        self.get_logger().info('Going idle: LiDAR off')
        self.idle = True
        self.pending_goal = None
        self.command_lidar(self.stop_scan)
        self.set_governor(self.idle_governor)
        self.publish_state()

    def on_wake(self, _, response):
        self.activity('wake service')
        response.success = True
        return response

    def on_sleep(self, _, response):
        response.success = not self.navigating
        if self.navigating:
            response.message = 'A navigation goal is active'
        elif not self.idle:
            self.sleep()
        return response

    def on_scan(self, _):
        self.last_scan = self.now()
        self.scans_since_start += 1

    def on_joy(self, msg):
        if any(msg.buttons):
            self.activity('gamepad')

    def on_goal_status(self, msg):
        self.navigating = any(status.status in GOAL_ACTIVE for status in msg.status_list)
        if self.navigating:
            self.activity('navigation goal')

    def on_goal(self, msg):
        if msg == self.resent_goal:
            return  # our own message
        if self.idle or self.pending_goal is not None or self.scans_missing():
            self.pending_goal = msg
        self.activity('navigation goal')

    def scans_missing(self):
        return self.now() - self.last_scan > 1.0

    def tick(self):
        now = self.now()
        if self.idle:
            # The driver starts scanning by itself when it restarts.
            if now - self.last_command > 5.0 and not self.scans_missing():
                self.command_lidar(self.stop_scan)
            return

        if self.navigating:
            self.last_activity = now
        if self.scans_missing():
            if now - self.last_command > self.start_timeout and now - self.last_scan > 3.0:
                self.restart_lidar()
        else:
            self.starts = 0
            # A dozen scans: enough for AMCL to publish the robot's position again.
            if self.pending_goal is not None and self.scans_since_start >= 12:
                goal, self.pending_goal = self.pending_goal, None
                if not self.navigating:
                    self.get_logger().info('LiDAR is back: sending the navigation goal again')
                    goal.header.stamp = self.get_clock().now().to_msg()
                    self.resent_goal = goal
                    self.goal_pub.publish(goal)
        if now - self.last_activity > self.idle_after:
            self.sleep()

    def restart_lidar(self):
        self.starts += 1
        if self.starts <= 2:
            self.get_logger().warn('No scans: starting the LiDAR again')
            self.command_lidar(self.start_scan)
            return
        # The launch file restarts the driver, after spinning the motor up with
        # lidar_motor_start.py. That takes longer than a plain start.
        self.get_logger().warn('Still no scans: restarting the LiDAR driver')
        self.starts = 0
        self.last_command = self.now() + 15.0
        subprocess.run(['pkill', '-INT', '-x', 'ydlidar_ros2_dr'], check=False)


def main():
    rclpy.init()
    node = IdleManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
