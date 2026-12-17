#!/usr/bin/env python3
"""
Save battery while the robot has nothing to do, in two steps.

- active: the LiDAR runs. Only here the robot may drive (see cmd_vel_arbiter.py).
- idle: after idle_after seconds without driving the LiDAR is off (motor and laser). He still
  looks around, talks and reacts.
- asleep: after sleep_after seconds in which nobody drove, touched or talked to him the eyes are
  closed, too, and the processor may slow down.

The motor controller, the odometry and the network stay on, so the robot keeps its position.

- A gamepad button, a motion command, a navigation goal, a new initial pose or the service
  /idle_manager/activate makes him active: only these need the LiDAR.
- The service /idle_manager/wake (a touch on the display) opens his eyes, with the LiDAR still off.
- The service /idle_manager/sleep lets him sleep at once.

Without scans Nav2 does not know where the robot is and rejects goals, so a goal that arrives
while the LiDAR is off is sent again once it is back. Nav2's collision_monitor holds the robot
until then. The state is on /robot_state (std_msgs/String, latched).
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
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty, Trigger

ACTIVE, IDLE, ASLEEP = 'active', 'idle', 'asleep'
GOAL_ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def is_moving(twist):
    return abs(twist.linear.x) > 1e-2 or abs(twist.angular.z) > 1e-2


class IdleManager(Node):

    def __init__(self):
        super().__init__('idle_manager')
        self.idle_after = self.declare_parameter('idle_after', 60.0).value
        self.sleep_after = self.declare_parameter('sleep_after', 180.0).value
        # Seconds to wait for scans after a start before trying again.
        self.start_timeout = self.declare_parameter('start_timeout', 8.0).value
        # Processor governors, '' to leave the processor alone. Changing them needs sudo.
        self.idle_governor = self.declare_parameter('idle_governor', 'schedutil').value
        self.awake_governor = self.declare_parameter('awake_governor', 'performance').value

        self.state = ACTIVE
        self.navigating = False
        self.pending_goal = None
        self.resent_goal = None
        # From place_finder in robotone_navigation. Without it he counts as localized.
        self.localized = True
        self.was_lost = False
        self.starts = 0
        self.scans_since_start = 0
        now = self.now()
        self.last_drive = now    # somebody wanted the robot to drive
        self.last_contact = now  # somebody touched or talked to him, or he drove
        self.last_scan = now
        self.last_command = now  # last start or stop request to the LiDAR

        self.state_pub = self.create_publisher(String, '/robot_state', LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.start_scan = self.create_client(Empty, '/start_scan')
        self.stop_scan = self.create_client(Empty, '/stop_scan')
        self.create_service(Trigger, '~/activate', self.on_activate)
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
        self.create_subscription(String, '/voice/state', self.on_voice, LATCHED)
        self.create_subscription(Bool, '/localized', self.on_localized, LATCHED)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            lambda msg: self.activity('initial pose'), 10)
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints'):
            self.create_subscription(
                GoalStatusArray, f'/{action}/_action/status', self.on_goal_status, 10)
        self.create_timer(0.5, self.tick)
        self.set_governor(self.awake_governor)
        self.publish_state()
        self.get_logger().info(
            f'LiDAR off after {self.idle_after:.0f} s without driving, asleep after '
            f'{self.sleep_after:.0f} s without driving, touch or talking')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, state):
        self.state = state
        self.publish_state()
        self.set_governor(self.idle_governor if state == ASLEEP else self.awake_governor)

    def publish_state(self):
        self.state_pub.publish(String(data=self.state))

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
        """Somebody wants the robot to drive: it needs the LiDAR."""
        self.last_drive = self.last_contact = self.now()
        if self.state != ACTIVE:
            self.get_logger().info(f'Active, LiDAR on: {reason}')
            self.starts = 1
            self.command_lidar(self.start_scan)
            self.set_state(ACTIVE)

    def contact(self, reason):
        """Somebody is here: awake, but without driving the LiDAR stays off."""
        self.last_contact = self.now()
        if self.state == ASLEEP:
            self.get_logger().info(f'Awake, LiDAR still off: {reason}')
            self.set_state(IDLE)

    def lidar_off(self, state):
        self.get_logger().info(
            'Asleep' if state == ASLEEP else 'Idle: LiDAR off until he has to drive')
        if self.state == ACTIVE:
            self.pending_goal = None
            self.command_lidar(self.stop_scan)
        self.set_state(state)

    def on_activate(self, _, response):
        self.activity('activate service')
        response.success = True
        return response

    def on_wake(self, _, response):
        self.contact('touched or told to wake up')
        response.success = True
        return response

    def on_sleep(self, _, response):
        response.success = not self.navigating
        if self.navigating:
            response.message = 'A navigation goal is active'
        elif self.state != ASLEEP:
            self.lidar_off(ASLEEP)
        return response

    def on_voice(self, msg):
        # Keeps him awake, but does not wake him: "Good night" is said while he falls asleep.
        if msg.data and self.state != ASLEEP:
            self.last_contact = self.now()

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

    def on_localized(self, msg):
        self.localized = msg.data
        if not msg.data:
            self.was_lost = True

    def on_goal(self, msg):
        if msg == self.resent_goal:
            return  # our own message
        if (self.state != ACTIVE or self.pending_goal is not None or self.scans_missing()
                or not self.localized):
            self.pending_goal = msg
        self.activity('navigation goal')

    def scans_missing(self):
        return self.now() - self.last_scan > 1.0

    def tick(self):
        now = self.now()
        if self.state != ACTIVE:
            # The driver starts scanning by itself when it restarts.
            if now - self.last_command > 5.0 and not self.scans_missing():
                self.command_lidar(self.stop_scan)
            if self.state == IDLE and now - self.last_contact > self.sleep_after:
                self.lidar_off(ASLEEP)
            return

        if self.navigating:
            self.last_drive = self.last_contact = now
        if self.scans_missing():
            if now - self.last_command > self.start_timeout and now - self.last_scan > 3.0:
                self.restart_lidar()
        else:
            self.starts = 0
            # A dozen scans: enough for AMCL to publish the robot's position again.
            # And he must know where he is: a path from a wrong place is useless.
            if (self.pending_goal is not None and self.scans_since_start >= 12
                    and self.localized):
                goal, self.pending_goal = self.pending_goal, None
                if not self.navigating or self.was_lost:
                    self.was_lost = False
                    self.get_logger().info('Ready: sending the navigation goal again')
                    goal.header.stamp = self.get_clock().now().to_msg()
                    self.resent_goal = goal
                    self.goal_pub.publish(goal)
        if now - self.last_drive > self.idle_after:
            self.lidar_off(IDLE)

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
