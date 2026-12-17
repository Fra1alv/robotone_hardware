#!/usr/bin/env python3
"""
Decide who drives the robot: the joystick or the navigation.

The teleop node publishes all the time (zeros when nobody drives), so it cannot share the
controller's topic with Nav2. This node is the only one that publishes to the controller:

- Enable button held: the joystick drives, and any running navigation goal is cancelled. Holding
  the button with the stick centred is therefore a stop.
- Otherwise: navigation drives, but only while the joystick is alive, so there is always a way to
  stop it. After a takeover the navigation stays blocked until it has really stopped.
- The robot never drives without its LiDAR: nobody drives until every required sensor is confirmed
  to be working, and the robot stops if one goes quiet. This is also true for the joystick alone.
  The LiDAR is off while the robot is idle; the joystick's button starts it (idle_manager.py).
"""

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

NAV_ACTIONS = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints')


def is_moving(msg):
    return abs(msg.twist.linear.x) > 1e-3 or abs(msg.twist.angular.z) > 1e-3


class Sensor:
    """A sensor that must keep sending before the robot may move."""

    def __init__(self, node, topic, type_name, timeout, confirm_count):
        self.node = node
        self.topic = topic
        self.timeout = timeout
        self.confirm_count = confirm_count
        self.count = 0
        self.last = None
        node.create_subscription(
            get_message(type_name), topic, self.on_message, qos_profile_sensor_data)

    def on_message(self, _):
        self.count = self.count + 1 if self.node.recent(self.last, self.timeout) else 1
        self.last = self.node.now()

    def confirmed(self):
        return self.count >= self.confirm_count and self.node.recent(self.last, self.timeout)


class CmdVelArbiter(Node):

    def __init__(self):
        super().__init__('cmd_vel_arbiter')
        self.enable_button = self.declare_parameter('enable_button', 2).value
        # Seconds without joystick messages before navigation is no longer allowed to drive.
        self.joy_timeout = self.declare_parameter('joy_timeout', 0.5).value
        # Navigation counts as active this long after its last command.
        self.nav_timeout = self.declare_parameter('nav_timeout', 0.5).value
        # Navigation must be stopped for this long after a takeover before it may drive again.
        self.release_time = self.declare_parameter('release_time', 1.0).value

        # Sensors to confirm before moving, as 'topic type'. For the IMU, add:
        # '/imu/data_raw sensor_msgs/msg/Imu'
        sensors = self.declare_parameter(
            'required_sensors', ['/scan sensor_msgs/msg/LaserScan']).value
        # A sensor counts as working after this many messages without a gap of sensor_timeout.
        sensor_timeout = self.declare_parameter('sensor_timeout', 1.0).value
        confirm_count = self.declare_parameter('sensor_confirm_count', 5).value
        self.sensors = [
            Sensor(self, *entry.split(), sensor_timeout, confirm_count)
            for entry in sensors if entry]

        self.held = False
        self.blocked = False
        # False: the robot does not know where he is (place_finder in robotone_navigation)
        self.localized = True
        self.last_joy = None
        self.last_nav = None
        self.last_nav_moving = None
        self.last_cancel = None

        self.pub = self.create_publisher(TwistStamped, 'cmd_vel_out', 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_subscription(TwistStamped, 'cmd_vel_joy', self.on_joy_cmd, 10)
        self.create_subscription(TwistStamped, 'cmd_vel_nav', self.on_nav_cmd, 10)
        self.create_subscription(
            Bool, '/localized', self.on_localized,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cancel_clients = [
            self.create_client(CancelGoal, f'/{name}/_action/cancel_goal')
            for name in NAV_ACTIONS]

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def recent(self, stamp, seconds):
        return stamp is not None and self.now() - stamp < seconds

    def send(self, msg):
        """Publish a command, or a stop if a required sensor is not confirmed."""
        if is_moving(msg):
            missing = [sensor.topic for sensor in self.sensors if not sensor.confirmed()]
            if missing:
                self.get_logger().warn(
                    f'Not moving: waiting for {", ".join(missing)}', throttle_duration_sec=2.0)
                stop = TwistStamped()
                stop.header = msg.header
                msg = stop
        self.pub.publish(msg)

    def cancel_navigation(self):
        self.last_cancel = self.now()
        for client in self.cancel_clients:
            if client.service_is_ready():
                # An empty request (no goal id, no time) cancels every goal.
                client.call_async(CancelGoal.Request())

    def on_joy(self, msg):
        self.last_joy = self.now()
        held = len(msg.buttons) > self.enable_button and bool(msg.buttons[self.enable_button])
        if held and not self.held:
            if self.recent(self.last_nav, self.nav_timeout):
                self.get_logger().info('Joystick takeover: cancelling the navigation goal')
            self.blocked = True
            self.last_nav_moving = self.now()
            self.cancel_navigation()
        self.held = held

    def on_joy_cmd(self, msg):
        # Zeros from a released joystick only pass while navigation is not driving.
        if self.held or not self.nav_allowed() or not self.recent(self.last_nav, self.nav_timeout):
            self.send(msg)

    def on_localized(self, msg):
        self.localized = msg.data

    def nav_allowed(self):
        return (self.localized and not self.held and not self.blocked
                and self.recent(self.last_joy, self.joy_timeout))

    def on_nav_cmd(self, msg):
        self.last_nav = self.now()
        if is_moving(msg):
            if self.blocked and not self.recent(self.last_nav_moving, self.release_time):
                # Quiet long enough since the takeover: this is a new goal.
                self.blocked = self.held
            self.last_nav_moving = self.now()
            if self.blocked and not self.recent(self.last_cancel, 1.0):
                self.cancel_navigation()
        if self.nav_allowed():
            self.send(msg)
        elif not self.recent(self.last_joy, self.joy_timeout):
            # Nothing is forwarded, so the controller's own timeout stops the robot.
            self.get_logger().warn(
                'Navigation blocked: no joystick messages, so there would be no way to stop it',
                throttle_duration_sec=2.0)
        elif not self.localized:
            self.get_logger().warn(
                'Navigation blocked: the robot does not know where he is',
                throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = CmdVelArbiter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
