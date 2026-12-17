"""
Operator PC side of the real RobotOne: joystick + teleop (+ optional RViz).

Everything else runs on the robot: the stack (systemd/robotone_start.sh) with the arbiter, which
decides who drives, and the navigation (robotone_navigation/systemd). Both machines must share the
same ROS_DOMAIN_ID and network. If the joystick messages stop (Wi-Fi drop), the arbiter blocks the
navigation, and the cmd_vel_timeout of the diff_drive_controller stops the motors.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    joystick_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_joystick'), 'launch', 'robotone_joystick_launch.py'])

    teleop_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_teleop'), 'launch', 'robotone_teleop_launch.py'])

    # Real-robot joystick speeds; the simulation uses robotone_teleop's own file.
    teleop_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'robotone_teleop.yaml'])

    rviz_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_visualization'), 'rviz', 'robotone_config.rviz'])

    ld = LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Run RViz (needs robotone_visualization)'),
    ])

    ld.add_action(IncludeLaunchDescription(PythonLaunchDescriptionSource(joystick_launch_file)))
    ld.add_action(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch_file),
        launch_arguments={'config_path': teleop_config_path}.items(),
    ))
    ld.add_action(Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config_path],
    ))
    return ld
