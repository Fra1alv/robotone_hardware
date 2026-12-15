"""
Operator PC side of the real RobotOne: joystick + teleop (+ optional RViz).

The robot computer runs:  ros2 launch robotone_hardware robotone_bringup_launch.py \
                              joystick:=false teleop:=false
Both machines must share the same ROS_DOMAIN_ID and network. Joystick commands reach the
robot as /diff_drive_controller/cmd_vel over ROS 2; if they stop (Wi-Fi drop), the
diff_drive_controller cmd_vel_timeout and the RoboClaw serial timeout stop the motors.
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
    # The only publisher to the controller: the joystick always wins over Nav2.
    ld.add_action(Node(
        package='robotone_hardware',
        executable='cmd_vel_arbiter.py',
        name='cmd_vel_arbiter',
        output='screen',
        remappings=[
            ('joy', '/robotone_joystick'),
            ('cmd_vel_joy', '/cmd_vel_joy'),
            ('cmd_vel_nav', '/cmd_vel_nav'),
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel'),
        ],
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
