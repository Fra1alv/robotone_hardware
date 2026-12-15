"""Bring up the real RobotOne: URDF, ros2_control with the RoboClaw, controllers, LiDAR, teleop."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    urdf_path = PathJoinSubstitution([
        FindPackageShare('robotone_description'), 'urdf', 'robotone.urdf.xacro'])

    controllers_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'robotone_controllers.yaml'])

    lidar_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'ydlidar_x4.yaml'])

    rviz_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_visualization'), 'rviz', 'robotone_config.rviz'])

    joystick_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_joystick'), 'launch', 'robotone_joystick_launch.py'])

    teleop_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_teleop'), 'launch', 'robotone_teleop_launch.py'])

    ld = LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=urdf_path, description='URDF path'),
        DeclareLaunchArgument('controllers', default_value=controllers_path,
                              description='ros2_control controllers configuration'),
        DeclareLaunchArgument('joystick', default_value='true', description='Launch joystick'),
        DeclareLaunchArgument('teleop', default_value='true', description='Launch teleop'),
        DeclareLaunchArgument('rviz', default_value='false', description='Run rviz'),
        DeclareLaunchArgument('lidar', default_value='false',
                              description='Run the YDLIDAR X4 driver (needs ydlidar_ros2_driver)'),
        DeclareLaunchArgument('lidar_config', default_value=lidar_config_path,
                              description='YDLIDAR driver parameters'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='Logging level (info or debug)'),
    ])

    # use_gazebo:=false swaps the Gazebo plugin for robotone_hardware/RobotoneSystem.
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('urdf'), ' use_gazebo:=false']), value_type=str)

    robot_state_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    # The controller manager reads the URDF from the /robot_description topic.
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[LaunchConfiguration('controllers')],
        remappings=[('~/robot_description', '/robot_description')],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'],
        output='screen',
    )

    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '60'],
        output='screen',
    )

    # Start the drive controller only after the joint state broadcaster is up.
    diff_drive_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[diff_drive_controller],
        )
    )

    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joystick_launch_file),
        condition=IfCondition(LaunchConfiguration('joystick')),
    )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch_file),
        condition=IfCondition(LaunchConfiguration('teleop')),
    )

    # Publishes /scan in the lidar_link frame, like the simulated LiDAR.
    lidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[LaunchConfiguration('lidar_config')],
        respawn=True,
        respawn_delay=5.0,
        condition=IfCondition(LaunchConfiguration('lidar')),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config_path],
    )

    ld.add_action(robot_state_node)
    ld.add_action(control_node)
    ld.add_action(joint_state_broadcaster)
    ld.add_action(diff_drive_after_broadcaster)
    ld.add_action(lidar_node)
    ld.add_action(joystick_launch)
    ld.add_action(teleop_launch)
    ld.add_action(rviz_node)

    return ld
