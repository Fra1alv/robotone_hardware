"""
Bring up the real RobotOne: URDF, ros2_control with the RoboClaw, controllers, LiDAR, teleop.

Runs on the robot, started by systemd/robotone_start.sh (service robotone).
sim:=true runs the same programs on the PC around Gazebo (robotone_gazebo robotone_sim_launch.py): Gazebo is then the
RoboClaw, the IMU chip and the LiDAR, everything else is unchanged.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
    Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command, IfElseSubstitution, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare


def unless_failed(*next_actions):
    """Go on after a spawner, or stop everything: without controllers the motors do nothing."""
    def on_exit(event, context):
        if event.returncode == 0:
            return list(next_actions)
        if context.is_shutdown:
            return []
        return [LogInfo(msg='A controller did not start: stopping, so that the service starts again'),
                Shutdown(reason='a controller did not start')]
    return on_exit


def report_ready(step):
    """Tell the start scripts that a step is done (start_order.sh in robotone_hardware)."""
    def write(context):
        folder = os.environ.get('ROBOTONE_START_DIR', '/dev/shm/robotone_start')
        try:
            os.makedirs(folder, exist_ok=True)
            open(os.path.join(folder, step), 'w').close()
        except OSError as error:
            return [LogInfo(msg=f'Start order: could not report "{step}": {error}')]
    return OpaqueFunction(function=write)


def generate_launch_description():
    urdf_path = PathJoinSubstitution([
        FindPackageShare('robotone_description'), 'urdf', 'robotone.urdf.xacro'])

    controllers_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'robotone_controllers.yaml'])

    lidar_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'ydlidar_x4.yaml'])

    lidar_motor_start = PathJoinSubstitution([
        FindPackagePrefix('robotone_hardware'), 'lib', 'robotone_hardware',
        'lidar_motor_start'])

    rviz_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_visualization'), 'rviz', 'robotone_config.rviz'])

    joystick_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_joystick'), 'launch', 'robotone_joystick_launch.py'])

    teleop_launch_file = PathJoinSubstitution([
        FindPackageShare('robotone_teleop'), 'launch', 'robotone_teleop_launch.py'])

    # Gamepad buttons and speeds. The arbiter reads the enable button from the same file.
    teleop_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'robotone_teleop.yaml'])

    ekf_config_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config', 'ekf.yaml'])

    # Only one of them may publish odom -> base_link: the controller, or the filter with the IMU.
    odom_tf_path = PathJoinSubstitution([
        FindPackageShare('robotone_hardware'), 'config',
        IfElseSubstitution(LaunchConfiguration('imu'), 'with_imu.yaml', 'without_imu.yaml')])

    ld = LaunchDescription([
        DeclareLaunchArgument('urdf', default_value=urdf_path, description='URDF path'),
        DeclareLaunchArgument('controllers', default_value=controllers_path,
                              description='ros2_control controllers configuration'),
        DeclareLaunchArgument('joystick', default_value='true', description='Launch joystick'),
        DeclareLaunchArgument('teleop', default_value='true', description='Launch teleop'),
        DeclareLaunchArgument('arbiter', default_value=LaunchConfiguration('teleop'),
                              description='Decide here who drives: joystick or navigation. '
                                          'Only one may run in the whole network'),
        DeclareLaunchArgument('rviz', default_value='false', description='Run rviz'),
        DeclareLaunchArgument('lidar', default_value='false',
                              description='Run the YDLIDAR X4 driver (needs ydlidar_ros2_driver)'),
        DeclareLaunchArgument('imu', default_value='false',
                              description='Measure turning with the IMU (needs robot_localization)'),
        DeclareLaunchArgument('idle_after', default_value='60.0',
                              description='Seconds without driving before the LiDAR is '
                                          'switched off to save battery (needs lidar:=true)'),
        DeclareLaunchArgument('sleep_after', default_value='180.0',
                              description='Seconds without driving, touch or talking before '
                                          'the robot sleeps (needs lidar:=true)'),
        DeclareLaunchArgument('lidar_config', default_value=lidar_config_path,
                              description='YDLIDAR driver parameters'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='Logging level (info or debug)'),
        DeclareLaunchArgument('sim', default_value='false',
                              description='Gazebo instead of the motors, IMU chip and LiDAR: the controller '
                                          'manager then runs inside Gazebo'),
        DeclareLaunchArgument('use_sim_time', default_value=LaunchConfiguration('sim'),
                              description='Use the clock of the simulation'),
        DeclareLaunchArgument('idle_manager', default_value=LaunchConfiguration('lidar'),
                              description='Run the idle manager (normally with the LiDAR)'),
        DeclareLaunchArgument('imu_driver', default_value=LaunchConfiguration('imu'),
                              description='Run the IMU chip driver (with imu:=true, unless Gazebo is the IMU)'),
        DeclareLaunchArgument('sim_controllers_extra', default_value=odom_tf_path,
                              description='Gazebo only: settings that replace some of the controllers file'),
        DeclareLaunchArgument('controller_timeout', default_value='30',
                              description='Seconds the spawners wait for the controller manager'),
    ])
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}

    # use_gazebo:=false swaps the Gazebo plugin for robotone_hardware/RobotoneSystem. In Gazebo the plugin gets the
    # same controller files as the real controller manager below.
    robot_description = ParameterValue(Command([
        'xacro ', LaunchConfiguration('urdf'), ' use_gazebo:=', LaunchConfiguration('sim'),
        ' sim_controllers:=', LaunchConfiguration('controllers'),
        ' sim_controllers_extra:=', LaunchConfiguration('sim_controllers_extra')]), value_type=str)

    robot_state_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}, sim_time],
    )

    # The controller manager reads the URDF from the /robot_description topic.
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[LaunchConfiguration('controllers'), odom_tf_path],
        remappings=[('~/robot_description', '/robot_description')],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
        condition=UnlessCondition(LaunchConfiguration('sim')),
    )

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', LaunchConfiguration('controller_timeout')],
        output='screen',
        parameters=[sim_time],
    )

    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_drive_controller', '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', LaunchConfiguration('controller_timeout')],
        output='screen',
        parameters=[sim_time],
    )

    # Start the drive controller only after the joint state broadcaster is up.
    diff_drive_after_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=unless_failed(diff_drive_controller),
        )
    )
    check_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=diff_drive_controller,
            on_exit=unless_failed(report_ready('motors')),
        )
    )

    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(joystick_launch_file),
        condition=IfCondition(LaunchConfiguration('joystick')),
    )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(teleop_launch_file),
        launch_arguments={'config_path': teleop_config_path}.items(),
        condition=IfCondition(LaunchConfiguration('teleop')),
    )

    # The only publisher to the controller: the joystick always wins over Nav2.
    cmd_vel_arbiter_node = Node(
        package='robotone_hardware',
        executable='cmd_vel_arbiter',
        name='cmd_vel_arbiter',
        output='screen',
        remappings=[
            ('joy', '/robotone_joystick'),
            ('cmd_vel_joy', '/cmd_vel_joy'),
            ('cmd_vel_nav', '/cmd_vel_nav'),
            ('cmd_vel_free', '/cmd_vel_free'),
            ('cmd_vel_out', '/diff_drive_controller/cmd_vel'),
        ],
        parameters=[teleop_config_path, sim_time],
        respawn=True,
        respawn_delay=1.0,
        condition=IfCondition(LaunchConfiguration('arbiter')),
    )

    # Switches the LiDAR off while the robot does not drive, and lets it sleep later.
    idle_manager_node = Node(
        package='robotone_hardware',
        executable='idle_manager',
        name='idle_manager',
        output='screen',
        parameters=[{
            name: ParameterValue(LaunchConfiguration(name), value_type=float)
            for name in ('idle_after', 'sleep_after')}, sim_time],
        respawn=True,
        respawn_delay=5.0,
        condition=IfCondition(LaunchConfiguration('idle_manager')),
    )

    # Publishes /scan in the lidar_link frame, like the simulated LiDAR.
    lidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        parameters=[LaunchConfiguration('lidar_config')],
        # Spins the LiDAR up before every (re)start: the driver alone can get stuck. It reads the
        # serial port from the same settings file as the driver.
        prefix=[lidar_motor_start, ' ', LaunchConfiguration('lidar_config')],
        respawn=True,
        respawn_delay=5.0,
        condition=IfCondition(LaunchConfiguration('lidar')),
    )

    imu_node = Node(
        package='robotone_hardware',
        executable='imu_node',
        name='imu_node',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(LaunchConfiguration('imu_driver')),
    )

    # Distance from the wheels, turning from the IMU. Without IMU data it goes on with the wheels.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path, sim_time],
        respawn=True,
        respawn_delay=1.0,
        condition=IfCondition(LaunchConfiguration('imu')),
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
    ld.add_action(check_diff_drive)
    ld.add_action(imu_node)
    ld.add_action(ekf_node)
    ld.add_action(lidar_node)
    ld.add_action(idle_manager_node)
    ld.add_action(joystick_launch)
    ld.add_action(teleop_launch)
    ld.add_action(cmd_vel_arbiter_node)
    ld.add_action(rviz_node)

    return ld
