cmake_minimum_required(VERSION 3.8)
project(robotone_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# RoboClaw packet serial driver (no ROS dependencies)
add_library(roboclaw_serial STATIC src/roboclaw_serial.cpp)
target_compile_features(roboclaw_serial PUBLIC cxx_std_17)
set_target_properties(roboclaw_serial PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(roboclaw_serial PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# ros2_control plugin
add_library(${PROJECT_NAME} SHARED src/robotone_system.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} PUBLIC
  roboclaw_serial
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS})

pluginlib_export_plugin_description_file(hardware_interface robotone_hardware.xml)

# IMU
add_executable(imu_node src/imu.cpp src/imu_node.cpp)
target_compile_features(imu_node PUBLIC cxx_std_17)
target_include_directories(imu_node PRIVATE include)
target_link_libraries(imu_node rclcpp::rclcpp ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

# Joystick or navigation: who drives
add_executable(cmd_vel_arbiter src/cmd_vel_arbiter.cpp src/cmd_vel_arbiter_node.cpp)
target_compile_features(cmd_vel_arbiter PUBLIC cxx_std_17)
target_include_directories(cmd_vel_arbiter PRIVATE include)
target_link_libraries(cmd_vel_arbiter rclcpp::rclcpp
  ${action_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

# LiDAR off while he does not drive, and sleep
add_executable(idle_manager src/idle_manager.cpp src/idle_manager_node.cpp)
target_compile_features(idle_manager PUBLIC cxx_std_17)
target_include_directories(idle_manager PRIVATE include)
target_link_libraries(idle_manager rclcpp::rclcpp
  ${action_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})

# Spins the LiDAR up before its driver starts (no ROS dependencies)
add_executable(lidar_motor_start src/lidar_motor.cpp src/lidar_motor_start.cpp)
target_compile_features(lidar_motor_start PUBLIC cxx_std_17)
target_include_directories(lidar_motor_start PRIVATE include)

# Drives a fixed move, to calibrate the odometry
add_executable(floor_test src/floor_test.cpp src/floor_test_node.cpp)
target_compile_features(floor_test PUBLIC cxx_std_17)
target_include_directories(floor_test PRIVATE include)
target_link_libraries(floor_test rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

install(TARGETS cmd_vel_arbiter floor_test idle_manager imu_node lidar_motor_start
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS roboclaw_serial ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config launch systemd DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_roboclaw_serial test/test_roboclaw_serial.cpp)
  target_link_libraries(test_roboclaw_serial roboclaw_serial util)
  ament_add_gtest(test_robotone_system test/test_robotone_system.cpp TIMEOUT 120)
  target_link_libraries(test_robotone_system ${PROJECT_NAME} util)
  ament_add_gtest(test_wheel_guard test/test_wheel_guard.cpp)
  target_include_directories(test_wheel_guard PRIVATE include)
  ament_add_gtest(test_gyro_bias test/test_gyro_bias.cpp)
  target_include_directories(test_gyro_bias PRIVATE include)
  ament_add_gtest(test_imu_sample test/test_imu_sample.cpp)
  target_include_directories(test_imu_sample PRIVATE include)
  ament_add_gtest(test_cmd_vel_arbiter test/test_cmd_vel_arbiter.cpp src/cmd_vel_arbiter.cpp)
  target_include_directories(test_cmd_vel_arbiter PRIVATE include)
  target_link_libraries(test_cmd_vel_arbiter rclcpp::rclcpp
    ${action_msgs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

  ament_add_gtest(test_idle_manager test/test_idle_manager.cpp src/idle_manager.cpp)
  target_include_directories(test_idle_manager PRIVATE include)
  target_link_libraries(test_idle_manager rclcpp::rclcpp
    ${action_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})

  ament_add_gtest(test_lidar_motor test/test_lidar_motor.cpp src/lidar_motor.cpp)
  target_include_directories(test_lidar_motor PRIVATE include)
  target_link_libraries(test_lidar_motor util)
  target_compile_definitions(test_lidar_motor PRIVATE
    SETTINGS_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/ydlidar_x4.yaml")
  ament_add_gtest(test_floor_test test/test_floor_test.cpp src/floor_test.cpp TIMEOUT 120)
  target_include_directories(test_floor_test PRIVATE include)
  target_link_libraries(test_floor_test rclcpp::rclcpp
    ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_srvs_TARGETS})

  find_package(ament_lint_auto REQUIRED)
  # The copyright check does not know the wording of the GPL notice in these files.
  set(ament_cmake_copyright_FOUND TRUE)
  # Formatting linters follow the style of the other RobotOne packages, not ament's.
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle std_msgs std_srvs)
ament_package()
