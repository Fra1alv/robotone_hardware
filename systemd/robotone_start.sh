#!/usr/bin/env bash
# Start the RobotOne stack on the robot's computer. Used by robotone.service.
#
# The joystick and teleop run on the remote PC (robotone_remote_launch.py), so they are off here. The
# arbiter, which decides who may drive, runs here. The LiDAR and the IMU are on.
# Extra arguments are passed on to the launch file: imu:=false turns from the wheels alone.
set -eo pipefail

WS="${ROBOTONE_WS:-$HOME/robotone_ws}"
PORT="${ROBOTONE_SERIAL_PORT:-/dev/serial/by-id/usb-Basicmicro_Inc._USB_Roboclaw_2x7A-if00}"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# The driver gives up if the RoboClaw is missing at start, so wait for it.
if [ ! -e "$PORT" ]; then
  echo "Waiting for the RoboClaw at $PORT ..."
  until [ -e "$PORT" ]; do sleep 2; done
  sleep 2  # let the USB device settle
fi
echo "RoboClaw found, starting the robot stack."

exec ros2 launch robotone_hardware robotone_bringup_launch.py \
  joystick:=false teleop:=false arbiter:=true lidar:=true imu:=true "$@"
