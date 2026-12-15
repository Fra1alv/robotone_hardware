# robotone_hardware

`ros2_control` hardware interface for the real RobotOne. It drives the four wheels through a
Basicmicro **RoboClaw 2x7A** using packet serial, over USB or the S1/S2 TTL UART.

The robot is skid steer, so it has two motor channels:

| Side | RoboClaw channel | Joints |
|---|---|---|
| Left | M2 (`left_channel: 2`) | `front_left_wheel_joint`, `rear_left_wheel_joint` |
| Right | M1 | `front_right_wheel_joint`, `rear_right_wheel_joint` |

## Run
```bash
ros2 launch robotone_hardware robotone_bringup_launch.py
# options: joystick:=false teleop:=false rviz:=true
```

This loads the URDF with `use_gazebo:=false`, so `robotone_description` swaps the Gazebo plugin
for `robotone_hardware/RobotoneSystem`. The controllers come from `config/robotone_controllers.yaml`.

### On the robot's computer, with the joystick on a PC
The robot's computer runs the stack without joystick or teleop. The PC, on the same network,
runs only the joystick, teleop and optionally RViz:
```bash
# PC
ros2 launch robotone_hardware robotone_remote_launch.py   # rviz:=true
```

`systemd/robotone.service` starts the stack on boot. It runs `systemd/robotone_start.sh`, which waits
for the RoboClaw to appear before launching. Install it once on the robot:
```bash
sudo cp ~/robotone_ws/src/robotone_hardware/systemd/robotone.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now robotone
journalctl -u robotone -f          # logs
sudo systemctl stop robotone       # before running the launch by hand (same serial port)
```
After changing the configuration, rebuild and run `sudo systemctl restart robotone`.

## Configuration
All settings are in `robotone_description/config/description_config.yaml` under
`robotone.roboclaw`:

| Parameter | Meaning |
|---|---|
| `serial_port` | Use the `/dev/serial/by-id/...` path; the `ttyACM` number can change |
| `baud_rate` | Only used on the S1/S2 UART; USB ignores it |
| `address` | Packet serial address, `0x80`..`0x87`, as set in Motion Studio |
| `control_mode` | `duty` (open loop, no encoders) or `velocity` (encoders + tuned PID) |
| `max_wheel_velocity` | `duty` mode: wheel rad/s at 100% duty. Measure it |
| `max_duty` | `duty` mode: output limit, 0..1 |
| `encoder_counts_per_rev` | `velocity` mode: quadrature counts per **wheel** revolution (encoder CPR x 4 x gear ratio) |
| `left_channel` | 1 if the left motors are on M1/A-B, 2 if on M2 |
| `invert_left` / `invert_right` | Flip a side that runs backwards, instead of rewiring it |
| `serial_timeout` | Seconds without commands before the RoboClaw stops the motors itself (0 = off) |

## LiDAR (YDLIDAR X4)
`lidar:=true` starts the X4 driver with `config/ydlidar_x4.yaml`. It publishes `/scan` in the
`lidar_link` frame, like the simulated LiDAR. The boot service turns it on; the launch default is
off, so machines without the driver can still run the launch. Connect the adapter board's USB-C
(data) port to the robot's computer; the micro-USB port is for extra 5 V power if needed.

The driver is not in `robotone.repos`, because it needs YDLIDAR's SDK. On the robot's computer:
```bash
git clone https://github.com/YDLIDAR/YDLidar-SDK.git && cd YDLidar-SDK && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/ydlidar_sdk -DCMAKE_POSITION_INDEPENDENT_CODE=ON
make -j4 install
cd ~/robotone_ws/src && git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git
cd ~/robotone_ws && colcon build --symlink-install --packages-select ydlidar_ros2_driver \
  --cmake-args -DCMAKE_PREFIX_PATH=$HOME/ydlidar_sdk -DCMAKE_EXE_LINKER_FLAGS=-L$HOME/ydlidar_sdk/lib
```
The mounting position and rotation are in `robotone_description/config/description_config.yaml`
under `robotone.lidar`. The X4's 0 deg points to the robot's right as mounted, hence `offset_yaw: -1.5708`.

## Velocity mode tuning
`velocity` mode uses the RoboClaw's own speed PID. Tune it in Motion Studio and **Write Settings**,
or the tuning is lost on power off. At start-up the driver reads the PID of both motors and
refuses to start if QPPS is 0, or P and I are both 0.

## Floor calibration
`scripts/floor_test.py` drives a fixed move and prints what the odometry measured. Compare it
with a tape measure. The robot moves on its own, so clear the area first.
```bash
ros2 run robotone_hardware floor_test.py straight 0.2 5     # about 1 m: checks wheel_radius
ros2 run robotone_hardware floor_test.py turn 0.5 25.13     # 2 turns: checks wheel_separation_multiplier
```
Skid steer wheels slip sideways when turning, so the effective wheel separation is larger than the
real one. If the robot turns less than the odometry says, multiply `wheel_separation_multiplier`
by (odometry angle / real angle). The current value, 1.36, was measured on 2026-12-14.

## Safety
- The RoboClaw watchdog (`serial_timeout`) stops the motors if this driver dies or the cable is unplugged.
- Motors stop when the hardware is deactivated, and after `max_consecutive_errors` communication failures.
- In `duty` mode, the joint states are the **commanded** velocities, not measurements, so the odometry is an estimate.

## Tests
`colcon test --packages-select robotone_hardware` runs the protocol tests against a simulated
RoboClaw on a pseudo terminal. No hardware is needed.
