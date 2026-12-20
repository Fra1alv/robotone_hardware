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
After changing the configuration, rebuild and restart the whole computer (`sudo reboot`). Restarting
single services can leave the controllers without their driver.

If a controller does not start within 30 s, the launch stops and the service starts everything again:
without controllers the robot would look ready, but its motors would do nothing.

The services do not start all at once, because that floods the Khadas: the eyes at once, then motors and LiDAR,
map and place, navigation, voice. Each one waits until the step before is ready, but only up to a fixed time after
power-on, so the rest also starts when a step fails (`systemd/start_order.sh`).

Also install `systemd/robotone-logind.conf` (steps in the file). Without it, closing an SSH session on
the robot deletes the shared memory the running nodes use to talk to each other.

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
| `motor_response_min`, `motor_response_max` | `velocity` mode: seconds the fastest and the slowest healthy motor need to reach 63 % of a new speed. Measure them |
| `max_position_error` | `velocity` mode: switch the motors off if a side is this far (wheel rad) outside the positions it may have (0 = no guard) |

## LiDAR (YDLIDAR X4)
`lidar:=true` starts the X4 driver with `config/ydlidar_x4.yaml`. It publishes `/scan` in the
`lidar_link` frame, like the simulated LiDAR. The boot service turns it on; the launch default is
off, so machines without the driver can still run the launch. Connect the adapter board's USB-C
(data) port to the robot's computer; the micro-USB port is for extra 5 V power if needed.

The launch starts the driver through `lidar_motor_start`, which spins the LiDAR up first, also
before every respawn: the driver alone can get stuck on "Failed to start the lidar" with the motor still.

The driver is not in `robotone.repos`, because it needs YDLIDAR's SDK. On the robot's computer:
```bash
git clone https://github.com/YDLIDAR/YDLidar-SDK.git && cd YDLidar-SDK && mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/ydlidar_sdk -DCMAKE_POSITION_INDEPENDENT_CODE=ON
make -j4 install
cd ~/robotone_ws/src && git clone -b humble https://github.com/YDLIDAR/ydlidar_ros2_driver.git
git -C ydlidar_ros2_driver apply ../robotone_hardware/patches/ydlidar_ros2_driver-*.patch
cd ~/robotone_ws && colcon build --symlink-install --packages-select ydlidar_ros2_driver \
  --cmake-args -DCMAKE_PREFIX_PATH=$HOME/ydlidar_sdk -DCMAKE_EXE_LINKER_FLAGS=-L$HOME/ydlidar_sdk/lib
```
The patches:
- `invalid-range-inf`, required for SLAM: without it, beams with no reading are published as 0 m and
  slam_toolbox draws doubled walls.
- `quiet-when-off`: without it the driver writes "Failed to get scan data" about 18 times a second
  while `idle_manager` has switched the LiDAR off. Errors while it should run are still reported.

The mounting position and rotation are in `robotone_description/config/description_config.yaml`
under `robotone.lidar`. The X4's 0 deg points to the robot's right as mounted, hence `offset_yaw: -1.5708`.

## Active, idle and asleep
To save battery, `idle_manager` (started with `lidar:=true`) has three states:

| State | When | LiDAR | Eyes | Processor |
|---|---|---|---|---|
| `active` | Gamepad button, motion command, navigation goal, initial pose | on | open | fast |
| `idle` | 1 minute without driving | **off** | open, he talks and reacts | fast |
| `asleep` | 3 minutes without driving, touch or talking | off | closed | slow |

A touch on the display opens his eyes, but leaves the LiDAR off. It is back about 3 s after
something wants to drive. A goal from RViz (`/goal_pose`) sent while it is off is kept, and sent again
once the LiDAR is back and the robot knows where he is (`/localized`). The RoboClaw, the odometry and
Wi-Fi stay on.

```bash
ros2 service call /idle_manager/activate std_srvs/srv/Trigger  # LiDAR on
ros2 service call /idle_manager/wake std_srvs/srv/Trigger      # awake, LiDAR off
ros2 service call /idle_manager/sleep std_srvs/srv/Trigger     # asleep now
ros2 topic echo /robot_state                                   # current state
```

Change the times with `idle_after:=<seconds>` and `sleep_after:=<seconds>` on the bringup launch.

## IMU (MPU-9250/9255)
The boot service turns it on; the launch default is off. `imu:=true` starts `imu_node`, which reads the
chip on I2C (`/dev/i2c-3`, address 0x68) and publishes `/imu/data_raw`, and the filter in `config/ekf.yaml`. The filter takes the distance from the wheels and
the turning from the IMU, and publishes `odom -> base_link` instead of the controller. The robot must
stand still at the start, so `imu_node` can learn the gyro's offset. If the IMU goes silent, the filter
goes on with the wheels alone. Without `imu:=true` the controller measures everything from the wheels.

Measured on 2026-12-17: turned by about 170 deg in the air, the gyro was less than 1 deg off and the
wheels noticed nothing. In normal driving AMCL's position is about as good without the IMU (4 to 5 cm).

## Who may drive, and when
`cmd_vel_arbiter` is the only publisher to the controller. It runs on the robot (`arbiter:=true`, set
by the boot service; it also starts with the local teleop). Only one may run in the whole network:

- Holding the enable button (X) gives the joystick control and cancels the navigation goal.
- Navigation only drives while the joystick is connected.
- Navigation does not drive while `/localized` is false: the robot does not know where he is. The
  joystick still works. `place_finder` in `robotone_navigation` publishes it; without that node he
  counts as localized.
- **The robot never drives without its LiDAR**, also not with the joystick alone: nobody moves it
  until every sensor in `required_sensors` has sent 5 messages in a row, and it stops if one is
  silent for 1 s. Holding X starts the LiDAR; the robot moves about 4 s later.
  If the robot must not drive without the IMU, add `'/imu/data_raw sensor_msgs/msg/Imu'` to that list.
- **A goal that waits for the joystick or a sensor is cancelled** after `cancel_after` (2 s): when
  it comes back, he does not drive off without warning but waits for a new goal. A shorter gap only
  stops him.

## Velocity mode tuning
`velocity` mode uses the RoboClaw's own speed PID. Tune it in Motion Studio and **Write Settings**,
or the tuning is lost on power off. At start-up the driver reads the PID of both motors and
refuses to start if QPPS is 0, or P and I are both 0.

## Floor calibration
`floor_test` drives a fixed move and prints what the odometry measured. Compare it
with a tape measure. The robot moves on its own, so clear the area first.
```bash
ros2 run robotone_hardware floor_test straight 0.2 5     # about 1 m: checks wheel_radius
ros2 run robotone_hardware floor_test turn 0.5 25.13     # 2 turns: checks wheel_separation_multiplier
```
Skid steer wheels slip sideways when turning, so the effective wheel separation is larger than the
real one. If the robot turns less than the odometry says, multiply `wheel_separation_multiplier`
by (odometry angle / real angle). The current value, 1.36, was measured on 2026-12-14.

## Safety
- **Wheel guard** (`velocity` mode): at every clock (50 times per second) the driver calculates
  where each side may be by now, for the fastest and the slowest healthy motor
  (`motor_response_min`, `motor_response_max`), and compares this with the encoder. It uses the
  commanded speed of every clock, so the ramps for starting and stopping are included. If a side
  is further outside than `max_position_error`, both motors are switched off. RobotOne uses 0.3 rad
  (1.8 cm at the wheel); its largest error on the floor was 0.07 rad on 2026-12-16. This finds swapped encoder or motor wires, a broken encoder wire, a blocked wheel and a broken belt,
  also when the robot should stand still. It does not use a timer: the faster a wheel goes wrong,
  the sooner the limit is reached.

  The motors then stay off, whatever is commanded. The reason is on `/motor_fault` (latched, empty
  if all is well); the eyes show it and the voice says it. After the repair, let go of the
  joystick and call `ros2 service call /reset_motor_fault std_srvs/srv/Trigger`. Restarting the
  driver also clears the fault. Pushing the robot by hand for more than the limit while the driver
  runs is a fault, too.

  The current errors are on `/wheel_position_error` (left, right, in rad): watch them to choose
  the limit. For every rad a wheel turns the commanded way, `position_error_tolerance` (0.25) rad
  of the error is forgiven, so that a small speed error does not add up over a long drive. In
  `duty` mode nothing is measured, so there is no guard.
- After any work on the motor or encoder wires, test with the **wheels in the air** first: the
  guard needs a small movement to see the fault, and with a broken encoder wire it cannot see how
  far the wheel really turned.
- The RoboClaw watchdog (`serial_timeout`) stops the motors if this driver dies or the cable is unplugged.
- Motors stop when the hardware is deactivated, and after `max_consecutive_errors` communication failures.
- In `duty` mode, the joint states are the **commanded** velocities, not measurements, so the odometry is an estimate.

## Tests
`colcon test --packages-select robotone_hardware` runs the protocol tests against a simulated
RoboClaw on a pseudo terminal. No hardware is needed.
