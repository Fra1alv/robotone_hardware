# robotone_hardware

Everything that touches the real RobotOne: the motor driver for the RoboClaw, the program that
decides who may drive, the helpers for the IMU and the LiDAR, the battery saving, and the files
that start the robot when it is switched on.

It runs on the robot's computer (Khadas VIM3). Only one launch file is for the PC: the gamepad.
ROS 2 Jazzy, C++.

## The programs

| Program | What it does |
|---|---|
| `RobotoneSystem` (ros2_control plugin) | Drives the four wheels through the RoboClaw 2x7A, reads the encoders, watches that the wheels obey |
| `cmd_vel_arbiter` | The only sender of velocity commands to the wheel controller: gamepad, navigation or freeing move |
| `idle_manager` | Switches the LiDAR off while the robot does not drive, and lets him sleep later |
| `imu_node` | Reads the MPU-9250/9255/6500 over I2C and publishes `/imu/data_raw` |
| `lidar_motor_start` | Spins the LiDAR up before its driver starts |
| `floor_test` | Drives a fixed move to calibrate the odometry |

## Use

On the robot nothing is started by hand: the service `robotone` starts everything after power-on
(see [Start at power-on](#start-at-power-on)).

On the PC, the gamepad, with RViz if wanted:

```bash
ros2 launch robotone_hardware robotone_remote_launch.py rviz:=true
```

By hand on the robot, after `sudo systemctl stop robotone` (both use the same serial port):

```bash
ros2 launch robotone_hardware robotone_bringup_launch.py joystick:=false teleop:=false arbiter:=true lidar:=true imu:=true
```

| Launch argument | Default | Meaning |
|---|---|---|
| `joystick`, `teleop` | `true` | Read the gamepad here. The service sets both to `false`: the gamepad is on the PC |
| `arbiter` | as `teleop` | Run `cmd_vel_arbiter`. Only one may run in the whole network. The service sets `true` |
| `lidar` | `false` | Run the YDLIDAR X4 driver. The service sets `true` |
| `imu` | `false` | Measure turning with the IMU, through the filter. The service sets `true` |
| `idle_manager` | as `lidar` | Run `idle_manager` |
| `idle_after`, `sleep_after` | `60.0`, `180.0` | Seconds until the LiDAR goes off, and until he sleeps |
| `sim` | `false` | Gazebo is the motors, the IMU chip and the LiDAR; everything else is unchanged. Used by `tools/sim.sh` |
| `rviz` | `false` | Run RViz |
| `lidar_config`, `controllers`, `urdf` | files of this package and of `robotone_description` | Other settings files |
| `controller_timeout` | `30` | Seconds the controllers may take to start |
| `log_level` | `info` | `debug` for more messages of the motor driver |

The launch loads the URDF with `use_gazebo:=false`, so `robotone_description` uses
`robotone_hardware/RobotoneSystem` in place of the Gazebo plugin. If a controller does not start
within 30 s, the launch stops and the service starts everything again: without controllers the
robot would look ready, but its motors would do nothing.

## Who may drive, and when

`cmd_vel_arbiter` is the only publisher to the wheel controller (`/diff_drive_controller/cmd_vel`).

| Input | From | Rule |
|---|---|---|
| `/cmd_vel_joy` | `robotone_teleop` on the PC | Wins while the enable button (X) is held |
| `/cmd_vel_nav` | Navigation | Drives only while gamepad messages arrive, so there is always a way to stop him |
| `/cmd_vel_free` | `get_free` (`robotone_navigation`) | The move that frees him from a wall. Never faster than 0.10 m/s and 0.35 rad/s. While it drives, the navigation is ignored |

- Holding X gives the gamepad control and cancels the navigation goal. Holding X with the stick
  centred is therefore a stop. After that the navigation stays out until it has really stopped.
- While he waits for help (`/help` says `waiting` or `going on`, from `call_for_help` in
  `robotone_navigation`), holding X does not cancel the goal: he goes on when he is free.
- The navigation does not drive while `/localized` is false: the robot does not know where he is.
  The gamepad still works. `place_finder` in `robotone_navigation` publishes it; without that
  program he counts as localized.
- **The robot never drives without its LiDAR**, also not with the gamepad alone: nobody moves him
  until every sensor in `required_sensors` has sent 5 messages in a row, and he stops if one is
  silent for 1 s. Holding X starts the LiDAR; the robot moves about 4 s later.
- **A goal that waits for the gamepad or a sensor is cancelled** after 2 s: when it comes back, he
  does not drive off without warning but waits for a new goal. A shorter gap only stops him.

| Setting of `cmd_vel_arbiter` | Default | Meaning |
|---|---|---|
| `enable_button` | `2` (X) | From `config/robotone_teleop.yaml`, the same file `robotone_teleop` reads |
| `required_sensors` | `['/scan sensor_msgs/msg/LaserScan']` | Topic and type of every sensor that must work. To add the IMU: `'/imu/data_raw sensor_msgs/msg/Imu'` |
| `sensor_confirm_count` | `5` | Messages in a row before a sensor counts as working |
| `sensor_timeout` | `1.0` | Seconds of silence before a sensor is lost |
| `joy_timeout` | `0.5` | Seconds without gamepad messages before the navigation stops |
| `nav_timeout` | `0.5` | The navigation counts as driving this long after a command |
| `release_time` | `1.0` | Seconds of rest after a takeover before the navigation may drive again |
| `cancel_after` | `2.0` | Seconds a goal may wait for the gamepad or a sensor |

A wrong setting ends the program at once with one line that names it. The same is true for
`idle_manager` and `imu_node`.

## Motors (RoboClaw 2x7A)

The robot is skid steer, so it has two motor channels. Packet serial, over USB or the S1/S2 UART.

| Side | RoboClaw channel | Joints |
|---|---|---|
| Left | M2 (`left_channel: 2`) | `front_left_wheel_joint`, `rear_left_wheel_joint` |
| Right | M1 | `front_right_wheel_joint`, `rear_right_wheel_joint` |

The settings are in `robotone_description/config/description_config.yaml` under
`robotone.roboclaw`:

| Setting | Meaning |
|---|---|
| `serial_port` | Use the `/dev/serial/by-id/...` path; the `ttyACM` number can change |
| `baud_rate` | Only used on the S1/S2 UART; USB ignores it |
| `address` | Packet serial address, `0x80` to `0x87`, as set in Motion Studio |
| `control_mode` | `velocity` (encoders and tuned PID, used by RobotOne) or `duty` (open loop, no encoders) |
| `encoder_counts_per_rev` | `velocity` mode: quadrature counts per **wheel** revolution (encoder CPR x 4 x gear ratio) |
| `max_wheel_velocity` | `duty` mode: wheel rad/s at 100 % duty. Measure it |
| `max_duty` | `duty` mode: output limit, 0 to 1 |
| `left_channel` | 1 if the left motors are on M1, 2 if on M2 |
| `invert_left`, `invert_right` | Turn a side around that runs backwards, in place of rewiring it |
| `serial_timeout` | Seconds without commands before the RoboClaw stops the motors itself (0 = off) |
| `motor_response_min`, `motor_response_max` | `velocity` mode: seconds the fastest and the slowest healthy motor need to reach 63 % of a new speed. Measure them |
| `max_position_error` | `velocity` mode: switch the motors off if a side is this far (wheel rad) outside the positions it may have (0 = no guard) |

`velocity` mode uses the RoboClaw's own speed PID. Tune it in Motion Studio and choose **Write
Settings**, or the tuning is lost at power off. At the start the driver reads the PID of both
motors and refuses to start if QPPS is 0, or P and I are both 0. It never commands more than QPPS.

The wheel controller and its limits (0.35 m/s, 1.5 rad/s) are in
`config/robotone_controllers.yaml`.

## Safety

- **Wheel guard** (`velocity` mode): 50 times per second the driver calculates where each side
  may be by now, for the fastest and the slowest healthy motor, and compares this with the
  encoder. It uses the commanded speed of every cycle, so the ramps for starting and stopping are
  included. If a side is further outside than `max_position_error`, both motors are switched off.
  RobotOne uses 0.3 rad (1.8 cm at the wheel); its largest error on the floor was 0.07 rad on
  2026-12-16. This finds swapped encoder or motor wires, a broken encoder wire, a blocked wheel
  and a broken belt, also when the robot should stand still. It does not use a timer: the faster
  a wheel goes wrong, the sooner the limit is reached.

  The motors then stay off, whatever is commanded. The reason is on `/motor_fault` (latched,
  empty if all is well); the eyes show it and the voice says it. After the repair, let go of the
  gamepad and call `ros2 service call /reset_motor_fault std_srvs/srv/Trigger`. Restarting the
  driver also clears the fault. Pushing the robot by hand for more than the limit while the
  driver runs is a fault, too.

  The current errors are on `/wheel_position_error` (left, right, in rad): watch them to choose
  the limit. For every rad a wheel turns the commanded way, `position_error_tolerance` (0.25) rad
  of the error is forgiven, so that a small speed error does not add up over a long drive. In
  `duty` mode nothing is measured, so there is no guard.
- After any work on the motor or encoder wires, test with the **wheels in the air** first: the
  guard needs a small movement to see the fault, and with a broken encoder wire it cannot see how
  far the wheel really turned.
- The RoboClaw's own watchdog (`serial_timeout`) stops the motors if the driver dies or the cable
  is unplugged.
- The wheel controller stops the robot when no command arrives for 0.5 s (`cmd_vel_timeout`).
- The motors stop when the hardware is deactivated, and after `max_consecutive_errors` (10)
  failed messages to the RoboClaw in a row.
- Errors of the RoboClaw itself (over temperature, over current, battery) are written to the log
  only.
- In `duty` mode the joint states are the **commanded** speeds, not measurements, so the odometry
  is an estimate.

## Floor calibration

`floor_test` drives a fixed move and prints what the odometry measured. Compare it with a tape
measure. The robot moves on its own, so clear the area first. It sends its commands straight to
the wheel controller, past `cmd_vel_arbiter`: keep the gamepad idle and send no goal.

```bash
ros2 run robotone_hardware floor_test straight 0.2 5     # about 1 m: checks wheel_radius
ros2 run robotone_hardware floor_test turn 0.5 25.13     # 2 turns: checks wheel_separation_multiplier
```

Skid steer wheels slip sideways when turning, so the wheels act as if they were further apart. If
the robot turns less than the odometry says, multiply `wheel_separation_multiplier` by (odometry
angle / real angle). The current value, 1.36, was measured on 2026-12-14.

## LiDAR (YDLIDAR X4)

`lidar:=true` starts the X4 driver with `config/ydlidar_x4.yaml`. It publishes `/scan` in the
frame `lidar_link`, like the simulated LiDAR. Connect the USB-C (data) port of the adapter board
to the robot's computer.

The launch starts the driver through `lidar_motor_start`, which spins the LiDAR up first, also
before every restart: the driver alone can get stuck on "Failed to start the lidar" with the
motor still. It reads the serial port from the same settings file, so the port is written once.

The driver is not in `robotone.repos`, because it needs YDLIDAR's SDK. `robot_setup/on_robot.sh`
in the workspace installs the SDK and the driver, and applies the two changes in `patches/`:

- `invalid-range-inf`: without it, beams with no reading are published as 0 m and slam_toolbox
  draws doubled walls.
- `quiet-when-off`: without it the driver writes "Failed to get scan data" about 18 times a
  second while `idle_manager` has switched the LiDAR off. Errors while it should run are still
  reported.

The place and the rotation of the LiDAR on the robot are in
`robotone_description/config/description_config.yaml` under `robotone.lidar`. As mounted since
2026-12-16, its 0 degrees point straight ahead (`offset_yaw: 0.0`).

## Active, idle and asleep

To save battery, `idle_manager` has three states. The current one is on `/robot_state` (latched).

| State | When | LiDAR | Eyes | Processor |
|---|---|---|---|---|
| `active` | Gamepad button, motion command, navigation goal, initial pose | on | open | fast |
| `idle` | 1 minute without driving | **off** | open, he talks and reacts | fast |
| `asleep` | 3 minutes without driving, touch or talking | off | closed | slow |

A touch on the display opens his eyes, but leaves the LiDAR off. It is back about 3 s after
something wants to drive. A goal from RViz (`/goal_pose`) sent while it is off is kept, and sent
again once the LiDAR is back and the robot knows where he is (`/localized`). The RoboClaw, the
odometry and Wi-Fi stay on.

If no scans arrive after the LiDAR was started, `idle_manager` starts it again, and if that does
not help it restarts the driver.

```bash
ros2 service call /idle_manager/activate std_srvs/srv/Trigger  # LiDAR on
ros2 service call /idle_manager/wake std_srvs/srv/Trigger      # awake, LiDAR off
ros2 service call /idle_manager/sleep std_srvs/srv/Trigger     # asleep now
ros2 topic echo /robot_state                                   # current state
```

"Fast" and "slow" are the processor governors `performance` and `schedutil` (settings
`awake_governor`, `idle_governor`; `""` leaves the processor alone). Changing them needs `sudo`
without a password, as on the robot. Where that is missing it only prints a warning.

## IMU (MPU-9250/9255)

`imu:=true` starts `imu_node` and the filter of `config/ekf.yaml`. `imu_node` reads the chip on
I2C (`/dev/i2c-3`, address 0x68) 100 times a second and publishes `/imu/data_raw` 50 times a
second. The filter takes the distance from the wheels and the turning from the IMU, and publishes
`odom -> base_link` in place of the wheel controller (`config/with_imu.yaml`,
`config/without_imu.yaml`: never both).

- The robot must stand still for 2 s at the start, so `imu_node` can learn the gyro's offset. It
  keeps learning whenever the wheels stand still.
- If the chip goes silent or restarts, `imu_node` says so, publishes nothing and tries again every
  second. The filter then goes on with the wheels alone.
- The filter also takes the forward speed from `/vo/odom`, the LiDAR scan matching on the Jetson
  (`robotone_rtabmap`). Nobody sends it while that switch is off, and the filter works as if it
  were not there.
- The magnetometer is not used: motors and metal disturb it indoors.

Measured on 2026-12-17: turned by about 170 degrees in the air, the gyro was less than 1 degree
off and the wheels noticed nothing. In normal driving the position is about as good without the
IMU (4 to 5 cm).

| Setting of `imu_node` | Default | Meaning |
|---|---|---|
| `device` | `/dev/i2c-3` | The I2C bus |
| `address` | `104` (0x68) | Address of the chip; 105 with its AD0 pin high |
| `frame_id` | `imu_link` | Frame of the chip in the robot description |
| `gyro_noise`, `accel_noise` | `0.005` rad/s, `0.2` m/s² | What the filter may expect of the measurements |

## Start at power-on

`systemd/robotone.service` runs `systemd/robotone_start.sh`, which waits for the RoboClaw to
appear and then starts the bringup launch with the LiDAR, the IMU and the arbiter, without the
gamepad. `robot_setup/on_robot.sh` in the workspace installs the service; nothing is copied by
hand.

```bash
journalctl -u robotone -f          # what he writes
sudo systemctl stop robotone       # before running the launch by hand
```

- After a change, restart the whole computer (`sudo reboot`). Restarting single services can
  leave the controllers without their driver.
- The services do not start all at once, because that floods the Khadas: the eyes at once, then
  motors and LiDAR, map and place, navigation, voice. Each one waits until the step before is
  ready, but only up to a fixed time after power-on, so the rest also starts when a step fails
  (`systemd/start_order.sh`).
- `systemd/robotone-logind.conf` keeps the shared memory when an SSH session closes. Without it,
  logging out cuts the running programs off from each other.

## Files

```plaintext
robotone_hardware/
├── config/
│   ├── robotone_controllers.yaml   # Wheel controller: wheel size, speed limits, odometry
│   ├── with_imu.yaml               # Who publishes odom -> base_link: the filter ...
│   ├── without_imu.yaml            # ... or the wheel controller
│   ├── ekf.yaml                    # The filter: wheels, IMU, LiDAR scan matching
│   ├── robotone_teleop.yaml        # Gamepad buttons and speeds, for teleop and the arbiter
│   └── ydlidar_x4.yaml             # LiDAR driver, with its serial port
├── include/robotone_hardware/
│   ├── robotone_system.hpp         # Motor driver (ros2_control plugin)
│   ├── roboclaw_serial.hpp         # Messages to and from the RoboClaw, no ROS
│   ├── wheel_guard.hpp             # Do the wheels obey? No ROS
│   ├── cmd_vel_arbiter.hpp         # Who may drive
│   ├── idle_manager.hpp            # Active, idle, asleep
│   ├── imu.hpp                     # The IMU program
│   ├── imu_sample.hpp              # Data bytes of the chip to numbers, no ROS
│   ├── gyro_bias.hpp               # Learns the gyro's offset, no ROS
│   ├── lidar_motor.hpp             # Spins the LiDAR up, no ROS
│   └── floor_test.hpp              # The calibration drive
├── launch/
│   ├── robotone_bringup_launch.py  # Everything on the robot
│   └── robotone_remote_launch.py   # The gamepad on the PC
├── patches/                        # Two changes to the YDLIDAR driver
├── src/                            # One .cpp per header, and one _node.cpp with main() per program
├── systemd/                        # Start at power-on
├── test/                           # See below
├── robotone_hardware.xml           # Tells ros2_control about the motor driver
├── CMakeLists.txt
└── package.xml
```

## Build and check

In the workspace folder:

```bash
colcon build --packages-select robotone_hardware --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select robotone_hardware && colcon test-result --verbose
```

The tests need no robot. They take about two minutes.

| Test | What it checks |
|---|---|
| `test_robotone_system` | The motor driver against a simulated RoboClaw: speeds to counts, channels and directions, limits, encoders to position and speed, the wheel guard, wrong settings |
| `test_roboclaw_serial` | The messages to and from the RoboClaw, with checksums and timeouts |
| `test_wheel_guard` | Healthy driving is no fault; dead encoder, runaway, too fast and too slow are found |
| `test_cmd_vel_arbiter` | Who drives when: takeover, missing gamepad or sensor, lost place, help, wrong settings |
| `test_idle_manager` | Idle, asleep, waking by touch, the kept goal, a LiDAR that does not scan |
| `test_imu_sample`, `test_gyro_bias` | The numbers from the IMU chip and the learning of the gyro's offset |
| `test_lidar_motor` | Spinning the LiDAR up, and finding its port in the settings file |
| `test_floor_test` | The calibration drive: it measures, never drives without the LiDAR, stops when told to |

Not covered by tests, because they need the real parts: the I2C handling of the IMU chip, the
restart of the LiDAR driver, and `/reset_motor_fault`.

## License

GPL-3.0-or-later.
