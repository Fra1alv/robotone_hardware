#!/usr/bin/env python3
"""
Spin up the YDLIDAR X4, then run the given command (the LiDAR driver).

ydlidar_ros2_driver sometimes fails with "Failed to start the lidar" while the
motor stands still, and then every retry fails too (seen 2026-12-15, cause not
found). Switching the motor on directly over the DTR line got it going again.
robotone_bringup_launch.py uses this as the driver's prefix, so it also runs
before every respawn. The command runs even if the LiDAR did not spin up.

Usage:  lidar_motor_start.py [command [arguments...]]
"""
import os
import sys
import time

import serial

PORT = ('/dev/serial/by-id/'
        'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0')
BAUD_RATE = 128000
START_SCAN = b'\xa5\x60'
STOP_SCAN = b'\xa5\x65'
PACKET_HEADER = b'\xaa\x55'
MIN_PACKETS = 100  # a spinning X4 sends about 140 per second
ATTEMPTS = 2
ATTEMPT_TIME = 5.0  # seconds


def spin_up(port):
    """Switch the motor on and return the number of scan packets received."""
    port.write(STOP_SCAN)
    time.sleep(0.3)
    port.dtr = False
    time.sleep(0.5)
    port.dtr = True
    time.sleep(1.5)
    port.reset_input_buffer()
    port.write(START_SCAN)
    packets = 0
    end = time.monotonic() + ATTEMPT_TIME
    while packets < MIN_PACKETS and time.monotonic() < end:
        packets += port.read(4096).count(PACKET_HEADER)
    port.write(STOP_SCAN)
    port.flush()
    return packets


def start_motor():
    """Try to get scan data. Return True if it arrived."""
    try:
        with serial.Serial(PORT, BAUD_RATE, timeout=0.2, write_timeout=1.0) as port:
            for attempt in range(1, ATTEMPTS + 1):
                packets = spin_up(port)
                print(f'LiDAR motor start, attempt {attempt}: {packets} scan packets',
                      flush=True)
                if packets >= MIN_PACKETS:
                    return True
    except (OSError, serial.SerialException) as error:
        print(f'LiDAR motor start failed: {error}', flush=True)
        return False
    print('LiDAR motor did not start: check its power and cable.', flush=True)
    return False


def main():
    """Spin up the LiDAR and replace this process with the command, if any."""
    try:
        started = start_motor()
    except KeyboardInterrupt:
        return 1
    if len(sys.argv) > 1:
        os.execvp(sys.argv[1], sys.argv[1:])
    return 0 if started else 1


if __name__ == '__main__':
    sys.exit(main())
