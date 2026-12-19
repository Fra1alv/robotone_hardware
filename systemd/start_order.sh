# shellcheck shell=bash
# The services start one after the other, so that the robot's computer is not flooded after power-on:
#   eyes (at once, they show "Getting ready...") | motors and LiDAR -> map and place -> navigation -> voice
# Read by the start scripts (source). Every step reports with a small file when it is ready. The files are
# in memory, so they are gone after a restart of the computer.
#
#   wait_for <step> <seconds>   waits for a step, but not longer than <seconds> after power-on. So the rest
#                               also starts when a step fails, and a later start by hand never waits.
START_DIR="${ROBOTONE_START_DIR:-/dev/shm/robotone_start}"

wait_for() {
  local up
  while [ ! -e "$START_DIR/$1" ]; do
    read -r up _ < /proc/uptime
    up="${up%.*}"
    if [ "$up" -ge "$2" ]; then
      echo "Start order: '$1' is not ready $up s after power-on, going on without it."
      return 0
    fi
    sleep 0.5
  done
  echo "Start order: '$1' is ready."
}
