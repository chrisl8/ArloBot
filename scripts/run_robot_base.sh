#!/usr/bin/env bash
# Runs ROS in the foreground. This is what the robot-base service runs.
# To start ROS yourself, use ros_start.sh, which starts that service.
#
# Keep "ros" out of this script's name, for the same reason as in robot-base.service.

SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

trap 'exit 130' INT

# ros_kill.sh kills everything that looks like ROS, so wait until it has finished.
# flock runs in the background because a trap can interrupt "wait", but not a command.
LOCK_FILE="${XDG_RUNTIME_DIR:-/tmp}/robot-base.lock"
exec 9>"${LOCK_FILE}"
flock --wait 30 9 &
if ! wait $!; then
  echo "ERROR: ros_kill.sh is still running."
  exit 1
fi
exec 9>&-

if pgrep -f "lib/arlobot_ros/propeller_node" >/dev/null; then
  echo "ERROR: ROS is already running. Stop it with ros_kill.sh first."
  exit 1
fi

# The scripts that find the USB devices need Node.
export NVM_DIR="${NVM_DIR:-${HOME}/.nvm}"
# shellcheck source=/dev/null
[[ -s "${NVM_DIR}/nvm.sh" ]] && . "${NVM_DIR}/nvm.sh"
# shellcheck source=/dev/null
source "${HOME}/ros2_ws/install/setup.bash"
# shellcheck source=scripts/ros_prep.sh
source "${SCRIPTDIR}/ros_prep.sh"

exec ros2 launch arlobot_ros robot_launch.py --noninteractive
