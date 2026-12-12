#!/usr/bin/env bash
# Attempt to kill all aspects of ROS if it is already running

YELLOW='\033[1;33m'
NC='\033[0m' # NoColor

printf "\n"
printf "${YELLOW}Shutting Down all ROS processes...${NC}\n"

# Grab and save the path to this script
# http://stackoverflow.com/a/246128
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do # resolve $SOURCE until the file is no longer a symlink
  DIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"
  SOURCE="$(readlink "$SOURCE")"
  [[ $SOURCE != /* ]] && SOURCE="$DIR/$SOURCE" # if $SOURCE was a relative symlink, we need to resolve it relative to the path where the symlink file was located
done
SCRIPTDIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"
# echo "${SCRIPTDIR}" # For debugging

# Not set when cron or a service started this.
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
[[ -d ${XDG_RUNTIME_DIR} ]] || unset XDG_RUNTIME_DIR

# run_robot_base.sh waits for this lock, so that the search below can't kill a new start.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/robot-base.lock"
flock --wait 30 9

# This is how ROS normally runs, and the clean way to stop it.
# The rest of this script is for anything started in another way, or left over.
systemctl --user stop robot-base 2>/dev/null

# rplidar_node only stops the lidar motor when it gets SIGINT (Ctrl+C).
# Any other way of killing it leaves the lidar spinning, so stop it first.
if pkill --signal INT -f rplidar_node; then
  echo "Stopping RPLIDAR . . ."
  for _ in {1..10}; do
    pgrep -f rplidar_node >/dev/null || break
    sleep 1
  done
fi
if (pkill --ignore-ancestors -f log.io); then
  while (pgrep --ignore-ancestors -f log.io); do
    echo "Waiting for log.io to close . . ."
    sleep 1
    pkill --signal 9 --ignore-ancestors -f log.io
  done
fi
if (pkill --ignore-ancestors -f robot.launch); then
  while (pgrep --ignore-ancestors -f robot.launch); do
    echo "Waiting for Robot Launch to close . . ."
    sleep 1
    pkill --signal 9 --ignore-ancestors -f robot.launch
  done
fi
if pgrep --ignore-ancestors -f ros2cli.daemon > /dev/null; then
  echo "Stopping ROS2 daemon . . ."
  source "${HOME}/ros2_ws/install/setup.bash"
  timeout 20 ros2 daemon stop
fi
if (pkill --ignore-ancestors -f ros); then
  while (pgrep --ignore-ancestors -f ros); do
    echo "Waiting for leftover ROS nodes to close . . ."
    sleep 1
    pkill --signal 9 --ignore-ancestors -f ros
  done
fi
echo "Everything Killed."
if [[ -f nohup.out ]]; then
  rm nohup.out
fi
"${SCRIPTDIR}/robot_base_cleanup.sh"
