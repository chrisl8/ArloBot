#!/usr/bin/env bash
# This is the primary script to
# Start the entire robot
#
# It starts the robot-base service and shows its log until ROS stops.
# Ctrl+C stops ROS. Closing the terminal does not.
# If ROS is already running as that service, it only shows the log.

YELLOW='\033[1;33m'
LIGHT_PURPLE='\033[1;35m'
NC='\033[0m' # NoColor

SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

printf "\n"
printf "${YELLOW}Starting Robot...${NC}\n"
printf "${LIGHT_PURPLE}Use ros_kill.sh to close.${NC}\n"

# Not set when cron or a service started this.
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
[[ -d ${XDG_RUNTIME_DIR} ]] || unset XDG_RUNTIME_DIR

if ! systemctl --user cat robot-base &>/dev/null; then
  # For example in Docker, where there are no user services.
  echo "The robot-base service is not installed, so running ROS directly."
  trap '"${SCRIPTDIR}/ros_kill.sh"' EXIT
  "${SCRIPTDIR}/run_robot_base.sh"
  exit
fi

property() {
  systemctl --user show --property "$1" --value robot-base
}

systemctl --user start robot-base || exit 1
INVOCATION=$(property InvocationID)

journalctl --user --follow --lines all --output cat "_SYSTEMD_INVOCATION_ID=${INVOCATION}" &
LOGGER=$!
# The old web server waits until everything that can write to it has ended.
trap 'kill "${LOGGER}" 2>/dev/null' EXIT
trap 'exit 143' TERM
trap 'echo "Stopping ROS . . ."; systemctl --user stop robot-base; exit 130' INT

while [[ $(property InvocationID) == "${INVOCATION}" && $(property ActiveState) =~ ^(active|activating|deactivating)$ ]]; do
  # In the background, because a trap can interrupt "wait", but not a command.
  sleep 1 &
  wait $!
done
sleep 1 # Let the end of the log arrive

[[ $(property Result) == success ]]
