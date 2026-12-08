#!/usr/bin/env bash
# Runs after ROS has stopped, from the robot-base service and from ros_kill.sh.

SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

# Backstop in case rplidar_node died without stopping the motor.
"${SCRIPTDIR}/stop_rplidar_motor.sh"

# USB Relay Controller
if [[ $(jq '.useUSBrelay' "${HOME}/.arlobot/personalDataForBehavior.json") == true ]]; then
  echo "Turning off all relays"
  PATH="${PATH}:${HOME}/.nvm/current/bin" "${SCRIPTDIR}/switch_relay_name.sh" all off
fi
exit 0
