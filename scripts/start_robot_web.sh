#!/usr/bin/env bash
# Starts the new web interface (robot-web/) for the real robot, beside the old one.
# Stop it with Ctrl+C. See robot-web/README.md for how to install it.

SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
WEBDIR="$(dirname "${SCRIPTDIR}")/robot-web"

if [[ ! -e "${WEBDIR}/web/dist/index.html" || ! -d "${WEBDIR}/ros/node_modules/rclnodejs" ]]; then
  echo "robot-web is not installed. Follow \"On the robot\" in ${WEBDIR}/README.md"
  exit 1
fi

export NVM_DIR="${NVM_DIR:-${HOME}/.nvm}"
# shellcheck source=/dev/null
[[ -s "${NVM_DIR}/nvm.sh" ]] && . "${NVM_DIR}/nvm.sh"
# shellcheck source=/dev/null
source "${HOME}/ros2_ws/install/setup.bash"

export ROBOT_WEB_ROBOT=ros
export ROBOT_WEB_HOST="${ROBOT_WEB_HOST:-0.0.0.0}"

# ros_kill.sh kills everything with "ros" in its command line, and this must keep running.
# So don't put that in the arguments here.
exec node "${WEBDIR}/server/src/main.ts"
