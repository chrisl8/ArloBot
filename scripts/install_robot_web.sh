#!/usr/bin/env bash
# Installs or updates the new web interface (robot-web/) and the two systemd user services.
# setup-jazzy.sh runs this. You can also run it alone after a git pull. It doesn't need sudo.

set -e

REPO="${HOME}/ArloBot" # The service files expect it here too

export NVM_DIR="${NVM_DIR:-${HOME}/.nvm}"
# shellcheck source=/dev/null
[[ -s "${NVM_DIR}/nvm.sh" ]] && . "${NVM_DIR}/nvm.sh"
# shellcheck source=/dev/null
source "${HOME}/ros2_ws/install/setup.bash"

cd "${REPO}/robot-web"
npm ci
npm run build
# This one needs ROS, and can take some minutes on a Pi.
cd ros
npm ci

export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
if ! systemctl --user show-environment >/dev/null 2>&1; then
  echo "There is no systemd for this user here (normal in Docker), so the services are not installed."
  exit 0
fi

mkdir -p "${HOME}/.config/systemd/user"
ln -sf "${REPO}/systemd/robot-base.service" "${REPO}/systemd/robot-web.service" "${HOME}/.config/systemd/user/"
systemctl --user daemon-reload
# Start this user's services on boot, and not only after a login.
if ! loginctl enable-linger; then
  echo "Run this, or the web interface will not start on boot: sudo loginctl enable-linger $(whoami)"
fi
systemctl --user enable robot-web
systemctl --user restart robot-web
