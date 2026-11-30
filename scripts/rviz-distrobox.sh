#!/usr/bin/env bash
# Launch RViz2 on a non-Ubuntu Linux desktop (e.g. Arch/CachyOS) using a
# distrobox running Ubuntu 24.04 with ROS Jazzy, and load navigation.rviz.
#
# One-time setup of the box (NVIDIA users keep --nvidia, others drop it):
#   distrobox create --yes --nvidia -n ros-jazzy -i docker.io/library/ubuntu:24.04
#   then inside it install ros-jazzy-ros-base, ros-jazzy-rviz2 and
#   ros-jazzy-rviz-default-plugins from the ROS apt repository.
#
# The robot must be reachable over the network with DDS (UDP 7400+) allowed
# through the desktop's firewall, e.g.: sudo ufw allow from <robot ip>
#
# Usage: rviz-distrobox.sh [extra rviz2 args...]
#   BOX=other-box-name rviz-distrobox.sh   to use a different box name.
set -euo pipefail

BOX="${BOX:-ros-jazzy}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="${SCRIPT_DIR}/../navigation.rviz"

if ! command -v distrobox >/dev/null 2>&1; then
  echo "distrobox is not installed." >&2
  exit 1
fi

if [[ ! -f "${CONFIG}" ]]; then
  echo "RViz config not found: ${CONFIG}" >&2
  exit 1
fi

CONFIG="$(realpath "${CONFIG}")"

# podman prints a harmless storage graph-driver warning on some systems; hide it.
exec distrobox enter "${BOX}" -- bash -c '
  source /opt/ros/jazzy/setup.bash
  export QT_QPA_PLATFORM=xcb
  exec rviz2 -d "$0" "$@"
' "${CONFIG}" "$@" 2> >(grep -v --line-buffered "graph driver" >&2)
