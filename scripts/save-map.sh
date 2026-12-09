#!/usr/bin/env bash

# Saves the current slam_toolbox map as ~/.arlobot/rosmaps/<name>.posegraph and .data

if [[ $# -ne 1 ]]; then
  echo 'Please provide a map name on the command line.'
  exit 1
fi

if [[ ! ${1} =~ ^[A-Za-z0-9_][A-Za-z0-9_-]*$ ]]; then
  echo 'Map names can only contain letters, numbers, - and _'
  exit 1
fi

# shellcheck source=/home/chrisl8/ros2_ws/install/setup.bash
source "${HOME}/ros2_ws/install/setup.bash"

mkdir -p "${HOME}/.arlobot/rosmaps"
MAP_FILE="${HOME}/.arlobot/rosmaps/${1}"
STARTED=$(mktemp)
trap 'rm -f "${STARTED}"' EXIT

# The timeout is because "ros2 service call" waits forever if slam_toolbox is not running.
OUTPUT=$(timeout 60 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '${MAP_FILE}'}" 2>&1)
echo "${OUTPUT}"

if [[ ${OUTPUT} != *"result=0"* ]]; then
  echo "Saving map ${1} FAILED."
  exit 1
fi
# While slam_toolbox only uses a map, it says that saving worked but writes nothing.
for FILE in "${MAP_FILE}.posegraph" "${MAP_FILE}.data"; do
  if [[ ! -s ${FILE} || ! ${FILE} -nt ${STARTED} ]]; then
    echo "Saving map ${1} FAILED: ${FILE} was not written."
    exit 1
  fi
done
echo "Map ${1} saved."
