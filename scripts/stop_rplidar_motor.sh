#!/usr/bin/env bash
# Stop the RPLIDAR's motor directly over its serial port, without ROS.
#
# The A3 keeps spinning until it is told to stop or loses power. rplidar_node
# only stops the motor when it exits cleanly on SIGINT, so if it is killed any
# other way (SIGTERM, SIGKILL, a crash) the lidar is left spinning. This script
# is the backstop: ros_kill.sh runs it after shutting ROS down, and the Node
# server runs it periodically whenever ROS is not running.
#
# It does nothing if rplidar_node is running, so it can never stop a lidar that
# ROS is using.

if [[ $(jq '.hasRPLIDAR' "${HOME}/.arlobot/personalDataForBehavior.json") != true ]]; then
  exit 0
fi

if pgrep -f rplidar_node >/dev/null; then
  echo "rplidar_node is running, leaving the RPLIDAR alone."
  exit 0
fi

# Grab and save the path to this script
# http://stackoverflow.com/a/246128
SOURCE="${BASH_SOURCE[0]}"
while [ -h "$SOURCE" ]; do # resolve $SOURCE until the file is no longer a symlink
  DIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"
  SOURCE="$(readlink "$SOURCE")"
  [[ $SOURCE != /* ]] && SOURCE="$DIR/$SOURCE" # if $SOURCE was a relative symlink, we need to resolve it relative to the path where the symlink file was located
done
SCRIPTDIR="$(cd -P "$(dirname "$SOURCE")" && pwd)"

RPLIDAR_PORT=$("${SCRIPTDIR}/find_RPLIDAR.sh")
if ! [[ ${RPLIDAR_PORT} == /dev/* ]]; then
  echo "RPLIDAR not found."
  exit 0
fi

RPLIDAR_BAUDRATE=$(jq '.rplidarBaudrate' "${HOME}/.arlobot/personalDataForBehavior.json")

python3 - "${RPLIDAR_PORT}" "${RPLIDAR_BAUDRATE}" <<'PYTHON'
import sys
import time

import serial


def packet(cmd, payload=b""):
    """RPLIDAR command: 0xA5, cmd, [size, payload], checksum (XOR of all bytes)."""
    data = bytes([0xA5, cmd])
    if payload:
        data += bytes([len(payload)]) + payload
        checksum = 0
        for byte in data:
            checksum ^= byte
        data += bytes([checksum])
    return data


port = serial.Serial(sys.argv[1], int(sys.argv[2]), timeout=1)
# Stop scanning first, as the SDK does before changing the motor speed.
port.write(packet(0x25))  # STOP
time.sleep(0.05)
# Different models use different motor controls, so send all of them.
# Unsupported commands are ignored by the lidar.
port.write(packet(0xA8, b"\x00\x00"))  # HQ_MOTOR_SPEED_CTRL: 0 rpm (A3 and newer)
time.sleep(0.05)
port.write(packet(0xF0, b"\x00\x00"))  # SET_MOTOR_PWM: 0 (A2 with accessory board)
time.sleep(0.05)
port.dtr = True  # A1 and older A2: DTR high turns the motor off
port.flush()
port.close()
print(f"Sent motor stop to RPLIDAR on {sys.argv[1]}")
PYTHON
