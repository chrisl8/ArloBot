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

# Find the port directly rather than with find_RPLIDAR.sh, which needs node on
# the PATH. Same USB ID that find_RPLIDAR.sh looks for.
RPLIDAR_PORT=$(readlink -f /dev/serial/by-id/*CP2102_USB_to_UART_Bridge_Controller* 2>/dev/null | head -1)
if ! [[ ${RPLIDAR_PORT} == /dev/* ]]; then
  echo "RPLIDAR not found."
  exit 0
fi

RPLIDAR_BAUDRATE=$(jq '.rplidarBaudrate' "${HOME}/.arlobot/personalDataForBehavior.json")

python3 - "${RPLIDAR_PORT}" "${RPLIDAR_BAUDRATE}" <<'PYTHON'
import sys
import time

import serial

# These are the exact bytes and timing Slamtec's SDK uses to stop the A3
# (captured with strace from rplidar_node's /stop_motor service).
#
# DTR must be cleared, as the SDK does right after opening the port: the A3
# ignores the motor PWM command while DTR is asserted, and pyserial asserts
# DTR on open by default.
port = serial.Serial()
port.port = sys.argv[1]
port.baudrate = int(sys.argv[2])
port.timeout = 1
port.dtr = False
port.open()
time.sleep(0.05)
port.write(b"\xa5\x25")  # STOP scanning
time.sleep(0.1)
port.write(b"\xa5\xf0\x02\x00\x00\x57")  # SET_MOTOR_PWM 0
time.sleep(0.05)
port.close()
print(f"Sent motor stop to RPLIDAR on {sys.argv[1]}")
PYTHON
