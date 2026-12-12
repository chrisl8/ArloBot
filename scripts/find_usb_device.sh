#!/usr/bin/env bash
# Prints the /dev path of the first USB serial device (/dev/ttyUSB*, /dev/ttyACM*)
# whose udev property KEY contains STRING. KEY defaults to ID_MODEL.
# Prints nothing and exits 1 when no device matches.
# Callers capture its output as a port name, so it must write nothing else to STDOUT.
#
# Usage: find_usb_device.sh STRING [KEY]
# e.g.   find_usb_device.sh CP2102_USB_to_UART_Bridge_Controller

STRING="${1}"
KEY="${2:-ID_MODEL}"
if [[ -z ${STRING} ]]; then
  echo "Usage: find_usb_device.sh STRING [KEY]" >&2
  exit 2
fi

shopt -s nullglob
for DEVICE in /dev/ttyUSB* /dev/ttyACM*; do
  VALUE=$(udevadm info --query=property --name="${DEVICE}" 2>/dev/null | sed -n "s/^${KEY}=//p")
  if [[ ${VALUE} == *"${STRING}"* ]]; then
    echo "${DEVICE}"
    exit 0
  fi
done
exit 1
