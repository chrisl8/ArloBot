#!/usr/bin/env bash
SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

# Called by check_hardware.sh, ros_prep.sh and PropellerSerialTest.sh, which use its output
# as the port name. Older boards call themselves "Propeller_Activity_Board".
"${SCRIPTDIR}/find_usb_device.sh" Propeller_Activity_Brd || "${SCRIPTDIR}/find_usb_device.sh" Propeller_Activity_Board
