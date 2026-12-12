#!/usr/bin/env bash
SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

"${SCRIPTDIR}/find_usb_device.sh" Propeller_QuickStart
