#!/usr/bin/env bash
SCRIPTDIR="$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

STRING=$(jq -r ".arduinoUniqueString" "${HOME}/.arlobot/personalDataForBehavior.json")
LOCATION=$(jq -r ".arduinoStringLocation" "${HOME}/.arlobot/personalDataForBehavior.json")

"${SCRIPTDIR}/find_usb_device.sh" "${STRING}" "${LOCATION}"
