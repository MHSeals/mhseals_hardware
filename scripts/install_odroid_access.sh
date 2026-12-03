#!/usr/bin/env bash
# Thin wrapper: the boot-time pin access service is tether's (`tether access install`), from the vessel's pin
# map. The device-tree overlay that enables the PWM controllers is still the board's own step (host/*.dts here,
# built and enabled on the ODROID host).
set -euo pipefail

readonly SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
tether="${SCRIPT_DIR}/../../tether/bin/tether"
[[ -x "${tether}" ]] || tether="${ROS_WS:+${ROS_WS}/src/tether/bin/tether}"
[[ -n "${tether}" && -x "${tether}" ]] || { echo "tether not found (beside this repo in src/, or \$ROS_WS/src/tether)" >&2; exit 1; }

"${tether}" access install
echo "The device-tree overlay is a separate, board-level step (see host/); recreate the container after."
