#!/usr/bin/env bash
# Install the official x86-64 SITL executable used for the revision.
set -euo pipefail
cd "$(dirname "$0")/.."
[[ "$(uname -sm)" == "Linux x86_64" ]] || { echo "Use sitl/build.sh for this platform."; exit 1; }
if [[ ! -x .venv/bin/python ]]; then python3 -m venv .venv; fi
.venv/bin/python -m pip install -r requirements.txt pymavlink==2.4.50 MAVProxy==1.8.75 pyserial==3.5
mkdir -p sitl/bin
tmp=$(mktemp -d)
cd "$tmp"
curl -fsSLo arducopter https://firmware.ardupilot.org/Copter/stable-4.7.3/SITL_x86_64_linux_gnu/arducopter
curl -fsSLo copter.parm https://raw.githubusercontent.com/ArduPilot/ardupilot/Copter-4.7.3/Tools/autotest/default_params/copter.parm
sha256sum -c <<'CHECK'
37e8502e9dd7ed19f4e825c37e2992f4128d41f1cc92837c1dc07a172b62cb1e  arducopter
5e01345b45d1c6190b28bece5638bbdd4cf1cce35e05bbbf480ab24d2b51aa0e  copter.parm
CHECK
cd - >/dev/null
install -m 755 "$tmp/arducopter" sitl/bin/
install -m 644 "$tmp/copter.parm" sitl/bin/
