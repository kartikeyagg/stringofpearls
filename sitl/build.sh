#!/usr/bin/env bash
# Build ArduCopter SITL from source into sitl/bin (Linux; needs git, g++, python3).
# Usage: bash sitl/build.sh [ardupilot tag] [clone directory]
set -euo pipefail
TAG=${1:-Copter-4.7.3}
HERE=$(cd "$(dirname "$0")" && pwd)
SRC=${2:-$HERE/bin/ardupilot}
mkdir -p "$HERE/bin"
python3 -m pip install -q 'empy==3.3.4' pexpect future setuptools packaging dronecan
[ -d "$SRC" ] || git clone -q --depth 1 -b "$TAG" https://github.com/ArduPilot/ardupilot.git "$SRC"
cd "$SRC"
git submodule update --init --recursive --depth 1
./waf configure --board sitl
./waf copter
cp build/sitl/bin/arducopter Tools/autotest/default_params/copter.parm "$HERE/bin/"
echo "installed $HERE/bin/arducopter ($TAG)"
