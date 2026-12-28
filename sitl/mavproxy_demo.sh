#!/usr/bin/env bash
# Real-time (1x) flight through MAVProxy: ArduCopter SITL <-tcp-> MAVProxy <-udp-> pearls.live pearl.
# Usage: bash sitl/mavproxy_demo.sh [drones] [route length, m]     (needs sitl/build.sh and `pip install MAVProxy`)
set -uo pipefail
N=${1:-3}; LEN=${2:-300}
R=$(cd "$(dirname "$0")/.." && pwd); W=$(mktemp -d); cd "$R"
BG=(); trap 'kill "${BG[@]}" 2>/dev/null' EXIT
for ((i = 0; i < N; i++)); do
  mkdir "$W/d$i"
  HOME_=$(python3 -c "
from pearls.vehicle import to_global; from pearls.agent import slots
la, lo = to_global((slots($N, 'column', 12.0)[$i][0], 0, 0)); print(f'{la*1e-7:.7f},{lo*1e-7:.7f},584,0')")
  printf 'WP_SPD 12\nWP_ACC 5\nWP_ACC_Z 2.5\n' > "$W/d$i/pearl.parm"
  (cd "$W/d$i" && exec "$R/sitl/bin/arducopter" --model + --wipe --instance $i --sysid $((i + 1)) --home "$HOME_" \
     --defaults "$R/sitl/bin/copter.parm,$W/d$i/pearl.parm" > sitl.txt 2>&1 < /dev/null) & BG+=($!)
  sleep 0.3
  (cd "$W/d$i" && exec mavproxy.py --master=tcp:127.0.0.1:$((5760 + 10 * i)) --out=udpout:127.0.0.1:$((14600 + i)) \
     --daemon --non-interactive > mavproxy.txt 2>&1 < /dev/null) & BG+=($!)
done
echo "logs in $W; waiting 50 s for the EKFs to use GPS"; sleep 50
EPOCH=$(date +%s.%N); P=()
for ((i = 0; i < N; i++)); do
  python3 -m pearls.live pearl --id $i -n "$N" --length "$LEN" --epoch "$EPOCH" --master udpin:127.0.0.1:$((14600 + i)) & P+=($!)
done
BG+=("${P[@]}"); wait "${P[@]}"; echo "all pearls landed"
