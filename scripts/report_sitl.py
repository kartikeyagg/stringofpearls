"""Summarise results/sitl.jsonl (ArduCopter SITL missions) as Markdown."""
import json
import sys

import numpy as np

sys.path.insert(0, ".")
from pearls.scenarios import SCENARIOS

rows = [json.loads(x) for x in open(sys.argv[1] if len(sys.argv) > 1 else "results/sitl.jsonl")]
cols = [c for c in (("matched", "base"), ("matched", "guarded"), ("stock", "base"))
        if any((r["limits"], r["controller"]) == c for r in rows)]
print("| Scenario | " + " | ".join(f"{c} controller, {l} limits" for l, c in cols) + " |")
print("|---" * (len(cols) + 1) + "|")


def cell(x):
    if not x:
        return "-"
    return f"{sum(r['success'] for r in x)}/{len(x)}, {min(r['min_sep'] for r in x):.1f} m"


for s in [*SCENARIOS, None]:
    print(f"| {s or '**All**'} | " + " | ".join(
        cell([r for r in rows if (r["limits"], r["controller"]) == c and s in (None, r["scenario"])]) for c in cols) + " |")
print("\nCells: missions succeeded / flown, closest approach of any two airborne drones.")
for c in cols:
    x = [r for r in rows if (r["limits"], r["controller"]) == c]
    print(f"{c}: collisions (<2 m) {sum(r['collision'] for r in x)}, with a healthy drone voted off "
          f"{sum(r['false_cuts'] > 0 for r in x)}, goal error > 6 m {sum(r['arrived'] and r['goal_err'] > 6 for r in x)}, "
          f"nominal rms {np.mean([r['rms_err'] for r in x if r['scenario'] == 'nominal']):.2f} m, "
          f"clock spread p99 max {max(r['skew_p99'] for r in x):.2f} s")
print("autopilot:", {r["autopilot"] for r in rows})
