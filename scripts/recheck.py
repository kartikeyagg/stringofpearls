"""Fresh, scenario-specific seeds with paired controllers. Run from repo root."""

import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run


def execute(cell):
    scenario, seed, method = cell
    options = {"legacy": {"stamp_fix": False}, "fixed": {"stamp_fix": True}}
    if method in options:
        params = options[method]
    else:
        from pearls.sitl import CONTROLLERS

        params = CONTROLLERS[method]
    r = run(scenario, seed=seed, params=params)
    m = evaluate(r)
    m.pop("err")
    m["controller"] = method
    m["cut"] = sorted(
        {
            (j, why)
            for a in r["agents"]
            if a.id not in r["sc"].lost
            for j, why in a.cut_reason.items()
            if j in a.cut
        }
    )
    return json.dumps(
        {k: (None if isinstance(v, float) and math.isnan(v) else v) for k, v in m.items()}, allow_nan=False
    )


def cells(stage):
    if stage == "coupling":
        scenarios = ("nominal", "slow", "erratic", "spoofed", "offline", "outage")
        methods, offset = ("alternating", "trim", "huber"), 101000
    elif stage == "timing":
        scenarios = tuple(SCENARIOS)
        methods, offset = ("fixed", "legacy"), 91000
    else:
        raise ValueError(stage)
    for i in range(4):
        for j, scenario in enumerate(scenarios):
            for method in methods:
                yield scenario, offset + 100 * j + i, method


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("timing", "coupling"))
    parser.add_argument("workers", type=int, nargs="?", default=2)
    parser.add_argument("--output", type=Path, default=Path("results/revision"))
    args = parser.parse_args()
    path = args.output / (args.stage + ".jsonl")
    path.parent.mkdir(exist_ok=True, parents=True)
    previous = set()
    if path.exists():
        for row in map(json.loads, path.read_text().splitlines()):
            previous.add((row["scenario"], row["seed"], row["controller"]))
    jobs = [c for c in cells(args.stage) if c not in previous]
    if jobs:
        with path.open("a") as f, Pool(args.workers) as pool:
            for row in pool.imap(execute, jobs):
                print(row, file=f, flush=True)
