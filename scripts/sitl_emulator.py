"""The SITL study's missions on the emulator, for comparison -> results/sitl_emulator.jsonl"""
import json
import os
import sys
from multiprocessing import Pool

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run
from pearls.sitl import CONTROLLERS


def one(job):
    s, c, seed, n = job
    m = evaluate(run(s, n=n, seed=seed, params=CONTROLLERS[c], t_max=420.0 + 20 * (n - 5)))
    m.pop("err")
    return json.dumps(dict(m, controller=c))


if __name__ == "__main__":
    jobs = [(s, c, d, 5) for s in SCENARIOS for c in ("base", "guarded", "jerk_aware") for d in range(8)]
    jobs = [(s, "jerk_aware", d, 15) for s in SCENARIOS for d in range(3)] + jobs
    out = os.path.join(ROOT, "results", "sitl_emulator.jsonl")  # finished runs are kept; delete the file to start over
    done = {(r["scenario"], r["controller"], r["seed"], r["n"]) for r in map(json.loads, open(out))} if os.path.exists(out) else set()
    jobs = [j for j in jobs if j not in done]
    with Pool() as p, open(out, "a") as f:
        for line in p.imap_unordered(one, jobs):
            f.write(line + "\n")
            f.flush()
