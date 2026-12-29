"""Resumable Monte-Carlo study.  python scripts/study.py OUT.jsonl GROUP SEEDS [WORKERS]
Finished (group, scenario, n, eta, shape, variant, seed) cells are skipped on re-run."""
import os, sys
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"): os.environ[k] = "1"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import json
from multiprocessing import Pool
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run
from pearls.airframes import AIRFRAMES, v_headway

FAULTS = ["slow", "stalled", "drift", "erratic", "spoofed", "offline", "landing", "outage", "cascade"]

def cells(group, seeds):
    d = dict(n=5, eta=1.0, shape="column", variant="full")
    if group == "dev":
        g = [dict(d, scenario=s, eta=e) for e in (1.0, 2.0, 3.0) for s in ("nominal", "drift", "spoofed", "erratic", "outage", "stalled")]
    elif group == "dev2":
        g = [dict(d, scenario=s, n=n) for n in (7, 10) for s in ("nominal", "drift")] + [dict(d, scenario="stalled")] \
            + [dict(d, scenario=s, eta=2.0) for s in ("stalled", "outage")]
    elif group == "main":
        g = [dict(d, scenario=s) for s in SCENARIOS]
    elif group == "tight":
        g = [dict(d, scenario=s) for s in ("stalled", "crash", "outage", "offline", "landing", "slow_temporary")]
    elif group == "noise":
        g = [dict(d, scenario=s, eta=e) for e in (0.0, 0.5, 1.0, 2.0, 3.0, 4.0) for s in FAULTS]
    elif group == "ablation":
        g = [dict(d, scenario=s, variant=v) for v in ("full", "no_speed", "no_heal", "rigid", "leader_follower")
             for s in ["nominal"] + FAULTS]
    elif group == "size":
        g = [dict(d, scenario=s, n=n) for n in (5, 7, 10) for s in ("nominal", "slow", "drift", "offline", "landing")]
    elif group == "shape":
        g = [dict(d, scenario=s, shape=h) for h in ("column", "line", "vee") for s in ("nominal", "slow", "drift", "offline", "landing")]
    elif group == "fleet":    # every scenario x airframe x cruise speed x link length
        g = [dict(d, scenario=s, frame=f, speed=v, spacing=x, barrier="rss") for f in FRAMES for v in SPEEDS
             for x in GAPS for s in SCENARIOS]
    elif group == "fleet_cv":  # ablation: closing-speed barrier that assumes the drone ahead keeps its speed
        g = [dict(d, scenario=s, frame=f, speed=v, spacing=x, barrier="cv") for f in FRAMES for v in SPEEDS
             for x in GAPS for s in SCENARIOS]
    return [dict(c, seed=s) for s in range(SEED0, SEED0 + seeds) for c in g]

FRAMES, SPEEDS, GAPS = list(AIRFRAMES), (2.0, 5.0, 10.0), (5.0, 10.0, 20.0)

SEED0 = int(os.environ.get("SEED0", 2000))   # development used seeds < 2000; the paper uses 2000+
KEY = ("scenario", "n", "eta", "shape", "variant", "seed", "frame", "speed", "spacing", "barrier")
def key(c): return tuple(c.get(k) for k in KEY)

def one(c):
    try:
        kw = dict(params=dict(stamp_fix=False))  # reproduce the historical first study
        if c.get("frame"):
            kw = dict(frame=c["frame"], speed=c["speed"], spacing=c["spacing"],
                      params=dict(rss=False) if c["barrier"] == "cv" else None)
        r = run(c["scenario"], n=c["n"], eta=c["eta"], seed=c["seed"], variant=c["variant"], shape=c["shape"], **kw)
        m = evaluate(r); m.pop("err")
        if c.get("frame"): m["barrier"] = c["barrier"]
        m["reasons"] = [a.cut_reason for a in r["agents"]]
        return m
    except Exception as e:
        return dict(c, error=repr(e))

if __name__ == "__main__":
    out, groups, seeds = sys.argv[1], sys.argv[2].split(","), int(sys.argv[3])
    done = set()
    if os.path.exists(out):
        for line in open(out):
            c = json.loads(line)
            if "error" not in c: done.add(key(c))
    todo, seen = [], set(done)
    for g in groups:
        for c in cells(g, seeds):
            if key(c) not in seen:
                seen.add(key(c)); todo.append(c)
    print(len(todo), "runs to do", flush=True)
    with Pool(int(sys.argv[4]) if len(sys.argv) > 4 else 7) as pool, open(out, "a") as f:
        for i, m in enumerate(pool.imap_unordered(one, todo)):
            f.write(json.dumps(m) + "\n"); f.flush()
            if (i + 1) % 100 == 0: print(i + 1, flush=True)
