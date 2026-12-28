"""One run of every scenario: python scripts/quick.py [eta] [seed] [variant]"""
import os, sys, time
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"): os.environ[k] = "1"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from multiprocessing import Pool
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run

def one(a):
    t = time.time(); r = run(a[0], eta=a[1], seed=a[2], variant=a[3]); m = evaluate(r)
    m["wall"] = time.time() - t
    m["cuts"] = [dict(sorted(x.cut_reason.items())) for x in r["agents"]]
    return m

if __name__ == "__main__":
    eta = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    var = sys.argv[3] if len(sys.argv) > 3 else "full"
    print(f"{'scenario':15s} ok  arr goalE  sep  sepM  rms  peak final reform  T   false wall")
    with Pool(6) as pool:
        for m in pool.imap(one, [(s, eta, seed, var) for s in SCENARIOS]):
            print(f"{m['scenario']:15s} {m['success']:d}   {m['arrived']:d} {m['goal_err']:6.1f} {m['min_sep']:5.1f} {m['min_sep_members']:5.1f} "
                  f"{m['rms_err']:5.2f} {m['peak_err']:5.1f} {m['final_err']:5.2f} {m['reform']:5.1f} {m['t_mission']:5.0f} {m['false_cuts']:2d} {m['wall']:5.1f} {m['cuts']}", flush=True)
