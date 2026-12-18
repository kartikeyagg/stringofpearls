import json, sys, collections, numpy as np
R = [json.loads(l) for l in open(sys.argv[1])]
keys = sys.argv[2].split(",")
G = collections.OrderedDict()
for r in R:
    if "error" in r: print("ERR", r); continue
    G.setdefault(tuple(r[k] for k in keys), []).append(r)
for k, v in sorted(G.items()):
    f = lambda q, fn=np.mean: fn([x[q] for x in v])
    print(f"{str(k):45s} N={len(v)} ok={f('success'):.2f} arr={f('arrived'):.2f} col={f('collision'):.2f} sepmin={f('min_sep',min):5.1f} rms={f('rms_err'):5.2f} peak={f('peak_err'):5.1f} fin={f('final_err'):5.2f} reform={np.nanmean([x['reform'] for x in v]+[np.nan]) if any(x['reform']==x['reform'] for x in v) else -1:5.1f} T={f('t_mission'):4.0f} false={f('false_cuts'):.2f} goalE={f('goal_err',max):.1f}",
          "FAIL", [x["seed"] for x in v if not x["success"]])
