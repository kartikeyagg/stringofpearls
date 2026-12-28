"""Ground-truth metrics. Nothing here is visible to the controller."""
import math

import numpy as np

from .agent import DONE, slots
from .airframes import CLEARANCE


def shape_error(p, order, path, shape, d):
    """RMS distance (m) of pearls from the ideal string of len(order), best along-path fit."""
    sl = slots(len(order), shape, d)
    q = p[list(order)]
    s = np.mean([path.project(x, x[0]) - a for x, (a, _) in zip(q, sl)])
    e = q - np.array([path.slot(s + a, l)[0] for a, l in sl])
    return float(np.sqrt((e ** 2).sum(1).mean()))


def evaluate(r, settle=2.5):
    log, path, par, sc, n = r["log"], r["path"], r["par"], r["sc"], r["n"]
    t, p = log["t"], log["p"]
    lost = set(sc.lost)
    keep = [i for i in range(n) if i not in lost]
    # string membership over time, from ground truth of the scenario
    ev = sorted((f.t0, f.drone) for f in sc.faults if f.drone in lost)
    tail = [f.drone for f in sc.faults if f.kind == "offline" and f.t1 < math.inf]
    base = list(range(n))
    err = np.full(len(t), np.nan)
    started = log["vref"][:, keep].mean(1) > 0.5
    i0 = int(np.argmax(started)) if started.any() else len(t) - 1
    done = (log["status"][:, keep] == DONE).any(1)
    i1 = int(np.argmax(done)) if done.any() else len(t) - 1
    for k in range(i0, i1):
        out = {d for t0, d in ev if t[k] >= t0}
        order = [j for j in base if j not in out]
        for f in sc.faults:
            if f.drone in tail:
                if f.t0 <= t[k] < f.t1:
                    order = [j for j in order if j != f.drone]
                elif t[k] >= f.t1:
                    order = [j for j in order if j != f.drone] + [f.drone]
        err[k] = shape_error(p[k], order, path, par.shape, par.spacing)
    ok = ~np.isnan(err)
    # separation between any two airborne drones, including the faulty one. With an airframe
    # it is the edge-to-edge gap between envelopes, and a collision is a gap under 1 m.
    af = r.get("airframe")
    body = 2 * af.radius if af is not None else 0.0
    limit = CLEARANCE if af is not None else 2.0
    tol = min(6.0, 0.75 * par.spacing) if af is not None else 6.0
    sep, sep_h = np.inf, np.inf
    iu = [(a, b) for a in range(n) for b in range(a + 1, n)]
    for a, b in iu:
        both = (p[:, a, 2] > 2) & (p[:, b, 2] > 2) & (np.arange(len(t)) >= 0)
        if both.any():
            d = np.linalg.norm(p[both, a] - p[both, b], axis=1).min() - body
            sep = min(sep, d)
            if a in keep and b in keep:
                sep_h = min(sep_h, d)
    # time from the last fault edge until the string is back in shape for 3 s
    reform = math.nan
    edges = [f.t0 for f in sc.faults if f.t0 < t[i1]] + [f.t1 for f in sc.faults if f.t1 < t[i1]]
    if edges:
        te = max(edges)
        run = 0
        for k in range(i0, i1):
            if t[k] < te:
                continue
            run = run + 1 if err[k] < settle else 0
            if run >= 30:
                reform = t[k] - 2.9 - te
                break
        # instants before the error first grows do not count as "re-formed"
        bad = [k for k in range(i0, i1) if t[k] >= te and err[k] >= settle]
        if bad and not math.isnan(reform) and t[bad[0]] > te + reform:
            run, reform = 0, math.nan
            for k in range(bad[0], i1):
                run = run + 1 if err[k] < settle else 0
                if run >= 30:
                    reform = t[k] - 2.9 - te
                    break
    m = len(keep)
    ends = slots(m, par.shape, par.spacing)
    fin = p[-1]
    centre = np.mean([path.project(fin[j], path.length) for j in keep])
    arrived = all(log["status"][-1][j] == DONE for j in keep) and abs(centre - path.length) < 10
    # each surviving pearl must land near its place on the final string
    order = [j for j in keep if j not in tail] + [j for j in keep if j in tail]
    goal_err = max(float(np.hypot(*(fin[j] - path.slot(path.length + a, l)[0])[:2]))
                   for j, (a, l) in zip(order, ends))
    cut_truth = set().union(*[r["agents"][i].cut for i in keep]) if keep else set()
    last = [k for k in range(i0, i1) if ok[k]][-50:]
    return dict(
        scenario=r["scenario"] if isinstance(r["scenario"], str) else sc.title, n=n, eta=r["eta"],
        seed=r["seed"], variant=r["variant"], shape=par.shape,
        arrived=bool(arrived), goal_err=goal_err,
        success=bool(arrived and goal_err < tol and sep > limit),
        collision=bool(sep <= limit), frame=r.get("frame"), speed=r.get("speed"), spacing=par.spacing, min_sep=float(sep), min_sep_members=float(sep_h),
        rms_err=float(np.sqrt(np.nanmean(err ** 2))) if ok.any() else math.nan,
        peak_err=float(np.nanmax(err)) if ok.any() else math.nan,
        final_err=float(np.mean(err[last])) if last else math.nan,
        reform=float(reform), t_mission=float(t[i1] - t[i0]), t_arrive=float(t[i1]),
        t_total=float(t[-1]),
        false_cuts=len(cut_truth - lost), loss=r["loss"], err=err)
