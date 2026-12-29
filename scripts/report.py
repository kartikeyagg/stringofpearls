"""Build every figure, table and number in the paper from results/runs.jsonl."""
import os, sys
for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"): os.environ.setdefault(k, "1")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
import json, math
from multiprocessing import Pool
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run

FIG = os.path.join(ROOT, "paper", "figures")
INK, INK2, BLUE, ORANGE, GRID = "#191919", "#666666", "#257de0", "#f47230", "#e4e4e2"
SEQ = LinearSegmentedColormap.from_list("b", ["#ffffff", "#cce3fd", "#84b9f3", "#338ced", "#1757ac"])
plt.rcParams.update({"font.family": "serif", "font.size": 8, "axes.edgecolor": INK2, "axes.labelcolor": INK,
    "text.color": INK, "xtick.color": INK2, "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False,
    "axes.linewidth": .6, "axes.grid": True, "grid.color": GRID, "grid.linewidth": .5, "axes.axisbelow": True,
    "pdf.fonttype": 42, "savefig.bbox": "tight"})
FAULTS = ["slow", "stalled", "drift", "erratic", "spoofed", "offline", "landing", "outage", "cascade"]
SHORT = {"nominal": "Nominal", "curved": "Curved route", "slow": "Slow (4 m/s)", "slow_temporary": "Slow, recovers",
         "stalled": "Stalled", "drift": "Fly-away", "erratic": "Erratic weaving", "spoofed": "GNSS spoofed",
         "offline": "Radio offline", "landing": "Lands midway", "crash": "Motor failure", "front_lost": "Front pearl lost",
         "outage": "10 s outage, re-joins", "two_lost": "Two lost", "cascade": "Cascade (3 faults)"}
VARS = {"full": "String of Pearls", "no_speed": "no speed governor", "no_heal": "no re-tying", "rigid": "rigid virtual structure",
        "leader_follower": "leader-follower chain"}

def wilson(k, n, z=1.96):
    p = k / n; d = 1 + z * z / n; c = (p + z * z / 2 / n) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / 4 / n / n) / d
    return max(0, c - h), min(1, c + h)

def load():
    R, seen = [], set()
    for l in open(os.path.join(ROOT, "results", "runs.jsonl")):
        r = json.loads(l)
        assert "error" not in r, r
        R.append(r)
    return R

def sel(R, **kw):
    d = dict(n=5, eta=1.0, shape="column", variant="full"); d.update(kw)
    return [r for r in R if all(r[k] == v for k, v in d.items() if v is not None)]

def _run(s):
    r = run(s, seed=0, params=dict(stamp_fix=False)); r["m"] = evaluate(r); r.pop("agents"); r.pop("path"); return s, r

def timelines(runs):
    names = ["nominal", "slow", "drift", "landing", "outage", "cascade"]
    fig, ax = plt.subplots(2, 3, figsize=(7.1, 3.9), sharex=False, sharey=True)
    for a, s in zip(ax.flat, names):
        r = runs[s]; L = r["log"]; t = L["t"]; lost = r["sc"].lost
        ref = next(i for i in range(r["n"]) if i not in lost)
        th = L["theta"][:, ref]; go = t > 14
        for i in range(r["n"]):
            y = L["p"][:, i, 0] - th
            m = go & (L["p"][:, i, 2] > 2)
            bad = i in {f.drone for f in r["sc"].faults}
            a.plot(t[m], y[m], color=ORANGE if bad else BLUE, lw=1.4)
        for f in r["sc"].faults:
            a.axvline(f.t0, color=INK2, lw=.6, ls=":")
        a.set_title(SHORT[s], fontsize=8, loc="left"); a.set_ylim(-60, 42)
    for a in ax[1]: a.set_xlabel("time (s)")
    for a in ax[:, 0]: a.set_ylabel("position along string (m)")
    from matplotlib.lines import Line2D
    fig.legend(handles=[Line2D([], [], color=BLUE, label="healthy pearl"), Line2D([], [], color=ORANGE, label="faulty pearl"),
                        Line2D([], [], color=INK2, ls=":", lw=.8, label="fault begins")], loc="upper center", ncol=3, frameon=False, bbox_to_anchor=(.5, 1.04))
    fig.tight_layout(); fig.savefig(f"{FIG}/timelines.pdf"); fig.savefig(f"{FIG}/timelines.png", dpi=170); plt.close(fig)

def topview(r):
    """Snapshots in a frame that moves with the string."""
    L, t = r["log"], r["log"]["t"]; n = r["n"]; lost = r["sc"].lost
    ref = next(i for i in range(n) if i not in lost)
    fig, ax = plt.subplots(1, 5, figsize=(7.1, 1.9), sharey=True)
    for a, tt in zip(ax, (59, 63, 66, 69, 80)):
        k = int(np.argmin(abs(t - tt))); act = [j for j in range(n) if L["active"][k, ref] >> j & 1]
        x, y = L["p"][k, :, 0] - L["theta"][k, ref], L["p"][k, :, 1]
        a.plot(x[act], y[act], color=BLUE, lw=1.2, zorder=2)
        for j in range(n):
            if abs(x[j]) < 38 and y[j] < 38:
                on = j in act
                a.plot(x[j], y[j], "o", ms=6, mfc=BLUE if on else "white", mec="white" if on else ORANGE, mew=1.1, zorder=3)
                a.annotate(str(j + 1), (x[j], y[j]), xytext=(0, -11), textcoords="offset points", ha="center", fontsize=6.5, color=INK2)
        a.set_title(f"t = {t[k]:.0f} s", fontsize=8, loc="left"); a.set_xlim(-38, 38); a.set_ylim(-9, 38)
    ax[2].set_xlabel("position along string (m)"); ax[0].set_ylabel("east (m)")
    fig.tight_layout(); fig.savefig(f"{FIG}/topview.pdf"); fig.savefig(f"{FIG}/topview.png", dpi=170); plt.close(fig)

def errors(runs):
    names = ["slow", "drift", "spoofed", "offline", "landing", "outage"]
    fig, ax = plt.subplots(2, 3, figsize=(7.1, 3.2), sharey=True)
    for a, s in zip(ax.flat, names):
        r = runs[s]; t = r["log"]["t"]; e = r["m"]["err"]
        a.plot(t, e, color=BLUE, lw=1.4)
        for f in r["sc"].faults:
            a.axvline(f.t0, color=INK2, lw=.6, ls=":")
        a.axhline(2.5, color=INK2, lw=.6); a.set_title(SHORT[s], fontsize=8, loc="left")
    ax[0, 0].set_ylim(0, 1.08 * max(np.nanmax(runs[s]["m"]["err"]) for s in names))
    ax[0, 0].annotate("re-formed below 2.5 m", (.98, 2.8), xycoords=("axes fraction", "data"), ha="right", fontsize=6.5, color=INK2)
    for a in ax[1]: a.set_xlabel("time (s)")
    for a in ax[:, 0]: a.set_ylabel("formation error (m)")
    fig.tight_layout(); fig.savefig(f"{FIG}/errors.pdf"); fig.savefig(f"{FIG}/errors.png", dpi=170); plt.close(fig)

def heat(M, rows, cols, name, w, h, xlabel=None):
    fig, ax = plt.subplots(figsize=(w, h)); ax.grid(False)
    ax.pcolormesh(np.arange(len(cols) + 1), np.arange(len(rows) + 1), M, cmap=SEQ, vmin=0, vmax=100, edgecolor="white", linewidth=1.5)
    for i in range(len(rows)):
        for j in range(len(cols)):
            ax.text(j + .5, i + .5, f"{M[i, j]:.0f}", ha="center", va="center", fontsize=7.5, color="white" if M[i, j] > 60 else INK)
    ax.set_xticks(np.arange(len(cols)) + .5); ax.set_xticklabels(cols); ax.set_yticks(np.arange(len(rows)) + .5); ax.set_yticklabels(rows)
    ax.invert_yaxis(); ax.tick_params(length=0)
    for s in ax.spines.values(): s.set_visible(False)
    if xlabel: ax.set_xlabel(xlabel)
    else: plt.setp(ax.get_xticklabels(), rotation=35, ha="right")
    fig.savefig(f"{FIG}/{name}.pdf"); fig.savefig(f"{FIG}/{name}.png", dpi=170); plt.close(fig)

def separation(R):
    fig, ax = plt.subplots(figsize=(3.5, 2.9))
    names = list(SHORT)
    for i, s in enumerate(names):
        x = [r["min_sep"] for r in sel(R, scenario=s)]
        ax.plot(x, np.full(len(x), i) + np.linspace(-.25, .25, len(x)), "o", ms=2.8, color=BLUE, alpha=.75, mew=0)
    ax.axvline(2, color=INK2, lw=.8); ax.text(2.15, -.95, "collision limit 2 m", fontsize=6.5, color=INK2, va="center")
    ax.set_yticks(range(len(names))); ax.set_yticklabels([SHORT[s] for s in names]); ax.invert_yaxis(); ax.set_xlim(0, 12.5); ax.set_ylim(len(names) - .4, -1.4)
    ax.set_xlabel("closest approach in mission (m)"); ax.grid(axis="y")
    fig.savefig(f"{FIG}/separation.pdf"); fig.savefig(f"{FIG}/separation.png", dpi=170); plt.close(fig)

def rate(v): return 100 * np.mean([r["success"] for r in v]) if v else float("nan")

def tables(R):
    P = os.path.join(ROOT, "paper"); mac = {}
    with open(f"{P}/table_main.tex", "w") as f:
        for s in SHORT:
            v = sel(R, scenario=s); g = lambda k, fn=np.mean: fn([r[k] for r in v])
            rf = [r["reform"] for r in v if r["reform"] == r["reform"]]
            f.write(f"{SHORT[s]} & {sum(r['success'] for r in v)}/{len(v)} & {g('rms_err'):.2f} & {g('peak_err'):.1f} & {g('final_err'):.2f} & "
                    f"{'--' if not rf or s in ('nominal', 'curved') else f'{np.median(rf):.1f}'} & {g('min_sep', min):.1f} & {g('t_mission'):.0f} \\\\\n")
    with open(f"{P}/table_size.tex", "w") as f:
        for key, vals in (("n", (5, 7, 10)), ("shape", ("column", "line", "vee"))):
            for x in vals:
                cs = ("nominal", "slow", "drift", "offline", "landing")
                v = [r for s in cs for r in sel(R, scenario=s, **{key: x})]
                if not v: continue
                f.write(f"{'$N=%d$, column' % x if key == 'n' else '$N=5$, ' + x} & {sum(r['success'] for r in v)}/{len(v)} & {np.mean([r['rms_err'] for r in v]):.2f} & "
                        f"{np.mean([r['final_err'] for r in v]):.2f} & {min(r['min_sep'] for r in v):.1f} & {sum(r['false_cuts'] for r in v)} \\\\\n")
            if key == "n": f.write("\\midrule\n")
    main = [r for s in SHORT for r in sel(R, scenario=s)]
    k, n = sum(r["success"] for r in main), len(main); lo, hi = wilson(k, n)
    seeds = len(sel(R, scenario="nominal"))
    mac.update(TotalRuns=len(R), MainRuns=n, MainOK=k, MainRate=f"{100 * k / n:.1f}", MainLo=f"{100 * lo:.1f}", MainHi=f"{100 * hi:.1f}", Seeds=seeds,
               MinSep=f"{min(r['min_sep'] for r in main):.1f}", FalseCuts=sum(r["false_cuts"] for r in main),
               NomRMS=f"{np.mean([r['rms_err'] for r in sel(R, scenario='nominal')]):.2f}")
    for e, nm in ((0.0, "Zero"), (2.0, "Two"), (3.0, "Three"), (4.0, "Four")):
        v = [r for s in FAULTS for r in sel(R, scenario=s, eta=e)]
        if v: mac["Noise" + nm] = f"{rate(v):.0f}"
    for q, nm in (("full", "Full"), ("no_speed", "NoSpeed"), ("no_heal", "NoHeal"), ("rigid", "Rigid"), ("leader_follower", "LF")):
        v = [r for s in ["nominal"] + FAULTS for r in sel(R, scenario=s, variant=q) if r["seed"] < 2010]
        if v: mac["Abl" + nm] = f"{rate(v):.0f}"
    with open(f"{P}/table_ablation.tex", "w") as f:
        for q, label in VARS.items():
            v = [r for s in ["nominal"] + FAULTS for r in sel(R, scenario=s, variant=q) if r["seed"] < 2010]
            if not v: continue
            safe = 100 * np.mean([r["arrived"] and not r["collision"] for r in v])
            f.write(f"{label[0].upper() + label[1:]} & {len(v)} & {rate(v):.0f} & {safe:.0f} & {np.median([r['rms_err'] for r in v]):.2f} & {min(r['min_sep'] for r in v):.1f} \\\\\n")
    mac["Collisions"] = sum(r["collision"] for r in R)
    mac["MaxSizeRuns"] = len(sel(R, n=10))
    with open(f"{P}/numbers.tex", "w") as f:
        for a, b in mac.items(): f.write(f"\\newcommand{{\\{a}}}{{{b}}}\n")
    print(mac)

if __name__ == "__main__":
    R = load(); tables(R); separation(R)
    etas = sorted({r["eta"] for r in R})
    heat(np.array([[rate(sel(R, scenario=s, eta=e)) for e in etas] for s in FAULTS]), [SHORT[s] for s in FAULTS], [f"{e:g}" for e in etas], "noise", 3.0, 2.5, r"noise level $\eta$")
    cs = ["nominal"] + FAULTS
    heat(np.array([[rate([r for r in sel(R, scenario=s, variant=q) if r["seed"] < 2010]) for s in cs] for q in VARS]), list(VARS.values()), [SHORT[s] for s in cs], "ablation", 5.6, 1.5)
    with Pool(6) as p:
        runs = dict(p.map(_run, ["nominal", "slow", "drift", "landing", "outage", "cascade", "spoofed", "offline"]))
    timelines(runs); errors(runs); topview(runs["drift"])
