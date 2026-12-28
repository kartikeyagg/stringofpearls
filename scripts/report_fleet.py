"""Tables, figures and numbers for the airframe x speed x spacing study (results/fleet.jsonl)."""
import os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scripts"))
import json
import numpy as np
import matplotlib.pyplot as plt
from report import FIG, INK, INK2, BLUE, ORANGE, SEQ, SHORT, wilson
from pearls.airframes import AIRFRAMES, CLEARANCE, params_for, v_headway, v_fly

P = os.path.join(ROOT, "paper")
FR, SP, GP = list(AIRFRAMES), (2.0, 5.0, 10.0), (5.0, 10.0, 20.0)


def load():
    R = []
    for name in ("fleet.jsonl", "fleet_cv.jsonl"):
        R += [json.loads(l) for l in open(os.path.join(ROOT, "results", name))]
    bad = [r for r in R if "error" in r]
    assert not bad, bad[:2]
    return R


def pick(R, barrier="rss", **kw):
    return [r for r in R if r["barrier"] == barrier and all(r[k] == v for k, v in kw.items())]


def pct(v, k="success"):
    return 100 * np.mean([r[k] for r in v]) if v else float("nan")


def table_airframes():
    with open(f"{P}/table_airframes.tex", "w") as f:
        for k, a in AIRFRAMES.items():
            p = params_for(k, 5.0, 10.0)
            f.write(f"{a.name} & {a.mass:g} & {2 * a.radius:.2f} & {a.tilt_max:g} & {a.a_tilt:.1f} & {p['a_max']:.1f} & "
                    f"{a.tau:.2f} & {a.v_top:.0f} & {p['t_react']:.2f} & "
                    + " & ".join(f"{v_headway(k, d):.1f}" for d in GP) + " \\\\\n")


def grid_figure(R):
    fig, axs = plt.subplots(1, 4, figsize=(7.1, 2.05), sharey=True)
    for ax, k in zip(axs, FR):
        M = np.array([[pct(pick(R, frame=k, speed=v, spacing=d)) for d in GP] for v in SP])
        ax.pcolormesh(np.arange(4), np.arange(4), M, cmap=SEQ, vmin=0, vmax=100, edgecolor="white", linewidth=1.5)
        for i, v in enumerate(SP):
            for j, d in enumerate(GP):
                vf = v_fly(k, v, d)
                ax.text(j + .5, i + .5, f"{M[i, j]:.0f}", ha="center", va="center",
                        fontsize=7.5, color="white" if M[i, j] > 60 else INK)
                if vf < v - 1e-6:
                    ax.text(j + .5, i + .2, f"{vf:.1f} m/s", ha="center", va="center", fontsize=5.2,
                            color="white" if M[i, j] > 60 else INK2)
        ax.set_xticks(np.arange(3) + .5); ax.set_xticklabels([f"{d:g}" for d in GP])
        ax.set_yticks(np.arange(3) + .5); ax.set_yticklabels([f"{v:g}" for v in SP])
        ax.set_title(AIRFRAMES[k].name, fontsize=8, loc="left"); ax.tick_params(length=0); ax.grid(False)
        for s in ax.spines.values(): s.set_visible(False)
        ax.set_xlabel("link length (m)")
    axs[0].set_ylabel("cruise speed (m/s)")
    fig.tight_layout(); fig.savefig(f"{FIG}/fleet.pdf"); fig.savefig(f"{FIG}/fleet.png", dpi=170); plt.close(fig)


def scenario_figure(R):
    cols = [(k, v) for k in FR for v in SP]
    M = np.array([[pct(pick(R, scenario=s, frame=k, speed=v)) for k, v in cols] for s in SHORT])
    fig, ax = plt.subplots(figsize=(7.1, 3.3)); ax.grid(False)
    ax.pcolormesh(np.arange(len(cols) + 1), np.arange(len(SHORT) + 1), M, cmap=SEQ, vmin=0, vmax=100,
                  edgecolor="white", linewidth=1.2)
    for i in range(M.shape[0]):
        for j in range(M.shape[1]):
            ax.text(j + .5, i + .5, f"{M[i, j]:.0f}", ha="center", va="center", fontsize=6.3,
                    color="white" if M[i, j] > 60 else INK)
    ax.set_xticks(np.arange(len(cols)) + .5); ax.set_xticklabels([f"{v:g}" for _, v in cols])
    for j, k in enumerate(FR):
        ax.text(3 * j + 1.5, -0.7, AIRFRAMES[k].name, ha="center", fontsize=7.5)
    ax.set_yticks(np.arange(len(SHORT)) + .5); ax.set_yticklabels(list(SHORT.values()))
    ax.invert_yaxis(); ax.tick_params(length=0); ax.set_xlabel("cruise speed (m/s); each cell pools the three link lengths")
    for s in ax.spines.values(): s.set_visible(False)
    fig.tight_layout(); fig.savefig(f"{FIG}/fleet_scen.pdf"); fig.savefig(f"{FIG}/fleet_scen.png", dpi=170); plt.close(fig)


def gap_figure(R):
    fig, axs = plt.subplots(1, 2, figsize=(7.1, 2.4), sharey=True)
    for ax, bar, title in zip(axs, ("cv", "rss"), ("constant-velocity barrier, no cap", "RSS barrier and headway cap")):
      seeds = {r["seed"] for r in pick(R, barrier="cv")}
      for k, c, m in zip(FR, (BLUE, ORANGE, "#2a9d55", "#8a4fd0"), "osD^"):
        v = [r for r in pick(R, barrier=bar, frame=k) if r["seed"] in seeds]
        x = [r["speed"] / v_headway(k, r["spacing"]) for r in v]
        ax.plot(x, [max(r["min_sep"], -1.5) for r in v], m, ms=2.4, color=c, alpha=.55, mew=0, label=AIRFRAMES[k].name)
      ax.axhline(CLEARANCE, color=INK2, lw=.8); ax.axvline(1, color=INK2, lw=.8, ls=":")
      ax.set_xscale("log"); ax.set_ylim(-1.6, 12); ax.set_title(title, fontsize=8, loc="left")
      ax.set_xlabel(r"requested speed / $v_{\rm hw}(d)$")
      ax.text(1.05, 11, "headway limit", fontsize=6.5, color=INK2); ax.text(0.13, 1.3, "1 m clearance", fontsize=6.5, color=INK2)
    axs[0].set_ylabel("closest edge-to-edge gap (m)")
    axs[1].legend(fontsize=6, frameon=False, loc="upper right", bbox_to_anchor=(1, .9))
    fig.tight_layout(); fig.savefig(f"{FIG}/gap.pdf"); fig.savefig(f"{FIG}/gap.png", dpi=170); plt.close(fig)


def tables(R):
    mac = {}
    base = pick(R)
    k, n = sum(r["success"] for r in base), len(base); lo, hi = wilson(k, n)
    coll = [r for r in base if r["collision"]]
    safe = [r for r in base if r["speed"] <= 0.9 * v_headway(r["frame"], r["spacing"])]
    uns = [r for r in base if r["speed"] > 0.9 * v_headway(r["frame"], r["spacing"])]
    mac.update(FleetRuns=n, FleetOK=k, FleetRate=f"{100 * k / n:.1f}", FleetLo=f"{100 * lo:.1f}", FleetHi=f"{100 * hi:.1f}",
               FleetSeeds=len({r["seed"] for r in base}), FleetCells=len({(r["scenario"], r["frame"], r["speed"], r["spacing"]) for r in base}),
               FleetColl=len(coll), FleetFalse=sum(r["false_cuts"] > 0 for r in base),
               SafeRuns=len(safe), SafeRate=f"{pct(safe):.1f}", SafeColl=sum(r["collision"] for r in safe),
               UnsRuns=len(uns), UnsRate=f"{pct(uns):.1f}", UnsColl=sum(r["collision"] for r in uns),
               NoArrive=sum(not r["arrived"] for r in base),
               CollTwenty=sum(r["collision"] for r in base if r["spacing"] == 20.0),
               FleetMinGap=f"{min(r['min_sep'] for r in base):.2f}",
               CapCells=sum(1 for kf in FR for v in SP for d in GP if v_fly(kf, v, d) < v - 1e-9),
               FleetRMS=f"{np.median([r['rms_err'] for r in base]):.2f}")
    for d in GP:
        mac["Rate" + ["Five", "Ten", "Twenty"][GP.index(d)]] = f"{pct([r for r in base if r['spacing'] == d]):.1f}"
    for v in SP:
        mac["RateV" + ["Two", "Five", "Ten"][SP.index(v)]] = f"{pct([r for r in base if r['speed'] == v]):.1f}"
    for kf in FR:
        mac["Rate" + {"e610": "Eft", "zmr250": "Zmr", "tarot650": "Tarot", "shadow": "Shadow"}[kf]] = f"{pct(pick(R, frame=kf)):.1f}"
    # mission time for each speed
    with open(f"{P}/table_time.tex", "w") as f:
        for v in SP:
            nom = pick(R, scenario="nominal", speed=v)
            allv = [r for r in base if r["speed"] == v and r["arrived"]]
            slow = [r for r in pick(R, scenario="slow", speed=v) if r["arrived"]]
            row = [np.mean([r["t_mission"] for r in nom]), np.std([r["t_mission"] for r in nom]),
                   np.mean([r["t_arrive"] for r in nom]), np.mean([r["t_mission"] for r in allv]),
                   np.max([r["t_mission"] for r in allv]), np.mean([r["t_mission"] for r in slow])]
            for d in GP:
                per = " & ".join(f"{np.mean([r['t_mission'] for r in pick(R, scenario='nominal', speed=v, frame=kf, spacing=d)]):.0f}" for kf in FR)
                fl = " & ".join(f"{v_fly(kf, v, d):.1f}" for kf in FR)
                al = np.mean([r["t_mission"] for r in base if r["speed"] == v and r["spacing"] == d and r["arrived"]])
                f.write(f"{v:g} & {d:g} & {1000 / v:.0f} & {per} & {al:.0f} & {fl} \\\\\n")
            if v != SP[-1]: f.write("\\midrule\n")
            mac["TimeNom" + ["Two", "Five", "Ten"][SP.index(v)]] = f"{row[0]:.0f}"
            mac["TimeAll" + ["Two", "Five", "Ten"][SP.index(v)]] = f"{row[2]:.0f}"
    # barrier ablation: same cells and seeds, constant-velocity barrier and no headway cap
    cv = pick(R, barrier="cv")
    keyf = lambda r: (r["frame"], r["scenario"], r["speed"], r["spacing"], r["seed"])
    have = {keyf(r) for r in cv}
    with open(f"{P}/table_barrier.tex", "w") as f:
        for kf in FR:
            for cap, label in ((False, "below"), (True, "above")):
                b = [r for r in base if keyf(r) in have and r["frame"] == kf and (r["speed"] > 0.9 * v_headway(kf, r["spacing"]) + 1e-9) == cap]
                a = [r for r in cv if r["frame"] == kf and (r["speed"] > 0.9 * v_headway(kf, r["spacing"]) + 1e-9) == cap]
                if not a: continue
                f.write(f"{AIRFRAMES[kf].name if not cap else ''} & {label} & {len(a)} & {pct(a):.0f} & {sum(r['collision'] for r in a)} & "
                        f"{np.mean([r['t_mission'] for r in a]):.0f} & {pct(b):.0f} & {sum(r['collision'] for r in b)} & {np.mean([r['t_mission'] for r in b]):.0f} \\\\\n")
    b = [r for r in base if keyf(r) in have]
    mac.update(CvRuns=len(cv), CvRate=f"{pct(cv):.1f}", CvColl=sum(r["collision"] for r in cv), CvBase=f"{pct(b):.1f}",
               CvBaseColl=sum(r["collision"] for r in b),
               CvCollSafe=sum(r["collision"] for r in cv if r["speed"] <= 0.9 * v_headway(r["frame"], r["spacing"])),
               CvMinGap=f"{min(r['min_sep'] for r in cv):.1f}",
               CvCollUns=sum(r["collision"] for r in cv if r["speed"] > 0.9 * v_headway(r["frame"], r["spacing"])))
    # success per frame x spacing x speed, as text table for the appendix
    with open(f"{P}/table_fleet.tex", "w") as f:
        for kf in FR:
            cells = []
            for v in SP:
                for d in GP:
                    c = pick(R, frame=kf, speed=v, spacing=d)
                    cells.append(f"{pct(c):.0f}" + ("$^\\ast$" if v > v_fly(kf, v, d) + 1e-9 else ""))
            g = min(r["min_sep"] for r in pick(R, frame=kf))
            f.write(f"{AIRFRAMES[kf].name} & " + " & ".join(cells) + f" & {max(g, -9):.1f} \\\\\n")
    with open(f"{P}/numbers_fleet.tex", "w") as f:
        for a, b in mac.items(): f.write(f"\\newcommand{{\\{a}}}{{{b}}}\n")
    print(mac)
    # failure causes, for the text
    why = {}
    for r in base:
        if r["success"]: continue
        c = "collision" if r["collision"] else ("not arrived" if not r["arrived"] else ("false cut" if r["false_cuts"] else "goal tolerance"))
        why[c] = why.get(c, 0) + 1
    print("failure causes", why)
    for s in SHORT:
        v = [r for r in base if r["scenario"] == s]
        print(f"{s:15s} {pct(v):5.1f} coll={sum(r['collision'] for r in v)} fc={sum(r['false_cuts']>0 for r in v)}")


if __name__ == "__main__":
    R = load()
    table_airframes(); tables(R); grid_figure(R); gap_figure(R)
