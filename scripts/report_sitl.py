"""ArduPilot SITL study: tables, figure and numbers for the paper, and a Markdown table (results/sitl*.jsonl)."""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT); sys.path.insert(0, os.path.join(ROOT, "scripts"))
import matplotlib.pyplot as plt
import numpy as np
from report import BLUE, FIG, INK2, ORANGE, SHORT, wilson

P = os.path.join(ROOT, "paper")
COLS = [("matched", "base", 5), ("matched", "guarded", 5), ("matched", "jerk_aware", 5), ("stock", "base", 5),
        ("stock", "jerk_aware", 5), ("matched", "jerk_aware", 15)]
HEAD = ["original", "guarded", "revised", "original, stock quad", "revised, stock quad", "revised, 15 drones"]
RISKY = ("landing", "stalled", "cascade")


def load(name):
    return [json.loads(x) for x in open(os.path.join(ROOT, "results", name))]


def pick(R, limits, controller, n, **kw):
    return [r for r in R if (r["limits"], r["controller"], r["n"]) == (limits, controller, n)
            and all(r[k] == v for k, v in kw.items())]


def cell(x):
    return f"{sum(r['success'] for r in x)}/{len(x)}", f"{min(r['min_sep'] for r in x):.1f}"


def main():
    R, E = load("sitl.jsonl"), load("sitl_emulator.jsonl")
    print("| Scenario | " + " | ".join(HEAD) + " |\n" + "|---" * (len(COLS) + 1) + "|")
    with open(f"{P}/table_sitl.tex", "w") as f:
        for s in [*SHORT, None]:
            c = [cell([r for r in pick(R, *k) if s in (None, r["scenario"])]) for k in COLS]
            print(f"| {s or '**All**'} | " + " | ".join(f"{a}, {b} m" for a, b in c) + " |")
            if s is None:
                f.write("\\midrule\n")
            f.write((SHORT[s] if s else "All") + " & " + " & ".join(f"{a} & {b}" for a, b in c) + " \\\\\n")
    mac = {}
    for key, k in zip(("Base", "Guard", "Rev", "BaseStock", "RevStock", "RevBig"), COLS):
        x = pick(R, *k)
        ok = sum(r["success"] for r in x)
        lo, hi = wilson(ok, len(x))
        mac.update({f"Sitl{key}Runs": len(x), f"Sitl{key}OK": ok, f"Sitl{key}Coll": sum(r["collision"] for r in x),
                    f"Sitl{key}Min": f"{min(r['min_sep'] for r in x):.1f}", f"Sitl{key}False": sum(r["false_cuts"] > 0 for r in x),
                    f"Sitl{key}Lo": f"{100 * lo:.0f}", f"Sitl{key}Hi": f"{100 * hi:.0f}",
                    f"Sitl{key}Time": f"{np.mean([r['t_mission'] for r in x if r['scenario'] == 'nominal']):.0f}",
                    f"Sitl{key}RMS": f"{np.mean([r['rms_err'] for r in x if r['scenario'] == 'nominal']):.2f}"})
    held = [r for r in pick(R, *COLS[2]) if r["seed"] > 3]
    mac.update(SitlRuns=len(R), SitlHeldRuns=len(held), SitlHeldOK=sum(r["success"] for r in held),
               SitlTiming=f"{max(max(r['skew_p99'], r['lag_p99']) for r in R):.2f}", SitlSeeds=len({r["seed"] for r in pick(R, *COLS[2])}),
               SitlBigSeeds=len({r["seed"] for r in pick(R, *COLS[5])}))
    for key, c, n in (("Base", "base", 5), ("Guard", "guarded", 5), ("Rev", "jerk_aware", 5), ("RevBig", "jerk_aware", 15)):
        x = [r for r in E if (r["controller"], r["n"]) == (c, n)]
        mac.update({f"Emu{key}Runs": len(x), f"Emu{key}OK": sum(r["success"] for r in x), f"Emu{key}Coll": sum(r["collision"] for r in x)})
    with open(f"{P}/table_sitl_ablation.tex", "w") as f:
        for name, lim, c in (("Neither (guarded)", "matched", "guarded"), ("Speed cap only", "matched", "guarded_slow"),
                             ("Commands only", "matched", "shaped_fast"), ("Both (revised)", "matched", "jerk_aware"),
                             (r"Guarded, \texttt{PSC\_NE\_JERK}=20", "matched_jerk20", "guarded")):
            x = [r for r in pick(R, lim, c, 5) if r["scenario"] in RISKY and r["seed"] < 4]
            f.write(f"{name} & {cell(x)[0]} & {sum(r['collision'] for r in x)} & {cell(x)[1]} & "
                    f"{np.median([r['min_sep'] for r in x]):.1f} & {np.mean([r['t_mission'] for r in x]):.0f} \\\\\n")
            print("ablation", name, *cell(x), "coll", sum(r["collision"] for r in x))
    J = [r for r in R if r["limits"] == "matched_jerk20"]
    same = [r for r in R if r["limits"] == "matched" and r["n"] == 5 and
            (r["scenario"], r["controller"], r["seed"]) in {(q["scenario"], q["controller"], q["seed"]) for q in J}]
    mac.update(JerkRuns=len(J), JerkOK=sum(r["success"] for r in J), JerkBefore=sum(r["success"] for r in same))
    with open(f"{P}/numbers_sitl.tex", "w") as f:
        for a, b in mac.items():
            f.write(f"\\newcommand{{\\{a}}}{{{b}}}\n")
    print(mac)
    for k in COLS:
        for r in pick(R, *k):
            if not r["success"] and k[1] == "jerk_aware":
                print("failed", k, r["scenario"], r["seed"], f"sep {r['min_sep']:.1f} goal {r['goal_err']:.1f}", r["cut"])
    figure(R)


def figure(R):
    fig, ax = plt.subplots(figsize=(7.1, 2.3))
    S = list(SHORT)
    for off, k, c, m, lab in ((-.27, COLS[0], ORANGE, "o", "original, 5 drones"), (-.09, COLS[1], "#8a4fd0", "s", "guarded, 5 drones"),
                              (.09, COLS[2], BLUE, "D", "revised, 5 drones"), (.27, COLS[5], "#2a9d55", "^", "revised, 15 drones")):
        x = pick(R, *k)
        ax.plot([S.index(r["scenario"]) + off for r in x], [r["min_sep"] for r in x], m, ms=3, color=c, alpha=.7, mew=0, label=lab)
    ax.axhline(2, color=INK2, lw=.8)
    ax.text(len(S) - .45, 2.15, "2 m", fontsize=6.5, color=INK2, ha="right")
    for i in range(1, len(S)):
        ax.axvline(i - .5, color="#e4e4e2", lw=.5)
    ax.grid(axis="x", visible=False)
    ax.set_xticks(range(len(S))); ax.set_xticklabels([SHORT[s] for s in S], rotation=30, ha="right", fontsize=6.8)
    ax.set_xlim(-.5, len(S) - .5); ax.set_ylim(0, 13.5); ax.set_ylabel("closest approach (m)")
    ax.legend(ncol=4, fontsize=6.5, frameon=False, loc="upper center")
    fig.tight_layout(); fig.savefig(f"{FIG}/sitl.pdf"); fig.savefig(f"{FIG}/sitl.png", dpi=170); plt.close(fig)


if __name__ == "__main__":
    main()
