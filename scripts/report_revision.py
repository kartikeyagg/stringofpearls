"""Generate both manuscripts' follow-up results from complete paired datasets."""

import json
from pathlib import Path
from statistics import mean

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from recheck import cells

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "paper"
DATA = ROOT / "results/revision"
rng = np.random.default_rng(729)
mac = {}


def load(name, expected):
    rows = list(map(json.loads, (DATA / f"{name}.jsonl").read_text().splitlines()))
    index = {(r["scenario"], r["seed"], r["controller"]): r for r in rows}
    assert len(index) == len(rows) and set(index) == set(expected), f"Check design of {name}"
    for r in rows:
        assert r["n"] == 5 and r["eta"] == 1 and r["spacing"] == 12
        assert r["collision"] == (r["min_sep"] <= 2)
        assert r["success"] == (r["arrived"] and r["goal_err"] < 6 and not r["collision"])
    return index


def summarize(table, controller, key, scenario=None):
    rows = [r for (s, _, m), r in table.items() if m == controller and (scenario is None or s == scenario)]
    mac[key + "OK"] = str(sum(r["success"] for r in rows))
    mac[key + "Min"] = f"{min(r['min_sep'] for r in rows):.2f}"
    mac[key + "False"] = str(sum(r["false_cuts"] > 0 for r in rows))
    mac[key + "Time"] = f"{mean(r['t_mission'] for r in rows):.1f}"
    mac[key + "RMS"] = f"{mean(r['rms_err'] for r in rows):.2f}"
    return rows


def paired(table, a, b, metric, key):
    scenarios = sorted({s for s, _, _ in table})
    delta = np.array(
        [
            [
                table[s, i, a][metric] - table[s, i, b][metric]
                for i in sorted({i for t, i, m in table if t == s})
            ]
            for s in scenarios
        ]
    )
    assert delta.shape == (len(scenarios), 4)
    draws = np.stack([rng.choice(x, size=(10000, len(x))) for x in delta])
    lo, hi = np.percentile(draws.mean(axis=(0, 2)), [2.5, 97.5])
    mac[key] = f"{delta.mean():.3f}"
    mac[key + "CI"] = f"[{lo:.3f}, {hi:.3f}]"


def main():
    timing = load("timing", cells("timing"))
    coupling = load("coupling", cells("coupling"))
    design = [("erratic", seed, c) for seed in range(130, 133) for c in ("jerk_aware", "alternating")]
    design += [(s, 133, "alternating") for s in ("nominal", "curved", "outage")]
    sitl = load("weave", design)
    for r in sitl.values():
        assert r["autopilot"].startswith("ArduCopter V4.7.3") and r["limits"] == "matched"
    for c, key in (("legacy", "Old"), ("fixed", "Fix")):
        summarize(timing, c, key)
        summarize(timing, c, key + "Nom", "nominal")
    paired(timing, "fixed", "legacy", "t_mission", "TimeDiff")
    paired(timing, "fixed", "legacy", "rms_err", "ErrorDiff")
    for c, key in (("alternating", "Path"), ("trim", "Trim"), ("huber", "Hub")):
        summarize(coupling, c, key)
        if c != "alternating":
            paired(coupling, c, "alternating", "rms_err", key + "Diff")
    for c, key in (("jerk_aware", "Before"), ("alternating", "After")):
        group = summarize(sitl, c, key, "erratic")
        mac[key + "Cut"] = str(sum(any(j == 2 for j, _ in r["cut"]) for r in group))
    other = [r for r in sitl.values() if r["scenario"] != "erratic"]
    mac["ControlsOK"] = str(sum(r["success"] for r in other))
    mac["ControlsFalse"] = str(sum(r["false_cuts"] > 0 for r in other))
    mac["CheckTiming"] = f"{max(max(r['skew_p99'], r['lag_p99']) for r in sitl.values()):.2f}"
    mac["CheckMin"] = f"{min(r['min_sep'] for r in sitl.values()):.2f}"
    (OUT / "followup.tex").write_text(
        "".join(rf"\newcommand{{\Rev{key}}}{{{value}}}" + "\n" for key, value in mac.items())
    )
    print(json.dumps(mac, indent=2))
    plot(coupling)


def plot(table):
    groups = ("nominal", "slow", "erratic", "spoofed", "offline", "outage")
    colors = ("#005a88", "#b94610", "#087962")
    fig, axes = plt.subplots(1, 2, figsize=(6.95, 2.24), sharey=True)
    for ax, key, label in zip(
        axes, ("rms_err", "min_sep"), ("RMS formation error (m)", "Closest separation (m)")
    ):
        for i, (method, name) in enumerate(
            zip(("alternating", "trim", "huber"), ("Path", "W-MSR", "Huber"))
        ):
            for j, s in enumerate(groups):
                values = [r[key] for (t, _, c), r in table.items() if t == s and c == method]
                y = 5 - j + (1 - i) * 0.225
                ax.plot([min(values), max(values)], [y, y], color=colors[i], lw=1.2)
                ax.plot(
                    mean(values),
                    y,
                    ("o", "^", "s")[i],
                    color=colors[i],
                    ms=3.4,
                    label=name if not j else None,
                )
        ax.set_yticks(range(6), ["Rejoin", "Offline", "Spoof", "Weave", "Slow", "Nominal"])
        ax.set_xlabel(label, fontsize=8)
        ax.tick_params(labelsize=8, length=0, pad=4)
        ax.set_xlim(left=0)
        ax.set_axisbelow(True)
        ax.grid(axis="x", color="#d4dde3", linewidth=0.6)
        for spine in ax.spines.values():
            spine.set_visible(False)
    fig.legend(*axes[0].get_legend_handles_labels(), frameon=False, ncol=3, loc="upper center", fontsize=8)
    fig.subplots_adjust(top=0.84, bottom=0.21, left=0.106, right=0.98, wspace=0.11)
    fig.savefig(OUT / "figures/paired.pdf")
    plt.close(fig)


if __name__ == "__main__":
    main()
