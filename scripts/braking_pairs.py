"""Pair original SITL stress cases by scenario and seed for the two-factor comparison."""

import json
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
scenarios = ("landing", "stalled", "cascade")
methods = ("guarded", "guarded_slow", "shaped_fast", "jerk_aware")


def differences():
    rows = [
        r
        for r in map(json.loads, (ROOT / "results/sitl.jsonl").read_text().splitlines())
        if r["limits"] == "matched"
        and r["n"] == 5
        and r["scenario"] in scenarios
        and r["seed"] < 4
        and r["controller"] in methods
    ]
    d = {(r["scenario"], r["seed"], r["controller"]): r["min_sep"] for r in rows}
    assert len(rows) == len(d) == 48
    x = np.array([[d[s, seed, m] for m in methods] for s in scenarios for seed in range(4)])
    assert np.array_equal((x <= 2).sum(axis=0), [7, 6, 0, 0])
    return np.array([x[:, 1] - x[:, 0], x[:, 2] - x[:, 0], x[:, 3] - x[:, 2]])


def main():
    delta = differences()
    fig, ax = plt.subplots(figsize=(3.45, 2.08))
    ax.axvline(0, lw=0.8, color="#4f5964")
    for j, (name, color) in enumerate(
        zip(("Landing", "Stall", "Cascade"), ("#005a88", "#b94610", "#087962"))
    ):
        for i, data in enumerate(delta):
            values = data[4 * j : 4 * j + 4]
            y = 2 - i + (1 - j) * 0.207
            ax.scatter(
                values,
                y + np.linspace(-0.05, 0.05, 4),
                marker=("o", "^", "s")[j],
                s=11,
                alpha=0.85,
                color=color,
                label=name if i == 0 else None,
            )
    for data in delta:
        print("Improved, range, median", sum(data > 0), data.min(), data.max(), np.median(data))
    ax.set_yticks([2, 1, 0], ["Cap only\nvs guarded", "Commands\nvs guarded", "Both vs\ncommands"])
    ax.set_xticks([-1, 0, 2, 4, 6, 8])
    ax.set_xlabel("Change in closest separation (m)", fontsize=7.5)
    ax.set_axisbelow(True)
    ax.grid(axis="x", color="#d4dde3", linewidth=0.5)
    for spine in ax.spines.values():
        spine.set_visible(False)
    ax.tick_params(labelsize=7.3, length=0, pad=3)
    fig.legend(
        *ax.get_legend_handles_labels(),
        loc="upper center",
        ncol=3,
        fontsize=7.3,
        frameon=False,
        handletextpad=0.15,
        columnspacing=0.8,
    )
    fig.subplots_adjust(top=0.82, bottom=0.22, left=0.24, right=0.97)
    fig.savefig(ROOT / "paper/figures/braking.pdf")
    plt.close(fig)


if __name__ == "__main__":
    main()
