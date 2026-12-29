"""Check the archived claims, then audit the compiled manuscripts and upload bundle."""

import json
import re
import subprocess
import tarfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAPER = ROOT / "paper"


def rows(name):
    return [json.loads(line) for line in (ROOT / "results" / (name + ".jsonl")).read_text().splitlines()]


def summary(group):
    return len(group), sum(r["success"] for r in group), sum(r["collision"] for r in group)


def verify():
    original = rows("runs")
    assert len(original) == 1350
    assert summary(
        [
            r
            for r in original
            if r["n"] == 5 and r["shape"] == "column" and r["eta"] == 1 and r["variant"] == "full"
        ]
    ) == (300, 300, 0)
    assert summary(rows("fleet")) == (2700, 2693, 0)
    assert summary(rows("fleet_cv")) == (540, 516, 23)
    assert summary(rows("sitl_emulator")) == (405, 405, 0)
    sitl = rows("sitl")
    assert len(sitl) == 381
    expected = {
        ("matched", 5, "base"): (60, 48, 6),
        ("matched", 5, "guarded"): (60, 48, 8),
        ("matched", 5, "jerk_aware"): (120, 111, 0),
        ("stock", 5, "base"): (30, 24, 2),
        ("stock", 5, "jerk_aware"): (30, 28, 0),
        ("matched", 15, "jerk_aware"): (45, 42, 0),
    }
    for k, counts in expected.items():
        assert summary([r for r in sitl if (r["limits"], r["n"], r["controller"]) == k]) == counts
    assert summary([r for r in sitl if r["controller"] == "jerk_aware"]) == (195, 181, 0)
    assert summary(rows("revision/timing")) == (120, 120, 0)
    for name in ("paper", "iros"):
        pdf = PAPER / (name + ".pdf")
        text = subprocess.check_output(["pdftotext", pdf, "-"], text=True)
        assert not any(x in text for x in ("??", "TBD", "FIXME", "TODO"))
        info = subprocess.check_output(["pdfinfo", pdf], text=True)
        pages = int(re.search(r"Pages:\s+(\d+)", info).group(1))
        if name == "iros":
            assert pages <= 8 and all(
                s not in (text + info).lower() for s in ("kartikey", "github.com", "/workspace/")
            )
        else:
            assert "Kartikey" in text
        fonts = subprocess.check_output(["pdffonts", pdf], text=True)
        assert all("yes" in line.split()[-5] for line in fonts.splitlines()[2:])
        print(name, pages, "pages with embedded fonts")
    with tarfile.open(PAPER / "arxiv.tar.gz") as bundle:
        files = {Path(m.name).as_posix() for m in bundle if m.isfile()}
        assert "paper.tex" in files and "iros.tex" not in files
        assert {f for f in files if f.endswith(".pdf")} == {
            "figures/" + k + ".pdf"
            for k in ["timelines", "topview", "errors", "separation", "noise", "ablation", "fleet", "gap", "sitl", "paired", "braking"]
        }
    print("Archive, manuscript checks and historical counts passed.")


if __name__ == "__main__":
    verify()
