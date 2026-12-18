"""End-to-end missions, all through MAVLink bytes with nominal noise."""
import pytest

from pearls.agent import DONE, VARIANTS
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS
from pearls.sim import run


@pytest.mark.parametrize("scenario", list(SCENARIOS))
def test_mission_succeeds_with_noise(scenario):
    r = run(scenario, seed=1)
    m = evaluate(r)
    assert m["success"], m
    assert m["false_cuts"] == 0
    assert m["final_err"] < 2.5
    for j in r["sc"].lost:                     # the string really closed around the loss
        assert all(j not in a.active for a in r["agents"] if a.id not in r["sc"].lost)


def test_runs_are_reproducible():
    a, b = (run("landing", seed=3, length=500)["log"]["p"] for _ in range(2))
    assert a.shape == b.shape and (a == b).all()


def test_rigid_baseline_leaves_slow_drone_behind():
    assert not evaluate(run("slow", seed=1, variant="rigid"))["success"]
