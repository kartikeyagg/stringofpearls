"""Airframe profiles, speed-scaled faults and the envelope-gap collision rule."""
import math

import pytest

from pearls.airframes import AIRFRAMES, CLEARANCE, params_for, v_headway
from pearls.metrics import evaluate
from pearls.scenarios import SCENARIOS, at_speed
from pearls.sim import run


@pytest.mark.parametrize("frame", list(AIRFRAMES))
def test_limits_are_physical(frame):
    af = AIRFRAMES[frame]
    for v in (2, 5, 10):
        for d in (5, 10, 20):
            p = params_for(frame, v, d)
            assert p["a_max"] <= af.a_lim <= af.a_tilt + 1e-9
            assert p["v_max"] < af.v_top and p["v_max"] >= v
            assert p["d_member"] - 2 * af.radius >= 2.0       # 1 m clearance + navigation margin
            assert p["r_member"] < d


def test_faults_keep_their_place_on_the_route():
    sc = SCENARIOS["cascade"]
    for v in (2.0, 10.0):
        s = at_speed(sc, v)
        assert [f.kind for f in s.faults] == [f.kind for f in sc.faults]
        assert s.faults[0].val == pytest.approx(5.0 * v / 8.0)          # slow keeps its fraction
        assert s.faults[0].t0 < s.faults[1].t0 < s.faults[2].t0
    assert at_speed(sc, 2.0).faults[-1].t0 > at_speed(sc, 10.0).faults[-1].t0


def test_headway_speed_grows_with_spacing():
    for f in AIRFRAMES:
        assert v_headway(f, 5) < v_headway(f, 10) < v_headway(f, 20)


@pytest.mark.parametrize("frame,speed", [("zmr250", 10.0), ("e610", 2.0)])
def test_nominal_airframe_mission(frame, speed):
    r = run("nominal", seed=1, frame=frame, speed=speed, spacing=10.0, length=400)
    m = evaluate(r)
    assert m["success"], m
    assert m["min_sep"] > CLEARANCE                      # edge-to-edge gap, not centre distance
    assert m["t_mission"] == pytest.approx(400 / speed, rel=0.5)


def test_shaping_limits_braking():
    """A speed-limit fault cannot make the autopilot brake harder than its acceleration limit."""
    r = run("stalled", seed=1, frame="e610", speed=10.0, spacing=20.0, length=600)
    v = r["log"]["v"][:, 2, 0]
    dv = (v[1:] - v[:-1]) / 0.1
    assert dv.min() > -(AIRFRAMES["e610"].a_lim + 0.6)
