"""Needs sitl/bin/arducopter (bash sitl/build.sh); skipped without it."""
import os

import pytest

from pearls import sitl
from pearls.metrics import evaluate


@pytest.mark.skipif(not os.path.exists(sitl.BINARY), reason="ArduCopter SITL is not built")
def test_short_mission_on_real_ardupilot():
    r = sitl.run("nominal", n=3, length=150.0, speedup=8, base=60)
    m = evaluate(r)
    assert r["autopilot"].startswith("ArduCopter")
    assert m["success"] and m["false_cuts"] == 0
    assert r["skew_p99"] < 0.2
