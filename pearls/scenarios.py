"""Fault library. Times are seconds after simulation start (cruise begins ~t=17 s)."""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Fault:
    kind: str
    drone: int
    t0: float = 60.0
    t1: float = math.inf
    val: float = 0.0


@dataclass
class Scenario:
    title: str
    faults: list = field(default_factory=list)
    route: str = "straight"
    shape: str = "column"
    lost: tuple = ()      # drones that are expected to leave the string


SCENARIOS = {
    "nominal": Scenario("Nominal (no fault)"),
    "curved": Scenario("Curved route", route="s_curve"),
    "slow": Scenario("Slow drone (4 m/s)", [Fault("slow", 2, 50, val=4.0)]),
    "slow_temporary": Scenario("Temporarily slow", [Fault("slow", 2, 50, 85, 3.5)]),
    "stalled": Scenario("Stalled drone", [Fault("slow", 2, 60, val=0.3)], lost=(2,)),
    "drift": Scenario("Fly-away (sideways)", [Fault("drift", 1, 60, val=4.0)], lost=(1,)),
    "erratic": Scenario("Erratic weaving", [Fault("erratic", 2, 60, val=8.0)], lost=(2,)),
    "spoofed": Scenario("GNSS spoofed", [Fault("spoof", 3, 60, val=1.0)], lost=(3,)),
    "offline": Scenario("Radio goes offline", [Fault("offline", 2, 60)], lost=(2,)),
    "landing": Scenario("Lands midway", [Fault("land", 2, 60)], lost=(2,)),
    "crash": Scenario("Motor failure, falls", [Fault("kill", 1, 60)], lost=(1,)),
    "front_lost": Scenario("Front pearl offline", [Fault("offline", 0, 60)], lost=(0,)),
    "outage": Scenario("10 s radio outage, re-joins", [Fault("offline", 2, 50, 60)]),
    "two_lost": Scenario("Two lost in sequence", [Fault("offline", 1, 50), Fault("land", 3, 80)], lost=(1, 3)),
    "cascade": Scenario("Slow + fly-away + landing",
                        [Fault("slow", 4, 40, val=5.0), Fault("drift", 1, 65, val=4.0), Fault("land", 2, 100)],
                        lost=(1, 2)),
}


def apply(fleet, radio, faults, t):
    """Write active fault inputs into the fleet. `radio` is a bool array (True = on)."""
    n = fleet.n
    fleet.cap[:] = np.inf
    fleet.rogue = [None] * n
    fleet.add_v[:] = 0
    radio[:] = True
    for f in faults:
        if not f.t0 <= t < f.t1:
            continue
        i = f.drone
        if f.kind == "slow":
            fleet.cap[i] = f.val
        elif f.kind == "drift":
            fleet.rogue[i] = lambda t, v=f.val: (v, v, 0.0)
        elif f.kind == "erratic":
            fleet.add_v[i] = (0, f.val * math.cos(2 * math.pi * (t - f.t0) / 9.0), 0)
        elif f.kind == "spoof":
            fleet.spoof[i] = (0, min(25.0, f.val * (t - f.t0)), 0)
        elif f.kind == "offline":
            radio[i] = False
        elif f.kind == "land":
            fleet.mode[i] = 9
        elif f.kind == "kill":
            fleet.dead[i] = True
            radio[i] = False
        else:
            raise ValueError(f.kind)


T_CRUISE, V_REF, A_RAMP = 17.0, 8.0, 0.6   # cruise starts ~17 s; faults were written for 8 m/s


def _dist(t, v):
    """Distance flown by the string centre at time t, ramping up at A_RAMP to speed v."""
    x = max(0.0, t - T_CRUISE)
    tr = v / A_RAMP
    return 0.5 * A_RAMP * x * x if x < tr else 0.5 * v * tr + v * (x - tr)


def _time(s, v):
    tr = v / A_RAMP
    sr = 0.5 * v * tr
    return T_CRUISE + (math.sqrt(2 * s / A_RAMP) if s < sr else tr + (s - sr) / v)


def at_speed(sc, v):
    """The same scenario for cruise speed v: each fault starts at the same point of the route,
    lasts the same time, and a 'slow' fault keeps the same fraction of cruise speed."""
    faults = []
    for f in sc.faults:
        t0 = _time(_dist(f.t0, V_REF), v)
        val = f.val * v / V_REF if f.kind == "slow" else f.val
        faults.append(Fault(f.kind, f.drone, t0, t0 + (f.t1 - f.t0), val))
    return Scenario(sc.title, faults, sc.route, sc.shape, sc.lost)
