"""Airframe profiles and the controller settings derived from them.

Every limit the swarm layer uses (acceleration, braking, reaction time, top speed, safety
radius) comes from the airframe below, from the cruise speed and from the link length.
Nothing is tuned per run. Numbers are the best public figures found; where a maker
publishes none, the value is an engineering estimate and is marked "est." here and in the
paper's Table of airframes.

    a_tilt = g tan(tilt_max)        horizontal acceleration available at the tilt limit
    drag   = a_tilt / v_top^2       quadratic drag giving the airframe's top speed
    radius = wheelbase / 2 + prop diameter / 2     (envelope used for the 1 m clearance)
"""
import math
from dataclasses import dataclass

G = 9.81


@dataclass(frozen=True)
class Airframe:
    key: str
    name: str
    mass: float          # kg, take-off weight flown in the study
    wheelbase: float     # m, motor-to-motor diagonal
    prop: float          # m, propeller diameter
    tilt_max: float      # deg, autopilot lean-angle limit (ArduCopter ANGLE_MAX)
    a_lim: float         # m/s^2, autopilot horizontal acceleration limit (PSC/WPNAV accel)
    tau: float           # s, attitude (thrust-vector) time constant
    v_top: float         # m/s, level-flight top speed
    climb: float         # m/s, vertical speed limit
    tw: float            # thrust-to-weight ratio at this mass
    kv: float = 2.0      # velocity-loop P gain (ArduCopter PSC_VELXY_P)
    note: str = ""

    @property
    def radius(self):
        return self.wheelbase / 2 + self.prop / 2

    @property
    def a_tilt(self):
        return G * math.tan(math.radians(self.tilt_max))

    @property
    def drag(self):
        return self.a_tilt / self.v_top ** 2

    @property
    def a_up(self):
        return min(0.8 * (self.tw - 1) * G, 6.0)


AIRFRAMES = {
    # 10 L agricultural hexacopter, flown with a full tank (26 kg MTOW). Wheelbase 1.40 m,
    # Hobbywing X6-class power (24 in props). Sprayer firmware keeps lean angles small.
    "e610": Airframe("e610", "EFT E610P", mass=24.0, wheelbase=1.40, prop=0.61, tilt_max=25,
                     a_lim=2.5, tau=0.35, v_top=12.0, climb=2.5, tw=1.8, kv=1.5,
                     note="v_top, tilt, tau est."),
    # 250 mm racing quad (5 in props) running ArduCopter on a small flight controller.
    "zmr250": Airframe("zmr250", "ZMR250", mass=0.55, wheelbase=0.25, prop=0.127, tilt_max=45,
                       a_lim=8.0, tau=0.08, v_top=28.0, climb=5.0, tw=4.0,
                       note="mass, v_top, tau est."),
    # 600 mm folding quad with 15 in props, 4-6S, about 2.7 kg all-up.
    "tarot650": Airframe("tarot650", "Tarot 650 Sport", mass=2.7, wheelbase=0.60, prop=0.38,
                         tilt_max=30, a_lim=4.0, tau=0.18, v_top=18.0, climb=3.0, tw=2.2,
                         note="v_top, tau est."),
    # Medium-lift tactical multirotor, 120 km/h, 15 kg payload. Maker gives no mass or size.
    "shadow": Airframe("shadow", "OMD Shadow", mass=35.0, wheelbase=1.30, prop=0.71, tilt_max=35,
                       a_lim=4.0, tau=0.30, v_top=33.3, climb=4.0, tw=1.9, kv=1.6,
                       note="mass, size, tilt, tau est."),
}

CLEARANCE = 1.0      # m, edge-to-edge gap below which two drones count as collided


def gap(r_a, r_b, dist):
    """Edge-to-edge clearance of two airframe envelopes at centre distance dist."""
    return dist - r_a - r_b


def params_for(frame, v_cruise, spacing):
    """Controller settings for one airframe, cruise speed and link length.

    The original study (generic quad: a_tilt 5.6, tau 0.2, d = 12 m, 8 m/s) used
    a_max 3.5, a_brake 2.0, t_react 0.5, d_member 5 m. The same ratios are kept here.
    """
    af = AIRFRAMES[frame]
    a_max = min(af.a_lim, 0.65 * af.a_tilt)
    d_body = 2 * af.radius
    # safety radius: envelope plus a margin that grows with the free space between pearls
    d_member = d_body + min(5.0, max(2.0, 0.45 * (spacing - d_body)))
    return dict(
        spacing=spacing,
        v_cruise=v_cruise,
        v_max=min(0.9 * af.v_top, max(1.5 * v_cruise, v_cruise + 3.0)),
        vz_max=af.climb,
        a_max=a_max,
        f_anchor=0.85 * a_max,
        a_brake=0.57 * a_max,
        a_emerg=af.a_lim,               # the autopilot's shaping allows no harder braking
        t_react=0.3 + af.tau,          # radio + 10 Hz control (~0.17 s) + attitude lag
        d_member=d_member,
        d_other=d_member + 1.0,
        r_member=min(d_member + 1.0, 0.95 * spacing),
        r_other=d_member + 4.0,
        v_stall=0.25 * v_fly(frame, v_cruise, spacing),   # a quarter of the speed actually flown
        use_range=True,
        stamp_fix=True,
        rss=True,
        a_lead=af.a_lim,                # same airframe ahead: brakes at most at the shaping limit
        a_follow=af.a_lim,
        k_stall=1.0,                    # a slow string never builds 2 lag0 of lag
        a_dec=min(1.5, 0.6 * a_max),
    )


def stopping_distance(frame, v, t_react=None):
    """Distance (m) to stop from v at the controller's braking limit, reaction included."""
    af = AIRFRAMES[frame]
    p = params_for(frame, v, 20.0)
    tr = p["t_react"] if t_react is None else t_react
    return v * tr + v * v / (2 * p["a_brake"])


def v_headway(frame, spacing):
    """Largest cruise speed at which a column link of this length still covers the follower's
    reaction distance when the pearl ahead brakes at the autopilot limit (equal braking)."""
    af = AIRFRAMES[frame]
    d_body = 2 * af.radius
    d_member = d_body + min(5.0, max(2.0, 0.45 * (spacing - d_body)))
    return (spacing - d_member) / (0.3 + af.tau)


def v_fly(frame, v_cruise, spacing):
    """Cruise speed the column will actually fly: the request, or the headway cap if lower."""
    return min(v_cruise, 0.9 * v_headway(frame, spacing))
