"""String-of-Pearls decentralised swarm controller (one Agent per drone).

Drones are pearls threaded, in order, on a string that slides along the route.
Each agent uses only its own navigation output, broadcast packets from peers and
inter-drone ranges. See paper/paper.pdf for the derivation.
"""
import math
from dataclasses import dataclass, field

import numpy as np

TAKEOFF, FLY, LEFT, DONE = 0, 1, 2, 3


@dataclass
class Params:
    spacing: float = 12.0
    shape: str = "column"        # column | line | vee
    v_cruise: float = 8.0
    v_max: float = 12.0
    vz_max: float = 2.5
    a_max: float = 3.5
    # string dynamics
    kp: float = 0.35             # slot anchor stiffness
    b: float = 1.2               # drag against the sliding string
    ks: float = 0.25             # link stiffness
    c: float = 0.40              # link damping
    f_anchor: float = 3.0        # anchor acceleration limit
    f_link: float = 1.5          # tension limit per link
    # repulsion
    r_member: float = 6.0
    r_other: float = 9.0
    k_rep: float = 1.6
    k_swirl: float = 0.8
    # closing-speed barrier: may only approach as fast as it can still brake
    d_member: float = 5.0
    d_other: float = 6.0
    a_brake: float = 2.0
    t_react: float = 0.5         # velocity-loop + radio reaction time
    k_bar: float = 2.5
    a_emerg: float = 5.0
    # string speed governor
    lag0: float = 2.5
    k_lag: float = 0.4
    a_dec: float = 1.5
    a_acc: float = 0.6
    k_cons: float = 1.0
    retie: float = 2.0           # m/s at which slots slide along the string
    # membership
    t_lost: float = 1.5
    dev_max: float = 6.0
    range_max: float = 2.5
    v_stall: float = 2.0
    k_stall: float = 2.0         # ...while lagging this many lag0 behind its slot
    k_out: float = 3.0           # ...and this many times the typical peer's value
    k_sig_dev: float = 6.0       # ...and these many position-accuracy sigmas
    k_sig_rng: float = 5.0
    t_forget: float = 5.0        # an accusation lapses this long after the evidence ends
    t_dev: float = 2.0
    t_stall: float = 8.0
    t_launch: float = 40.0       # drones still on the ground by then are left behind
    t_hold: float = 20.0         # isolated pearl waits this long below the string
    drop: float = 12.0
    t_sink: float = 3.5          # leaving pearl keeps its speed while sinking, then brakes
    # switches for baselines / ablations
    rss: bool = False            # also assume the drone ahead may brake at a_lead at any time
    a_lead: float = 5.6
    a_follow: float = 5.0
    stamp_fix: bool = True      # broadcast theta at its time stamp (the first study did not)
    jerk: float = 0.0            # m/s^3 the autopilot can follow (ArduPilot PSC_NE_JERK); 0 = ignore
    cap_jerk: bool = True        # count the build-up of braking in the headway cap (False: ablation)
    long_rejoin: bool = False    # excuse a re-joining pearl for as long as this string needs (n > 5)
    queue: bool = False          # leave room for the pearls in between when braking for one further ahead
    v_back: float = math.inf     # m/s, fastest retreat along the route while a pearl is close behind
    use_range: bool = False      # tighten the constraint with inter-drone ranges
    links: bool = True
    adapt: bool = True
    heal: bool = True
    detect: bool = True
    leader_follower: bool = False
    weave: bool = False           # enable alternating lateral excursion detector
    coupling: str = "path"        # path | trim | huber


VARIANTS = {
    "full": {},
    "no_speed": dict(adapt=False),
    "no_heal": dict(heal=False, detect=False),
    "rigid": dict(links=False, adapt=False, heal=False, detect=False),
    "leader_follower": dict(links=False, adapt=False, heal=False, detect=False, leader_follower=True),
}


def slots(n, shape, d):
    """(along, lateral) offset of each of n pearls, centred on the string midpoint."""
    k = np.arange(n) - (n - 1) / 2
    if shape == "column":
        return [(-x * d, 0.0) for x in k]
    if shape == "line":
        return [(0.0, x * d) for x in k]
    if shape == "vee":
        c = math.sqrt(0.5) * d
        a = -np.abs(k) * c
        return [(ai - a.mean(), x * c) for ai, x in zip(a, k)]
    raise ValueError(shape)


def clamp(v, m):
    h = math.sqrt(float(v @ v))
    return v if h <= m else v * (m / h)


@dataclass
class Packet:
    id: int
    t: float
    p: np.ndarray
    v: np.ndarray
    theta: float
    vref: float
    status: int
    key: float                   # threading order: 0 at start, time of re-join later
    votes: int = 0               # bitmask of drones this one accuses


@dataclass
class Peer:
    pkt: Packet
    off: np.ndarray = None       # observer's estimate of the peer's sliding slot offset
    lag: float = 0.0
    speed: float = 0.0
    dev: float = 0.0
    rres: float = 0.0
    t_dev: float = 0.0
    t_rng: float = 0.0
    t_stall: float = 0.0
    excursion: float = 0.0
    last_side: int = 0
    last_peak: float = -math.inf
    t_acc: float = -1e9          # last time the evidence against this peer held


def alternating(q, t, dt, lateral, limit, excused):
    """Two sustained, opposite cross-track excursions. Ignore old or excused evidence."""
    if excused:
        q.last_side, q.last_peak, q.excursion = 0, -math.inf, 0.0
        return False
    side = 1 if lateral > limit else -1 if lateral < -limit else 0
    q.excursion = (q.excursion if side * q.excursion > 0 else 0.0) + side * dt
    if abs(q.excursion) < 0.4 - 1e-9:
        return False
    detected = q.last_side == -side and t - q.last_peak <= 8.0
    q.last_side, q.last_peak = side, t
    return detected


def robust_link(residuals, mode):
    """Complete-graph displacement feedback. Rows are relative slot errors in metres."""
    if mode == "trim":
        # W-MSR with F=1 and zero own residual, independently on each axis.
        result = []
        for column in zip(*residuals):
            x = sorted([0.0, *column])
            if x[-1] > 0:
                x.pop()
            if x[0] < 0:
                x.pop(0)
            result.append(sum(x) / len(x))
        return np.array(result)
    if mode == "huber":
        return sum((clamp(e, 1.0) for e in residuals), np.zeros(3)) / (len(residuals) + 1)
    raise ValueError(mode)


class Agent:
    def __init__(self, idx, n, path, par=None):
        self.id, self.n0, self.path, self.par = idx, n, path, par or Params()
        self.peers = {}
        self.theta, self.vref = 0.0, 0.0
        self.key = 0.0
        self.status = TAKEOFF
        self.vsp = np.zeros(3)
        self.acc = np.zeros(3)                # acceleration commanded in the last tick
        self.accused, self.cut = set(), set()
        self.cut_reason = {}
        self.me = Peer(None)
        self.t_iso = None
        self.hold = None
        self.t_done = 0.0
        self.t_end = 0.0
        self.active = list(range(n))
        self.tension = 0.0
        self.last_t = None
        self.land = False
        self.launched = False                 # string has started to move
        self._adv = 0.0                       # phase advance applied in the last tick
        self.sigma = 0.5                      # own horizontal accuracy (GPS_RAW_INT.h_acc), m

    def hear(self, pkt):
        q = self.peers.get(pkt.id)
        if q is None:
            self.peers[pkt.id] = Peer(pkt)
        elif pkt.t > q.pkt.t:
            q.pkt = pkt

    def packet(self, t, p, v):
        # theta has already been advanced to t + dt this tick; peers extrapolate from t
        th = self.theta - self._adv if self.par.stamp_fix else self.theta
        return Packet(self.id, t, p, v, th, self.vref, self.status, self.key,
                      sum(1 << j for j in self.accused))

    # ---- membership --------------------------------------------------------
    def _members(self, t):
        pr = self.par
        if not pr.heal:
            return list(range(self.n0))
        act = [(self.key, self.id)]
        for j, q in self.peers.items():
            if t - q.pkt.t < pr.t_lost and q.pkt.status != LEFT and j not in self.cut \
                    and not (t > pr.t_launch and q.pkt.status == TAKEOFF):
                act.append((q.pkt.key, j))
        return [j for _, j in sorted(act)]

    def _vote(self, active):
        """Cut a pearl once a strict majority of the other active pearls accuse it."""
        n = len(active)
        if n < 3:
            return
        for j in list(active):
            voters = [i for i in active if i != j]
            yes = sum((j in self.accused) if i == self.id else (self.peers[i].pkt.votes >> j) & 1
                      for i in voters)
            if yes > len(voters) / 2:
                self.cut.add(j)

    def _limits(self, active):
        """Eviction thresholds: a fault must stand out from the group, not just from zero.

        If this drone's own navigation is off, or noise is high, all peers look bad alike and
        the typical (lower-median) value rises with them, so nobody is accused.
        """
        out = []
        pr = self.par
        for name, floor in (("dev", max(pr.dev_max, pr.k_sig_dev * self.sigma)),
                            ("rres", max(pr.range_max, pr.k_sig_rng * self.sigma))):
            x = sorted(getattr(self.peers[j], name) for j in active if j != self.id and j in self.peers)
            out.append(max(floor, pr.k_out * x[(len(x) - 1) // 2]) if x else floor)
        return out

    def _monitor(self, t, dt, p, ranges, active, obstacles):
        pr = self.par
        dev_max, range_max = self._limits(active)
        # a re-joining pearl drops back to the tail at the re-tie speed: the longer the string, the later
        grace = max(25.0, (self.n0 - 1) * pr.spacing / pr.retie) if pr.long_rejoin else 25.0
        for j in active:
            if j == self.id:
                continue
            q = self.peers[j]
            if q.pkt.status != FLY:
                continue
            pj = q.pkt.p + q.pkt.v * (t - q.pkt.t)
            s = self.theta + q.off[0]
            ref, tan = self.path.slot(s, q.off[1])
            e = pj - ref
            along = float(e @ tan)
            cross = e - along * tan
            dev = math.sqrt(float(cross @ cross) + max(0.0, along) ** 2)
            q.dev += (dev - q.dev) * min(1, dt / 1.0)
            # a pearl dodging a known obstacle, or climbing back after re-joining, is excused
            excused = any(np.hypot(*(pj - o)[:2]) < pr.r_other + 6 for o, _ in obstacles) \
                or t - q.pkt.key < grace * (q.pkt.key > 0)
            q.t_dev = q.t_dev + dt if q.dev > dev_max and not excused else 0.0
            weave = False
            if pr.weave:
                lateral = float(tan[0] * e[1] - tan[1] * e[0])
                weave = alternating(q, t, dt, lateral, 0.8 * dev_max,
                                    excused or t - q.pkt.t > 0.4)
            if j in ranges:
                res = abs(ranges[j] - float(np.linalg.norm(pj - p)))
                q.rres += (res - q.rres) * min(1, dt / 1.0)
            q.t_rng = q.t_rng + dt if q.rres > range_max else 0.0
            stalled = q.lag > pr.k_stall * pr.lag0 and q.speed < pr.v_stall
            # everyone slows behind (or is tied to) a stalled pearl: blame only the furthest behind
            if stalled and q.lag < max([self.me.lag] + [self.peers[i].lag for i in active if i != self.id]):
                stalled = False
            if stalled and self.par.rss:
                # a pearl waiting for a re-joining one to drop back past it to the tail is not stalled
                tan = self.path.slot(s)[1]
                back = [(self.key, p)] + [(self.peers[i].pkt.key, self.peers[i].pkt.p) for i in active
                                          if i != j and i != self.id]
                stalled = not any(k > q.pkt.key and float((o - pj) @ tan) > -pr.d_member for k, o in back)
            q.t_stall = q.t_stall + dt if stalled and not excused else 0.0
            for cond, why in ((weave, "weave"), (q.t_dev > pr.t_dev, "deviation"), (q.t_rng > pr.t_dev, "range"),
                              (q.t_stall > pr.t_stall, "stall")):
                if cond:
                    self.accused.add(j)
                    self.cut_reason[j] = why
                    q.t_acc = t
                    break
            else:
                if j in self.accused and t - q.t_acc > pr.t_forget:
                    self.accused.discard(j)
                    self.cut_reason.pop(j, None)

    def _obstacles(self, t, active):
        """Last-known / predicted positions of drones that are no longer pearls."""
        out = []
        for j, q in self.peers.items():
            if j in active and self.par.heal:
                continue
            k, age = q.pkt, t - q.pkt.t
            if age < self.par.t_lost:
                if k.p[2] > 1.0:
                    out.append((k.p + k.v * age, k.v))
            elif age < 45 and k.p[2] > 1.0 and k.status != DONE:
                # protocol: an isolated pearl sinks at constant forward speed, then brakes
                coast = min(age, self.par.t_lost + self.par.t_sink)
                tb = min(max(0.0, age - coast), float(np.hypot(*k.v[:2])) / 2.5)
                pos = k.p + k.v * (coast + tb)
                sp = float(np.hypot(*k.v[:2]))
                if sp > 0.1:
                    pos = pos - k.v / sp * 1.25 * tb * tb
                pos[2] = k.p[2] - min(self.par.drop, 2.0 * max(0, age - self.par.t_lost - 0.5))
                vel = k.v * (max(0.0, 1 - 2.5 * tb / sp) if sp > 0.1 else 0.0)
                out.append((pos, vel))
        return out

    def _repel(self, p, q, radius):
        d = p - q
        if abs(d[2]) > 6:
            return np.zeros(3)
        h = math.hypot(d[0], d[1])
        if h >= radius:
            return np.zeros(3)
        u = np.array([d[0], d[1], 0]) / h if h > 0.05 else np.array([0, 1.0, 0])
        g = radius / max(h, 1.0) - 1
        return self.par.k_rep * g * u + self.par.k_swirl * g * np.array([-u[1], u[0], 0])

    def _ranged(self, p, j, q, ranges):
        """Pull a peer's GNSS position toward us when the measured range says it is closer.

        Navigation biases of two drones add up; a ranging radio measures the gap itself.
        Used only to tighten the constraint, never to relax it.
        """
        if not self.par.use_range or j not in ranges:
            return q
        d = q - p
        h = math.sqrt(float(d @ d))
        return q if h < 1e-3 or ranges[j] >= h else p + d * (max(ranges[j], 0.05) / h)

    def _barrier(self, acc, p, v, q, vq, d_safe, queued=False):
        """Project acc so the gap to q can never close faster than it can be braked.

        Allowed closing speed w solves w t_react + w^2 / (2 a) = h - d_safe outside d_safe;
        inside it the gap must open (only stop closing, if the gap is to a pearl further ahead).
        With pr.jerk, acceleration takes a / jerk to build up and as long to end: the first adds to
        the reaction time, and the speed still to change during the second counts as already changed.
        This is a constraint, not a force: the other terms cannot outvote it.
        """
        d = q - p
        if abs(d[2]) > 6:
            return acc
        h = math.hypot(d[0], d[1])
        if h < 0.05 or h > 40:
            return acc
        u = np.array([d[0], d[1], 0]) / h
        gap = h - d_safe
        if queued:
            gap = max(gap, 0.0)
        jerk, w, wsp = self.par.jerk, v, self.vsp
        if jerk:
            a = float(self.acc @ u)
            dv = a * abs(a) / (2 * jerk)
            wsp = self.vsp + dv * u
            w = v + (dv - 1.0) * u           # v trails vsp: count it only if it is well above
        at = self.par.a_brake * self._t_react(self.par.a_brake)
        allow = math.sqrt(at * at + 2 * self.par.a_brake * gap) - at if gap > 0 else 0.8 * gap
        over = max(float((w - vq) @ u), float((wsp - vq) @ u)) - allow
        if self.par.rss:
            # responsibility-sensitive form: we must be able to stop behind q even if q brakes now
            # at its full limit a_lead; our own braking is a_follow after t_react
            af, al = self.par.a_follow, self.par.a_lead
            budget = gap + max(0.0, float(vq @ u)) ** 2 / (2 * al)
            at = af * self._t_react(af)
            allow2 = math.sqrt(at * at + 2 * af * budget) - at if budget > 0 else 0.8 * budget
            over = max(over, max(float(w @ u), float(wsp @ u)) - allow2)
        if over <= 0:
            return acc
        return acc - (max(0.0, float(acc @ u)) + self.par.k_bar * over) * u

    def _t_react(self, a):
        """Reaction time, plus half the time that braking at a takes to build up."""
        return self.par.t_react + (a / (2 * self.par.jerk) if self.par.jerk else 0.0)

    def _between(self, p, q, tan, ahead, cons):
        """Number of drones on the way from p to q, which is `ahead` metres further on."""
        n = 0
        for a, (o, _, _) in cons:
            if 1.0 < a < ahead - 1.0:
                e = o - p - a / ahead * (q - p)
                n += math.hypot(e[0], e[1]) < 0.5 * self.par.d_member and abs(e[2]) < 6
        return n

    def _shape(self, acc, dt):
        """Change the commanded acceleration no faster than the autopilot can follow."""
        if self.par.jerk:
            acc = self.acc + clamp(acc - self.acc, self.par.jerk * dt)
        self.acc = acc
        return acc

    # ---- control --------------------------------------------------------------
    def step(self, t, p, v, ranges):
        """Advance one tick; returns (v_sp, a_ff) or None when the drone should LAND."""
        pr = self.par
        dt = 0.1 if self.last_t is None else max(1e-3, t - self.last_t)
        self.last_t = t
        if self.land:
            return None
        if self.status == TAKEOFF and p[2] > self.path.alt - 1.5:
            self.status = FLY

        # isolation failsafe: a pearl that hears nobody leaves the string downwards
        heard = max([q.pkt.t for q in self.peers.values()], default=t if t < 5 else -1e9)
        alone = all(q.pkt.status in (LEFT, DONE) or j in self.cut for j, q in self.peers.items())
        if self.n0 > 1 and t - heard > pr.t_lost and not (self.peers and alone):
            if self.t_iso is None:
                self.t_iso = t
            if t - self.t_iso > pr.t_hold:
                self.status, self.land = LEFT, True
                return None
            tgt = self.path.alt - pr.drop
            brake = pr.b if t - self.t_iso > pr.t_sink else 0.0   # sink clear of followers first
            acc = np.array([-brake * self.vsp[0], -brake * self.vsp[1],
                            pr.b * (np.clip(0.8 * (tgt - p[2]), -2.5, 2.5) - self.vsp[2])])
            acc = clamp(acc * 2, pr.a_max)
            acc = self._shape(acc, dt)
            self.vsp = self.vsp + acc * dt
            return self.vsp, acc
        if self.t_iso is not None:            # link is back: re-thread at the tail
            self.t_iso, self.key = None, t
            self.me = Peer(None)
            fresh = [q.pkt for q in self.peers.values() if t - q.pkt.t < pr.t_lost]
            self.theta = float(np.median([k.theta for k in fresh]))
            self.vref = float(np.median([k.vref for k in fresh]))

        active = self._members(t)
        if pr.detect and self.status == FLY:
            self._vote(active)
            if self.id in self.cut:
                self.status, self.land = LEFT, True
                return None
            active = [j for j in active if j not in self.cut]
        self.active = active
        me = active.index(self.id)

        # slots slide smoothly along the string to their new places (re-tie)
        goal = slots(len(active), pr.shape, pr.spacing)
        for k, j in enumerate(active):
            q = self.me if j == self.id else self.peers.get(j)
            if q is None:
                continue
            tgt = np.array(goal[k])
            if q.off is None:
                q.off = tgt
            else:
                d = tgt - q.off
                h = math.hypot(*d)
                q.off = tgt if h <= pr.retie * dt or not self.launched else q.off + d * (pr.retie * dt / h)

        fresh = {j: self.peers[j].pkt for j in active
                 if j != self.id and j in self.peers and t - self.peers[j].pkt.t < pr.t_lost}
        obstacles = self._obstacles(t, active)

        # lag of every pearl behind its own slot
        worst, worst_speed = 0.0, pr.v_cruise
        for j in active:
            q = self.me if j == self.id else self.peers.get(j)
            if q is None or (j != self.id and j not in fresh):
                continue
            pj, vj = (p, v) if j == self.id else (fresh[j].p + fresh[j].v * (t - fresh[j].t), fresh[j].v)
            s = self.theta + q.off[0]
            lag = s - self.path.project(pj, s)
            tan = self.path.slot(s)[1]
            q.lag += (lag - q.lag) * min(1, dt / 0.5)
            q.speed += (float(vj @ tan) - q.speed) * min(1, dt / 0.8)
            if q.lag > worst and j not in self.accused:
                worst, worst_speed = q.lag, q.speed
        if pr.detect and self.status == FLY and self.launched:
            self._monitor(t, dt, p, ranges, active, obstacles)

        # string speed governor + median consensus on (theta, vref)
        ready = self.status >= FLY and all(k.status >= FLY for k in fresh.values()) and t > 5
        if ready:
            self.launched = True
            tgt = pr.v_cruise
            if pr.adapt and worst > pr.lag0:
                tgt = min(tgt, max(0.0, worst_speed - pr.k_lag * (worst - pr.lag0)))
            tgt = min(tgt, math.sqrt(2 * 0.8 * max(0.0, self.path.length - self.theta)))
            if pr.rss and pr.shape == "column":   # headway cap: ask only for a speed every link can absorb
                tgt = min(tgt, max(pr.v_stall, 0.9 * (pr.spacing - pr.d_member) / (self._t_react(pr.a_follow) if pr.cap_jerk else pr.t_react)))
            self.vref += max(-pr.a_dec * dt, min(pr.a_acc * dt, tgt - self.vref))
            if fresh and not pr.leader_follower:
                th = float(np.median([k.theta + k.vref * (t - k.t) for k in fresh.values()] + [self.theta]))
                vr = float(np.median([k.vref for k in fresh.values()] + [self.vref]))
                self.vref += pr.k_cons * dt * (vr - self.vref)
                self.theta += max(-3, min(3, pr.k_cons * (th - self.theta))) * dt
            th0 = self.theta
            self.theta = min(self.theta + self.vref * dt, self.path.length)
            self._adv = self.theta - th0

        if self.status == TAKEOFF:            # the autopilot is climbing; do not wind up
            self.vsp, self.acc = np.zeros(3), np.zeros(3)
            return self.vsp, np.zeros(3)

        # forces on this pearl
        slot, tan = self.path.slot(self.theta + self.me.off[0], self.me.off[1])
        vdes = self.vref * tan
        if pr.leader_follower and self.id > 0:
            q = self.peers.get(self.id - 1)
            if q is not None:
                a0, a1 = slots(self.n0, pr.shape, pr.spacing)[self.id - 1:self.id + 1]
                s = self.path.project(q.pkt.p, self.theta + a0[0]) - a0[0]
                self.theta = min(s, self.path.length)
                slot = self.path.slot(s + a1[0], a1[1])[0]
                vdes = q.pkt.v if t - q.pkt.t < pr.t_lost else np.zeros(3)
        acc = clamp(pr.kp * (slot - p), pr.f_anchor) - pr.b * (self.vsp - vdes)
        self.tension = 0.0
        if pr.links and pr.coupling != "path":
            residuals = []
            for j, pk in fresh.items():
                offset = self.peers[j].off
                ref_j = self.path.slot(self.theta + offset[0], offset[1])[0]
                residuals.append(pk.p + pk.v * (t - pk.t) - p - (ref_j - slot))
            if residuals:
                link_force = clamp(2 * pr.ks * robust_link(residuals, pr.coupling), 2 * pr.f_link)
                self.tension = float(np.linalg.norm(link_force))
                acc = acc + link_force
        elif pr.links:
            for k in (me - 1, me + 1):
                if 0 <= k < len(active) and active[k] in fresh:
                    j = active[k]
                    pk = fresh[j]
                    ref_j = self.path.slot(self.theta + self.peers[j].off[0], self.peers[j].off[1])[0]
                    strain = (pk.p + pk.v * (t - pk.t) - p) - (ref_j - slot)
                    f = clamp(pr.ks * strain + pr.c * (pk.v - v), pr.f_link)
                    self.tension = max(self.tension, math.sqrt(float(f @ f)))
                    acc = acc + f
        for j, k in fresh.items():
            acc = acc + self._repel(p, k.p + k.v * (t - k.t), pr.r_member)
        for o, _ in obstacles:
            acc = acc + self._repel(p, o, pr.r_other)
        acc = clamp(acc, pr.a_max)
        wide = 3 * max(0.0, self.sigma - 0.5)      # poorer navigation, wider safety radius
        # give-way rule: whoever is behind yields. Constraints from ahead are applied last, so
        # a pearl is never pushed into the one in front by the one behind it.
        cons = [(self._ranged(p, j, k.p + k.v * (t - k.t), ranges), k.v, pr.d_member + wide)
                for j, k in fresh.items()]
        cons += [(o, vo, pr.d_other + wide) for o, vo in obstacles]
        cons = sorted(((float((c[0] - p) @ tan), c) for c in cons), key=lambda x: x[0])
        for ahead, (q, vq, ds) in cons:
            if ahead > -0.5 * ds or float(np.hypot(*(q - p)[:2])) < ds:
                m = self._between(p, q, tan, ahead, cons) if pr.queue else 0
                acc = self._barrier(acc, p, v, q, vq, ds + m * pr.d_member, m > 0)
        acc = clamp(acc, pr.a_emerg)
        acc = self._shape(acc, dt)
        if pr.v_back < math.inf and any(-2 * pr.spacing < a < 0 for a, _ in cons):
            back = -pr.v_back - float((self.vsp + acc * dt) @ tan)
            if back > 0:
                acc = acc + back / dt * tan
                self.acc = acc
        self.vsp = self.vsp + acc * dt
        h = math.hypot(self.vsp[0], self.vsp[1])
        if h > pr.v_max:
            self.vsp[:2] *= pr.v_max / h
        self.vsp[2] = max(-pr.vz_max, min(pr.vz_max, self.vsp[2]))

        # arrival
        if self.theta > self.path.length - 0.5 and self.status == FLY:
            self.t_end += dt
            near = np.linalg.norm(slot - p) < 2.5 and worst < pr.lag0
            self.t_done = self.t_done + dt if near else 0.0
            if self.t_done > 4 or self.t_end > 40:
                self.status = DONE
        if self.status == DONE:
            waiting = [k for k in fresh.values() if k.status == FLY]
            if not waiting or self.t_end > 45:
                self.land = True
                return None
        return self.vsp, acc
