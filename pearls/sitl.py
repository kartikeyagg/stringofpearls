"""Fly the swarm on real ArduCopter SITL: one arducopter process per pearl, over MAVLink/TCP.

  bash sitl/build.sh                                             # clone + build ArduCopter once
  python -m pearls.sitl --scenario offline                       # one mission
  python -m pearls.sitl --scenario all --seeds 1 --out results/sitl.jsonl

The agents, radio model, faults and scoring are those of pearls/sim.py. What changes is that
ArduPilot's EKF, position controller, motor mixer and physics replace vehicle.Fleet.

Time is ArduPilot's own clock. A 10 Hz control tick runs once every vehicle has reached it,
and SIM_SPEEDUP is trimmed per vehicle so that no vehicle runs ahead ("skew" in the output).
Truth (SIM_STATE) goes only to the metrics and to the simulated ranging sensor.
How each fault reaches ArduPilot:
  slow, drift, erratic   the companion's velocity setpoint is altered (as in the emulator)
  spoof                  SIM_GPS1_GLTCH, so the EKF is really fed a drifting GNSS position
  kill                   SIM_ENGINE_FAIL on all motors
  land                   LAND mode;  offline: the peer radio is cut
"""
import argparse
import heapq
import json
import math
import os
import re
import shutil
import socket
import subprocess
import tempfile
import time
from pathlib import Path as File
from types import SimpleNamespace

import numpy as np

from . import link
from .agent import DONE, FLY, LEFT, Agent, Params, slots
from .metrics import evaluate
from .scenarios import SCENARIOS, apply
from .sim import make_path
from .vehicle import GUIDED, LAND, M_LAT, M_LON, Fleet, Noise, codec, from_global, mav, to_global

ROOT = File(__file__).resolve().parent.parent
BINARY = os.environ.get("ARDUCOPTER", str(ROOT / "sitl/bin/arducopter"))
DEFAULTS = os.environ.get("ARDUCOPTER_PARM", str(ROOT / "sitl/bin/copter.parm"))
ALT0, TICK = 584.0, 0.1
# "stock" flies ArduCopter's default limits and SITL's default quad, whose drag needs its whole
# 30 deg lean at about 11.5 m/s airspeed. "matched" uses the limits (Params.v_max, a_emerg, vz_max)
# and the drag (Fleet.DRAG: 0.02 v^2 m/s^2) of the emulator's generic quad.
LIMITS = {"stock": {}, "matched": dict(WP_SPD=12, WP_ACC=5, WP_SPD_UP=2.5, WP_SPD_DN=2.5, WP_ACC_Z=2.5)}
LIMITS["matched_jerk20"] = dict(LIMITS["matched"], PSC_NE_JERK=20)   # default is 5 m/s^3
MODELS = {"stock": None, "matched": dict(mdrag_coef=0, refAngle=45, refSpd=round(math.sqrt(9.81 / Fleet.DRAG), 2))}
MODELS["matched_jerk20"] = MODELS["matched"]
# "base": the generic controller of the main study. "guarded": the additions of the airframe study
# (hard-braking barrier, ranging-tightened barrier, phase stamp) at the same 12 m / 8 m/s.
CONTROLLERS = {"base": dict(stamp_fix=False), "guarded": dict(rss=True, use_range=True, stamp_fix=True, a_lead=5.0, a_follow=5.0,
                                           k_stall=1.0)}
# "jerk_aware": guarded, but its commands can be followed at ArduPilot's jerk limit (PSC_NE_JERK, 5 m/s^3),
# it brakes for the whole queue ahead and hardly backs up. Use this one on ArduPilot.
CONTROLLERS["jerk_aware"] = dict(CONTROLLERS["guarded"], jerk=4.0, queue=True, v_back=2.5,
                                 long_rejoin=True)
CONTROLLERS["alternating"] = dict(CONTROLLERS["jerk_aware"], weave=True)
for mode in ("trim", "huber"):
    CONTROLLERS[mode] = dict(CONTROLLERS["alternating"], coupling=mode)
# ablations that separate its two parts: flying no faster than a link can absorb, and the braking commands
CONTROLLERS["guarded_slow"] = dict(CONTROLLERS["guarded"], v_cruise=5.6)       # the speed cap alone
CONTROLLERS["shaped_fast"] = dict(CONTROLLERS["jerk_aware"], cap_jerk=False)   # the commands alone


class Autopilot:
    """One arducopter process and the MAVLink connection of its companion computer."""

    def __init__(self, i, p0, workdir, params, speedup, base, model=None):
        self.i, self.sys = i, i + 1
        self.dir = File(workdir) / f"drone{i}"
        self.dir.mkdir(parents=True)
        parm = self.dir / "pearl.parm"
        parm.write_text("".join(f"{k} {v}\n" for k, v in params.items()))
        frame = "+"
        if model:
            (self.dir / "frame.json").write_text(json.dumps(model))
            frame = "+:frame.json"      # ArduPilot opens files relative to its directory
        lat, lon = to_global(p0)
        self.proc = subprocess.Popen(
            [BINARY, "--model", frame, "--wipe", "--speedup", str(speedup), "--instance", str(base + i),
             "--sysid", str(self.sys), "--home", f"{lat * 1e-7:.7f},{lon * 1e-7:.7f},{ALT0},0",
             "--defaults", f"{DEFAULTS},{parm}"],
            cwd=self.dir, stdin=subprocess.DEVNULL, stdout=open(self.dir / "log.txt", "w"), stderr=subprocess.STDOUT)
        self.addr = ("127.0.0.1", 5760 + 10 * (base + i))
        self.tx, self.rx = codec(self.sys, 191), codec(255, 191)
        self.sock = None
        self.t = 0.0                    # autopilot clock, s
        self.nav = self.truth = None
        self.vtruth = np.zeros(3)
        self.armed, self.mode, self.sigma = False, None, 0.5
        self.acks, self.text, self.version = {}, [], None

    def connect(self, timeout=30):
        end = time.time() + timeout
        while True:
            try:
                self.sock = socket.create_connection(self.addr, 1)
                break
            except OSError:
                if time.time() > end or self.proc.poll() is not None:
                    raise RuntimeError(f"arducopter {self.i} did not start, see {self.dir}/log.txt")
                time.sleep(0.1)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.setblocking(False)

    def send(self, data):
        self.sock.setblocking(True)
        self.sock.sendall(data)
        self.sock.setblocking(False)

    def param(self, name, value):
        self.send(link.pack(self.tx, self.tx.param_set_encode(
            self.sys, 1, name.encode(), float(value), mav.MAV_PARAM_TYPE_REAL32)))

    def poll(self):
        while True:
            try:
                data = self.sock.recv(65536)
            except BlockingIOError:
                return
            if not data:
                raise RuntimeError(f"arducopter {self.i} closed the link, see {self.dir}/log.txt")
            for m in self.rx.parse_buffer(data) or []:
                self._handle(m)

    def _handle(self, m):
        ty = m.get_type()
        if ty == "GLOBAL_POSITION_INT":
            self.nav, self.t = from_global(m), m.time_boot_ms * 1e-3
        elif ty == "SIM_STATE":
            q = SimpleNamespace(lat=m.lat_int, lon=m.lon_int, relative_alt=(m.alt - ALT0) * 1e3,
                                vx=m.vn * 100, vy=m.ve * 100, vz=m.vd * 100)
            self.truth, self.vtruth = from_global(q)
        elif ty == "GPS_RAW_INT" and m.h_acc:
            self.sigma = m.h_acc * 1e-3
        elif ty == "HEARTBEAT" and m.get_srcComponent() == 1:
            self.armed, self.mode = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED), m.custom_mode
        elif ty == "COMMAND_ACK":
            self.acks[m.command] = m.result
        elif ty == "STATUSTEXT":
            self.text.append((round(self.t, 1), m.text))
            v = re.match(r"ArduCopter V\S+ \(\w+\)", m.text)
            self.version = v.group(0) if v else self.version

    def close(self):
        if self.sock:
            self.sock.close()
        self.proc.kill()
        self.proc.wait()


class Swarm:
    def __init__(self, p0, workdir, params, speedup, base, model=None):
        self.speedup, self.trim = speedup, [1.0] * len(p0)
        self.v = []
        try:
            for i, p in enumerate(p0):
                self.v.append(Autopilot(i, p, workdir, params, speedup, base, model))
            for a in self.v:
                a.connect()
        except BaseException:
            self.close()
            raise
        self.epoch = [0.0] * len(p0)

    def close(self):
        for a in self.v:
            a.close()

    def clocks(self):
        return [a.t - e for a, e in zip(self.v, self.epoch)]

    def wait(self, cond, what, sim_s, wall_s=120):
        """Poll until cond() holds, limited in both ArduPilot time and wall time."""
        t0, end = min(a.t for a in self.v), time.time() + wall_s
        while True:
            for a in self.v:
                a.poll()
            if cond():
                return
            if min(a.t for a in self.v) - t0 > sim_s or time.time() > end:
                txt = [f"drone {a.i}: {a.text[-3:]}" for a in self.v]
                raise RuntimeError(f"timeout waiting for {what}; " + "; ".join(txt))
            time.sleep(0.001)

    def pace(self, t=math.inf):
        """Slow down vehicles that run ahead of the slowest, or of the controllers' clock t.

        Returns the spread of the clocks and how far the slowest is ahead of t (s).
        """
        c = self.clocks()
        lo = min(c)
        for k, a in enumerate(self.v):
            want = round(1.0 - min(0.5, max(0.0, c[k] - lo - 0.03, c[k] - t - 0.1) * 2), 2)
            if abs(want - self.trim[k]) >= 0.04:
                self.trim[k] = want
                a.param("SIM_SPEEDUP", self.speedup * want)
        return max(c) - lo, lo - t

    def launch(self, alt):
        """Arm (all ArduPilot pre-arm checks on) and take off together. That instant is t = 0."""
        asked = [0.0]

        def telemetry():                 # requests sent while ArduPilot boots can be lost: repeat
            if time.time() - asked[0] > 0.5:
                asked[0] = time.time()
                for a in self.v:
                    for msg, hz in ((mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 20), (mav.MAVLINK_MSG_ID_SIM_STATE, 20),
                                    (mav.MAVLINK_MSG_ID_GPS_RAW_INT, 1), (mav.MAVLINK_MSG_ID_HEARTBEAT, 5)):
                        a.send(link.command(a.tx, a.sys, mav.MAV_CMD_SET_MESSAGE_INTERVAL, msg, 1e6 / hz))
            return all(a.nav and a.truth is not None for a in self.v)

        self.wait(telemetry, "telemetry", 60)
        for a in self.v:
            a.send(link.pack(a.tx, a.tx.command_long_encode(
                a.sys, 1, mav.MAV_CMD_DO_SEND_BANNER, 0, 0, 0, 0, 0, 0, 0, 0)))
        tried = [-1e9] * len(self.v)

        def armed():
            for k, a in enumerate(self.v):
                if not a.armed and a.t - tried[k] > 1.0:
                    tried[k] = a.t
                    a.send(link.set_mode(a.tx, a.sys, GUIDED))
                    a.send(link.arm(a.tx, a.sys))
            self.epoch = [0.0] * len(self.v)
            self.pace()
            return all(a.armed and a.mode == GUIDED for a in self.v)

        self.wait(armed, "arming", 120)
        for a in self.v:
            a.acks.pop(mav.MAV_CMD_NAV_TAKEOFF, None)
            a.send(link.takeoff(a.tx, a.sys, alt))
        self.epoch = [a.t for a in self.v]
        self.wait(lambda: all(mav.MAV_CMD_NAV_TAKEOFF in a.acks for a in self.v), "take-off ACK", 5)
        bad = [a.i for a in self.v if a.acks[mav.MAV_CMD_NAV_TAKEOFF] != 0]
        if bad:
            raise RuntimeError(f"take-off refused by {bad}")


def run(scenario="nominal", n=5, eta=1.0, seed=0, controller="jerk_aware", length=1000.0, t_max=None,
        limits="matched", speedup=5.0, base=0, workdir=None, params=None):
    """Fly one mission; returns the same dictionary as pearls.sim.run, so evaluate() applies.

    `params` are laid over the settings of `controller`; pass controller="base" to start from none.
    """
    sc = SCENARIOS[scenario]
    par = Params(**{"shape": sc.shape, **CONTROLLERS[controller], **(params or {})})
    path = make_path(sc.route, length)
    # seeded per scenario, so that one unlucky GNSS bias draw is not shared by all of them
    rng, noise = np.random.default_rng([seed, list(SCENARIOS).index(scenario)]), Noise(eta)
    p0 = [path.slot(a, l)[0] * (1, 1, 0) for a, l in slots(n, par.shape, par.spacing)]
    ap = {"LOG_BACKEND_TYPE": 1 if workdir else 0, "SIM_WIND_SPD": noise.wind_mean,
          "SIM_WIND_DIR": round(float(rng.uniform(0, 360)), 1), "SIM_WIND_TURB": noise.gust, **LIMITS[limits]}
    tmp = os.path.abspath(workdir) if workdir else tempfile.mkdtemp(prefix="pearls_sitl_")
    swarm = Swarm(p0, tmp, ap, speedup, base, MODELS[limits])
    ok = False
    try:
        swarm.launch(path.alt)
        r = _fly(swarm, sc, par, path, n, rng, noise, t_max or 420.0 + 20 * max(0, n - 5))
        ok = True
    finally:
        swarm.close()
        if ok and not workdir:
            shutil.rmtree(tmp, ignore_errors=True)
    r.update(eta=eta, seed=seed, variant="full", controller=controller, scenario=scenario, limits=limits, frame=None, speed=None,
             airframe=None)
    return r


def _fly(swarm, sc, par, path, n, rng, noise, t_max):
    agents = [Agent(i, n, path, par) for i in range(n)]
    mesh = codec(255, 191)          # every receiver decodes the same bytes, so decode them once
    radio, air, cnt = np.ones(n, bool), [[] for _ in range(n)], 0
    # stand-in with the fields scenarios.apply() writes; translated to ArduPilot below
    fx = SimpleNamespace(n=n, cap=np.full(n, np.inf), rogue=[None] * n, add_v=np.zeros((n, 3)),
                         spoof=np.zeros((n, 3)), dead=np.zeros(n, bool), mode=np.zeros(n, int))
    bias, killed, landing = rng.normal(0, 1, (n, 2)) * noise.gps_bias, np.zeros(n, bool), np.zeros(n, bool)
    log = dict(t=[], p=[], v=[], theta=[], vref=[], tension=[], active=[], status=[])
    sent = lost = 0
    skew, lag, wall0 = [], [], time.time()
    for k in range(int(t_max / TICK)):
        t = k * TICK
        swarm.wait(lambda: min(swarm.clocks()) >= t, f"t={t:.1f}", 30)
        ahead, behind = swarm.pace(t)
        skew.append(ahead)
        lag.append(behind)
        apply(fx, radio, sc.faults, t)
        true = np.array([a.truth for a in swarm.v])
        if k % 10 == 0:                         # slow Gauss-Markov GNSS bias, plus spoofing
            if noise.eta:
                bias += -bias / 60 + noise.gps_bias * math.sqrt(2 / 60) * rng.normal(0, 1, (n, 2))
            for i, ap in enumerate(swarm.v):
                off = bias[i] + fx.spoof[i, :2]
                ap.param("SIM_GPS1_GLTCH_X", off[0] / M_LAT)
                ap.param("SIM_GPS1_GLTCH_Y", off[1] / M_LON)
        for i, (a, ap) in enumerate(zip(agents, swarm.v)):
            while air[i] and air[i][0][0] <= t:
                data = heapq.heappop(air[i])[2]
                if radio[i]:
                    a.hear(data)
            rngs = {j: float(np.linalg.norm(true[i] - true[j]) + rng.normal() * noise.range_white)
                    for j in range(n) if j != i and radio[i] and radio[j]}
            a.sigma = ap.sigma
            if fx.dead[i]:
                if not killed[i]:
                    killed[i] = True
                    ap.param("SIM_ENGINE_FAIL", 15)
                a.status = LEFT
                continue
            if (fx.mode[i] == LAND or ap.mode == LAND) and a.status != DONE:
                a.status, a.land = LEFT, True
            p, v = ap.nav
            cmd = a.step(t, p, v, rngs)
            if cmd is None:
                if ap.mode != LAND and (not landing[i] or k % 10 == 0):
                    landing[i] = True
                    ap.send(link.set_mode(ap.tx, ap.sys, LAND))
            elif a.status >= FLY:
                sp, ff = cmd[0].copy(), cmd[1].copy()
                if fx.rogue[i] is not None:
                    sp, ff = np.array(fx.rogue[i](t), float), np.zeros(3)
                h = math.hypot(sp[0], sp[1])
                if h > fx.cap[i]:
                    sp[:2] *= fx.cap[i] / h
                    ff[:] = 0
                ap.send(link.setpoint(ap.tx, ap.sys, t, sp + fx.add_v[i], ff))
            if radio[i]:
                data, = map(link.decode_packet, mesh.parse_buffer(link.encode_packet(ap.tx, a.packet(t, p, v))))
                for j in range(n):
                    if j == i:
                        continue
                    sent += 1
                    if rng.random() < noise.loss:
                        lost += 1
                        continue
                    cnt += 1
                    heapq.heappush(air[j], (t + noise.delay + rng.exponential() * noise.jitter, cnt, data))
        log["t"].append(t)
        log["p"].append(true)
        log["v"].append(np.array([a.vtruth for a in swarm.v]))
        for key, val in (("theta", [a.theta for a in agents]), ("vref", [a.vref for a in agents]),
                         ("tension", [a.tension for a in agents]), ("status", [a.status for a in agents]),
                         ("active", [sum(1 << j for j in a.active) for a in agents])):
            log[key].append(val)
        if t > 5 and not any(a.armed for a in swarm.v if a.i not in sc.lost):
            break
    return dict(log={k: np.array(v) for k, v in log.items()}, agents=agents, path=path, sc=sc, par=par, n=n,
                loss=lost / max(1, sent), skew=float(np.max(skew)), skew_p99=float(np.percentile(skew, 99)),
                lag=float(np.max(lag)), lag_p99=float(np.percentile(lag, 99)),
                rate=t / (time.time() - wall0), text=[a.text for a in swarm.v],
                autopilot=next((a.version for a in swarm.v if a.version), None))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", default="nominal", choices=["all", *SCENARIOS])
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--eta", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0, help="first seed")
    ap.add_argument("--seeds", type=int, default=1, help="number of seeds")
    ap.add_argument("--length", type=float, default=1000.0)
    ap.add_argument("--limits", default="matched", choices=LIMITS)
    ap.add_argument("--controller", default="jerk_aware", choices=CONTROLLERS)
    ap.add_argument("--speedup", type=float, default=5.0)
    ap.add_argument("--base", type=int, default=0, help="first SITL instance number (ports 5760 + 10 * base)")
    ap.add_argument("--out", help="append one JSON line per mission; missions already there are skipped")
    ap.add_argument("--workdir", help="keep ArduPilot's logs here (new directory per mission)")
    a = ap.parse_args()
    done = set()
    if a.out and os.path.exists(a.out):
        done = {(r["scenario"], r["seed"], r["limits"], r["controller"], r["n"], r["eta"]) for r in map(json.loads, open(a.out))}
    for seed in range(a.seed, a.seed + a.seeds):
        for name in SCENARIOS if a.scenario == "all" else [a.scenario]:
            if (name, seed, a.limits, a.controller, a.n, a.eta) in done:
                continue
            wd = str(File(a.workdir).resolve() / f"{name}_{a.limits}_{a.controller}_{seed}") if a.workdir else None
            r = run(name, n=a.n, eta=a.eta, seed=seed, length=a.length, limits=a.limits,
                    controller=a.controller, speedup=a.speedup,
                    base=a.base, workdir=wd)
            m = evaluate(r)
            m.pop("err")
            m.update({k: r[k] for k in ("limits", "controller", "skew", "skew_p99", "lag", "lag_p99", "rate", "autopilot")})
            m["cut"] = sorted({(j, why) for g in r["agents"] if g.id not in r["sc"].lost
                               for j, why in g.cut_reason.items() if j in g.cut})
            if a.out:
                with open(a.out, "a") as f:
                    f.write(json.dumps({k: None if isinstance(v, float) and math.isnan(v) else v
                                        for k, v in m.items()}, allow_nan=False) + "\n")
            print(f"{name:15s} seed {seed} {'ok  ' if m['success'] else 'FAIL'} arrived={m['arrived']!s:5} "
                  f"min_sep={m['min_sep']:5.2f} m  rms={m['rms_err']:5.2f} m  goal={m['goal_err']:4.1f} m  "
                  f"T={m['t_total']:5.0f} s  cut={m['cut']} false={m['false_cuts']}  "
                  f"skew={m['skew']:.2f}/{m['skew_p99']:.2f} s lag={m['lag']:.2f}/{m['lag_p99']:.2f} s x{m['rate']:.1f}", flush=True)


if __name__ == "__main__":
    main()
