"""Deterministic lockstep simulation. All traffic passes through MAVLink 2 bytes."""
import heapq
import math

import numpy as np

from . import link
from .agent import Agent, DONE, FLY, LEFT, Params, VARIANTS, slots
from .path import Path
from .airframes import AIRFRAMES, params_for, v_fly as v_fly_
from .scenarios import SCENARIOS, apply, at_speed
from .vehicle import GUIDED, LAND, Fleet, Noise, codec, from_global

DT, CTRL = 0.02, 5            # 50 Hz physics, 10 Hz control / radio


def make_path(route, length=1000.0):
    return Path.straight(length) if route == "straight" else Path.s_curve(length)


def run(scenario="nominal", n=5, eta=1.0, seed=0, variant="full", shape=None, length=1000.0,
        t_max=420.0, params=None, frame=None, speed=None, spacing=None):
    """frame/speed/spacing (all or none) select an airframe from pearls/airframes.py, a cruise
    speed and a link length; the controller limits and the fault timing follow from them."""
    sc = SCENARIOS[scenario] if isinstance(scenario, str) else scenario
    af, tuned = None, {}
    if frame is not None:
        af = AIRFRAMES[frame]
        tuned = params_for(frame, speed, spacing)
        v_fly = v_fly_(frame, speed, spacing)   # what the headway cap will allow
        if not (params or {}).get("rss", True):  # ablation: plain closing-speed barrier, no cap
            v_fly = speed
            tuned["v_stall"] = 0.25 * speed
        sc = at_speed(sc, v_fly)
        t_max = max(t_max, 170.0 + 2.2 * length / v_fly)
    par = Params(**{"shape": shape or sc.shape, **tuned, **VARIANTS[variant], **(params or {})})
    path = make_path(sc.route, length)
    rng = np.random.default_rng(seed)
    noise = Noise(eta)
    p0 = [path.slot(a, l)[0] * (1, 1, 0) for a, l in slots(n, par.shape, par.spacing)]
    fleet = Fleet(p0, noise, rng, af)
    agents = [Agent(i, n, path, par) for i in range(n)]
    tx = [codec(i + 1, 191) for i in range(n)]      # companion computers (send)
    rx = [codec(255, 191) for _ in range(n)]        # telemetry parser on each companion
    mesh = [codec(255, 191) for _ in range(n)]      # peer-radio parser
    radio = np.ones(n, bool)
    air, cnt = [[] for _ in range(n)], 0
    nav = [None] * n
    for i in range(n):
        for b in (link.set_mode(tx[i], i + 1, GUIDED), link.arm(tx[i], i + 1),
                  link.takeoff(tx[i], i + 1, path.alt)):
            fleet.receive(i, b)
    log = dict(t=[], p=[], v=[], theta=[], vref=[], tension=[], active=[], status=[], spoof=[])
    sent = lost = 0
    for k in range(int(t_max / DT)):
        t = k * DT
        if k % CTRL == 0:
            apply(fleet, radio, sc.faults, t)
            for i in range(n):
                fleet.telemetry(i, heartbeat=k % 50 == 0)
                for m in rx[i].parse_buffer(fleet.drain(i)) or []:
                    if m.get_type() == "GLOBAL_POSITION_INT":
                        nav[i] = from_global(m)
                    elif m.get_type() == "GPS_RAW_INT":
                        agents[i].sigma = m.h_acc * 1e-3
            for i in range(n):
                a = agents[i]
                while air[i] and air[i][0][0] <= t:
                    data = heapq.heappop(air[i])[2]
                    if radio[i]:
                        for m in mesh[i].parse_buffer(data) or []:
                            if m.get_type() == "DEBUG_FLOAT_ARRAY":
                                a.hear(link.decode_packet(m))
                rngs = {j: float(np.linalg.norm(fleet.p[i] - fleet.p[j]) + rng.normal() * noise.range_white)
                        for j in range(n) if j != i and radio[i] and radio[j]}
                p, v = nav[i]
                if fleet.mode[i] == LAND and a.status != DONE:
                    a.status, a.land = LEFT, True          # autopilot reports LAND mode
                if fleet.dead[i]:
                    a.status = LEFT
                    continue
                cmd = a.step(t, p, v, rngs)
                if cmd is None:
                    if fleet.mode[i] != LAND:
                        fleet.receive(i, link.set_mode(tx[i], i + 1, LAND))
                elif math.isnan(fleet.tko[i]):
                    fleet.receive(i, link.setpoint(tx[i], i + 1, t, *cmd))
                if radio[i]:
                    data = link.encode_packet(tx[i], a.packet(t, p, v))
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
            log["p"].append(fleet.p.copy())
            log["v"].append(fleet.v.copy())
            log["theta"].append([a.theta for a in agents])
            log["vref"].append([a.vref for a in agents])
            log["tension"].append([a.tension for a in agents])
            log["active"].append([sum(1 << j for j in a.active) for a in agents])
            log["status"].append([a.status for a in agents])
            if t > 5 and not fleet.armed[[a.id for a in agents if a.id not in sc.lost]].any():
                break
        fleet.step(DT)
    log = {k: np.array(v) for k, v in log.items()}
    return dict(log=log, agents=agents, path=path, sc=sc, par=par, n=n, eta=eta, seed=seed,
                variant=variant, scenario=scenario, loss=lost / max(1, sent),
                frame=frame, speed=speed, airframe=af)
