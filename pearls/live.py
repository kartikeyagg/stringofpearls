"""Real-time run over UDP: one process per pearl, talking MAVLink to its autopilot.

  python -m pearls.live demo --scenario offline --length 300
  python -m pearls.live serve -n 5                      # emulated autopilots only
  python -m pearls.live pearl --id 0 -n 5 --master udpout:127.0.0.1:7360

`pearl` uses the ArduCopter GUIDED command set, so --master can in principle name a
SITL or telemetry endpoint. Tested on ArduCopter SITL via MAVProxy (sitl/mavproxy_demo.sh),
never on hardware. For faults and scoring on SITL use pearls.sitl.
No ranging sensor exists here, so the range (spoofing) check is inactive.
"""
import argparse
import math
import multiprocessing as mp
import socket
import time

import numpy as np
from pymavlink import mavutil

from . import link
from .agent import FLY, DONE, LEFT, Agent, Params, slots
from .scenarios import SCENARIOS, apply
from .sim import make_path
from .vehicle import GUIDED, LAND, Fleet, Noise, codec, from_global, mav

VEH_PORT, PEER_PORT = 7360, 7380


def send(sock, data, addr):
    """A datagram the OS refuses (full buffer, firewall hiccup) is just a lost packet."""
    try:
        sock.sendto(data, addr)
    except OSError:
        pass


def serve(n, scenario, eta, seed, length, radio=None, track=None, stop=None):
    """Host n emulated autopilots, one UDP port each, in real time."""
    sc = SCENARIOS[scenario]
    path, par = make_path(sc.route, length), Params(shape=sc.shape)
    p0 = [path.slot(a, l)[0] * (1, 1, 0) for a, l in slots(n, par.shape, par.spacing)]
    fleet = Fleet(p0, Noise(eta), np.random.default_rng(seed))
    socks, clients = [], [set() for _ in range(n)]
    for i in range(n):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", VEH_PORT + i))
        s.setblocking(False)
        socks.append(s)
    on = np.ones(n, bool)
    t0, k, dt = time.time(), 0, 0.02
    while stop is None or not stop.is_set():
        for i, s in enumerate(socks):
            while True:
                try:
                    data, addr = s.recvfrom(4096)
                except (BlockingIOError, ConnectionError):
                    break
                clients[i].add(addr)
                fleet.receive(i, data)
        apply(fleet, on, sc.faults, fleet.t)
        if radio is not None:
            radio[:] = [int(x) for x in on]
        fleet.step(dt)
        k += 1
        if k % 5 == 0:
            for i, s in enumerate(socks):
                fleet.telemetry(i, heartbeat=k % 50 == 0)
                data = fleet.drain(i)
                for c in clients[i]:
                    send(s, data, c)
            if track is not None:
                track[:] = fleet.p.ravel().tolist()
        time.sleep(max(0.0, t0 + k * dt - time.time()))


def pearl(i, n, master, epoch, scenario, length, radio=None, status=None):
    """Companion computer of drone i."""
    sc = SCENARIOS[scenario]
    path = make_path(sc.route, length)
    agent = Agent(i, n, path, Params(shape=sc.shape))
    link_ = mavutil.mavlink_connection(master, source_system=i + 1, source_component=191)
    tx, peers = codec(i + 1, 191), codec(255, 191)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", PEER_PORT + i))
    sock.setblocking(False)
    nav, armed, mode, climb, nxt, hb = None, False, None, False, time.time(), 0.0
    while True:
        while True:
            m = link_.recv_msg()
            if m is None:
                break
            ty = m.get_type()
            if ty == "GLOBAL_POSITION_INT":
                nav = from_global(m)
            elif ty == "GPS_RAW_INT" and getattr(m, "h_acc", 0):
                agent.sigma = m.h_acc * 1e-3
            elif ty == "HEARTBEAT" and m.get_srcComponent() == 1:
                armed, mode = bool(m.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED), m.custom_mode
            elif ty == "COMMAND_ACK" and m.command == mav.MAV_CMD_NAV_TAKEOFF and m.result == 0:
                climb = True
        up = radio is None or radio[i]
        while True:
            try:
                data = sock.recv(4096)
            except (BlockingIOError, ConnectionError):
                break
            if up:
                for m in peers.parse_buffer(data) or []:
                    if m.get_type() == "DEBUG_FLOAT_ARRAY":
                        agent.hear(link.decode_packet(m))
        now = time.time()
        t = now - epoch
        if now - hb > 1.0:
            hb = now
            link_.write(link.pack(tx, tx.heartbeat_encode(mav.MAV_TYPE_ONBOARD_CONTROLLER, 8, 0, 0, 4)))
            if not climb:
                link_.write(link.command(tx, i + 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 33, 100000))
                link_.write(link.set_mode(tx, i + 1, GUIDED))
                link_.write(link.arm(tx, i + 1))
                if armed:
                    link_.write(link.takeoff(tx, i + 1, path.alt))
        if nav is not None:
            p, v = nav
            if climb and mode == LAND and agent.status not in (DONE, LEFT):
                agent.status, agent.land = LEFT, True
            cmd = agent.step(t, p, v, {}) if climb else np.zeros((2, 3))
            if cmd is None:
                link_.write(link.set_mode(tx, i + 1, LAND))
            elif climb and agent.status >= FLY:
                link_.write(link.setpoint(tx, i + 1, t, *cmd))
            if up:
                data = link.encode_packet(tx, agent.packet(t, p, v))
                for j in range(n):
                    if j != i:
                        send(sock, data, ("127.0.0.1", PEER_PORT + j))
            if status is not None:
                status[i] = agent.status
            if cmd is None and climb and not armed:
                return
        nxt += 0.1
        time.sleep(max(0.0, nxt - time.time()))


def demo(n, scenario, eta, seed, length, quiet=False, timeout=400):
    """Server + n pearl processes. Returns final true positions, statuses and min separation."""
    radio, track = mp.Array("i", [1] * n), mp.Array("d", [0.0] * 3 * n)
    status, stop = mp.Array("i", [0] * n), mp.Event()
    epoch = time.time()
    srv = mp.Process(target=serve, args=(n, scenario, eta, seed, length, radio, track, stop), daemon=True)
    srv.start()
    ps = [mp.Process(target=pearl, args=(i, n, f"udpout:127.0.0.1:{VEH_PORT + i}", epoch, scenario,
                                         length, radio, status), daemon=True) for i in range(n)]
    for p in ps:
        p.start()
    lost, sep, last = SCENARIOS[scenario].lost, math.inf, 0
    try:
        while time.time() - epoch < timeout and any(p.is_alive() for i, p in enumerate(ps) if i not in lost):
            time.sleep(0.1)
            x = np.array(track[:]).reshape(n, 3)
            fly = [i for i in range(n) if x[i, 2] > 2]
            sep = min([sep] + [float(np.linalg.norm(x[a] - x[b])) for a in fly for b in fly if a < b])
            if not quiet and time.time() - last > 5:
                last = time.time()
                print(f"t={last - epoch:5.0f}s  " + "  ".join(
                    f"P{i}:{x[i, 0]:6.0f}m/{x[i, 2]:3.0f}m" for i in range(n)), flush=True)
        return np.array(track[:]).reshape(n, 3), list(status[:]), sep
    finally:
        stop.set()
        for p in ps + [srv]:
            p.join(1)
            if p.is_alive():
                p.terminate()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["demo", "serve", "pearl"])
    ap.add_argument("-n", type=int, default=5)
    ap.add_argument("--scenario", default="nominal", choices=SCENARIOS)
    ap.add_argument("--eta", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--length", type=float, default=1000.0)
    ap.add_argument("--id", type=int, default=0)
    ap.add_argument("--master", default=None)
    ap.add_argument("--epoch", type=float, default=None, help="shared start time (unix s) for all pearls")
    a = ap.parse_args()
    if a.cmd == "serve":
        print(f"MAVLink autopilots on udp 127.0.0.1:{VEH_PORT}-{VEH_PORT + a.n - 1}")
        serve(a.n, a.scenario, a.eta, a.seed, a.length)
    elif a.cmd == "pearl":
        pearl(a.id, a.n, a.master or f"udpout:127.0.0.1:{VEH_PORT + a.id}", a.epoch or time.time(),
              a.scenario, a.length)
    else:
        x, st, sep = demo(a.n, a.scenario, a.eta, a.seed, a.length)
        for i in range(a.n):
            print(f"pearl {i}: {'arrived' if st[i] == DONE else 'left string':11s} at {x[i].round(1)}")
        print(f"minimum separation {sep:.1f} m")


if __name__ == "__main__":
    main()
