"""Quadrotor autopilot emulator speaking the ArduCopter GUIDED-mode MAVLink subset.

This is NOT ArduPilot. It is a thrust-vector quadrotor model (tilt lag, drag,
wind) with a PI velocity loop and noisy navigation output. Commands come in and
telemetry goes out only as MAVLink 2 bytes, so the swarm layer cannot see truth.
"""
import binascii
import math
import os

os.environ.setdefault("MAVLINK20", "1")
import numpy as np
from pymavlink.dialects.v20 import ardupilotmega as mav

# pymavlink's pure-Python X.25 checksum dominates run time; same result via binascii (C).
_REV8 = bytes(int(f"{i:08b}"[::-1], 2) for i in range(256))


def _rev16(x):
    return _REV8[x & 255] << 8 | _REV8[x >> 8]


def _accumulate(self, buf):
    self.crc = _rev16(binascii.crc_hqx(bytes(buf).translate(_REV8), _rev16(self.crc)))


mav.x25crc.accumulate = _accumulate
G = 9.81
LAT0, LON0 = -35.363262, 149.165237  # ArduPilot's public default SITL location
M_LAT = 111319.49
M_LON = M_LAT * math.cos(math.radians(LAT0))
STABILIZE, GUIDED, LAND = 0, 4, 9
# use velocity + acceleration, ignore position / yaw / yaw-rate
SP_MASK = 0b0000110000000111


def codec(sysid, compid=1):
    m = mav.MAVLink(None, srcSystem=sysid, srcComponent=compid)
    m.robust_parsing = True
    return m


def to_global(p):
    return int(round((LAT0 + p[0] / M_LAT) * 1e7)), int(round((LON0 + p[1] / M_LON) * 1e7))


def from_global(msg):
    return (np.array([(msg.lat * 1e-7 - LAT0) * M_LAT, (msg.lon * 1e-7 - LON0) * M_LON,
                      msg.relative_alt * 1e-3]),
            np.array([msg.vx, msg.vy, -msg.vz]) * 1e-2)


class Noise:
    """All disturbance magnitudes, scaled by one level eta (1 = nominal)."""

    def __init__(self, eta=1.0):
        self.eta = eta
        self.gps_bias = 0.5 * eta       # m, 1-sigma of slow Gauss-Markov bias, per axis
        self.gps_white = 0.08 * eta     # m
        self.vel_white = 0.10 * eta     # m/s
        self.wind_mean = 3.0 * eta      # m/s
        self.gust = 1.0 * eta           # m/s, 1-sigma per horizontal axis
        self.loss = min(0.10 * eta, 0.9)  # packet loss probability
        self.delay = 0.04 if eta else 0.0  # s fixed
        self.jitter = 0.03 * eta        # s mean exponential
        self.range_white = 0.15 * eta   # m, inter-drone ranging


class Fleet:
    KV, KI = 2.0, 0.6
    TAU_ATT = 0.2
    DRAG = 0.02
    A_H, A_UP, A_DN = 5.6, 4.0, 4.0
    V_CLIMB = 2.5
    A_SHAPE = None      # ArduCopter-style shaping of the horizontal velocity target (m/s^2)

    def __init__(self, p0, noise, rng, airframe=None):
        n = len(p0)
        if airframe is not None:          # see pearls/airframes.py
            self.KV, self.TAU_ATT, self.DRAG = airframe.kv, airframe.tau, airframe.drag
            self.A_H, self.A_UP = airframe.a_tilt, airframe.a_up
            self.A_DN = min(4.0, 0.8 * G)
            self.V_CLIMB = airframe.climb
            self.A_SHAPE = airframe.a_lim
        self.n, self.noise, self.rng = n, noise, rng
        self.p = np.array(p0, float)
        self.v = np.zeros((n, 3))
        self.a = np.zeros((n, 3))
        self.integ = np.zeros((n, 3))
        self.vsp = np.zeros((n, 3))
        self.aff = np.zeros((n, 3))
        self.t_sp = np.full(n, -1e9)
        self.mode = np.full(n, STABILIZE)
        self.armed = np.zeros(n, bool)
        self.tko = np.full(n, np.nan)
        self.bias = rng.normal(0, 1, (n, 3)) * noise.gps_bias
        ang = rng.uniform(0, 2 * np.pi)
        self.wind0 = noise.wind_mean * np.array([math.cos(ang), math.sin(ang), 0])
        self.gust = np.zeros((n, 3))
        # fault inputs, written by the scenario
        self.cap = np.full(n, np.inf)
        self.rogue = [None] * n         # callable t -> velocity override
        self.add_v = np.zeros((n, 3))
        self.spoof = np.zeros((n, 3))
        self.dead = np.zeros(n, bool)
        self.t = 0.0
        self.io = [codec(i + 1) for i in range(n)]
        self.out = [bytearray() for _ in range(n)]
        self._vn = np.zeros((n, 3))
        self.shaped = np.zeros((n, 3))  # horizontal velocity target after kinematic shaping

    # ---- MAVLink side -------------------------------------------------
    def receive(self, i, data):
        for m in self.io[i].parse_buffer(bytes(data)) or []:
            t = m.get_type()
            if t == "SET_POSITION_TARGET_LOCAL_NED":
                if self.mode[i] == GUIDED:
                    self.vsp[i] = (m.vx, m.vy, -m.vz)
                    self.aff[i] = (m.afx, m.afy, -m.afz)
                    self.t_sp[i] = self.t
            elif t == "COMMAND_LONG":
                self._command(i, m)

    def _command(self, i, m):
        ok = True
        if m.command == mav.MAV_CMD_DO_SET_MODE:
            ok = int(m.param2) in (STABILIZE, GUIDED, LAND)
            if ok:
                self.mode[i] = int(m.param2)
        elif m.command == mav.MAV_CMD_COMPONENT_ARM_DISARM:
            ok = not self.dead[i]
            if ok:
                self.armed[i] = m.param1 > 0.5
        elif m.command == mav.MAV_CMD_NAV_TAKEOFF:
            ok = self.armed[i] and self.mode[i] == GUIDED
            if ok:
                self.tko[i] = m.param7
        elif m.command == mav.MAV_CMD_NAV_LAND:
            self.mode[i] = LAND
        else:
            ok = False
        self._send(i, self.io[i].command_ack_encode(
            m.command, mav.MAV_RESULT_ACCEPTED if ok else mav.MAV_RESULT_DENIED))

    def _send(self, i, msg):
        self.out[i] += msg.pack(self.io[i])
        self.io[i].seq = (self.io[i].seq + 1) % 256

    def telemetry(self, i, heartbeat=False):
        if heartbeat:
            # the receiver's own 1-sigma accuracy estimate; it knows nothing about spoofing
            acc = int(math.hypot(self.noise.gps_bias, self.noise.gps_white) * 1000)
            self._send(i, self.io[i].gps_raw_int_encode(
                int(self.t * 1e6), 3, 0, 0, 0, 65535, 65535, 65535, 65535, 12, 0, acc, acc, 0, 0, 0))
            base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (
                mav.MAV_MODE_FLAG_SAFETY_ARMED if self.armed[i] else 0)
            self._send(i, self.io[i].heartbeat_encode(
                mav.MAV_TYPE_QUADROTOR, mav.MAV_AUTOPILOT_ARDUPILOTMEGA, base, int(self.mode[i]),
                mav.MAV_STATE_ACTIVE if self.armed[i] else mav.MAV_STATE_STANDBY))
        ns = self.noise
        p = self.p[i] + self.bias[i] + self.spoof[i] + self.rng.normal(0, 1, 3) * ns.gps_white
        v = self.v[i] + self._vn[i]
        lat, lon = to_global(p)
        self._send(i, self.io[i].global_position_int_encode(
            int(self.t * 1000), lat, lon, int(round(p[2] * 1000)) + 584000, int(round(p[2] * 1000)),
            int(round(v[0] * 100)), int(round(v[1] * 100)), int(round(-v[2] * 100)), 65535))

    def drain(self, i):
        b = bytes(self.out[i])
        self.out[i].clear()
        return b

    # ---- physics --------------------------------------------------------
    def airborne(self):
        return self.p[:, 2] > 0.3

    def step(self, dt):
        self.t += dt
        n, ns, rng = self.n, self.noise, self.rng
        if ns.eta:
            z = rng.normal(0, 1, (3, n, 3))
            self.bias += -self.bias * dt / 60 + ns.gps_bias * math.sqrt(2 * dt / 60) * z[0]
            self.gust += -self.gust * dt / 3 + ns.gust * math.sqrt(2 * dt / 3) * z[1]
            self.gust[:, 2] *= 0.98
            self._vn = ns.vel_white * z[2]
        sp, ff = self.vsp.copy(), self.aff.copy()
        for i in range(n):
            if self.mode[i] == GUIDED and not math.isnan(self.tko[i]):
                err = self.tko[i] - self.p[i, 2]
                sp[i], ff[i] = (0, 0, min(self.V_CLIMB, 2.5, max(-1.0, err))), 0
                if err < 0.5:
                    self.tko[i] = math.nan
                    self.vsp[i] = self.aff[i] = 0
                    self.t_sp[i] = self.t
            elif self.mode[i] == LAND:
                sp[i], ff[i] = (0, 0, -2.5 if self.p[i, 2] > 8 else -0.8), 0
            elif self.t - self.t_sp[i] > 3.0:      # GUIDED setpoint timeout: stop
                sp[i], ff[i] = 0, 0
            if self.mode[i] == GUIDED and math.isnan(self.tko[i]):
                if self.rogue[i] is not None:
                    sp[i], ff[i] = self.rogue[i](self.t), 0
                h = math.hypot(sp[i, 0], sp[i, 1])
                if h > self.cap[i]:
                    sp[i, :2] *= self.cap[i] / h
                    ff[i] = 0
                sp[i] += self.add_v[i]
        if self.A_SHAPE is not None:
            # like ArduCopter's position controller, move the velocity target toward the request
            # no faster than the acceleration limit, and clip the feed-forward to it
            d = sp[:, :2] - self.shaped[:, :2]
            h = np.hypot(d[:, 0], d[:, 1])
            k = np.minimum(1.0, self.A_SHAPE * dt / np.maximum(h, 1e-9))
            self.shaped[:, :2] += d * k[:, None]
            sp[:, :2] = self.shaped[:, :2]
            hf = np.hypot(ff[:, 0], ff[:, 1])
            ff[:, :2] *= np.minimum(1.0, self.A_SHAPE / np.maximum(hf, 1e-9))[:, None]
        err = sp - (self.v + self._vn)
        cmd = ff + self.KV * err + self.integ
        h = np.hypot(cmd[:, 0], cmd[:, 1])
        sat = h > self.A_H
        cmd[sat, :2] *= (self.A_H / h[sat])[:, None]
        cmd[:, 2] = np.clip(cmd[:, 2], -self.A_DN, self.A_UP)
        fly = self.armed & ~self.dead & ((self.mode != STABILIZE))
        ok = fly & ~sat
        self.integ[ok] = np.clip(self.integ[ok] + self.KI * err[ok] * dt, -3, 3)
        self.a += (cmd - self.a) * dt / self.TAU_ATT
        va = self.v - (self.wind0 + self.gust)
        acc = self.a - self.DRAG * np.linalg.norm(va, axis=1)[:, None] * va
        acc[self.dead] = np.array([0, 0, -G]) - 0.05 * self.v[self.dead] * np.abs(self.v[self.dead])
        on = fly | self.dead
        self.v[on] += acc[on] * dt
        self.p[on] += self.v[on] * dt
        low = self.p[:, 2] <= 0
        self.p[low, 2] = 0
        self.v[low & (self.v[:, 2] < 0)] = 0
        down = low & ((self.mode == LAND) | self.dead)
        self.armed[down] = False
        self.v[down] = self.a[down] = 0
