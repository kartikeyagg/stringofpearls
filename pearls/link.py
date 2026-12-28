"""MAVLink encodings shared by the lockstep simulator and the live UDP runner."""
import numpy as np

from .agent import Packet
from .vehicle import GUIDED, LAND, SP_MASK, mav


def pack(c, msg):
    b = msg.pack(c)
    c.seq = (c.seq + 1) % 256
    return bytes(b)


def command(c, target, cmd, *p):
    p = list(p) + [0] * (7 - len(p))
    return pack(c, c.command_long_encode(target, 1, cmd, 0, *p))


def set_mode(c, target, mode):
    return command(c, target, mav.MAV_CMD_DO_SET_MODE, 1, mode)


def arm(c, target):
    return command(c, target, mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)


def takeoff(c, target, alt):
    return command(c, target, mav.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, alt)


def setpoint(c, target, t, v, a):
    return pack(c, c.set_position_target_local_ned_encode(
        int(t * 1000), target, 1, mav.MAV_FRAME_LOCAL_NED, SP_MASK, 0, 0, 0,
        v[0], v[1], -v[2], a[0], a[1], -a[2], 0, 0))


def encode_packet(c, k):
    """Pearl state broadcast, carried in a standard DEBUG_FLOAT_ARRAY message."""
    d = [*k.p, *k.v, k.theta, k.vref, float(k.status), k.key, float(k.votes)]
    return pack(c, c.debug_float_array_encode(int(k.t * 1e6), b"PEARL", 1, d + [0.0] * (58 - len(d))))


def decode_packet(m):
    d = m.data
    return Packet(m.get_srcSystem() - 1, m.time_usec * 1e-6, np.array(d[0:3]), np.array(d[3:6]),
                  d[6], d[7], int(d[8]), d[9], int(d[10]))
