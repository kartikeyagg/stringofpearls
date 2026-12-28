"""Arc-length parameterised route. Frame: [north, east, up] metres."""
import math
import numpy as np


class Path:
    """Horizontal route sampled every ~1 m, extended linearly past both ends."""

    def __init__(self, pts, alt=30.0):
        pts = np.asarray(pts, float)
        seg = np.hypot(*np.diff(pts, axis=0).T)
        s = np.r_[0, np.cumsum(seg)]
        self.length = float(s[-1])
        n = max(2, int(round(self.length)) + 1)
        self.ds = self.length / (n - 1)
        g = np.linspace(0, self.length, n)
        self.n = np.interp(g, s, pts[:, 0]).tolist()
        self.e = np.interp(g, s, pts[:, 1]).tolist()
        self.alt = alt

    @classmethod
    def straight(cls, length=1000.0, alt=30.0):
        return cls([(0, 0), (length, 0)], alt)

    @classmethod
    def s_curve(cls, length=1000.0, amp=60.0, alt=30.0):
        x = np.linspace(0, length, 2001)
        return cls(np.c_[x, amp * np.sin(2 * np.pi * x / length) ** 3], alt)

    def at(self, s):
        """Return (n, e, tn, te): point and unit tangent at arc length s."""
        k = min(max(int(s / self.ds), 0), len(self.n) - 2)
        dn, de = self.n[k + 1] - self.n[k], self.e[k + 1] - self.e[k]
        h = math.hypot(dn, de)
        tn, te = dn / h, de / h
        r = s - k * self.ds
        return self.n[k] + tn * r, self.e[k] + te * r, tn, te

    def slot(self, s, lateral=0.0):
        n, e, tn, te = self.at(s)
        return np.array([n - te * lateral, e + tn * lateral, self.alt]), np.array([tn, te, 0.0])

    def project(self, p, guess):
        s = guess
        for _ in range(4):
            n, e, tn, te = self.at(s)
            s += (p[0] - n) * tn + (p[1] - e) * te
        return s
