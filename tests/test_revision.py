import numpy as np
import pytest

from pearls.agent import Agent, Peer, alternating, robust_link
from pearls.path import Path
from pearls.sitl import CONTROLLERS


def test_packet_phase_is_at_measurement_time():
    a = Agent(0, 5, Path.straight())
    a.theta, a._adv, a.vref = 100.8, 0.8, 8
    k = a.packet(15, np.zeros(3), np.zeros(3))
    assert k.theta == pytest.approx(100)
    assert k.theta + 0.1 * k.vref == pytest.approx(a.theta)
    assert CONTROLLERS["base"]["stamp_fix"] is False


def excursions(peer, start, side, count=4):
    return [alternating(peer, start + 0.1 * i, 0.1, 5 * side, 4.8, False) for i in range(count)]


def test_weave_requires_persistent_opposite_sides():
    q = Peer(None)
    assert not any(excursions(q, 1, 1))
    assert not any(excursions(q, 2, 1))
    assert excursions(q, 6, -1) == [False, False, False, True]


def test_weave_rejects_short_stale_and_excused_evidence():
    q = Peer(None)
    assert not any(excursions(q, 1, 1, 3))
    assert not any(excursions(q, 3, -1))
    assert not any(excursions(q, 13, 1))
    assert not alternating(q, 14, 0.1, -5, 4.8, True)
    assert not any(excursions(q, 15, -1))


def test_robust_couplings():
    rows = np.array([[1.0, 0, 0], [2.0, 0, 0], [100.0, 0, 0], [-100.0, 0, 0]])
    assert np.allclose(robust_link(rows, "trim"), [1, 0, 0])
    assert np.allclose(robust_link(rows, "huber"), [0.4, 0, 0])
    assert np.allclose(robust_link(rows[:1], "trim"), [0, 0, 0])
    for name in ("trim", "huber"):
        assert dict(CONTROLLERS[name], coupling="path") == dict(CONTROLLERS["alternating"], coupling="path")
