import numpy as np
import pytest

from pearls import link
from pearls.agent import FLY, Agent, Packet, Params, Peer, slots
from pearls.path import Path
from pearls.vehicle import GUIDED, Fleet, Noise, codec, from_global


def test_path_projection_inverts_slot():
    path = Path.s_curve()
    for s in (-20.0, 100.0, 512.3, 1010.0):
        assert path.project(path.slot(s)[0], s + 4) == pytest.approx(s, abs=0.3)


@pytest.mark.parametrize("shape", ["column", "line", "vee"])
def test_slots_are_centred_with_equal_links(shape):
    s = np.array(slots(5, shape, 12.0))
    assert np.allclose(s.mean(0), 0)
    assert np.allclose(np.linalg.norm(np.diff(s, axis=0), axis=1), 12.0)


def test_packet_survives_mavlink():
    k = Packet(3, 12.5, np.array([1.0, 2, 3]), np.array([4.0, 5, 6]), 99.5, 7.5, FLY, 30.0, 0b10110)
    m = codec(255).parse_buffer(link.encode_packet(codec(4, 191), k))[0]
    q = link.decode_packet(m)
    assert (q.id, q.t, q.status, q.votes, q.key, q.theta) == (3, 12.5, FLY, 0b10110, 30.0, 99.5)
    assert np.allclose(q.p, k.p) and np.allclose(q.v, k.v)


def test_autopilot_obeys_mavlink_and_reports_position():
    f, c = Fleet([(5, -3, 0)], Noise(0), np.random.default_rng(0)), codec(1, 191)
    for b in (link.set_mode(c, 1, GUIDED), link.arm(c, 1), link.takeoff(c, 1, 20)):
        f.receive(0, b)
    for _ in range(1000):
        f.step(0.02)
    for k in range(300):
        f.receive(0, link.setpoint(c, 1, f.t, (6, 0, 0), (0, 0, 0)))
        f.step(0.02)
    f.telemetry(0)
    p, v = from_global([m for m in codec(255).parse_buffer(f.drain(0)) if m.get_type() == "GLOBAL_POSITION_INT"][0])
    assert np.allclose(p, f.p[0], atol=0.03)
    assert v == pytest.approx([6, 0, 0], abs=0.4) and p[2] == pytest.approx(20, abs=1)


def _voting(accusers, n=5, target=2):
    a = Agent(0, n, Path.straight())
    for j in range(1, n):
        votes = 1 << target if j in accusers else 0
        a.peers[j] = Peer(Packet(j, 0, np.zeros(3), np.zeros(3), 0, 0, FLY, 0, votes))
    if 0 in accusers:
        a.accused.add(target)
    a._vote(list(range(n)))
    return a.cut


def test_cut_needs_strict_majority():
    assert _voting({0, 1, 3}) == {2}
    assert _voting({0, 1}) == set()
    assert _voting({4}) == set()          # one liar cannot evict anyone


def test_barrier_is_a_hard_constraint():
    a = Agent(0, 2, Path.straight())
    o, z, push = np.zeros(3), np.zeros(3), np.array([3.0, 1.0, 0])
    q = np.array([10.0, 0, 0])
    hit = a._barrier(push, o, np.array([8.0, 0, 0]), q, z, 5)
    assert hit[0] < 0 and hit[1] == 1.0                       # brakes, sidestep untouched
    assert a._barrier(push, o, np.array([2.0, 0, 0]), q, z, 5) is push
    assert a._barrier(push, o, np.array([-8.0, 0, 0]), q, z, 5) is push
    assert a._barrier(push, o, z, np.array([4.0, 0, 0]), z, 5)[0] < 0   # too close: back off


@pytest.mark.parametrize("n", range(2, 21))
def test_linear_string_is_stable(n):
    """Closed-form Routh condition of the paper, cross-checked by eigenvalues."""
    q, tau = Params(), 0.6
    L = 2 * np.eye(n) - np.eye(n, k=1) - np.eye(n, k=-1)
    L[0, 0] = L[-1, -1] = 1
    for mu in np.linalg.eigvalsh(L):
        assert (1 + q.b * tau) * (q.b + q.c * mu) > tau * (q.kp + q.ks * mu)
        r = np.roots([tau, 1 + q.b * tau, q.b + q.c * mu, q.kp + q.ks * mu])
        assert r.real.max() < 0


def test_fast_checksum_matches_reference_bitwise_crc():
    from pymavlink.dialects.v20.ardupilotmega import x25crc
    data = bytes(np.random.default_rng(0).integers(0, 256, 300, dtype=np.uint8))
    for cut in (0, 1, 7, 300):
        ref = 0xFFFF
        for b in data[:cut]:
            ref ^= b
            for _ in range(8):
                ref = ref >> 1 ^ (0x8408 if ref & 1 else 0)
        assert x25crc(data[:cut]).crc == ref


def test_drone_that_never_takes_off_is_left_behind():
    a = Agent(0, 3, Path.straight())
    for j, st in ((1, FLY), (2, 0)):
        a.hear(Packet(j, 30.0, np.zeros(3), np.zeros(3), 0, 0, st, 0))
    assert a._members(30.5) == [0, 1, 2]
    for j, st in ((1, FLY), (2, 0)):
        a.hear(Packet(j, 41.0, np.zeros(3), np.zeros(3), 0, 0, st, 0))
    assert a._members(41.5) == [0, 1]


def test_slots_do_not_drift_while_peers_are_still_being_discovered():
    a = Agent(4, 10, Path.straight())
    for j in (0, 1, 2, 3, 5, 6, 7, 8, 9):                  # peers appear one by one
        a.hear(Packet(j, 1 + j * 0.1, np.zeros(3), np.zeros(3), 0, 0, 0, 0))
        v, acc = a.step(1 + j * 0.1, np.array([6.0, 0, 5]), np.zeros(3), {})
        assert not v.any() and not acc.any()
    assert a.me.off == pytest.approx([6.0, 0.0])


def _follower(par, x_front, v=8.0):
    """Agent 1 flying at v behind a neighbour (0) that has stopped at x_front."""
    a = Agent(1, 3, Path.straight(1000), par)
    a.status, a.launched = 1, True
    a.theta, a.vref, a.vsp = 100.0, v, np.array([v, 0, 0])
    for j, x, vj in ((0, x_front, 0.0), (2, 88.0, v)):
        a.hear(Packet(j, 10.0, np.array([x, 0, 30.0]), np.array([vj, 0, 0]), 100.0, v, 1, 0.0))
    return a


def test_jerk_limited_commands_stay_within_the_limit():
    a, last = _follower(Params(jerk=4.0, queue=True, v_back=1.0), 112.0), np.zeros(3)
    for k in range(20):
        _, acc = a.step(10.0 + 0.1 * k, np.array([100.0 + 0.4 * k, 0, 30.0]), a.vsp.copy(), {})
        # dt of the first tick is the 0.1 s default; the retreat limit may only cut braking short
        assert np.linalg.norm(acc - last) <= 0.4 + 1e-6
        last = acc
    assert last[0] < -0.5                       # and it does brake


def test_retreat_is_limited_while_a_pearl_is_behind():
    for v_back, slow in ((np.inf, False), (1.0, True)):
        a = _follower(Params(v_back=v_back), 101.0, 0.0)
        for k in range(12):
            a.step(10.0 + 0.1 * k, np.array([100.0, 0, 30.0]), np.zeros(3), {})
        assert (a.vsp[0] >= -1.0 - 1e-6) == slow


def test_queue_counts_only_drones_in_between():
    a = Agent(0, 4, Path.straight(1000), Params())
    p, tan = np.array([0, 0, 30.0]), np.array([1.0, 0, 0])
    cons = [(x, (np.array([x, y, 30.0]), np.zeros(3), 5.0)) for x, y in ((12.0, 0.0), (13.0, 9.0), (24.0, 0.0), (36.0, 0.0))]
    assert a._between(p, np.array([24.0, 0, 30.0]), tan, 24.0, cons) == 1
    assert a._between(p, np.array([12.0, 0, 30.0]), tan, 12.0, cons) == 0
