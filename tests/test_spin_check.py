"""The spin check must name the spin that made the scans, on a synthetic street with known answer."""
import numpy as np
import pytest

from scripts import spin_check as S


def _street(rng, n=60000):
    """Points on facades along the road, facades across it, and the ground."""
    parts = []
    for k in range(-6, 9):
        x, y = 8.0 * k, 9.0 + 2.0 * (k % 3)
        for side in (1, -1):
            m = n // 60
            parts.append(np.c_[x + rng.uniform(0, 6, m), np.full(m, side * y), rng.uniform(-1.7, 3, m)])      # along
            parts.append(np.c_[np.full(m, x), side * (y + rng.uniform(0, 4, m)), rng.uniform(-1.7, 3, m)])   # across
    m = n // 3
    parts.append(np.c_[rng.uniform(-40, 50, m), rng.uniform(-15, 15, m), np.full(m, -1.73)])
    return np.vstack(parts)


def _scan(world, x0, v, spin):
    """Sensor drives along x: a point seen at azimuth a is measured at t = -spin a / (2 pi) * 0.1 s."""
    p = world - [x0, 0, 0]
    for _ in range(5):
        t = -spin * np.arctan2(p[:, 1], p[:, 0]) / (2 * np.pi) * 0.1
        p = world - np.c_[x0 + v * t, np.zeros((len(world), 2))]
    return np.c_[p, np.zeros(len(p))]


@pytest.mark.parametrize("spin", [1, 0, -1])
def test_spin_check_names_the_spin_of_a_synthetic_street(spin):
    rng = np.random.default_rng(0)
    v = 12.0
    a, b = _scan(_street(rng), 0.0, v, spin), _scan(_street(rng), 6.0, v, spin)   # other points on the same walls
    x0 = np.eye(4)
    x0[0, 3] = 5.8                                                               # start 0.2 m off
    curve = S.pair_curve(a, b, (v, 0.0, 0.0), (v, 0.0, 0.0), x0)
    assert S.FACTORS[int(np.argmin([r for r, _ in curve]))] == spin


def test_relative_pose_of_a_quarter_circle():
    w, v, n = np.pi / 2, 3.0, 11                                                  # 1 s at 90 deg/s
    T = S.relative_pose(np.tile([v, 0.0, w], (n, 1)))
    assert np.allclose(T[:2, 3], [v / w, v / w], atol=0.01) and np.allclose(T[:2, 0], [0, 1], atol=1e-6)


def test_pick_pairs_travel_and_gap():
    fast, slow = np.tile([10.0, 0, 0], (50, 1)), np.tile([0.0, 0, 0], (50, 1))
    assert all(j - i == 5 for i, j in S.pick_pairs(fast, 8, 5.0, 15))
    assert all(j - i == 15 for i, j in S.pick_pairs(slow, 8, 5.0, 15))


def test_neighbour_search_is_exact():
    p = np.random.default_rng(1).normal(size=(3000, 3)) * [20, 20, 2]
    q = np.random.default_rng(2).normal(size=(500, 3)) * [20, 20, 2]
    brute = np.sort(np.linalg.norm(q[:, None] - p[None], axis=2), axis=1)[:, :10]
    assert np.allclose(S.nearest(S.tree(p), q, 10)[1], brute, atol=1e-4)
