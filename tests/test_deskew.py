import numpy as np

from clp.deskew import deskew


def _measure(world_pts, v, period, spin):
    """Simulate a moving sensor: point at azimuth a seen at time t, sensor at x = v t."""
    out = []
    for p in world_pts:
        az = np.arctan2(p[1], p[0])            # azimuth ~ unchanged by a small forward move
        t = -spin * az / (2 * np.pi) * period
        out.append([p[0] - v * t, p[1], p[2], 0])
    return np.array(out, float)


def test_deskew_recovers_static_points():
    world = np.array([[10.0, 10.0, 0], [10.0, -10.0, 0], [-5.0, 8.0, 1]])
    meas = _measure(world, 10.0, 0.1, 1)
    fixed = deskew(meas, 10.0, 0.0, 0.0)
    assert np.abs(fixed[:, :3] - world).max() < 0.02
    assert np.abs(meas[:, :3] - world).max() > 0.2


def test_wrong_spin_makes_it_worse():
    world = np.array([[10.0, 10.0, 0], [10.0, -10.0, 0]])
    meas = _measure(world, 10.0, 0.1, 1)
    err = lambda q: np.abs(q[:, :3] - world).max()
    assert err(deskew(meas, 10.0, 0, 0, spin=-1)) > err(meas)


def test_zero_motion_is_identity():
    p = np.random.default_rng(0).normal(size=(50, 4))
    assert np.allclose(deskew(p, 0, 0, 0), p)


def test_read_oxts_motion_picks_vf_vl_wz(tmp_path):
    from clp.deskew import read_oxts_motion
    # KITTI OXTS line: lat lon alt roll pitch yaw vn ve vf vl vu ax ay az af al au wx wy wz ... (30 fields)
    vals = np.arange(30, dtype=float)
    (tmp_path / "0000000000.txt").write_text(" ".join(map(str, vals)) + "\n")
    assert read_oxts_motion(tmp_path / "0000000000.txt") == (8.0, 9.0, 19.0)
