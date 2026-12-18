import numpy as np

from clp.ground import fit_ground_plane, height_above


def test_tilted_ground_found_and_objects_above():
    rng = np.random.default_rng(1)
    xy = rng.uniform([2, -10], [35, 10], size=(3000, 2))
    z = -1.73 + 0.03 * xy[:, 0] + rng.normal(0, 0.02, 3000)   # road rising 3 %
    ground = np.c_[xy, z, np.zeros(3000)]
    box = np.c_[rng.uniform(10, 12, 200), rng.uniform(-1, 1, 200), rng.uniform(-1.0, 0.0, 200), np.zeros(200)]
    pts = np.r_[ground, box]
    pl = fit_ground_plane(pts)
    h = height_above(pts, pl)
    assert np.abs(h[:3000]).max() < 0.15
    assert (h[3000:] > 0.3).mean() > 0.95
    assert pl[0][2] > 0.99


def test_deterministic_for_seed():
    rng = np.random.default_rng(2)
    pts = np.c_[rng.uniform(2, 30, 500), rng.uniform(-8, 8, 500), rng.normal(-1.7, 0.05, 500), np.zeros(500)]
    a, b = fit_ground_plane(pts, seed=3), fit_ground_plane(pts, seed=3)
    assert np.allclose(a[0], b[0]) and np.allclose(a[1], b[1])
