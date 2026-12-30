import numpy as np

from clp.edges import depth_edge_mask, edge_distance_map, edge_score


def test_depth_edge_marks_foreground_only():
    # ring: wall at 20 m with a pole at 5 m in the middle
    r = np.array([20, 20, 20, 5, 5, 20, 20], float)
    pts = np.c_[r, np.zeros((7, 3))]
    assert depth_edge_mask(pts).tolist() == [False, False, False, True, True, False, False]


def test_depth_edge_does_not_compare_two_lasers():
    # the first laser ends straight ahead at 20 m, the next one starts there at 5 m: no edge, two lasers
    az = np.arange(5, 360, 10.0)
    far, near = _ring(np.full(len(az), 20.0), 0, az), _ring(np.full(len(az), 5.0), -2, az)
    near[7, :3] *= 0.8                                        # 4 m: a real edge inside the second ring
    assert np.flatnonzero(depth_edge_mask(np.r_[far, near])).tolist() == [len(az) + 7]


def test_edge_score_zero_on_edge_grows_off_edge():
    img = np.zeros((100, 100, 3), np.uint8)
    img[:, 50:] = 255
    d = edge_distance_map(img)
    on = edge_score(np.array([[49.0, 10], [50.0, 60]]), d)
    off = edge_score(np.array([[30.0, 10], [70.0, 60]]), d)
    assert on <= 1.0 and off > 15


def _ring(rng, elev_deg, az_deg):
    e, a = np.deg2rad(elev_deg), np.deg2rad(np.asarray(az_deg, float))
    return np.c_[rng * np.cos(e) * np.cos(a), rng * np.cos(e) * np.sin(a), rng * np.sin(e) * np.ones_like(a), np.zeros_like(a)]


def test_ring_ids_start_straight_ahead():
    # as KITTI stores a scan: every ring starts at azimuth 0 and runs to 360 deg
    from clp.edges import ring_ids
    az = np.arange(5, 360, 20.0)
    pts = np.r_[_ring(np.full(len(az), 10.0), 0, az), _ring(np.full(len(az), 10.0), 2, az)]
    assert ring_ids(pts).tolist() == [0] * len(az) + [1] * len(az)


def test_cross_ring_edge_marks_object_top():
    from clp.edges import cross_ring_edge_mask
    az = np.arange(0.25, 360, 0.25)
    low = _ring(np.full(len(az), 5.0), 0, az)                 # all on a close object
    top = np.full(len(az), 5.0)
    top[:4] = 30.0                                            # above it: far wall for the first 4 azimuths
    high = _ring(top, 2, az)
    m = cross_ring_edge_mask(np.r_[low, high])
    assert m[:4].all() and not m[4:len(az)].any() and not m[len(az):].any()


def test_cross_ring_ignores_flat_ground():
    from clp.edges import cross_ring_edge_mask
    az = np.arange(0.25, 360, 0.25)
    h = 1.73
    rings = [_ring(np.full(len(az), h / np.sin(np.deg2rad(-e))), e, az) for e in (-8.0, -7.6, -7.2)]
    assert not cross_ring_edge_mask(np.concatenate(rings)).any()


def test_oriented_maps_separate_vertical_and_horizontal_edges():
    from clp.edges import oriented_distance_maps
    img = np.zeros((200, 200, 3), np.uint8)
    img[:, 100:] = 255            # vertical edge at u = 100
    img[150:, :50] = 255          # horizontal edge at v = 150 (left part only)
    dv, dh = oriented_distance_maps(img)
    assert dv[50, 100] <= 1.0 and dh[50, 100] > 20          # on the vertical edge
    assert dh[150, 25] <= 1.0 and dv[150, 25] > 20          # on the horizontal edge
