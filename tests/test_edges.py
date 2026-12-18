import numpy as np

from clp.edges import depth_edge_mask, edge_distance_map, edge_score


def test_depth_edge_marks_foreground_only():
    # ring: wall at 20 m with a pole at 5 m in the middle
    r = np.array([20, 20, 20, 5, 5, 20, 20], float)
    pts = np.c_[r, np.zeros((7, 3))]
    assert depth_edge_mask(pts).tolist() == [False, False, False, True, True, False, False]


def test_edge_score_zero_on_edge_grows_off_edge():
    img = np.zeros((100, 100, 3), np.uint8)
    img[:, 50:] = 255
    d = edge_distance_map(img)
    on = edge_score(np.array([[49.0, 10], [50.0, 60]]), d)
    off = edge_score(np.array([[30.0, 10], [70.0, 60]]), d)
    assert on <= 1.0 and off > 15
