"""Edge cases of the projection, the edge score and the grid search."""
import warnings

import numpy as np
import pytest

from clp.edges import cross_ring_edge_mask, depth_edge_mask, edge_distance_map, edge_score, ring_ids
from clp.kitti import frame_paths, read_velodyne
from clp.project import perturb, project, rot
from scripts.recover_calib import GRID, frame_score, search

W, H = 1242, 375
P = np.array([[700, 0, 600, 0.0], [0, 700, 180, 0], [0, 0, 1, 0]])
TR = np.eye(4)
TR[:3, :3] = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]      # velo (x fwd, y left, z up) -> cam (x right, y down, z fwd)
I4 = np.eye(4)


def cam_pts(xyz):
    """Velodyne points that land at the given camera-frame coordinates under TR."""
    xyz = np.atleast_2d(np.asarray(xyz, float))
    return np.c_[xyz @ TR[:3, :3], np.zeros(len(xyz))]


def test_empty_cloud_everywhere():
    e = np.zeros((0, 4), np.float32)
    uv, z, keep = project(e, P, I4, TR, W, H)
    assert uv.shape == (0, 2) and z.shape == (0,) and keep.shape == (0,)
    assert depth_edge_mask(e).shape == (0,) and ring_ids(e).shape == (0,) and cross_ring_edge_mask(e).shape == (0,)
    assert np.isnan(edge_score(uv, np.zeros((H, W), np.float32)))


def test_single_point_is_no_edge():
    p = np.array([[10.0, 0, 0, 0]])
    assert depth_edge_mask(p).tolist() == [False] and cross_ring_edge_mask(p).tolist() == [False]


def test_points_behind_and_at_camera_plane_dropped_without_warning():
    pts = cam_pts([[0, 0, -5], [0, 0, 0], [0, 0, 0.05], [0, 0, 0.2]])
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        _, z, keep = project(pts, P, I4, TR, W, H)
    assert keep.tolist() == [False, False, False, True] and z[0] == pytest.approx(0.2)


def test_mirror_point_behind_camera_not_kept():
    # a point behind the camera has a valid-looking pixel after the divide; it must not survive
    front, back = cam_pts([[1, 0.5, 10], [-1, -0.5, -10]])
    uv, _, keep = project(np.array([front, back]), P, I4, TR, W, H)
    assert keep.tolist() == [True, False] and len(uv) == 1


def test_image_border_is_half_open():
    z = 10.0
    x = lambda u: (u - 600) * z / 700
    y = lambda v: (v - 180) * z / 700
    pts = cam_pts([[x(0.25), y(0.25), z], [x(W - 0.5), y(H - 0.5), z], [x(W), y(10), z], [x(10), y(H), z],
                   [x(-0.4), y(10), z], [x(10), y(-0.4), z]])
    uv, _, keep = project(pts, P, I4, TR, W, H)
    assert keep.tolist() == [True, True, False, False, False, False]
    d = np.zeros((H, W), np.float32)
    assert edge_score(uv, d) == 0.0            # every kept pixel is a valid index into the map


def test_degenerate_calibration_keeps_nothing():
    pts = cam_pts([[0, 0, 10], [1, 1, 5]])
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        for Tr in (np.zeros((4, 4)), np.full((4, 4), np.nan)):
            uv, z, keep = project(pts, P, I4, Tr, W, H)
            assert not keep.any() and uv.shape == (0, 2)
        assert not project(pts, np.zeros((3, 4)), I4, TR, W, H)[2].any()


def test_keep_mask_aligns_with_outputs():
    rng = np.random.default_rng(0)
    pts = np.c_[rng.uniform(-40, 40, (500, 2)), rng.uniform(-2, 2, 500), np.zeros(500)]
    uv, z, keep = project(pts, P, I4, TR, W, H)
    assert len(uv) == len(z) == keep.sum() and 0 < keep.sum() < 500
    assert np.allclose(z, pts[keep, 0])        # depth = forward distance for this TR


def test_rot_is_a_rotation_with_documented_signs():
    for ax in "xyz":
        R = rot(ax, 7.0)
        assert np.allclose(R @ R.T, np.eye(3)) and np.linalg.det(R) == pytest.approx(1.0)
        assert np.allclose(rot(ax, 7.0) @ rot(ax, -7.0), np.eye(3))
    pt = cam_pts([[0, 0, 20]])
    u0, v0 = project(pt, P, I4, TR, W, H)[0][0]
    uy, vy = project(pt, P, I4, perturb(TR, "y", 1.0), W, H)[0][0]
    ux, vx = project(pt, P, I4, perturb(TR, "x", 1.0), W, H)[0][0]
    f = 700 * np.tan(np.deg2rad(1.0))
    assert (uy - u0, vy - v0) == pytest.approx((f, 0.0), abs=1e-6)      # +yaw: point moves right
    assert (ux - u0, vx - v0) == pytest.approx((0.0, -f), abs=1e-6)     # +pitch: point moves up


def test_translation_shift_falls_off_with_depth():
    for z in (5.0, 40.0):
        pt = cam_pts([[0, 0, z]])
        u0 = project(pt, P, I4, TR, W, H)[0][0, 0]
        u1 = project(pt, P, I4, perturb(TR, "x", 0.0, 0.10), W, H)[0][0, 0]
        assert u1 - u0 == pytest.approx(700 * 0.10 / z)
    T = perturb(TR, "y", 0.0, 0.2)
    assert T[1, 3] == pytest.approx(0.2) and np.allclose(T[:3, :3], TR[:3, :3])


def _rectangle_scene():
    """White rectangle on black, plus LiDAR points lying exactly on its outline at 10 m."""
    img = np.zeros((H, W, 3), np.uint8)
    img[120:260, 500:760] = 255
    z = 10.0
    us = np.r_[np.full(40, 499.5), np.full(40, 759.5), np.linspace(505, 755, 60), np.linspace(505, 755, 60)]
    vs = np.r_[np.linspace(125, 255, 40), np.linspace(125, 255, 40), np.full(60, 119.5), np.full(60, 259.5)]
    pts = cam_pts(np.c_[(us - 600) * z / 700, (vs - 180) * z / 700, np.full(len(us), z)])
    return [([(pts, edge_distance_map(img))], W, H)]


def test_search_undoes_injected_yaw_and_pitch():
    frames = _rectangle_scene()
    assert frame_score(*frames[0][:1], P, I4, TR, W, H) < 1.0
    assert search(frames, P, I4, TR) == (0.0, 0.0)
    assert search(frames, P, I4, perturb(TR, "y", 1.0)) == (-1.0, 0.0)
    cy, cx = search(frames, P, I4, perturb(perturb(TR, "y", -0.7), "x", 0.5))
    assert (cy, cx) == pytest.approx((0.7, -0.5), abs=0.1001)


def test_search_skips_corrections_that_lose_every_point():
    # one point near the left image border: some corrections push it out of the image (score NaN)
    img = np.zeros((H, W, 3), np.uint8)
    img[:, :8] = 255
    z = 10.0
    pts = cam_pts([[(7.5 - 600) * z / 700, 0.0, z]])
    frames = [([(pts, edge_distance_map(img))], W, H)]
    assert np.isnan(frame_score(frames[0][0], P, I4, perturb(TR, "y", -2.5), W, H))
    cy, cx = search(frames, P, I4, TR)
    assert cy == 0.0 and GRID[0] == -2.5


def test_frame_paths_rejects_mismatched_streams(tmp_path):
    (tmp_path / "image_02" / "data").mkdir(parents=True)
    (tmp_path / "velodyne_points" / "data").mkdir(parents=True)
    with pytest.raises(ValueError):
        frame_paths(tmp_path)                                   # empty drive
    (tmp_path / "image_02" / "data" / "0000000000.png").write_bytes(b"")
    with pytest.raises(ValueError):
        frame_paths(tmp_path)                                   # image without scan


def test_read_velodyne_roundtrip(tmp_path):
    a = np.arange(12, dtype=np.float32).reshape(3, 4)
    a.tofile(tmp_path / "s.bin")
    assert np.array_equal(read_velodyne(tmp_path / "s.bin"), a)
