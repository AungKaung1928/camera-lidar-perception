import numpy as np
import pytest

from clp.kitti import load_calib, read_calib_file
from clp.project import perturb, project, rot

# Velodyne (x fwd, y left, z up) -> camera (x right, y down, z fwd)
R_V2C = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]], float)
P2 = np.array([[700, 0, 600, 45.0], [0, 700, 180, 0], [0, 0, 1, 0]])


def write_calib(d, R=R_V2C, T=(0.0, -0.08, -0.27), R0=np.eye(3)):
    (d / "calib_cam_to_cam.txt").write_text(
        "calib_time: 09-Jan-2012 13:57:47\n"
        f"R_rect_00: {' '.join(map(str, np.ravel(R0)))}\n"
        f"P_rect_02: {' '.join(map(str, P2.ravel()))}\n")
    (d / "calib_velo_to_cam.txt").write_text(
        "calib_time: 15-Mar-2012 11:37:16\n"
        f"R: {' '.join(map(str, np.ravel(R)))}\nT: {' '.join(map(str, T))}\n")


def test_parser_skips_text(tmp_path):
    write_calib(tmp_path)
    c = read_calib_file(tmp_path / "calib_cam_to_cam.txt")
    assert "calib_time" not in c and c["P_rect_02"].shape == (12,)


def test_known_point_hand_computed_pixel(tmp_path):
    write_calib(tmp_path)
    P, R0, Tr = load_calib(tmp_path)
    # velo (10, 1, 0.5) -> cam (-1, -0.5-0.08, 10-0.27) = (-1, -0.58, 9.73)
    uv, z, keep = project(np.array([[10.0, 1.0, 0.5, 0]]), P, R0, Tr, 1242, 375)
    u = (700 * -1 + 600 * 9.73 + 45) / 9.73
    v = (700 * -0.58 + 180 * 9.73) / 9.73
    assert keep.all() and z[0] == pytest.approx(9.73)
    np.testing.assert_allclose(uv[0], [u, v], atol=1e-9)


def test_rect_rotation_is_applied(tmp_path):
    write_calib(tmp_path, R0=rot("y", 1.0))
    P, R0, Tr = load_calib(tmp_path)
    write_calib(tmp_path)
    P_, R0_, Tr_ = load_calib(tmp_path)
    pt = np.array([[20.0, 0, 0, 0]])
    assert abs(project(pt, P, R0, Tr, 1242, 375)[0][0, 0] - project(pt, P_, R0_, Tr_, 1242, 375)[0][0, 0]) > 5


def test_behind_and_outside_dropped(tmp_path):
    write_calib(tmp_path)
    P, R0, Tr = load_calib(tmp_path)
    pts = np.array([[-10.0, 0, 0, 0], [10.0, 50.0, 0, 0], [10.0, 0, 0, 0]])
    _, _, keep = project(pts, P, R0, Tr, 1242, 375)
    assert keep.tolist() == [False, False, True]


def test_perturb_zero_is_identity_and_composes():
    Tr = np.eye(4)
    Tr[:3, :3] = R_V2C
    assert np.allclose(perturb(Tr), Tr)
    T1 = perturb(Tr, "y", 1.0)
    assert np.allclose(perturb(T1, "y", -1.0), Tr)
    assert np.allclose(perturb(Tr, "z", 0, 0.1)[2, 3] - Tr[2, 3], 0.1)


def test_yaw_shift_matches_focal_times_angle(tmp_path):
    """Small yaw error moves a far point by ~ f * tan(angle) pixels, independent of depth."""
    write_calib(tmp_path, T=(0, 0, 0))
    P, R0, Tr = load_calib(tmp_path)
    pt = np.array([[50.0, 0, 0, 0]])
    u0 = project(pt, P, R0, Tr, 1242, 375)[0][0, 0]
    u1 = project(pt, P, R0, perturb(Tr, "y", 1.0), 1242, 375)[0][0, 0]
    assert abs(u1 - u0) == pytest.approx(700 * np.tan(np.deg2rad(1.0)), rel=0.02)
