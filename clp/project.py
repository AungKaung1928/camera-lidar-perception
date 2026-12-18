"""LiDAR -> image projection and extrinsic perturbation."""
import numpy as np


def project(points, P, R0, Tr, width, height):
    """Project Velodyne points: u ~ P @ R0 @ Tr @ X.

    Returns uv (M, 2), depth (M,) in the rectified camera frame, and the boolean
    mask (N,) of input points kept (in front of the camera and inside the image).
    """
    X = np.c_[points[:, :3], np.ones(len(points))]
    cam = (R0 @ Tr @ X.T)            # 4 x N, rectified cam0 frame
    uvw = P @ cam                    # 3 x N
    z = cam[2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = uvw[0] / uvw[2]
        v = uvw[1] / uvw[2]
    keep = (z > 0.1) & (uvw[2] > 0) & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return np.c_[u[keep], v[keep]], z[keep], keep


def rot(axis, deg):
    """3x3 rotation about camera axis 'x' (pitch), 'y' (yaw) or 'z' (roll)."""
    a = np.deg2rad(deg)
    c, s = np.cos(a), np.sin(a)
    return {
        "x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
        "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
        "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]),
    }[axis]


def perturb(Tr, axis="x", rot_deg=0.0, trans_m=0.0):
    """Left-multiply Tr (velo->cam) by an error expressed in the camera frame."""
    D = np.eye(4)
    D[:3, :3] = rot(axis, rot_deg)
    D["xyz".index(axis), 3] = trans_m
    return D @ Tr
