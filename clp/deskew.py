"""Motion compensation of one Velodyne sweep to the camera trigger time.

KITTI raw scans are not motion-compensated. The reference timestamp is mid-sweep, when
the laser faces forward and the cameras are triggered (Geiger et al. 2013). A point at
azimuth a was measured at t = -spin * a / (2 pi) * period, spin = +1 for clockwise
rotation seen from above (azimuth decreasing in time). KITTI's devkit readme says
counter-clockwise; the scans fit clockwise (scripts/spin_check.py, docs/SPIN_PLAN.md).
"""
import numpy as np


def deskew(points, vf, wz, period=0.1035, spin=1):
    """Move each point into the sensor frame at t = 0 using constant forward speed vf (m/s) and yaw rate wz (rad/s).

    The sideways speed of OXTS (vl) is left out: it makes scan pairs fit worse. t = 0 is the scan stamp, not the later
    image stamp. period: start to end stamp of a sweep. All three: docs/DESKEW_INPUTS_PLAN.md."""
    az = np.arctan2(points[:, 1], points[:, 0])
    t = -spin * az / (2 * np.pi) * period
    c, s = np.cos(wz * t), np.sin(wz * t)
    x, y = points[:, 0], points[:, 1]
    out = points.copy()
    out[:, 0] = c * x - s * y + vf * t
    out[:, 1] = s * x + c * y
    return out


def read_oxts_motion(path):
    """(vf, vl, wz) from one KITTI OXTS line: fields 8, 9, 19."""
    o = np.loadtxt(path)
    return o[8], o[9], o[19]
