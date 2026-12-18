"""Label-free alignment score: LiDAR depth edges vs image edges (after Levinson & Thrun, RSS 2013)."""
import cv2
import numpy as np


def depth_edge_mask(points, min_jump_m=0.5):
    """Points closer than a scan-order neighbour by > min_jump_m (foreground edges).

    Relies on KITTI raw scans being stored ring by ring, so array neighbours are
    azimuth neighbours on the same laser except at the few ring boundaries.
    """
    r = np.linalg.norm(points[:, :3], axis=1)
    prev = np.r_[r[0], r[:-1]] - r
    nxt = np.r_[r[1:], r[-1]] - r
    return np.maximum(prev, nxt) > min_jump_m


def edge_distance_map(img_bgr, lo=100, hi=200):
    """Per-pixel distance (px) to the nearest Canny edge."""
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, lo, hi)
    return cv2.distanceTransform((edges == 0).astype(np.uint8), cv2.DIST_L2, 3)


def edge_score(uv, dist_map):
    """Mean distance (px) from projected depth-edge points to image edges; lower = aligned."""
    if len(uv) == 0:
        return float("nan")
    u = uv[:, 0].astype(int)
    v = uv[:, 1].astype(int)
    return float(dist_map[v, u].mean())
