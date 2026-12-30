"""Label-free alignment score: LiDAR depth edges vs image edges (after Levinson & Thrun, RSS 2013)."""
import cv2
import numpy as np


def depth_edge_mask(points, min_jump_m=0.5):
    """Points closer than a scan-order neighbour by > min_jump_m (foreground edges).

    Relies on KITTI raw scans being stored ring by ring, so array neighbours are azimuth
    neighbours on the same laser. The last point of a ring and the first point of the next
    one are not compared: they belong to two lasers.
    """
    if len(points) == 0:
        return np.zeros(0, bool)
    r = np.linalg.norm(points[:, :3], axis=1)
    same_ring = np.diff(ring_ids(points)) == 0
    step = np.where(same_ring, np.diff(r), 0.0)       # 0 across a ring start = no edge
    return np.maximum(np.r_[0.0, -step], np.r_[step, 0.0]) > min_jump_m


def edge_distance_map(img_bgr, lo=100, hi=200):
    """Per-pixel distance (px) to the nearest Canny edge."""
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, lo, hi)
    return cv2.distanceTransform((edges == 0).astype(np.uint8), cv2.DIST_L2, 3)


def edge_score(uv, dist_map, cap=None):
    """Mean distance (px) from projected depth-edge points to image edges; lower = aligned.

    cap: count no point as farther than this (px). A point far from every image edge has no
    match, and its distance only says how empty that part of the image is."""
    if len(uv) == 0:
        return float("nan")
    u = uv[:, 0].astype(int)
    v = uv[:, 1].astype(int)
    d = dist_map[v, u]
    return float((d if cap is None else np.minimum(d, cap)).mean())


def local_contrast(dist_map, half_px, cap=None):
    """Distance map minus its mean over a (2 * half_px + 1) px square: how much closer to an edge a
    pixel is than its surroundings.

    The plain distance also measures how dense the image edges are around a point, and in a road
    scene that density changes with the image row (empty sky, busy horizon, smooth road). A constant
    or linear trend of the distance cancels in the difference; a point on its own edge stays negative."""
    d = dist_map if cap is None else np.minimum(dist_map, cap)
    k = 2 * int(half_px) + 1
    return d - cv2.blur(d, (k, k))


def ring_ids(points):
    """Laser ring index per point. Every ring of the ring-by-ring storage starts straight ahead and runs
    from 0 to 360 deg of azimuth, so a new ring starts where the azimuth falls back to 0."""
    az = np.mod(np.arctan2(points[:, 1], points[:, 0]), 2 * np.pi)
    return np.r_[0, np.cumsum(np.diff(az) < -np.pi)][:len(points)]


def cross_ring_edge_mask(points, min_jump_m=0.5, max_daz_deg=0.5, ground_z=-1.4):
    """Non-ground points closer than the nearest-azimuth point on the laser above or below
    by > min_jump_m (neighbour within max_daz_deg).

    These mark horizontal boundaries (object tops), which scan-order neighbours
    (depth_edge_mask) cannot see. Ground points (z < ground_z in the Velodyne frame,
    sensor 1.73 m above the road) are excluded: on a flat road the laser above always
    hits farther away, which would mark every ground point.
    """
    ring = ring_ids(points)
    r = np.linalg.norm(points[:, :3], axis=1)
    az = np.arctan2(points[:, 1], points[:, 0])
    order = np.unique(ring)                    # storage order = top laser to bottom laser
    mask = np.zeros(len(points), bool)
    sorted_az = {}
    for i in order:
        idx = np.flatnonzero(ring == i)
        s = np.argsort(az[idx])
        sorted_az[i] = (az[idx][s], idx[s])
    for k, i in enumerate(order):
        idx = np.flatnonzero(ring == i)
        for j in (order[k - 1] if k > 0 else None, order[k + 1] if k + 1 < len(order) else None):
            if j is None or len(sorted_az[j][0]) == 0:
                continue
            a, nb = sorted_az[j]
            nxt = np.clip(np.searchsorted(a, az[idx]), 0, len(a) - 1)
            prv = np.maximum(nxt - 1, 0)
            pos = np.where(np.abs(az[idx] - a[prv]) < np.abs(a[nxt] - az[idx]), prv, nxt)
            close = np.abs(a[pos] - az[idx]) < np.deg2rad(max_daz_deg)
            mask[idx] |= close & ((r[nb[pos]] - r[idx]) > min_jump_m)
    return mask & (points[:, 2] > ground_z)


def oriented_distance_maps(img_bgr, lo=100, hi=200):
    """Distance maps to vertical and to horizontal Canny edges, split by gradient direction.

    A pixel with |dI/dx| >= |dI/dy| lies on a vertical edge. Scan-order LiDAR edges
    (vertical object boundaries) should be scored against the first map, cross-ring
    edges (object tops) against the second.
    """
    gray = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2GRAY)
    edges = cv2.Canny(gray, lo, hi) > 0
    gx = np.abs(cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3))
    gy = np.abs(cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3))
    vert = edges & (gx >= gy)
    horz = edges & (gx < gy)
    dt = lambda m: cv2.distanceTransform((~m).astype(np.uint8), cv2.DIST_L2, 3)
    return dt(vert), dt(horz)
