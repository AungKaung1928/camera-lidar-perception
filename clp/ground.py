"""Ground-plane fit (RANSAC) to drop LiDAR 'edges' that lie on rough ground (gravel, grass, kerbs)."""
import numpy as np


def fit_ground_plane(points, seed=0, iters=200, tol=0.15):
    """Return (n, p0): unit normal (z-up) and a point of the dominant near-horizontal plane
    among low points in front of the car. Deterministic for a fixed seed."""
    c = points[(points[:, 2] < -1.0) & (np.abs(points[:, 1]) < 15) & (points[:, 0] > 0) & (points[:, 0] < 40)][:, :3]
    rng = np.random.default_rng(seed)
    best, best_in = (np.array([0.0, 0.0, 1.0]), np.array([0.0, 0.0, -1.73])), 0
    if len(c) < 3:
        return best
    for _ in range(iters):
        a, b, d = c[rng.choice(len(c), 3, replace=False)]
        n = np.cross(b - a, d - a)
        if np.linalg.norm(n) < 1e-6:
            continue
        n = n / np.linalg.norm(n)
        if n[2] < 0:
            n = -n
        if n[2] < 0.9:                        # within ~25 deg of horizontal
            continue
        k = int((np.abs((c - a) @ n) < tol).sum())
        if k > best_in:
            best, best_in = (n, a), k
    return best


def height_above(points, plane):
    n, p0 = plane
    return (points[:, :3] - p0) @ n
