"""Which sweep correction do the KITTI scans themselves support: clockwise, counter-clockwise, or none?

Two scans of the same place, taken a few metres apart, are registered (point-to-plane ICP) after both
were corrected with factor * the full-sweep correction of clp/deskew.py. factor +1 = clockwise,
-1 = counter-clockwise, 0 = scans used as stored. The correction that matches the real point times
leaves the smallest residual. Rule and settings: docs/SPIN_PLAN.md. Writes runs/spin_check.json.
"""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from clp.deskew import deskew, read_oxts_motion
from clp.kitti import read_velodyne

FACTORS = (-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
VOXEL, NEAR, FAR, GROUND_Z, CAP = 0.3, 3.0, 50.0, -1.3, 0.3   # m


def thin(p):
    """Range window, then one point per voxel (the first in file order)."""
    r = np.linalg.norm(p[:, :3], axis=1)
    p = p[(r > NEAR) & (r < FAR)]
    _, i = np.unique(np.floor(p[:, :3] / VOXEL).astype(np.int64), axis=0, return_index=True)
    return p[np.sort(i)].astype(np.float64)


def tree(p):
    # 4 = KDTREE_SINGLE, exact. The randomised KD-tree (1) misses about 0.5 % of the neighbours, at random.
    return cv2.flann.Index(p.astype(np.float32), dict(algorithm=4, leaf_max_size=10))


def nearest(index, q, k):
    i, d2 = index.knnSearch(q.astype(np.float32), k, params=dict(checks=-1))
    return i, np.sqrt(d2)


def normals(p, index):
    """Unit normal and a flatness mask from the 10 nearest neighbours."""
    i, _ = nearest(index, p, 10)
    n = p[i] - p[i].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", n, n))
    return v[:, :, 0], w[:, 0] < 0.05 * w[:, 1]


def register(src, dst, x0, iters=30):
    """Point-to-plane ICP of src onto dst from the pose x0 (4x4). Returns the pose and the residual (m):
    mean over the source points off the ground, with a flat match within 1 m, of min(|distance to plane|, CAP)."""
    index = tree(dst)
    nrm, flat = normals(dst, index)
    T = x0.copy()
    for k in range(iters + 1):
        q = src @ T[:3, :3].T + T[:3, 3]
        i, d = nearest(index, q, 1)
        i, d = i[:, 0], d[:, 0]
        ok = flat[i] & (d < 1.0)
        n, r = nrm[i[ok]], np.einsum("ij,ij->i", nrm[i[ok]], q[ok] - dst[i[ok]])
        if k == iters:
            break
        w = 1 / (1 + (r / 0.1) ** 2) ** 2                          # Geman-McClure
        J = np.hstack([np.cross(q[ok], n), n])
        dx = -np.linalg.solve(J.T @ (J * w[:, None]) + 1e-9 * np.eye(6), J.T @ (w * r))
        D = np.eye(4)
        D[:3, :3] = cv2.Rodrigues(dx[:3])[0]
        D[:3, 3] = dx[3:]
        T = D @ T
        if np.abs(dx).max() < 1e-5:
            iters = k + 1 if k + 1 < iters else iters
    off = src[ok][:, 2] > GROUND_Z
    return T, float(np.minimum(np.abs(r[off]), CAP).mean()), int(off.sum())


def pair_curve(a, b, ma, mb, x0):
    """Residual of registering scan b onto scan a for every factor. ma, mb: (vf, vl, wz) of each scan."""
    a, b = thin(a), thin(b)
    out = []
    for f in FACTORS:
        _, r, n = register(deskew(b, *mb, spin=f)[:, :3], deskew(a, *ma, spin=f)[:, :3], x0)
        out.append((r, n))
    return out


def relative_pose(motion, dt=0.1):
    """Pose of the last scan in the frame of the first, integrated from (vf, vl, wz) per frame."""
    T = np.eye(4)
    for (vf, vl, wz), (vf2, vl2, wz2) in zip(motion[:-1], motion[1:]):
        v, w = np.array([vf + vf2, vl + vl2, 0]) / 2, (wz + wz2) / 2
        S = np.eye(4)
        S[:3, :3] = cv2.Rodrigues(np.array([0, 0, w * dt]))[0]
        S[:3, 3] = cv2.Rodrigues(np.array([0, 0, w * dt / 2]))[0] @ v * dt
        T = T @ S
    return T


def pick_pairs(motion, n_pairs, travel, max_gap):
    """n_pairs start frames spread evenly over the drive; the partner is the first frame `travel` m further on
    (at most max_gap frames)."""
    speed = np.hypot(motion[:, 0], motion[:, 1])
    pairs = []
    for i in range(len(motion) - 1):
        run = np.cumsum(speed[i:i + max_gap]) * 0.1
        far = np.flatnonzero(run >= travel)
        j = i + (int(far[0]) + 1 if len(far) else max_gap)
        if j < len(motion):
            pairs.append((i, j))
    return [pairs[k] for k in np.linspace(0, len(pairs) - 1, min(n_pairs, len(pairs))).round().astype(int)]


def _job(args):
    va, vb, ma, mb, x0 = args
    cv2.setNumThreads(1)
    return pair_curve(read_velodyne(va), read_velodyne(vb), ma, mb, x0)


def boot(x, seed=0, n=2000):
    """95 % interval of the mean over resampled pairs."""
    x = np.asarray(x)
    m = x[np.random.default_rng(seed).integers(0, len(x), (n, len(x)))].mean(1)
    return [round(float(v), 5) for v in np.percentile(m, [2.5, 97.5])]


def summarise(curves):
    """curves: (pairs, factors) residuals in m."""
    c = np.asarray(curves)
    col = {f: c[:, k] for k, f in enumerate(FACTORS)}
    best = FACTORS[int(c.mean(0).argmin())]
    out = {"residual_mm": {f"{f:+.1f}": round(float(v.mean()) * 1000, 2) for f, v in col.items()}, "best_factor": best}
    for name, x, y in (("cw_minus_none", 1.0, 0.0), ("ccw_minus_none", -1.0, 0.0), ("cw_minus_ccw", 1.0, -1.0)):
        d = (col[x] - col[y]) * 1000
        out[name + "_mm"] = {"mean": round(float(d.mean()), 2), "ci95": boot(d)}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--pairs", type=int, default=20)
    ap.add_argument("--travel", type=float, default=5.0)
    ap.add_argument("--max-gap", type=int, default=15)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out", default="runs/spin_check.json")
    a = ap.parse_args()
    res = []
    with ProcessPoolExecutor(a.jobs) as pool:
        for d in a.drives:
            d = Path(d)
            velo = sorted((d / "velodyne_points/data").glob("*.bin"))
            motion = np.array([read_oxts_motion(d / "oxts/data" / (v.stem + ".txt")) for v in velo])
            pairs = pick_pairs(motion, a.pairs, a.travel, a.max_gap)
            got = list(pool.map(_job, [(velo[i], velo[j], motion[i], motion[j], relative_pose(motion[i:j + 1])) for i, j in pairs]))
            curves = [[r for r, _ in g] for g in got]
            row = {"drive": d.name, "speed_mean_mps": round(float(motion[:, 0].mean()), 2),
                   "yaw_rate_mean_abs_radps": round(float(np.abs(motion[:, 2]).mean()), 3),
                   **summarise(curves), "frames": pairs,
                   "scored_points_min": min(n for g in got for _, n in g),
                   "curves_mm": [[round(r * 1000, 2) for r in c] for c in curves]}
            res.append(row)
            print(row["drive"], row["speed_mean_mps"], row["residual_mm"], "best", row["best_factor"],
                  row["cw_minus_none_mm"], row["ccw_minus_none_mm"], flush=True)
    Path(a.out).write_text(json.dumps({"factors": FACTORS, "pairs": a.pairs, "travel_m": a.travel, "max_gap": a.max_gap,
                                       "cap_m": CAP, "voxel_m": VOXEL, "drives": res}, indent=1) + "\n")
