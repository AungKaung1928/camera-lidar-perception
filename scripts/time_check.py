"""Were the images taken at the scan stamp or later? Edge points, deskewed to the scan stamp, are moved on by tau with
the car's speed and yaw rate; the right tau brings them closest to the image edges. The image of the next frame is the
control: its best tau must be one period later. Rule: docs/DESKEW_INPUTS_PLAN.md. Writes runs/time_check.json.
"""
import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from clp.deskew import deskew, read_oxts_motion
from clp.edges import cross_ring_edge_mask, depth_edge_mask, edge_distance_map
from clp.kitti import frame_paths, load_calib, read_image, read_velodyne

STAMP = 0.0105                                                    # s: stamp of camera 2 minus scan stamp
SAME = np.sort(np.r_[np.arange(-40, 61, 5) / 1000, STAMP])
NEXT = np.arange(60, 161, 5) / 1000


def move_on(p, vf, wz, tau):
    """Points in the sensor frame at t = 0 -> sensor frame at t = tau (the car drives on, so points come closer)."""
    x, y = p[:, 0] - vf * tau, p[:, 1]
    c, s = np.cos(wz * tau), np.sin(wz * tau)
    return np.c_[c * x + s * y, -s * x + c * y, p[:, 2]]


def curve(p, vf, wz, taus, dist, P, R0, T):
    """Mean distance to the image edges per tau, over the points inside the image for every tau."""
    h, w = dist.shape
    M = P @ R0 @ T
    d, ok = [], np.ones(len(p), bool)
    for tau in taus:
        q = np.c_[move_on(p, vf, wz, tau), np.ones(len(p))] @ M.T
        z = np.where(q[:, 2] > 0.1, q[:, 2], np.nan)
        u, v = q[:, 0] / z, q[:, 1] / z
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)          # False for nan
        ok &= inside
        d.append(dist[np.where(inside, v, 0).astype(int), np.where(inside, u, 0).astype(int)])
    return np.array(d)[:, ok].mean(1) if ok.any() else np.full(len(taus), np.nan)


def _frame(args):
    ip, nxt, vp, calib = args
    cv2.setNumThreads(1)
    P, R0, T = load_calib(calib)
    vf, _, wz = read_oxts_motion(str(vp).replace("velodyne_points", "oxts").replace(".bin", ".txt"))
    p = deskew(read_velodyne(vp), vf, wz)
    p = p[(depth_edge_mask(p) | cross_ring_edge_mask(p)) & (p[:, 0] > 0.5)][:, :3]
    return [curve(p, vf, wz, t, edge_distance_map(read_image(i)), P, R0, T).tolist() for i, t in ((ip, SAME), (nxt, NEXT))]


def boot(drives, n=2000, block=10, seed=0):
    """95 % interval of the mean over all frames, redrawing blocks of frames inside each drive."""
    rng, out = np.random.default_rng(seed), []
    parts = [[x[i:i + block] for i in range(0, len(x), block)] for x in drives]
    for _ in range(n):
        out.append(np.concatenate([b[k] for b in parts for k in rng.integers(0, len(b), len(b))]).mean())
    return [round(float(v), 4) for v in np.percentile(out, [2.5, 97.5])]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--out", default="runs/time_check.json")
    a = ap.parse_args()
    rows, gaps = [], []
    i0, i1 = int(np.flatnonzero(SAME == 0)[0]), int(np.flatnonzero(SAME == STAMP)[0])
    with ProcessPoolExecutor(a.jobs) as pool:
        for d in a.drives:
            fr = frame_paths(d)
            got = list(pool.map(_frame, [(i, n, v, a.calib) for (i, v), (n, _) in zip(fr[:-1], fr[1:])]))
            s, n = np.array([g[0] for g in got]), np.array([g[1] for g in got])
            gap = s[:, i1] - s[:, i0]
            gaps.append(gap)
            rows.append({"drive": Path(d).name, "frames": len(got), "best_ms": round(1000 * float(SAME[s.mean(0).argmin()]), 1),
                         "best_next_image_ms": round(1000 * float(NEXT[n.mean(0).argmin()]), 1),
                         "stamp_minus_scan_px": round(float(gap.mean()), 4), "ci95": boot([gap]),
                         "curve_px": s.mean(0).round(4).tolist(), "curve_next_px": n.mean(0).round(4).tolist()})
            print({k: v for k, v in rows[-1].items() if "curve" not in k}, flush=True)
    diff = [r["best_next_image_ms"] - r["best_ms"] for r in rows]
    res = {"tau_ms": (SAME * 1000).round(1).tolist(), "tau_next_ms": (NEXT * 1000).round(1).tolist(),
           "control_mean_difference_ms": round(float(np.mean(diff)), 1),
           "all": {"stamp_minus_scan_px": round(float(np.concatenate(gaps).mean()), 4), "ci95": boot(gaps),
                   "drives_scan_stamp_better": sum(r["stamp_minus_scan_px"] > 0 for r in rows)}, "drives": rows}
    print(res["control_mean_difference_ms"], res["all"])
    Path(a.out).write_text(json.dumps(res, indent=1) + "\n")
