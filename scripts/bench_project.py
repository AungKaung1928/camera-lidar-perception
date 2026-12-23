"""Latency and peak memory of project() and depth_edge_mask() per scan.

With --drive/--calib: real KITTI scans, read one at a time (the file read is not timed).
Without: a synthetic 64-ring scan of the same size (120,000 points, random ranges), which
times the same array code but is not KITTI data. Writes runs/bench_project.json.
"""
import argparse
import json
import os
import resource
import time
import tracemalloc
from pathlib import Path

import numpy as np

from clp.edges import depth_edge_mask
from clp.kitti import frame_paths, load_calib, read_velodyne
from clp.project import project


def synthetic_scan(n_ring=64, n_az=1875, seed=0):
    rng = np.random.default_rng(seed)
    az = np.tile(np.linspace(np.pi, -np.pi, n_az, endpoint=False), n_ring)
    el = np.repeat(np.deg2rad(np.linspace(2.0, -24.8, n_ring)), n_az)
    r = rng.uniform(3.0, 80.0, n_ring * n_az)
    return np.c_[r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), r * np.sin(el), np.zeros(len(r))].astype(np.float32)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive")
    ap.add_argument("--calib")
    ap.add_argument("--reps", type=int, default=50, help="synthetic: timed repetitions; real: first N frames")
    ap.add_argument("--out", default="runs/bench_project.json")
    a = ap.parse_args()
    if a.drive:
        P, R0, Tr = load_calib(a.calib)
        paths = [vp for _, vp in frame_paths(a.drive)[:a.reps]]
        get, n, source = (lambda i: read_velodyne(paths[i])), len(paths), Path(a.drive).name
    else:
        P = np.array([[721.5, 0, 609.6, 44.9], [0, 721.5, 172.9, 0.2], [0, 0, 1, 0.003]])
        R0, Tr = np.eye(4), np.eye(4)
        Tr[:3, :3] = [[0, -1, 0], [0, 0, -1], [1, 0, 0]]
        Tr[:3, 3] = [0.0, -0.08, -0.27]
        scan = synthetic_scan()
        get, n, source = (lambda i: scan), a.reps, "synthetic 64 x 1875 scan"
    first = get(0)
    project(first, P, R0, Tr, 1242, 375)                         # warm-up
    t_proj, t_edge, kept, size = [], [], [], []
    for i in range(n):
        s = get(i)
        t = time.perf_counter()
        _, _, k = project(s, P, R0, Tr, 1242, 375)
        t_proj.append(time.perf_counter() - t)
        t = time.perf_counter()
        depth_edge_mask(s)
        t_edge.append(time.perf_counter() - t)
        kept.append(int(k.sum()))
        size.append(len(s))
    tracemalloc.start()
    project(first, P, R0, Tr, 1242, 375)
    peak = tracemalloc.get_traced_memory()[1]
    tracemalloc.stop()
    ms = lambda v, q: round(float(np.percentile(v, q)) * 1e3, 3)
    res = {"source": source, "n_scans": n, "points_per_scan_mean": int(np.mean(size)),
           "points_in_image_mean": int(np.mean(kept)), "image": [1242, 375],
           "project_ms": {"median": ms(t_proj, 50), "p95": ms(t_proj, 95)},
           "depth_edge_mask_ms": {"median": ms(t_edge, 50), "p95": ms(t_edge, 95)},
           "project_peak_alloc_mb": round(peak / 2**20, 2),
           "process_max_rss_mb": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
           "threads_env": os.environ.get("OMP_NUM_THREADS"), "loadavg_1min": round(os.getloadavg()[0], 2)}
    Path(a.out).write_text(json.dumps(res, indent=1) + "\n")
    print(json.dumps(res))
