"""Share of in-image LiDAR edge points (both edge types) within 0.3 m of a RANSAC ground plane.
Writes runs/ground_share.json."""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.edges import cross_ring_edge_mask, depth_edge_mask
from clp.ground import fit_ground_plane, height_above
from clp.kitti import frame_paths, load_calib, read_velodyne
from clp.project import project

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True)
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--step", type=int, default=20)
    ap.add_argument("--tol", type=float, default=0.3)
    a = ap.parse_args()
    P, R0, Tr = load_calib(a.calib)
    out = {}
    for d in a.drives:
        share = []
        for _, vp in frame_paths(d)[::a.step]:
            p = read_velodyne(vp)
            e = (depth_edge_mask(p) | cross_ring_edge_mask(p)) & (p[:, 0] > 0.5)
            _, _, k = project(p[e], P, R0, Tr, 1242, 375)
            share.append(float((np.abs(height_above(p[e][k], fit_ground_plane(p))) < a.tol).mean()))
        out[Path(d).name] = {"share_mean": round(float(np.mean(share)), 3), "n_frames": len(share)}
        print(Path(d).name, out[Path(d).name])
    Path("runs/ground_share.json").write_text(json.dumps({"tol_m": a.tol, "step": a.step, "drives": out}, indent=1) + "\n")
