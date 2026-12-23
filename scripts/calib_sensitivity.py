"""Extrinsic-error sensitivity on one KITTI raw drive.

For every frame and every injected error (rotation or translation about one camera
axis, both signs), measure (A) pixel displacement of projected LiDAR points vs the true
calibration, by depth bin, and (B) the label-free edge alignment score.
Writes runs/calib_sensitivity.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.edges import depth_edge_mask, edge_distance_map, edge_score
from clp.kitti import frame_paths, load_calib, read_image, read_velodyne
from clp.project import perturb, project

ROT_DEG = [0.25, 0.5, 1.0, 2.0]
TRANS_M = [0.02, 0.05, 0.10, 0.20]
AXES = {"x": "pitch", "y": "yaw", "z": "roll"}
BINS = [(0, 10), (10, 20), (20, 40), (40, 1e9)]


def configs():
    yield ("none", "x", 0.0, 0.0)
    for sign in (1, -1):
        for ax in AXES:
            for d in ROT_DEG:
                yield ("rot", ax, sign * d, 0.0)
            for t in TRANS_M:
                yield ("trans", ax, 0.0, sign * t)


def run(drive, calib, step):
    P, R0, Tr = load_calib(calib)
    pairs = frame_paths(drive)[::step]
    cfgs = list(configs())
    disp = np.full((len(cfgs), len(pairs), len(BINS)), np.nan)
    score = np.full((len(cfgs), len(pairs)), np.nan)
    for f, (img_p, velo_p) in enumerate(pairs):
        img = read_image(img_p)
        h, w = img.shape[:2]
        pts = read_velodyne(velo_p)
        edge = depth_edge_mask(pts)          # on the full ordered scan
        front = pts[:, 0] > 0.5
        pts, edge = pts[front], edge[front]
        dmap = edge_distance_map(img)
        uv0, z0, k0 = project(pts, P, R0, Tr, w, h)
        full0 = np.full((len(pts), 2), np.nan)
        full0[k0] = uv0
        zfull = np.full(len(pts), np.nan)
        zfull[k0] = z0
        for c, (_, ax, rd, tm) in enumerate(cfgs):
            uv, _, k = project(pts, P, R0, perturb(Tr, ax, rd, tm), w, h)
            score[c, f] = edge_score(uv[edge[k]], dmap)
            full = np.full((len(pts), 2), np.nan)
            full[k] = uv
            both = k0 & k
            d = np.linalg.norm(full[both] - full0[both], axis=1)
            zb = zfull[both]
            for b, (lo, hi) in enumerate(BINS):
                m = (zb >= lo) & (zb < hi)
                if m.any():
                    disp[c, f, b] = d[m].mean()
    base = score[0]
    rows = []
    for c, (kind, ax, rd, tm) in enumerate(cfgs):
        rows.append({
            "kind": kind, "axis": ax, "name": {"rot": AXES[ax], "trans": f"t{ax}"}.get(kind, "none"),
            "rot_deg": rd, "trans_m": tm,
            "disp_px_mean_by_depth": np.nanmean(disp[c], axis=0).round(3).tolist(),
            "disp_px_std_over_frames_by_depth": np.nanstd(disp[c], axis=0).round(3).tolist(),
            "edge_score_mean": round(float(np.nanmean(score[c])), 4),
            "edge_score_std": round(float(np.nanstd(score[c])), 4),
            "edge_rise_pct_mean": round(float(np.nanmean(score[c] / base - 1) * 100), 2),
            "frac_frames_score_worse": round(float(np.mean(score[c] > base)), 4),
        })
    return {"drive": Path(drive).name, "n_frames": len(pairs), "frame_step": step,
            "depth_bins_m": [list(b) for b in BINS], "camera": "image_02 (rectified)",
            "edge_detector": "Canny 100/200, LiDAR jump > 0.5 m", "results": rows}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--out", default="runs/calib_sensitivity.json")
    a = ap.parse_args()
    res = run(a.drive, a.calib, a.step)
    Path(a.out).parent.mkdir(exist_ok=True)
    Path(a.out).write_text(json.dumps(res, indent=1) + "\n")
    for r in res["results"]:
        print(f'{r["name"]:6s} rot={r["rot_deg"]:<5} t={r["trans_m"]:<5} '
              f'disp={r["disp_px_mean_by_depth"]} edge={r["edge_score_mean"]:.3f} '
              f'(+{r["edge_rise_pct_mean"]}%, worse in {r["frac_frames_score_worse"]:.0%})')
