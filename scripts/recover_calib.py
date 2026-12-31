"""Targetless calibration recovery: inject a known yaw/pitch error, then search the
yaw x pitch correction that minimises the mean edge score over frames.
Writes runs/recover_calib.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.deskew import deskew, read_oxts_motion
from clp.ground import fit_ground_plane, height_above
from clp.edges import cross_ring_edge_mask, depth_edge_mask, edge_distance_map, oriented_distance_maps
from clp.kitti import frame_paths, load_calib, read_image, read_velodyne
from clp.project import perturb, project

INJECT = [(1.0, 0.0), (0.0, 1.0), (-0.7, 0.5), (2.0, -1.0)]   # (yaw, pitch) deg
GRID = np.round(np.arange(-2.5, 2.51, 0.1), 2)


def load(drive, step, start=0, edges="ring", max_range=None, spin=0, min_height=None):
    """edges: 'ring' = scan-order jumps only; 'both' = plus jumps between adjacent lasers;
    'oriented' = both, with scan-order edges scored against vertical and cross-ring edges
    against horizontal image edges. Returns per frame ([(points, distance map), ...], w, h).
    max_range: keep only edge points closer than this (m); None = all.
    min_height: drop edge points less than this (m) above a RANSAC ground plane; None = off.
    spin: 0 = raw scan; +1 / -1 = motion-compensate assuming clockwise / counter-clockwise spin."""
    out = []
    for ip, vp in frame_paths(drive)[start::step]:
        img = read_image(ip)
        pts = read_velodyne(vp)
        if spin:
            ox = str(vp).replace("velodyne_points", "oxts").replace(".bin", ".txt")
            vf, _, wz = read_oxts_motion(ox)
            pts = deskew(pts, vf, wz, spin=spin)
        ring = depth_edge_mask(pts)
        cross = cross_ring_edge_mask(pts) if edges in ("both", "oriented") else np.zeros(len(pts), bool)
        keep = pts[:, 0] > 0.5
        if min_height is not None:
            keep &= height_above(pts, fit_ground_plane(pts)) > min_height
        if max_range is not None:
            keep &= np.linalg.norm(pts[:, :3], axis=1) < max_range
        h, w = img.shape[:2]
        if edges == "oriented":
            dv, dh = oriented_distance_maps(img)
            out.append(([(pts[ring & keep], dv), (pts[cross & keep], dh)], w, h))
        else:
            out.append(([(pts[(ring | cross) & keep], edge_distance_map(img))], w, h))
    return out


def frame_score(pairs, P, R0, T, w, h):
    """Mean distance (px) to the matching image edges over all projected edge points of one frame."""
    vals = []
    for p, d in pairs:
        uv = project(p, P, R0, T, w, h)[0].astype(int)
        vals.append(d[uv[:, 1], uv[:, 0]])
    v = np.concatenate(vals)
    return float(v.mean()) if len(v) else float("nan")


def mean_score(frames, P, R0, T):
    return float(np.mean([frame_score(pairs, P, R0, T, w, h) for pairs, w, h in frames]))


def search(frames, P, R0, Tbad):
    S = np.array([[mean_score(frames, P, R0, perturb(perturb(Tbad, "y", y), "x", x)) for x in GRID] for y in GRID])
    # a correction that leaves a frame with no edge point in the image scores NaN: skip it
    i, j = np.unravel_index(np.nanargmin(S), S.shape)
    return GRID[i], GRID[j]


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--step", type=int, default=10)
    ap.add_argument("--edges", choices=["ring", "both", "oriented"], default="ring")
    ap.add_argument("--out", default="runs/recover_calib.json")
    a = ap.parse_args()
    P, R0, Tr = load_calib(a.calib)
    frames = load(a.drive, a.step, 0, a.edges)
    c0y, c0x = search(frames, P, R0, Tr)   # where the score optimum sits for KITTI's own calib
    rows = []
    for yaw, pitch in INJECT:
        Tbad = perturb(perturb(Tr, "y", yaw), "x", pitch)
        cy, cx = search(frames, P, R0, Tbad)
        # correction composes approximately; residual = injected + correction (small-angle)
        rows.append({"inject_yaw_deg": yaw, "inject_pitch_deg": pitch,
                     "found_yaw_deg": float(-cy), "found_pitch_deg": float(-cx),
                     "residual_yaw_deg": round(float(yaw + cy), 2), "residual_pitch_deg": round(float(pitch + cx), 2)})
        rows[-1]["residual_vs_kitti_optimum_yaw_deg"] = round(float(yaw + cy - c0y), 2)
        rows[-1]["residual_vs_kitti_optimum_pitch_deg"] = round(float(pitch + cx - c0x), 2)
        print(rows[-1], flush=True)
    res = {"drive": Path(a.drive).name, "n_frames": len(frames), "frame_step": a.step, "edges": a.edges,
           "grid_deg": [float(GRID[0]), float(GRID[-1]), 0.1],
           "kitti_calib_offset_found": {"yaw_deg": float(c0y), "pitch_deg": float(c0x)}, "results": rows}
    print(res["kitti_calib_offset_found"])
    Path(a.out).write_text(json.dumps(res, indent=1) + "\n")
