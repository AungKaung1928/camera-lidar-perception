"""Object-level effect of extrinsic error, using KITTI tracklet 3D boxes.

Per labelled object and frame: the 2D box = true-calibration projection of its 3D box
corners (stand-in for a perfect camera detector). Under each injected error (both signs):
  hit   = share of the object's own LiDAR points that still project inside that 2D box
  depth = |median depth of all LiDAR points projected inside the 2D box - median true depth
          of the object's points| (camera box + LiDAR depth fusion)
Writes runs/box_fusion.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.kitti import frame_paths, load_calib, read_image, read_velodyne
from clp.project import perturb, project
from clp.tracklets import boxes_at, corners, in_box, read_tracklets

CFGS = [("none", "x", 0, 0)]
for _s in (1, -1):
    CFGS += [("rot", a, _s * d, 0) for a in "yxz" for d in (0.5, 1.0, 2.0)] \
          + [("trans", a, 0, _s * t) for a in "xyz" for t in (0.05, 0.10, 0.20)]
NAMES = {"x": "pitch", "y": "yaw", "z": "roll"}
MIN_PTS = 20


def run(drive, calib):
    P, R0, Tr = load_calib(calib)
    tr = read_tracklets(Path(drive) / "tracklet_labels.xml")
    pairs = frame_paths(drive)
    h, w = read_image(pairs[0][0]).shape[:2]
    recs = {c: [] for c in range(len(CFGS))}
    for f, (_, vp) in enumerate(pairs):
        pts = read_velodyne(vp)
        pts = pts[pts[:, 0] > 0.5]
        for obj, (typ, bh, bw, bl, tx, ty, tz, rz) in ((i, x) for i, t in enumerate(tr) for x in boxes_at([t], f)):
            inside = in_box(pts, bh, bw, bl, tx, ty, tz, rz)
            cn = np.c_[corners(bh, bw, bl, tx, ty, tz, rz), np.zeros(8)]
            uvc, _, kc = project(cn, P, R0, Tr, 1e9, 1e9)
            if inside.sum() < MIN_PTS or not kc.all():
                continue
            u0, v0 = np.clip(uvc.min(0), 0, [w - 1, h - 1])
            u1, v1 = np.clip(uvc.max(0), 0, [w - 1, h - 1])
            if (u1 - u0) * (v1 - v0) < 100:
                continue
            _, zt, kt = project(pts[inside], P, R0, Tr, w, h)
            if kt.sum() < MIN_PTS:
                continue
            z_true = np.median(zt)
            for c, (_, ax, rd, tm) in enumerate(CFGS):
                Tp = perturb(Tr, ax, rd, tm)
                uv, z, k = project(pts, P, R0, Tp, w, h)
                inb = (uv[:, 0] >= u0) & (uv[:, 0] <= u1) & (uv[:, 1] >= v0) & (uv[:, 1] <= v1)
                own = inside[k]
                hit = (inb & own).sum() / max(own.sum(), 1)
                derr = abs(np.median(z[inb]) - z_true) if inb.any() else np.nan
                recs[c].append((typ, z_true, hit, derr, obj))
    rows = []
    for c, (kind, ax, rd, tm) in enumerate(CFGS):
        r = recs[c]
        for lo, hi in ((0, 20), (20, 1e9)):
            sel = [x for x in r if lo <= x[1] < hi]
            hit = np.array([x[2] for x in sel])
            de = np.array([x[3] for x in sel])
            rows.append({"kind": kind, "name": {"rot": NAMES[ax], "trans": f"t{ax}"}.get(kind, "none"),
                         "rot_deg": rd, "trans_m": tm, "range_m": [lo, hi], "n": len(sel),
                         "hit_mean": round(float(hit.mean()), 4),
                         "hit_p10": round(float(np.percentile(hit, 10)), 4),
                         "depth_err_median_m": round(float(np.nanmedian(de)), 3),
                         "depth_err_p90_m": round(float(np.nanpercentile(de, 90)), 3)})
    types = sorted({x[0] for x in recs[0]})
    return {"drive": Path(drive).name, "n_instances": len(recs[0]),
            "n_objects": len({x[4] for x in recs[0]}), "n_tracklets_in_file": len(tr),
            "instances_by_type": {t: sum(x[0] == t for x in recs[0]) for t in types},
            "min_lidar_points": MIN_PTS, "results": rows}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--drive", required=True)
    ap.add_argument("--calib", required=True)
    ap.add_argument("--out", default="runs/box_fusion.json")
    a = ap.parse_args()
    res = run(a.drive, a.calib)
    Path(a.out).write_text(json.dumps(res, indent=1) + "\n")
    print(res["n_instances"], res["instances_by_type"])
    for r in res["results"]:
        print(f'{r["name"]:6s} {r["rot_deg"]:<4} {r["trans_m"]:<5} {r["range_m"]} n={r["n"]} hit={r["hit_mean"]:.3f} '
              f'p10={r["hit_p10"]:.3f} dz_med={r["depth_err_median_m"]} dz_p90={r["depth_err_p90_m"]}')
