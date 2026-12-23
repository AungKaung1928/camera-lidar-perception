"""Scene statistics quoted in the README: mean speed per drive (OXTS) and how many near LiDAR
edge points land in the image. Writes runs/drive_stats.json."""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.deskew import read_oxts_motion
from clp.kitti import frame_paths, load_calib
from clp.project import project
from recover_calib import load

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True)
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--max-range", type=float, default=15.0)
    ap.add_argument("--out", default="runs/drive_stats.json")
    a = ap.parse_args()
    P, R0, Tr = load_calib(a.calib)
    out = {}
    for d in a.drives:
        speed = []
        for _, vp in frame_paths(d):
            vf, vl, _ = read_oxts_motion(str(vp).replace("velodyne_points", "oxts").replace(".bin", ".txt"))
            speed.append(np.hypot(vf, vl))
        # same edge points as score_optimum.py --edges both --max-range 15, counted inside the image
        n = np.array([sum(int(project(p, P, R0, Tr, w, h)[2].sum()) for p, _ in pairs)
                      for pairs, w, h in load(d, 1, 0, "both", a.max_range)])
        out[Path(d).name] = {"n_frames": len(speed), "speed_mean_mps": round(float(np.mean(speed)), 3),
                             "near_edge_points_in_image_mean": round(float(n.mean()), 1),
                             "near_edge_points_in_image_mean_every_10th_frame": round(float(n[::10].mean()), 1)}
        print(Path(d).name, out[Path(d).name], flush=True)
    Path(a.out).write_text(json.dumps({"speed": "mean of hypot(vf, vl) over all OXTS frames", "edges": "both",
                                       "max_range_m": a.max_range, "drives": out}, indent=1) + "\n")
