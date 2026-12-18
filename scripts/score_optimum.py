"""Where does the edge-score optimum sit relative to KITTI's calibration?

For each drive, split the frames into `--step` disjoint subsets (frames start, start+step, ...)
and grid-search the yaw x pitch correction that minimises the mean edge score on each.
A stable offset across subsets and drives (all 2011_09_26 drives share one calibration)
points at the calibration; an offset that moves with the scene points at the score.
Writes runs/score_optimum.json.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.kitti import load_calib
from recover_calib import GRID, load, search

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--calib", required=True)
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--step", type=int, default=10)
    ap.add_argument("--edges", choices=["ring", "both", "oriented"], default="ring")
    ap.add_argument("--max-range", type=float, default=None)
    ap.add_argument("--spin", type=int, choices=[-1, 0, 1], default=0, help="deskew: 0 off, 1 clockwise, -1 control")
    ap.add_argument("--min-height", type=float, default=None, help="drop edge points below this height (m) above a RANSAC ground plane")
    ap.add_argument("--out", default="runs/score_optimum.json")
    a = ap.parse_args()
    P, R0, Tr = load_calib(a.calib)
    drives = []
    for d in a.drives:
        subs = []
        for start in range(a.step):
            frames = load(d, a.step, start, a.edges, a.max_range, a.spin, a.min_height)
            cy, cx = search(frames, P, R0, Tr)
            subs.append({"start": start, "n_frames": len(frames), "yaw_deg": float(cy), "pitch_deg": float(cx)})
            print(Path(d).name, subs[-1], flush=True)
        y = np.array([s["yaw_deg"] for s in subs])
        p = np.array([s["pitch_deg"] for s in subs])
        drives.append({"drive": Path(d).name, "subsets": subs,
                       "yaw_mean": round(float(y.mean()), 3), "yaw_std": round(float(y.std()), 3),
                       "pitch_mean": round(float(p.mean()), 3), "pitch_std": round(float(p.std()), 3)})
        print({k: v for k, v in drives[-1].items() if k != "subsets"}, flush=True)
    Path(a.out).write_text(json.dumps({"grid_deg": [float(GRID[0]), float(GRID[-1]), 0.1],
                                       "frame_step": a.step, "edges": a.edges, "max_range_m": a.max_range, "deskew_spin": a.spin, "min_height_m": a.min_height, "drives": drives}, indent=1) + "\n")
