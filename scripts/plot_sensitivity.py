"""runs/calib_sensitivity.json -> docs/calib_sensitivity.png"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

src = sys.argv[1] if len(sys.argv) > 1 else "runs/calib_sensitivity.json"
dst = sys.argv[2] if len(sys.argv) > 2 else "docs/calib_sensitivity.png"
res = json.load(open(src))
rows = res["results"]
none = next(r for r in rows if r["kind"] == "none")
fig, ax = plt.subplots(2, 2, figsize=(10, 7))
for col, (kind, key, unit, scale) in enumerate([("rot", "rot_deg", "deg", 1), ("trans", "trans_m", "cm", 100)]):
    for name in sorted({r["name"] for r in rows if r["kind"] == kind}):
        rs = sorted([none] + [r for r in rows if r["name"] == name], key=lambda r: r[key])
        x = [r[key] * scale for r in rs]
        ax[0, col].plot(x, [r["disp_px_mean_by_depth"][2] for r in rs], "o-", label=name)
        ax[1, col].errorbar(x, [r["edge_rise_pct_mean"] for r in rs], fmt="o-", label=name)
    ax[0, col].set(title=f"{kind} error: pixel shift of points at 20-40 m", xlabel=f"error ({unit})", ylabel="mean shift (px)")
    ax[1, col].set(title=f"{kind} error: label-free edge score rise", xlabel=f"error ({unit})", ylabel="edge score vs true calib (%)")
    for a in ax[:, col]:
        a.grid(alpha=0.3)
        a.legend()
fig.suptitle(f'KITTI {res["drive"]}, {res["n_frames"]} frames, camera 2')
fig.tight_layout()
fig.savefig(dst, dpi=110)
print(dst)
