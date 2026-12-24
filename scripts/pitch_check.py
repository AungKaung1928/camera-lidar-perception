"""Why does the edge check miss -1 deg of pitch, and does a capped distance repair it?

    pitch_check.py diagnose --drives .../0005_sync ...          -> runs/pitch_diagnose.json  (today's score on the first drive, candidate on all)
    pitch_check.py tune --drives .../0005_sync                  -> runs/pitch_tune.json      (chooses edges and cap)
    pitch_check.py decide --drives ... --edges both --cap 3     -> runs/pitch_decide.json    (today against the choice)
Second candidate (docs/PITCH_PLAN_2.md), distance minus its local mean, files with the tag "_local":
    pitch_check.py tune --drives .../0005_sync --wins 13 25 38 --tag _local
    pitch_check.py decide --drives ... --edges E --cap C --win W --tag _local
Third candidate (docs/PITCH_PLAN_3.md), one decision from the last N frames, files with the tag "_window":
    pitch_check.py tune --drives .../0005_sync --windows 5 10 20 --tag _window
    pitch_check.py decide --drives ... --fresh ... --edges E [--cap C --win W] --window N --how mean|vote --tag _window

Rates are shares of frames, with the rule of calib_sensitivity.py: an error is flagged when its score is above the score
of the true calibration. That rule cannot raise an alarm at 0 deg by construction, so the false alarm reported here is
the same comparison read the other way: some 1 deg neighbour scores no worse than the true calibration.
docs/PITCH_PLAN.md holds the decision rule.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from clp.deskew import read_oxts_motion
from clp.edges import cross_ring_edge_mask, depth_edge_mask, edge_distance_map, edge_score, local_contrast
from clp.ground import fit_ground_plane, height_above
from clp.kitti import frame_paths, load_calib, read_image, read_velodyne
from clp.project import perturb, project

ERRORS = [("yaw", "y", 1.0), ("yaw", "y", -1.0), ("pitch", "x", 1.0), ("pitch", "x", -1.0), ("roll", "z", 1.0), ("roll", "z", -1.0)]
NAMES = [f"{n} {d:+.0f}" for n, _, d in ERRORS]
CAPS = [2, 3, 5, 8, 12, 20, None]
PITCH = [-2.0, -1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5, 2.0]
HEIGHTS = [("below 0.3 m", -np.inf, 0.3), ("0.3-1.5 m", 0.3, 1.5), ("above 1.5 m", 1.5, np.inf)]
TODAY = ("ring", None, None)   # (edges, cap, half window of the local mean)
LOCAL_CAP = 12                 # px: about the shift of a 1 deg error (12.6 px); a point farther away has no match at that scale
LOCAL = ("both", LOCAL_CAP, 13)  # the second candidate, as chosen in docs/PITCH_PLAN_2.md
BLOCK, DRAWS = 10, 2000        # 10 frames = 1 s; neighbouring frames are not independent


def frame(ip, vp, edges):
    img, pts = read_image(ip), read_velodyne(vp)
    m = depth_edge_mask(pts)
    if edges == "both":
        m = m | cross_ring_edge_mask(pts)
    m &= pts[:, 0] > 0.5
    return pts, m, edge_distance_map(img), img.shape[1], img.shape[0]


def scores(drive, calib, settings):
    """{(edges, cap, win): array (frames, 7)}: true calibration first, then ERRORS. win = half window (px) of
    the local mean that is subtracted from the distance map, None = plain distance."""
    P, R0, Tr = calib
    out = {s: [] for s in settings}
    for ip, vp in frame_paths(drive):
        for edges in sorted({s[0] for s in settings}):
            pts, m, dmap, w, h = frame(ip, vp, edges)
            uvs = [project(pts[m], P, R0, perturb(Tr, ax, d), w, h)[0] for _, ax, d in [("", "x", 0.0)] + ERRORS]
            for e, cap, win in settings:
                if e == edges:
                    dm, c = (dmap, cap) if win is None else (local_contrast(dmap, win, cap), None)
                    out[e, cap, win].append([edge_score(uv, dm, c) for uv in uvs])
    return {k: np.array(v) for k, v in out.items()}


def rates(s):
    """Flag share per error, and the false-alarm share at the true calibration."""
    worse = s[:, 1:] > s[:, :1]
    return worse.mean(0), float((~worse).any(1).mean())


def summary(s):
    r, fa = rates(s)
    return {"flagged": {n: round(float(v), 4) for n, v in zip(NAMES, r)}, "false_alarm_at_0": round(fa, 4)}


def windowed(s, n, how):
    """One decision from n frames in a row: rows = windows (frames - n + 1), same columns as s, so rates() reads it.

    mean: the scores are averaged over the window, then compared as before.
    vote: an error is flagged when more than half of the frames of the window flag it (true calibration = 0.5,
    error = share of flagging frames)."""
    if how == "mean":
        return np.lib.stride_tricks.sliding_window_view(s, n, axis=0).mean(-1)
    share = np.lib.stride_tricks.sliding_window_view((s[:, 1:] > s[:, :1]).astype(float), n, axis=0).mean(-1)
    return np.hstack([np.full((len(share), 1), 0.5), share])


def confirm(old, new):
    """docs/PITCH_PLAN_3.md, the fresh drive on its own: point values, no interval."""
    (ro, fo), (rn, fn) = rates(old), rates(new)
    k = NAMES.index("pitch -1")
    c = {"pitch -1 not lower": rn[k] >= ro[k],
         "no other direction falls by more than 5 points": all(rn[i] >= ro[i] - 0.05 for i in range(6) if i != k),
         "false alarm not higher": fn <= fo}
    return {**{a: bool(b) for a, b in c.items()}, "passes": bool(all(c.values()))}


def speed(drive):
    """Mean speed (m/s) from OXTS, as scripts/drive_stats.py."""
    v = [read_oxts_motion(str(vp).replace("velodyne_points", "oxts").replace(".bin", ".txt"))[:2] for _, vp in frame_paths(drive)]
    return round(float(np.mean(np.hypot(*np.array(v).T))), 3)


def blocks(n, block=BLOCK):
    return [np.arange(i, min(i + block, n)) for i in range(0, n, block)]


def paired(old, new, seed=0, block=BLOCK):
    """Difference new - old of the mean rate over drives, 95 % interval over redraws of 1 s blocks inside each drive."""
    stat = lambda S: np.mean([np.r_[rates(s)[0], rates(s)[1]] for s in S], 0)
    rng = np.random.default_rng(seed)
    draws = []
    for _ in range(DRAWS):
        idx = []
        for s in old:
            b = blocks(len(s), block)
            idx.append(np.concatenate([b[i] for i in rng.integers(len(b), size=len(b))]))
        draws.append(stat([s[i] for s, i in zip(new, idx)]) - stat([s[i] for s, i in zip(old, idx)]))
    lo, hi = np.percentile(draws, [2.5, 97.5], axis=0)
    o, n = stat(old), stat(new)
    return {k: {"today": round(float(o[i]), 4), "new": round(float(n[i]), 4), "diff": round(float(n[i] - o[i]), 4),
                "ci95": [round(float(lo[i]), 4), round(float(hi[i]), 4)]} for i, k in enumerate(NAMES + ["false_alarm_at_0"])}


def verdict(p, drives, old, new):
    """docs/PITCH_PLAN.md: all three conditions."""
    up = sum(rates(n)[0][3] > rates(o)[0][3] for o, n in zip(old, new))
    c = {"pitch -1 rises": p["pitch -1"]["ci95"][0] > 0 and up > len(drives) / 2,
         "no other direction falls": all(p[k]["ci95"][1] >= 0 and p[k]["diff"] >= -0.05 for k in NAMES if k != "pitch -1"),
         "false alarm does not rise": p["false_alarm_at_0"]["diff"] <= 0}
    return {**{k: bool(v) for k, v in c.items()}, "drives_with_pitch_-1_up": int(up), "passes": bool(all(c.values()))}


def diagnose(drive, calib, edges="ring", cap=None):
    P, R0, Tr = calib
    raw, fixed, far, group = [], [], [], []
    z = PITCH.index(0.0)
    for ip, vp in frame_paths(drive):
        pts, m, dmap, w, h = frame(ip, vp, edges)
        hgt = height_above(pts, fit_ground_plane(pts))[m]
        d = np.full((len(PITCH), m.sum()), np.nan)
        for i, a in enumerate(PITCH):
            uv, _, k = project(pts[m], P, R0, perturb(Tr, "x", a), w, h)
            q = uv.astype(int)
            d[i, k] = dmap[q[:, 1], q[:, 0]] if cap is None else np.minimum(dmap[q[:, 1], q[:, 0]], cap)
        always = ~np.isnan(d).any(0)                       # points that stay in the image at every pitch: no crop effect
        raw.append(np.nanmean(d, 1))
        fixed.append(d[:, always].mean(1))
        t = d[z][~np.isnan(d[z])]
        far.append([(t > 10).mean(), t[t > 10].sum() / t.sum()])
        g = [always & (hgt >= lo) & (hgt < hi) for _, lo, hi in HEIGHTS]
        group.append([[x.sum(), *(d[:, x].sum(1))] for x in g])
    raw, fixed, far, group = map(np.array, (raw, fixed, far, group))
    tot = group.sum(0)
    lst = lambda a: [round(float(x), 3) for x in a]
    return {"drive": Path(drive).name, "n_frames": len(raw), "edges": edges, "cap_px": cap, "pitch_deg": PITCH, "score_mean": lst(raw.mean(0)),
            "score_mean_fixed_points": lst(fixed.mean(0)), "frames_worse": lst((raw > raw[:, [z]]).mean(0)),
            "frames_worse_fixed_points": lst((fixed > fixed[:, [z]]).mean(0)),
            "points_over_10px": {"share_of_points": round(float(far[:, 0].mean()), 3), "share_of_score": round(float(far[:, 1].mean()), 3)},
            "score_change_by_height_above_ground": {n: {"share_of_points": round(float(tot[i, 0] / tot[:, 0].sum()), 3),
                                                        "px_per_point": lst((tot[i, 1:] - tot[i, 1 + z]) / tot[i, 0])}
                                                    for i, (n, _, _) in enumerate(HEIGHTS)}}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["diagnose", "tune", "decide"])
    ap.add_argument("--drives", nargs="+", required=True)
    ap.add_argument("--parked", nargs="*", default=[], help="decide: drives that are reported but do not decide")
    ap.add_argument("--calib", required=True)
    ap.add_argument("--edges", choices=["ring", "both"], default="ring")
    ap.add_argument("--cap", type=float)
    ap.add_argument("--win", type=int, help="decide: half window (px) of the local mean, see clp.edges.local_contrast")
    ap.add_argument("--wins", type=int, nargs="*", default=[], help="tune: half windows to try instead of the cap list")
    ap.add_argument("--windows", type=int, nargs="*", default=[], help="tune: window lengths (frames) to try, on today's score and on LOCAL")
    ap.add_argument("--window", type=int, help="decide: frames per decision")
    ap.add_argument("--how", choices=["mean", "vote"], default="mean")
    ap.add_argument("--fresh", nargs="*", default=[], help="decide --window: drives no earlier candidate was scored on; each must confirm")
    ap.add_argument("--tag", default="", help="suffix of the run file name")
    a = ap.parse_args()
    calib = load_calib(a.calib)
    if a.mode == "diagnose":
        res = {"today": diagnose(a.drives[0], calib), "candidate": [diagnose(d, calib, "both", 3) for d in a.drives]}
    elif a.mode == "tune" and a.windows:
        s = scores(a.drives[0], calib, [TODAY, LOCAL])
        row = lambda b, v: {"edges": b[0], "cap_px": b[1], "win_px": b[2], **summary(v)}
        res = {"drive": Path(a.drives[0]).name, "n_frames": len(s[TODAY]), "single_frame": [row(b, s[b]) for b in (TODAY, LOCAL)],
               "rows": [{"window_frames": n, "how": how, **row(b, windowed(s[b], n, how))}
                        for b in (TODAY, LOCAL) for how in ("mean", "vote") for n in a.windows]}
    elif a.mode == "tune":
        grid = ([(e, c, w) for e in ("ring", "both") for c in (None, LOCAL_CAP) for w in a.wins] + [TODAY] if a.wins
                else [(e, c, None) for e in ("ring", "both") for c in CAPS])
        s = scores(a.drives[0], calib, grid)
        res = {"drive": Path(a.drives[0]).name, "n_frames": len(next(iter(s.values()))),
               "rows": [{"edges": e, "cap_px": c, **({"win_px": w} if a.wins else {}), **summary(v)} for (e, c, w), v in s.items()]}
    elif a.window:
        base, n, every = (a.edges, a.cap, a.win), a.window, a.drives + a.fresh + a.parked
        raw = [scores(d, calib, [TODAY, LOCAL] if base in (TODAY, LOCAL) else [TODAY, LOCAL, base]) for d in every]
        old = [s[TODAY][n - 1:] for s in raw]                 # today's check in the frames in which the window has an answer
        new = [windowed(s[base], n, a.how) for s in raw]
        n_dec = len(a.drives)
        role = lambda d: "decides" if d in a.drives else "fresh" if d in a.fresh else "parked"
        p = paired(old[:n_dec], new[:n_dec], block=max(BLOCK, n))
        mean = lambda S: {k: round(float(np.mean([summary(s)["flagged"][k] if k in NAMES else summary(s)[k] for s in S])), 4)
                          for k in NAMES + ["false_alarm_at_0"]}
        v = verdict(p, a.drives, old[:n_dec], new[:n_dec])
        fresh = {Path(d).name: confirm(o, w) for d, o, w in zip(every, old, new) if d in a.fresh}
        res = {"today": {"edges": "ring", "cap_px": None, "frames": "single"},
               "new": {"edges": base[0], "cap_px": base[1], "win_px": base[2], "window_frames": n, "how": a.how},
               "block_frames": max(BLOCK, n),
               "drives": {Path(d).name: {"n_frames": len(s[TODAY]), "n_decisions": len(o), "role": role(d), "speed_mean_mps": speed(d),
                                         "today": summary(o), "new": summary(w)} for d, s, o, w in zip(every, raw, old, new)},
               "mean_over_deciding_drives": p, "verdict": v, "fresh": fresh,
               "passes": bool(v["passes"] and fresh and all(f["passes"] for f in fresh.values())),
               "not_deciding_other_settings": [
                   {"edges": b[0], "cap_px": b[1], "win_px": b[2], "window_frames": m, "how": how,
                    "mean_over_deciding_drives": mean([s[b] if m == 1 else windowed(s[b], m, how) for s in raw[:n_dec]]),
                    **{f"fresh_{Path(d).name.split('_')[4]}": summary(s[b] if m == 1 else windowed(s[b], m, how))
                       for d, s in zip(every, raw) if d in a.fresh}}
                   for b in (TODAY, LOCAL) for how in ("mean", "vote") for m in (1, 5, 10, 20, 30) if not (m == 1 and how == "vote")]}
    else:
        both = [scores(d, calib, [TODAY, (a.edges, a.cap, a.win)]) for d in a.drives + a.parked]
        old, new = ([s[k] for s in both] for k in (TODAY, (a.edges, a.cap, a.win)))
        n_dec = len(a.drives)
        p = paired(old[:n_dec], new[:n_dec])
        res = {"today": {"edges": "ring", "cap_px": None}, "new": {"edges": a.edges, "cap_px": a.cap, **({"win_px": a.win} if a.win else {})},
               "block_frames": BLOCK,
               "drives": {Path(d).name: {"n_frames": len(o), "decides": d in a.drives, "today": summary(o), "new": summary(n)}
                          for d, o, n in zip(a.drives + a.parked, old, new)},
               "mean_over_deciding_drives": p, "verdict": verdict(p, a.drives, old[:n_dec], new[:n_dec])}
    Path(f"runs/pitch_{a.mode}{a.tag}.json").write_text(json.dumps(res, indent=1) + "\n")
    print(json.dumps(res, indent=1))
