"""scripts/time_check.py and the README paragraph on the deskew inputs."""
import json
from pathlib import Path

import numpy as np

from clp.deskew import deskew
from scripts import time_check as T

ROOT = Path(__file__).resolve().parents[1]


def test_move_on_brings_points_closer_and_undoes_deskew():
    assert np.allclose(T.move_on(np.array([[10.0, 5.0, 0.0]]), 10.0, 0.0, 0.1), [[9.0, 5.0, 0.0]])
    p = np.array([[0.0, 10.0, 1.0]])                                # azimuth 90 deg: measured a quarter sweep before t = 0
    assert np.allclose(T.move_on(deskew(p, 7.0, 0.3), 7.0, 0.3, -0.1035 / 4), p)


def test_curve_finds_the_time_of_a_made_up_image():
    P = np.array([[700.0, 0, 200, 0], [0, 700, 200, 0], [0, 0, 1, 0]])
    cam = np.array([[0.0, -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1]])
    p = np.random.default_rng(0).uniform([8, -1.5, -1.5], [12, 1.5, 1.5], (200, 3))
    q = np.c_[T.move_on(p, 10.0, 0.3, 0.02), np.ones(200)] @ (P @ cam).T
    uv, taus = q[:, :2] / q[:, 2:], np.arange(-40, 61, 10) / 1000
    v, u = np.mgrid[:400, :400]
    dist = np.min([np.hypot(u - a, v - b) for a, b in uv], axis=0)
    assert taus[T.curve(p, 10.0, 0.3, taus, dist, P, np.eye(4), cam).argmin()] == 0.02


def test_rule_and_readme_match_the_run():
    j, text = json.loads((ROOT / "runs/time_check.json").read_text()), (ROOT / "README.md").read_text()
    r, a = {d["drive"][17:21]: d for d in j["drives"]}, j["all"]
    assert abs(j["control_mean_difference_ms"] - 103) <= 20 and a["ci95"][0] > 0 and a["drives_scan_stamp_better"] >= 4
    assert f"{a['stamp_minus_scan_px']:.2f} px further from the image edges ({a['ci95'][0]:.2f} to {a['ci95'][1]:.2f}), and it is worse on {a['drives_scan_stamp_better']} of 5" in text
    assert f"It is {j['control_mean_difference_ms']:.0f} ms on average" in text
    assert f"0 ms for both, and {r['0005']['best_next_image_ms']:.0f} and {r['0046']['best_next_image_ms']:.0f} ms with the next image" in text
    assert r["0005"]["best_ms"] == r["0046"]["best_ms"] == 0
    assert all(r[k]["best_next_image_ms"] == 60 for k in ("0001", "0002", "0013"))


def test_new_inputs_move_the_deskew_rows_by_at_most_3_hundredths():
    k = ("yaw_mean", "yaw_std", "pitch_mean", "pitch_std")
    moved = []
    for old in (ROOT / "runs/before_deskew_inputs").glob("deskew_*.json"):
        a, b = (json.loads(f.read_text())["drives"][0] for f in (old, ROOT / "runs" / old.name))
        moved += [abs(a[i] - b[i]) for i in k]
    assert len(moved) == 16 and max(moved) < 0.035 and "by at most 0.03 deg" in (ROOT / "README.md").read_text()
