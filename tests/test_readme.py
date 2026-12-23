"""README result table must match runs/calib_sensitivity.json."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_readme_table_matches_json():
    res = json.loads((ROOT / "runs/calib_sensitivity.json").read_text())["results"]
    rows = re.findall(r"^\| (\w+) \| ([\d.]+) (deg|cm) \| ([\d.]+) \| ([\d.]+) \| ([+-][\d.]+) \| (\d+) \|$",
                      (ROOT / "README.md").read_text(), re.M)
    assert len(rows) == 6
    for name, size, unit, near, far, edge, worse in rows:
        d, t = (float(size), 0.0) if unit == "deg" else (0.0, float(size) / 100)
        r = next(x for x in res if x["name"] == name and x["rot_deg"] == d and abs(x["trans_m"] - t) < 1e-9)
        assert f'{r["disp_px_mean_by_depth"][0]:.1f}' == near
        assert f'{r["disp_px_mean_by_depth"][2]:.1f}' == far
        assert f'{r["edge_rise_pct_mean"]:+.1f}' == edge
        assert f'{r["frac_frames_score_worse"] * 100:.0f}' == worse


def test_readme_box_table_matches_json():
    res = json.loads((ROOT / "runs/box_fusion.json").read_text())
    text = (ROOT / "README.md").read_text()
    rows = re.findall(r"^\| (\w+) \| ([\d.]+) (deg|cm) \| (0\.\d{3}) \| (0\.\d{3}) \|$", text, re.M)
    assert len(rows) == 5
    for name, size, unit, near, far in rows:
        d, t = (float(size), 0.0) if unit == "deg" else (0.0, float(size) / 100)
        got = [f'{r["hit_mean"]:.3f}' for r in res["results"]
               if r["name"] == name and r["rot_deg"] == d and abs(r["trans_m"] - t) < 1e-9]
        assert got == [near, far]
    assert f'{res["n_instances"]} object-frames' in text
    none_far = next(r for r in res["results"] if r["kind"] == "none" and r["range_m"][0] == 20)
    pitch_far = next(r for r in res["results"] if r["name"] == "pitch" and r["rot_deg"] == 1.0 and r["range_m"][0] == 20)
    assert f'{none_far["depth_err_median_m"]:.2f} m off' in text and f'{pitch_far["depth_err_median_m"]:.2f} m off' in text


def test_readme_recovery_table_matches_json():
    res = json.loads((ROOT / "runs/recover_calib.json").read_text())["results"]
    both = json.loads((ROOT / "runs/recover_calib_both.json").read_text())["results"]
    rows = re.findall(r"^\| (-?[\d.]+), (-?[\d.]+) \| (-?[\d.]+) \| (-?[\d.]+) \| (-?[\d.]+) \|$",
                      (ROOT / "README.md").read_text(), re.M)
    assert len(rows) == len(res) == len(both) == 4
    for (iy, ip, ry, rp, rpb), r, rb in zip(rows, res, both):
        assert (float(iy), float(ip)) == (r["inject_yaw_deg"], r["inject_pitch_deg"]) == (rb["inject_yaw_deg"], rb["inject_pitch_deg"])
        assert (float(ry), float(rp), float(rpb)) == (r["residual_yaw_deg"], r["residual_pitch_deg"], rb["residual_pitch_deg"])
        assert rb["residual_yaw_deg"] == r["residual_yaw_deg"]


def _check_optimum_table(json_name, label):
    res = {re.search(r"drive_(\d{4})", d["drive"]).group(1): d
           for d in json.loads((ROOT / "runs" / json_name).read_text())["drives"]}
    text = (ROOT / "README.md").read_text()
    head = f"| {label} | speed (m/s) |"
    block = text[text.index(head):].split("\n\n")[0]
    rows = re.findall(r"^\| (\d{4}) \| [\d.]+ \| (-?[\d.]+) \+- ([\d.]+) \| (-?[\d.]+) \+- ([\d.]+) \|$", block, re.M)
    assert sorted(r[0] for r in rows) == sorted(res)
    for d, ym, ys, pm, ps in rows:
        r = res[d]
        assert [f'{r[k]:.2f}' for k in ("yaw_mean", "yaw_std", "pitch_mean", "pitch_std")] == [ym, ys, pm, ps]


def test_readme_optimum_tables_match_json():
    _check_optimum_table("score_optimum.json", "drive")
    _check_optimum_table("score_optimum_both.json", "drive (both)")
    _check_optimum_table("score_optimum_both_near15.json", "drive (both, < 15 m)")
    _check_optimum_table("score_optimum_oriented.json", "drive (oriented)")


def test_readme_deskew_table_matches_json():
    text = (ROOT / "README.md").read_text()
    names = {"all ranges, clockwise": "deskew_0002_both_spin1", "all ranges, wrong spin": "deskew_0002_both_spin-1",
             "< 15 m, clockwise": "deskew_0002_both_near15_spin1", "< 15 m, wrong spin": "deskew_0002_both_near15_spin-1"}
    for label, f in names.items():
        d = json.loads((ROOT / "runs" / f"{f}.json").read_text())["drives"][0]
        row = f"| {label} | {d['yaw_mean']:.2f} +- {d['yaw_std']:.2f} | {d['pitch_mean']:.2f} +- {d['pitch_std']:.2f} |"
        assert row in text, row


def test_readme_heldout_table_matches_json():
    text = (ROOT / "README.md").read_text()
    for label, f in {"0001, both edge types (pre-registered)": "heldout_0001_both", "0001, scan-order edges only": "heldout_0001_ring",
                     "0017, both edge types (pre-registered, parked car)": "heldout_0017_both"}.items():
        d = json.loads((ROOT / "runs" / f"{f}.json").read_text())["drives"][0]
        row = f"| {label} | {d['yaw_mean']:.2f} +- {d['yaw_std']:.2f} | {d['pitch_mean']:.2f} +- {d['pitch_std']:.2f} |"
        assert row in text, row


def test_readme_ground_removal_numbers_match_json():
    text = (ROOT / "README.md").read_text()
    g = {re.search(r"drive_(\d{4})", d["drive"]).group(1): d
         for d in json.loads((ROOT / "runs/score_optimum_both_ground03.json").read_text())["drives"]}
    assert f'pitch on 0060 {g["0060"]["pitch_mean"]:.2f}, on 0001 {g["0001"]["pitch_mean"]:.2f}' in text
    assert f'yaw on 0002 {g["0002"]["yaw_mean"]:.2f} +- {g["0002"]["yaw_std"]:.2f}' in text


def test_readme_ground_share_matches_json():
    text = (ROOT / "README.md").read_text()
    g = json.loads((ROOT / "runs/ground_share.json").read_text())["drives"]
    got = ", ".join(f'{k[17:21]}: {v["share_mean"]:.2f}' for k, v in g.items())
    assert f"({got}; every 20th frame" in text


def test_readme_summary_rotation_range_matches_json():
    res = json.loads((ROOT / "runs/calib_sensitivity.json").read_text())["results"]
    d = [v for r in res if r["rot_deg"] == 1.0 and r["name"] in ("yaw", "pitch") for v in r["disp_px_mean_by_depth"]]
    assert f"moves projected LiDAR points {min(d):.1f}-{max(d):.1f} px at every depth" in (ROOT / "README.md").read_text()


def test_readme_heldout_0013_matches_json():
    d = json.loads((ROOT / "runs/heldout_0013_oriented.json").read_text())["drives"][0]
    row = f"| 0013 | {d['yaw_mean']:.2f} +- {d['yaw_std']:.2f} | {d['pitch_mean']:.2f} +- {d['pitch_std']:.2f} |"
    assert row in (ROOT / "README.md").read_text()


def test_readme_object_counts_match_json():
    res = json.loads((ROOT / "runs/box_fusion.json").read_text())
    text = (ROOT / "README.md").read_text()
    by_type = ", ".join(f"{n} {t.lower()}" for t, n in sorted(res["instances_by_type"].items(), key=lambda kv: -kv[1]))
    assert (f'{res["n_instances"]} object-frames from {res["n_objects"]} of the drive\'s '
            f'{res["n_tracklets_in_file"]} tracked objects: {by_type};') in text
    assert f'({res["n_objects"]} objects), so read them as {res["n_objects"]} objects, not {res["n_instances"]} samples' in text


def _drive_stats():
    return {re.search(r"drive_(\d{4})", k).group(1): v
            for k, v in json.loads((ROOT / "runs/drive_stats.json").read_text())["drives"].items()}


def test_readme_speeds_and_frame_counts_match_drive_stats():
    st = _drive_stats()
    text = (ROOT / "README.md").read_text()
    rows = re.findall(r"^\| (\d{4}) \| ([\d.]+) \| -?[\d.]+ \+- ", text, re.M)      # every table row with a speed column
    assert len(rows) == 14
    for d, speed in rows:
        assert f'{st[d]["speed_mean_mps"]:.1f}' == speed, d
    assert f'2011_09_26_0001 ({st["0001"]["n_frames"]} frames, {st["0001"]["speed_mean_mps"]:.1f} m/s' in text
    assert f'0013 ({st["0013"]["n_frames"]} frames, {st["0013"]["speed_mean_mps"]:.1f} m/s)' in text
    assert f'all {st["0005"]["n_frames"]} frames' in text
    manifest = (ROOT / "data/MANIFEST.md").read_text()
    n = [st[d]["n_frames"] for d in ("0002", "0060", "0001", "0017", "0013")]
    assert f'({n[0]}, {n[1]}, {n[2]}, {n[3]} and {n[4]} frames)' in manifest
    assert f'{st["0005"]["n_frames"]} image_02 frames' in manifest


def test_readme_near_edge_counts_match_drive_stats():
    st = _drive_stats()
    a, b = st["0002"], st["0060"]
    k10, k = "near_edge_points_in_image_mean_every_10th_frame", "near_edge_points_in_image_mean"
    want = f'{a[k10]:.0f} per frame vs {b[k10]:.0f} in 0060 on every 10th frame, {a[k]:.0f} vs {b[k]:.0f} over all frames'
    assert want in (ROOT / "README.md").read_text(), want
