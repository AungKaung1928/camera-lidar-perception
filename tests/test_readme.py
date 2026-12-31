"""README result table must match runs/calib_sensitivity.json."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_readme_table_matches_json():
    res = json.loads((ROOT / "runs/calib_sensitivity.json").read_text())["results"]
    rows = re.findall(r"^\| (\w+) \| ([+-]\d+) (deg|cm) \| ([\d.]+) \| ([\d.]+) \| ([+-][\d.]+) \| (\d+) \|$",
                      (ROOT / "README.md").read_text(), re.M)
    assert len(rows) == 12 == len({r[:2] for r in rows})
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
    rows = re.findall(r"^\| (\w+) \| ([+-]\d+) (deg|cm) \| (0\.\d{3}) \| (0\.\d{3}) \|$", text, re.M)
    assert len(rows) == 10 == len({r[:3] for r in rows})
    for name, size, unit, near, far in rows:
        d, t = (float(size), 0.0) if unit == "deg" else (0.0, float(size) / 100)
        got = [f'{r["hit_mean"]:.3f}' for r in res["results"]
               if r["name"] == name and r["rot_deg"] == d and abs(r["trans_m"] - t) < 1e-9]
        assert got == [near, far]
    assert f'{res["n_instances"]} object-frames' in text
    assert "+2 deg of yaw under 20 m, 0.822 before, " + next(r[3] for r in rows if r[:2] == ("yaw", "+2")) + " now" in text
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
    d = [v for r in res if abs(r["rot_deg"]) == 1.0 and r["name"] in ("yaw", "pitch") for v in r["disp_px_mean_by_depth"]]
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


def _row(res, name, size, far=None):
    d, t = (0.0, size) if name.startswith("t") else (size, 0.0)
    return next(r for r in res if r["name"] == name and r["rot_deg"] == d and abs(r["trans_m"] - t) < 1e-9
                and (far is None or (r["range_m"][0] == 20) == far))


def test_readme_signed_edge_score_text_matches_json():
    res = json.loads((ROOT / "runs/calib_sensitivity.json").read_text())["results"]
    text = (ROOT / "README.md").read_text()
    w = lambda name, size: f'{_row(res, name, size)["frac_frames_score_worse"] * 100:.0f} %'
    s = lambda size: f'{_row(res, "pitch", size)["edge_score_mean"]:.2f} px'
    for want in (
        f'worse in {w("yaw", 1)} of the frames of drive 0005 at +1 deg of yaw and in {w("yaw", -1)} at -1 deg',
        f'{w("pitch", 1)} at +1 deg, {w("pitch", -1)} at -1 deg, so a -1 deg pitch error',
        f'worse in {w("yaw", 1)} of frames at +1 deg and {w("yaw", -1)} at -1 deg',
        f'{w("tx", 0.1)} at +10 cm and {w("tx", -0.1)} at -10 cm',
        f'worse in {w("pitch", 1)} and {w("ty", -0.1)} of frames; points moved down',
        f'(-1 deg of pitch, +10 cm of ty) in {w("pitch", -1)} and {w("ty", 0.1)}.',
        f'worse in {w("yaw", -1)[:-2]} to {w("yaw", 1)} of frames, table at the top',
    ):
        assert want in text, want
    none = next(r for r in res if r["kind"] == "none")
    assert f'falls from {none["edge_score_mean"]:.2f} px at the true calibration to {s(-1)} at -1 deg' in text
    assert all(abs(_row(res, "roll", d)["edge_rise_pct_mean"]) < 5 for d in (1, -1))
    assert _row(res, "pitch", -1)["edge_score_mean"] < none["edge_score_mean"] < _row(res, "pitch", 1)["edge_score_mean"]
    offset = json.loads((ROOT / "runs/recover_calib.json").read_text())["kitti_calib_offset_found"]["pitch_deg"]
    assert offset == -1.0 and "1.0 deg off KITTI's on the negative side" in text
    ends = [r["residual_pitch_deg"] for r in json.loads((ROOT / "runs/recover_calib.json").read_text())["results"]]
    assert ends == [-1.0, -1.0, -1.0, -0.8] and "three of the four injections land 1.0 deg from KITTI's value" in text


def test_readme_signed_box_text_matches_json():
    res = json.loads((ROOT / "runs/box_fusion.json").read_text())["results"]
    text = (ROOT / "README.md").read_text()
    far = lambda name, size: _row(res, name, size, True)["hit_mean"] * 100
    dz = lambda size, is_far: _row(res, "pitch", size, is_far)["depth_err_median_m"]
    none_near = next(r for r in res if r["kind"] == "none" and r["range_m"][0] == 0)["depth_err_median_m"]
    assert f'{far("yaw", 1):.1f}' == f'{far("yaw", -1):.1f}' == "82.4"
    assert min(far(n, d) for n in ("yaw", "pitch", "roll") for d in (1, -1)) == far("pitch", -1)
    for want in (
        f'keep {far("yaw", 1):.1f} % of their LiDAR points inside their camera box (+2 deg: {far("yaw", 2):.1f} %, -2 deg: {far("yaw", -2):.1f} %)',
        f'pitch at -1 deg: {far("pitch", -1):.1f} %',
        f'{100 - far("yaw", 2):.0f} % (+2 deg) or {100 - far("yaw", -2):.0f} % (-2 deg)',
        f'at -1 deg of pitch it is {dz(-1, True):.2f} m for far objects, while for objects under 20 m it rises from {none_near:.2f} to {dz(-1, False):.2f} m',
    ):
        assert want in text, want


def test_readme_spin_table_and_verdict_match_json():
    text = (ROOT / "README.md").read_text()
    j = json.loads((ROOT / "runs/spin_check.json").read_text())
    r = {re.search(r"drive_(\d{4})", d["drive"]).group(1): d for d in j["drives"]}
    assert sorted(r) == sorted(["0002", "0001", "0013", "0046", "0005", "0060", "0017"])

    def cell(c):
        return f"{c['mean']:+.1f} ({c['ci95'][0]:+.1f} to {c['ci95'][1]:+.1f})"
    for k, d in r.items():
        m = d["residual_mm"]
        row = (f"| {k} | {abs(d['speed_mean_mps']):.1f} | {d['yaw_rate_mean_abs_radps']:.2f} | {m['+1.0']:.1f} | {m['+0.0']:.1f} | {m['-1.0']:.1f} "
               f"| {cell(d['cw_minus_none_mm'])} | {cell(d['cw_minus_ccw_mm'])} |")
        assert row in text, row
        assert len(d["frames"]) == 20
    # the rule of docs/SPIN_PLAN.md: clockwise lowest of the whole curve, both intervals below 0
    for k in ("0002", "0001", "0013", "0046"):
        d = r[k]
        assert d["best_factor"] == 1.0 and d["cw_minus_none_mm"]["ci95"][1] < 0 and d["cw_minus_ccw_mm"]["ci95"][1] < 0
    fast = [r[k]["residual_mm"]["+1.0"] for k in ("0002", "0001", "0013")]
    assert f"residual of {min(fast):.0f} to {max(fast):.0f} mm" in text


def test_readme_box_sign_text_matches_json():
    sign = json.loads((ROOT / "runs/box_sign.json").read_text())
    size = json.loads((ROOT / "runs/box_fusion.json").read_text())["results"]
    text = (ROOT / "README.md").read_text()
    keys = ("kind", "name", "rot_deg", "trans_m", "range_m", "n")
    assert [[r[k] for k in keys] for r in sign["results"]] == [[r[k] for k in keys] for r in size]
    row = lambda name, deg, is_far: next(r for r in sign["results"] if (r["name"], r["rot_deg"]) == (name, deg)
                                         and (r["range_m"][0] > 0) == is_far)
    true_far, true_near, up = row("none", 0, True), row("none", 0, False), row("pitch", 1, True)
    pct = lambda v: f"{v * 100:.0f} %"
    assert sign["foreign_beyond_m"] == 1.0
    assert up["n_too_short"] == up["n"] and up["n_too_long"] == 0
    for want in (
        f'on average {pct(true_far["foreign_nearer_mean"])} lie more than 1 m nearer than the object and {pct(true_far["foreign_farther_mean"])} more than 1 m farther',
        f'At +1 deg of pitch {pct(up["foreign_nearer_mean"])} lie nearer',
        f'too short in all {up["n_too_short"]} far object-frames ({up["n_objects"]} objects)',
        f'{pct(true_near["foreign_farther_mean"])} lie farther and the depth is too long in {true_near["n_too_long"]} of {true_near["n"]}',
    ):
        assert want in text, want


def test_readme_sentences_about_single_subsets_match_json():
    """The text between the optimum tables names single subsets and distances; the tables hold only mean and std."""
    def pick(name, drive):
        d = next(d for d in json.loads((ROOT / f"runs/{name}.json").read_text())["drives"] if drive in d["drive"])
        yaw, pitch = ([s[k] for s in d["subsets"]] for k in ("yaw_deg", "pitch_deg"))
        assert len(yaw) == 10
        return yaw, pitch

    def off(name, drive, axis):
        v = pick(name, drive)[axis]
        return abs(sum(v) / len(v))

    text = (ROOT / "README.md").read_text()
    yaw, _ = pick("score_optimum_both", "0002")
    assert sum(abs(y) <= 0.2 for y in yaw) == 9 and min(yaw) == -2.5
    assert "on 0002 nine of the ten subsets lie within 0.2 deg of KITTI's yaw and one lands at -2.5 deg" in text
    assert {p for n in ("score_optimum", "score_optimum_both") for p in pick(n, "0060")[1]} == {-2.3}
    assert "The parked scene stays at -2.3 deg pitch with either score" in text
    assert set(pick("heldout_0001_both", "0001")[1]) == {-2.5}
    assert "Pitch sits at the -2.5 deg end of the search grid in every subset" in text

    both = {d: "score_optimum_both" for d in ("0005", "0002", "0060")} | {d: f"heldout_{d}_both" for d in ("0001", "0017")}
    near_yaw = [d for d in both if off(both[d], d, 0) <= 0.11 + 1e-9]
    near_pitch = [d for d in both if off(both[d], d, 1) <= 0.3]
    assert (near_yaw, near_pitch) == (["0005", "0060", "0017"], ["0005", "0002"])
    assert "yaw is within 0.11 deg of KITTI's calibration on three (0005, 0060, 0017), pitch within 0.3 deg on two (0005, 0002)" in text
    ori = {d: off("score_optimum_oriented", d, 1) for d in both}
    assert [d for d in both if ori[d] >= off(both[d], d, 1)] == ["0002"]
    assert f"(worse on 0002: {off(both['0002'], '0002', 1):.2f} to {ori['0002']:.2f} deg)" in text
    assert [d for d in both if ori[d] <= 0.3] == ["0005", "0002", "0017"] and "is within 0.3 deg on three (0005, 0002, 0017)" in text
    parked = pick("score_optimum_oriented", "0060")[1]
    assert sum(p in (-0.6, -0.7) for p in parked) == 9 and set(parked) == {-0.6, -0.7, -2.0}
    assert "nine of ten subsets at -0.6 or -0.7, the others at -2.0" in text
