"""docs/OBJECT_TOP_CORRECTION.md: every table row is rebuilt from the run files before the fix, after it, and of the second implementation."""
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
DOC = (ROOT / "docs/OBJECT_TOP_CORRECTION.md").read_text()
README = (ROOT / "README.md").read_text()
OLD, NEW, SECOND = ROOT / "runs/before_fix", ROOT / "runs", ROOT / "runs/second_implementation"
load = lambda folder, name: json.loads((folder / f"{name}.json").read_text())
BEFORE_INPUTS = ROOT / "runs/before_deskew_inputs"      # the note compares the deskew runs made before docs/DESKEW_INPUTS_PLAN.md
pc = lambda x: f"{100 * x:.0f}"
ORDER = ("yaw +1", "yaw -1", "pitch +1", "pitch -1", "roll +1", "roll -1", "false_alarm_at_0")


def drive(folder, name, d):
    return next(x for x in load(folder, name)["drives"] if x["drive"][17:21] == d)


def optimum(name, d):
    def cell(folder):
        x = drive(BEFORE_INPUTS if folder == NEW and name.startswith("deskew") else folder, name, d)
        return f"{x['yaw_mean']:.2f} +- {x['yaw_std']:.2f} / {x['pitch_mean']:.2f} +- {x['pitch_std']:.2f}"
    return cell


def repair(name, col):
    return lambda folder: " / ".join(pc(load(folder, name)["mean_over_deciding_drives"][k][col]) for k in ORDER)


def recovery(name):
    return lambda folder: ", ".join(f"{r['residual_pitch_deg']}" for r in load(folder, name)["results"])


def frames(folder):
    r = load(folder, "calib_sensitivity")["results"]
    get = lambda n, s: next(x for x in r if x["name"] == n and x["rot_deg"] == s)["frac_frames_score_worse"]
    return " / ".join(f"{100 * get(n, s):.1f}" for n in ("yaw", "pitch", "roll") for s in (1.0, -1.0))


ROWS = [("drive 0005, frames worse at yaw +1 / -1, pitch +1 / -1, roll +1 / -1 deg (%)", frames),
        ("today's check, single frames (%)", repair("pitch_decide", "today")),
        ("first repair (%)", repair("pitch_decide", "new")),
        ("second repair (%)", repair("pitch_decide_local", "new")),
        ("third repair (%)", repair("pitch_decide_window", "new")),
        ("recovery, pitch error, scan-order edges (deg)", recovery("recover_calib")),
        ("recovery, pitch error, with object tops (deg)", recovery("recover_calib_both"))]
ROWS += [(f"{label}, {d}", optimum(name, d)) for label, name, ds in (
    ("scan-order edges", "score_optimum", ("0005", "0002", "0060")),
    ("scan-order edges, held out", "heldout_0001_ring", ("0001",)),
    ("both edge types", "score_optimum_both", ("0005", "0002", "0060")),
    ("both edge types, held out", "heldout_0001_both", ("0001",)),
    ("both edge types, held out", "heldout_0017_both", ("0017",)),
    ("both, under 15 m", "score_optimum_both_near15", ("0005", "0002", "0060")),
    ("both, deskew clockwise", "deskew_0002_both_spin1", ("0002",)),
    ("both, deskew wrong spin", "deskew_0002_both_spin-1", ("0002",)),
    ("both, under 15 m, deskew clockwise", "deskew_0002_both_near15_spin1", ("0002",)),
    ("both, under 15 m, deskew wrong spin", "deskew_0002_both_near15_spin-1", ("0002",)),
    ("both, ground removed", "score_optimum_both_ground03", ("0005", "0002", "0060", "0001")),
    ("oriented", "score_optimum_oriented", ("0005", "0002", "0060", "0001", "0017")),
    ("oriented, held out", "heldout_0013_oriented", ("0013",))) for d in ds]


def test_every_row_matches_the_three_sets_of_run_files():
    for label, cell in ROWS:
        row = f"| {label} | {cell(OLD)} | {cell(NEW)} | {cell(SECOND)} |"
        assert row in DOC, row
    assert sum(line.startswith("| ") for line in DOC.split("## Old and new numbers")[1].split("## Beyond")[0].splitlines()) == len(ROWS) + 1


def test_verdicts_and_chosen_settings_did_not_change():
    for folder in (OLD, NEW, SECOND):
        for name in ("pitch_decide", "pitch_decide_local", "pitch_decide_window"):
            assert load(folder, name)["verdict"]["passes"] is False
        assert load(folder, "pitch_decide_window")["fresh"]["2011_09_26_drive_0046_sync"]["passes"] is True
        a = min(load(folder, "pitch_tune")["rows"], key=lambda r: r["false_alarm_at_0"])
        b = min((r for r in load(folder, "pitch_tune_local")["rows"] if r["win_px"]), key=lambda r: r["false_alarm_at_0"])
        assert (a["edges"], a["cap_px"], b["edges"], b["cap_px"], b["win_px"]) == ("both", 3, "both", 12, 13)
        for name, d in (("heldout_0001_both", "0001"), ("heldout_0017_both", "0017"), ("heldout_0013_oriented", "0013")):
            assert abs(drive(folder, name, d)["pitch_mean"]) > 0.3
    flip = [load(f, "pitch_decide")["verdict"]["false alarm does not rise"] for f in (OLD, NEW, SECOND)]
    assert flip == [False, True, True] and "is met now (+1 before, -1 now)" in DOC


def _both():
    return {d: drive(NEW, f, d) for f, ds in (("score_optimum_both", ("0005", "0002", "0060")), ("heldout_0001_both", ("0001",)),
                                              ("heldout_0017_both", ("0017",))) for d in ds}


def test_readme_counts_of_drives():
    b = _both()
    yaw, pitch = [d for d in b if abs(b[d]["yaw_mean"]) <= 0.11], [d for d in b if abs(b[d]["pitch_mean"]) <= 0.3]
    assert (yaw, pitch) == (["0005", "0060", "0017"], ["0005", "0002"])
    assert "yaw within 0.11 deg on 3 of 5 drives (4 of 5 before the correction of 2026-12-31) and pitch within 0.3 deg on 2 of 5" in README
    assert "on three (0005, 0060, 0017), pitch within 0.3 deg on two (0005, 0002)" in README
    o = load(NEW, "score_optimum_oriented")["drives"]
    assert [d["drive"][17:21] for d in o if abs(d["pitch_mean"]) <= 0.3] == ["0005", "0002", "0017"]
    assert all(abs(d["pitch_mean"]) < abs(b[d["drive"][17:21]]["pitch_mean"]) for d in o if d["drive"][17:21] != "0002")


def test_readme_sentences_about_single_subsets():
    yaw = [abs(s["yaw_deg"]) for s in _both()["0002"]["subsets"]]
    assert sorted(yaw)[-1] == 2.5 and sorted(yaw)[-2] <= 0.2 and "nine of the ten subsets lie within 0.2 deg" in README
    spread = lambda f, n: drive(f, n, "0002")["yaw_std"]
    assert (f"{spread(NEW, 'score_optimum_both'):.2f} deg without it, {spread(NEW, 'deskew_0002_both_spin1'):.2f} deg clockwise "
            f"and {spread(NEW, 'deskew_0002_both_spin-1'):.2f} deg with the wrong spin") in README
    for f, n in ((NEW, "score_optimum_both"), (NEW, "deskew_0002_both_spin1"), (SECOND, "deskew_0002_both_spin1"), (NEW, "deskew_0002_both_spin-1")):
        assert [i for i, s in enumerate(drive(f, n, "0002")["subsets"]) if abs(s["yaw_deg"]) > 2] == [7]
    for f, near in ((NEW, 9), (SECOND, 8)):
        p = [s["pitch_deg"] for s in drive(f, "score_optimum_oriented", "0060")["subsets"]]
        assert (sum(x in (-0.6, -0.7) for x in p), sum(x == -2.0 for x in p)) == (near, 10 - near)
    n = drive(NEW, "score_optimum_both_near15", "0002")
    assert f"pitch is {-n['pitch_mean']:.1f} deg off and scatters by {n['pitch_std']:.1f} deg between subsets (yaw stays at {n['yaw_mean']:.2f} +- {n['yaw_std']:.2f} deg)" in README


def test_note_says_which_rows_the_readme_replaced():
    """The README shows the deskew runs made after the inputs changed; the note keeps the ones before."""
    d = [abs(drive(NEW, n, "0002")[k] - drive(BEFORE_INPUTS, n, "0002")[k]) for near in ("", "near15_")
         for spin in ("1", "-1") for n in [f"deskew_0002_both_{near}spin{spin}"] for k in ("yaw_mean", "yaw_std", "pitch_mean", "pitch_std")]
    assert len(d) == 16 and 0 < max(d) < 0.035
    assert "except in the four deskew rows" in DOC and "at most 0.03 deg away from the values here" in DOC


def test_second_implementation_agrees_on_a_made_up_scan():
    from second_edges import laser_order, object_top_mask, ring_starts, scan_order_mask

    from clp.edges import cross_ring_edge_mask, depth_edge_mask
    az, rings = np.deg2rad(np.arange(0, 360, 0.2)), []
    for slope in np.deg2rad([0.5, -1.0, -2.5]):                       # a wall 20 m away, seen by three lasers, a box in front of two
        r = np.where((slope < 0) & (np.abs(np.rad2deg(az) - 30) < 5.05), 10.0, 20.0)
        rings.append(np.c_[r * np.cos(az), r * np.sin(az), r * np.tan(slope), 0 * az])
    p = np.vstack(rings).astype(np.float32)
    s = ring_starts(p)
    assert s == [0, 1800, 3600]
    a, b = depth_edge_mask(p), scan_order_mask(p, s)
    c, d = cross_ring_edge_mask(p), object_top_mask(p, s, laser_order(p, s))
    assert a.sum() == 4 and (a == b).all()                            # both sides of the box, two lasers
    assert c.sum() == 51 and (c == d).all() and not c[3600:].any()    # its top, on the upper of the two
