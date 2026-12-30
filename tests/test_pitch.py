"""scripts/pitch_check.py on made-up scores, and the README pitch section against its run files."""
import json
from pathlib import Path

import numpy as np
import pytest

from clp.edges import edge_score
from scripts.pitch_check import NAMES, paired, rates, verdict

ROOT = Path(__file__).resolve().parents[1]
TEXT = (ROOT / "README.md").read_text()
PLAN = (ROOT / "docs/PITCH_PLAN.md").read_text()
load = lambda n, folder="runs": json.loads((ROOT / f"{folder}/pitch_{n}.json").read_text())
WHEN_WRITTEN = "runs/before_fix"                       # the plans quote the numbers seen then


def test_cap_limits_far_points_only():
    d = np.array([[0.0, 2.0, 50.0]])
    uv = np.array([[0.0, 0], [1, 0], [2, 0]])
    assert edge_score(uv, d) == pytest.approx(52 / 3)
    assert edge_score(uv, d, cap=3) == pytest.approx(5 / 3)


def _scores(n, blind=()):
    """n frames where every error scores worse than the true calibration, except the ones in blind."""
    s = np.full((n, 7), 2.0)
    s[:, 0] = 1.0
    for k in blind:
        s[:, 1 + NAMES.index(k)] = 0.5
    return s


def test_rates_and_false_alarm():
    r, fa = rates(_scores(4))
    assert r.tolist() == [1.0] * 6 and fa == 0.0
    s = _scores(4)
    s[0, 1 + NAMES.index("pitch -1")] = 1.0          # equal is not flagged, and counts as a false alarm
    r, fa = rates(s)
    assert r[NAMES.index("pitch -1")] == 0.75 and fa == 0.25


def test_verdict_rejects_a_blind_side_that_only_moved():
    old = [_scores(30, ["pitch -1"])] * 3
    for blind, ok in (((), True), (("pitch +1",), False), (("pitch -1",), False)):
        new = [_scores(30, blind)] * 3
        assert verdict(paired(old, new), "abc", old, new)["passes"] is ok


def test_decision_table_and_verdict_match_json():
    d = load("decide")
    p = d["mean_over_deciding_drives"]
    pc = lambda x: f"{100 * x:.0f}"
    for k, v in p.items():
        label = "false alarm at 0 deg" if k.startswith("false") else f"{k} deg"
        row = (f"| {label} | {pc(v['today'])} | {pc(v['new'])} | {100 * v['diff']:+.0f} "
               f"({100 * v['ci95'][0]:+.0f} to {100 * v['ci95'][1]:+.0f}) |")
        assert row in TEXT, row
    alarms = []
    for name, v in d["drives"].items():
        t, n = v["today"], v["new"]
        row = f"| {name.split('_')[4]}{'' if v['decides'] else ' (parked)'} | " + " | ".join(
            f"{pc(a)} → {pc(b)}" for a, b in [(t["flagged"][k], n["flagged"][k]) for k in ("pitch +1", "pitch -1")]
            + [(t["false_alarm_at_0"], n["false_alarm_at_0"])]) + " |"
        assert row in TEXT, row
        if v["decides"]:
            alarms.append(t["false_alarm_at_0"])
    assert d["verdict"]["passes"] is False and "**It failed**" in TEXT
    assert f"goes unnoticed in {pc(min(alarms))}-{pc(max(alarms))} % of the frames" in TEXT


def test_choice_follows_the_plan():
    rows = load("tune")["rows"]
    best = min(rows, key=lambda r: r["false_alarm_at_0"])
    new = load("decide")["new"]
    assert (best["edges"], best["cap_px"]) == (new["edges"], new["cap_px"]) == ("both", 3)
    today = next(r for r in rows if r["edges"] == "ring" and r["cap_px"] is None)
    assert (f"in {100 * best['flagged']['pitch -1']:.0f} % of the frames instead of {100 * today['flagged']['pitch -1']:.0f} %") in TEXT


def test_diagnosis_numbers_match_json():
    d = load("diagnose")
    t = d["today"]
    at = t["pitch_deg"].index
    far, high = t["points_over_10px"], t["score_change_by_height_above_ground"]["above 1.5 m"]
    assert f"- {100 * far['share_of_points']:.0f} % of the edge points" in TEXT and f"make up {100 * far['share_of_score']:.0f} % of the score" in TEXT
    assert f"({100 * high['share_of_points']:.0f} % of the points). At -1 deg they get {-high['px_per_point'][at(-1.0)]:.1f} px closer" in TEXT
    assert f"at +1 deg {high['px_per_point'][at(1.0)]:.1f} px farther" in TEXT
    then = load("diagnose", WHEN_WRITTEN)["today"]["score_mean"]
    assert f"lowest at -1 deg ({then[at(-1.0)]:.2f} px against {then[at(0.0)]:.2f} px at 0)" in PLAN
    assert t["score_mean"][at(-1.0)] == min(t["score_mean"])
    for low in ("below 0.3 m", "0.3-1.5 m"):
        assert min(t["score_change_by_height_above_ground"][low]["px_per_point"]) == 0.0
    gap = max(abs(a - b) for a, b in zip(t["frames_worse"], t["frames_worse_fixed_points"]))
    assert f"nearly the same curve (frames worse: at most {100 * gap:.0f} points apart)" in TEXT
    share, best = {}, {}
    for c in d["candidate"]:
        g = c["score_change_by_height_above_ground"]["below 0.3 m"]
        k = c["drive"].split("_")[4]
        share[k], best[k] = g["share_of_points"], c["pitch_deg"][int(np.argmin(g["px_per_point"]))]
    moving = [share[k] for k in ("0001", "0002", "0013")]
    assert f"{100 * min(moving):.0f}-{100 * max(moving):.0f} % of the edge points are less than 0.3 m above the ground ({100 * share['0005']:.0f} % on 0005)" in TEXT
    assert {k: best[k] for k in ("0005", "0001", "0002", "0013")} == {"0005": 2.0, "0001": 2.0, "0002": 1.5, "0013": 2.0}


def test_local_contrast_cancels_a_trend_and_keeps_a_match():
    from clp.edges import local_contrast
    rows = np.arange(80, dtype=np.float32)[:, None] * np.ones((1, 80), np.float32)   # distance grows with the row: a density trend
    c = local_contrast(0.5 * rows + 7, 13)
    assert np.abs(c[20:60, 20:60]).max() < 1e-3                                       # constant + linear trend: gone
    d = np.abs(np.arange(80, dtype=np.float32) - 40)[None, :] * np.ones((80, 1), np.float32)   # one vertical edge at column 40
    c = local_contrast(d, 13, cap=12)
    assert c[40, 40] < -5 and c[40, 40] < c[40, 46] < c[40, 53]                       # on the edge: clearly negative, weaker when shifted
    assert abs(c[40, 70]) < 1e-3                                                      # farther than the cap: no match, counts 0


def test_second_choice_follows_the_plan():
    rows = load("tune_local")["rows"]
    best = min((r for r in rows if r["win_px"] is not None), key=lambda r: r["false_alarm_at_0"])
    assert (best["edges"], best["cap_px"], best["win_px"]) == ("both", 12, 13)
    plan = (ROOT / "docs/PITCH_PLAN_2.md").read_text()
    then = load("tune_local", WHEN_WRITTEN)["rows"]
    seen = min((r for r in then if r["win_px"] is not None), key=lambda r: r["false_alarm_at_0"])
    assert [seen[k] for k in ("edges", "cap_px", "win_px")] == [best[k] for k in ("edges", "cap_px", "win_px")]
    today = next(r for r in then if r["win_px"] is None)
    assert "**both edge types, cap 12 px, half window 13 px**" in plan
    assert f"(false alarm {100 * seen['false_alarm_at_0']:.1f} % on 0005, today {100 * today['false_alarm_at_0']:.1f} %)" in plan


def test_second_decision_table_and_verdict_match_json():
    d = load("decide_local")
    assert d["new"] == {"edges": "both", "cap_px": 12.0, "win_px": 13}
    p = d["mean_over_deciding_drives"]
    pc = lambda x: f"{100 * x:.0f}"
    for k, v in p.items():
        label = "false alarm at 0 deg" if k.startswith("false") else f"{k} deg"
        assert (f"| {label} | {pc(v['today'])} | {pc(v['new'])} | {100 * v['diff']:+.0f} "
                f"({100 * v['ci95'][0]:+.0f} to {100 * v['ci95'][1]:+.0f}) |") in TEXT, k
        assert v["today"] == load("decide")["mean_over_deciding_drives"][k]["today"]      # same baseline as the first repair
    for name, v in d["drives"].items():
        t, n = v["today"], v["new"]
        row = f"| {name.split('_')[4]}{'' if v['decides'] else ' (parked)'} | " + " | ".join(
            f"{pc(a)} → {pc(b)}" for a, b in [(t["flagged"][k], n["flagged"][k]) for k in ("pitch +1", "pitch -1")]
            + [(t["false_alarm_at_0"], n["false_alarm_at_0"])]) + " |"
        assert row in TEXT, row
    v = d["verdict"]
    assert (v["pitch -1 rises"], v["no other direction falls"], v["false alarm does not rise"], v["passes"]) == (True, False, True, False)
    assert "**It failed too**" in TEXT and f"on {v['drives_with_pitch_-1_up']} of 3 drives" in TEXT
    for k in ("pitch +1", "roll +1"):                                                     # the two directions the README names
        assert p[k]["ci95"][1] < 0 and p[k]["diff"] < -0.05
    assert all(p[k]["ci95"][1] >= 0 for k in ("yaw +1", "yaw -1", "roll -1"))
    weak = lambda c: min(p["pitch +1"][c], p["pitch -1"][c])
    first = load("decide")["mean_over_deciding_drives"]
    assert pc(min(first["pitch +1"]["new"], first["pitch -1"]["new"])) == "34"
    assert f"is at {pc(weak('new'))} % (today {pc(weak('today'))} %, first repair 34 %)" in TEXT
    assert f"goes unnoticed in {pc(p['false_alarm_at_0']['new'])} % of the frames of a moving drive" in TEXT
    best = min((r for r in load("tune_local")["rows"] if r["win_px"] is not None), key=lambda r: r["false_alarm_at_0"])
    assert f"in {pc(best['flagged']['pitch -1'])} % of the frames there, with a false alarm of {100 * best['false_alarm_at_0']:.1f} %" in TEXT


def test_window_joins_frames_and_keeps_a_bias():
    from scripts.pitch_check import confirm, windowed
    s = _scores(20)
    k = 1 + NAMES.index("pitch -1")
    s[::3, k] = 0.9                                     # every third frame misses it by a little: noise
    assert rates(s)[0][k - 1] < 0.7
    for how in ("mean", "vote"):
        w = windowed(s, 10, how)
        assert w.shape == (11, 7) and rates(w)[0][k - 1] == 1.0 and rates(w)[1] == 0.0
        assert confirm(s[9:], w)["passes"]
    b = _scores(20)
    b[::3, k], b[1::3, k] = 0.0, 0.0                    # two of three frames prefer the error: a bias, the window makes it worse
    for how in ("mean", "vote"):
        w = windowed(b, 10, how)
        assert rates(w)[0][k - 1] == 0.0 and not confirm(b[9:], w)["passes"]


def test_third_plan_and_tuning_match_json():
    plan = (ROOT / "docs/PITCH_PLAN_3.md").read_text()
    assert all(r["false_alarm_at_0"] == 0.0 for r in load("tune_window")["rows"] if r["edges"] == "both")
    t = load("tune_window", WHEN_WRITTEN)
    local = [r for r in t["rows"] if r["edges"] == "both"]
    ring = [r["false_alarm_at_0"] for r in t["rows"] if r["edges"] == "ring"]
    assert len(local) == 6 and all(r["false_alarm_at_0"] == 0.0 for r in local)       # the tie the plan describes
    single = {r["edges"]: r["false_alarm_at_0"] for r in t["single_frame"]}
    assert f"(false alarm {100 * min(ring):.0f} to {100 * max(ring):.0f} %, single frame {100 * single['ring']:.0f} %;" in plan
    assert f"0 % false alarm (single frame {100 * single['both']:.1f} %)" in plan
    assert "**second candidate's score, mean, N = 10 frames (1 s at 10 Hz)**" in plan
    assert load("decide_window")["new"] == {"edges": "both", "cap_px": 12.0, "win_px": 13, "window_frames": 10, "how": "mean"}
    assert "486,623,395 bytes" in plan and "| 2011_09_26_drive_0046_sync.zip | 486623395 |" in (ROOT / "data/MANIFEST.md").read_text()


def test_third_decision_tables_and_verdict_match_json():
    d = load("decide_window")
    p = d["mean_over_deciding_drives"]
    pc = lambda x: f"{100 * x:.0f}"
    for k, v in p.items():
        label = "false alarm at 0 deg" if k.startswith("false") else f"{k} deg"
        assert (f"| {label} | {pc(v['today'])} | {pc(v['new'])} | {100 * v['diff']:+.0f} "
                f"({100 * v['ci95'][0]:+.0f} to {100 * v['ci95'][1]:+.0f}) |") in TEXT, k
    lab = {"decides": "", "fresh": " (fresh)", "parked": " (parked)"}
    for name, v in d["drives"].items():
        t, n = v["today"], v["new"]
        row = f"| {name.split('_')[4]}{lab[v['role']]} | " + " | ".join(
            f"{pc(a)} → {pc(b)}" for a, b in [(t["flagged"][k], n["flagged"][k]) for k in ("pitch +1", "pitch -1", "roll +1")]
            + [(t["false_alarm_at_0"], n["false_alarm_at_0"])]) + " |"
        assert row in TEXT, row
        assert v["n_decisions"] == v["n_frames"] - 9
    assert [v["role"] for v in d["drives"].values()] == ["decides"] * 3 + ["fresh"] + ["parked"] * 2
    v, f = d["verdict"], d["drives"]["2011_09_26_drive_0046_sync"]
    assert (v["pitch -1 rises"], v["no other direction falls"], v["false alarm does not rise"], v["passes"]) == (True, False, True, False)
    assert d["fresh"]["2011_09_26_drive_0046_sync"]["passes"] is True and d["passes"] is False and "**It failed as well**" in TEXT
    assert p["roll +1"]["ci95"][1] < 0 and p["roll +1"]["diff"] < -0.05                   # the one direction that breaks condition 2
    assert all(p[k]["ci95"][1] >= 0 and p[k]["diff"] >= -0.05 for k in NAMES if k not in ("roll +1", "pitch -1"))
    r2 = d["drives"]["2011_09_26_drive_0002_sync"]
    assert f"it stronger: {pc(r2['today']['flagged']['roll +1'])} → {pc(r2['new']['flagged']['roll +1'])} %" in TEXT
    assert f"rises on {v['drives_with_pitch_-1_up']} of 3 drives" in TEXT
    assert f"drops from {pc(p['false_alarm_at_0']['today'])} to {pc(p['false_alarm_at_0']['new'])} %" in TEXT
    assert f"0046 ({f['n_frames']} frames, {f['speed_mean_mps']:.1f} m/s, same day and calibration)" in TEXT and f["speed_mean_mps"] >= 1.0
    assert (f"flagged in at least {pc(min(f['new']['flagged'].values()))} % of the decisions, "
            f"false alarm {pc(f['today']['false_alarm_at_0'])} → {pc(f['new']['false_alarm_at_0'])} %") in TEXT
    assert f"1 deg error in {pc(p['false_alarm_at_0']['new'])} % of the decisions" in TEXT
    rows = [r for r in d["not_deciding_other_settings"] if r["edges"] == "both" and r["how"] == "mean"]
    assert [r["window_frames"] for r in rows] == [1, 5, 10, 20, 30]
    for r in rows:
        m = r["mean_over_deciding_drives"]
        assert (f"| {r['window_frames']} | " + " | ".join(pc(m[k]) for k in ("pitch +1", "pitch -1", "roll +1", "false_alarm_at_0"))
                + f" | {pc(r['fresh_0046']['false_alarm_at_0'])} |") in TEXT
        assert 0.6 < m["roll +1"] < 0.72                                                  # "about two thirds at every length"
    second = load("decide_local")["mean_over_deciding_drives"]                            # 1 frame = the second repair
    assert all(abs(rows[0]["mean_over_deciding_drives"][k] - second[k]["new"]) < 2e-4 for k in second)
    assert rows[2]["mean_over_deciding_drives"] == {k: x["new"] for k, x in p.items()}
