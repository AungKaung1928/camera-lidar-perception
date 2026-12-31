"""The rules of the method, each checked by hand or against a second implementation on a made-up drive."""
import cv2
import numpy as np
import pytest
from test_edge_cases import I4, TR, H, P, W, cam_pts
from test_edges import _ring
from test_project import write_calib

from clp.deskew import deskew, read_oxts_motion
from clp.edges import cross_ring_edge_mask, depth_edge_mask, edge_distance_map, edge_score, local_contrast, oriented_distance_maps
from clp.ground import fit_ground_plane, height_above
from clp.kitti import frame_paths, load_calib, read_image, read_velodyne
from clp.project import perturb, project
from clp.tracklets import in_box
from scripts import box_fusion, calib_sensitivity, pitch_check, recover_calib, spin_check


# ---------- clp ----------

def test_deskew_turns_and_moves_by_hand():
    # azimuth 90 deg is measured a quarter turn before the scan stamp: t = -0.025 s
    out = deskew(np.array([[0.0, 10.0, 1.0, 0.5]]), vf=4.0, wz=1.0, period=0.1)
    assert out[0] == pytest.approx([10 * np.sin(0.025) - 0.1, 10 * np.cos(0.025), 1.0, 0.5])


def test_depth_edge_jump_is_half_a_metre():
    pts = np.c_[[20.0, 19.4, 20.0, 19.6, 20.0], np.zeros((5, 3))]
    assert depth_edge_mask(pts).tolist() == [False, True, False, False, False]


@pytest.mark.parametrize("step, seen", [(20, False), (40, False), (60, True)])
def test_image_edges_use_canny_100_200(step, seen):
    img = np.full((60, 60, 3), 90, np.uint8)                  # a vertical step of s grey levels has the gradient 4 s
    img[:, 30:] += step
    assert (edge_distance_map(img).min() == 0) == seen
    assert (oriented_distance_maps(img)[0].min() == 0) == seen


def test_cross_ring_looks_at_the_laser_below_too():
    az = np.arange(0.25, 360, 0.25)
    m = cross_ring_edge_mask(np.r_[_ring(np.full(len(az), 30.0), 0, az), _ring(np.full(len(az), 5.0), 2, az)])
    assert not m[:len(az)].any() and m[len(az):].all()        # the lower laser passes under the object


def test_cross_ring_needs_a_neighbour_at_the_same_azimuth():
    az, part = np.arange(0.25, 360, 0.25), np.arange(0.25, 90, 0.25)
    m = cross_ring_edge_mask(np.r_[_ring(np.full(len(az), 5.0), 0, az), _ring(np.full(len(part), 30.0), 2, part)])
    assert m[:len(az)][az < 90].all() and not m[:len(az)][(az > 91) & (az < 359)].any()   # 359.75 has a neighbour across 0 deg


def test_cross_ring_neighbours_follow_storage_from_top_to_bottom():
    # the lasers do not sit at one height: the middle one is 0.2 m higher, so close to the car its points look higher
    # than those of the laser above it. Its beam still points lower, and KITTI stores it second.
    az = np.arange(0.25, 360, 0.25)
    n = len(az)
    top, mid, low = (_ring(np.full(n, r), 0, az) for r in (5.0, 5.1, 30.0))
    mid[:, 2], low[:, 2] = 0.2 - 0.005 * 5.1, -0.01 * 30.0
    m = cross_ring_edge_mask(np.r_[top, mid, low])
    assert not m[:n].any() and m[n:2 * n].all() and not m[2 * n:].any()      # only the middle laser is next to the far wall


def test_cross_ring_takes_the_nearest_azimuth_on_both_sides():
    low = _ring(np.full(3, 5.0), 0, [10.0, 20.0, 30.0])
    high = _ring(np.array([5.0, 30.0, 30.0, 5.0, 5.0, 5.0]), 2, [9.9, 10.3, 20.1, 20.3, 30.0, 350.0])
    m = cross_ring_edge_mask(np.r_[high, low])
    assert m[6:].tolist() == [False, True, False]             # 9.9 is nearer to 10 than 10.3 is; 20.1 is nearer to 20 than 20.3


def _road(rng, n, z=-1.73):
    return np.c_[rng.uniform(2, 35, n), rng.uniform(-10, 10, n), np.full(n, z)]


@pytest.mark.parametrize("seed", range(4))
def test_ground_is_the_road_and_not_a_wall_a_kerb_or_a_bridge(seed):
    rng = np.random.default_rng(seed)
    road = _road(rng, 800)
    wall = np.c_[np.full(1000, 12.0), rng.uniform(-10, 10, 1000), rng.uniform(-6, -2.2, 1000)]      # more points, but vertical
    kerb = _road(rng, 500, -1.33)                                                                    # 0.4 m higher
    bridge = _road(rng, 3000, 2.0)                                                                   # flat, but overhead
    for other in (wall, kerb, bridge):
        assert np.abs(height_above(road, fit_ground_plane(np.r_[other, road], seed=seed))).max() < 0.05


def test_calibration_of_the_asked_camera(tmp_path):
    write_calib(tmp_path)
    with (tmp_path / "calib_cam_to_cam.txt").open("a") as f:
        f.write(f"P_rect_03: {' '.join(map(str, range(12)))}\n")
    assert load_calib(tmp_path, cam=3)[0].tolist() == np.arange(12.0).reshape(3, 4).tolist()
    assert load_calib(tmp_path)[0][0, 0] == 700


def test_depth_is_measured_from_camera_0():
    Pz = P.copy()
    Pz[2, 3] = 0.5                                            # camera 2 sits 0.5 m behind camera 0
    uv, z, _ = project(cam_pts([1, 0, 10]), Pz, I4, TR, W, H)
    assert z[0] == pytest.approx(10.0) and uv[0, 0] == pytest.approx((700 + 6000) / 10.5)


def test_positive_roll_moves_a_point_on_the_right_down():
    pt = cam_pts([2, 0, 10])
    (u0, v0), (u, v) = (project(pt, P, I4, T, W, H)[0][0] for T in (TR, perturb(TR, "z", 1.0)))
    a = np.deg2rad(1.0)
    assert (u - u0, v - v0) == pytest.approx((140 * (np.cos(a) - 1), 140 * np.sin(a)), abs=1e-9)


def test_box_ends_at_its_height():
    z = np.array([-0.1, 0.1, 1.4, 1.6])
    assert in_box(np.c_[np.full(4, 10.0), np.zeros(4), z, z], 1.5, 2, 4, 10, 0, 0, 0.3).tolist() == [False, True, True, False]


# ---------- a made-up drive ----------

RINGS = np.arange(-20, 4, 2.0)
OXTS = [(8.0, 1.0, 0.4), (9.0, -1.0, -0.4), (10.0, 0.5, 0.3)]
OBJECTS = [("Car", 1.6, 1.8, 4.0, 12.0, 1.0, -1.7, 0.4), ("Van", 2.2, 2.0, 5.0, 26.0, -5.0, -1.7, -0.3), ("Car", 1.5, 1.8, 4.0, 17.0, 6.0, -1.7, 1.2),
           ("Truck", 3.0, 2.5, 8.0, 3.0, 3.5, -1.7, 0.0),               # reaches behind the camera
           ("Pole", 0.12, 0.12, 0.12, 30.0, 2.0, 0.0, 0.0),             # 2D box below 100 px
           ("Cyclist", 1.7, 0.6, 1.7, 14.0, -4.0, -1.7, 0.0)]           # only 10 points
CLUSTER = [120, 60, 80, 60, 40, 10]


@pytest.fixture(scope="module")
def drive(tmp_path_factory):
    """3 frames: an image of random blocks, a ring-by-ring scan with random close points, 6 labelled objects, oxts and calibration."""
    d = tmp_path_factory.mktemp("made_up_drive_0001_sync")
    write_calib(d)
    for s in ("image_02/data", "velodyne_points/data", "oxts/data"):
        (d / s).mkdir(parents=True)
    rng = np.random.default_rng(7)
    az = np.arange(179, -180, -1.5)
    for f in range(3):
        img = cv2.resize(rng.integers(0, 255, (6, 20, 3), dtype=np.uint8), (W, H), interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(str(d / f"image_02/data/{f:010d}.png"), img)
        ground = [np.minimum(1.73 / max(np.sin(np.deg2rad(-e)), 1e-3), 60.0) for e in RINGS]
        rings = [_ring(np.where(rng.random(len(az)) < 0.35, rng.uniform(4, 45, len(az)), g), e, az) for e, g in zip(RINGS, ground)]
        obj = []
        for (_, h, w, l, x, y, z, rz), n in zip(OBJECTS, CLUSTER):
            q = rng.uniform([-l / 2, -w / 2, 0], [l / 2, w / 2, h], (n, 3)) * 0.98 + [0, 0, 0.01 * h]
            c, s = np.cos(rz), np.sin(rz)
            obj.append(np.c_[c * q[:, 0] - s * q[:, 1] + x, s * q[:, 0] + c * q[:, 1] + y, q[:, 2] + z, np.zeros(n)])
        np.concatenate(rings + obj).astype(np.float32).tofile(d / f"velodyne_points/data/{f:010d}.bin")
        ox = np.zeros(30)
        ox[[8, 9, 19]] = OXTS[f]
        (d / f"oxts/data/{f:010d}.txt").write_text(" ".join(map(str, ox)) + "\n")
    pose = "<item><tx>{4}</tx><ty>{5}</ty><tz>{6}</tz><rx>0</rx><ry>0</ry><rz>{7}</rz></item>"
    items = "".join(("<item><objectType>{0}</objectType><h>{1}</h><w>{2}</w><l>{3}</l><first_frame>0</first_frame><poses><count>3</count>"
                     + 3 * pose + "</poses></item>").format(*o) for o in OBJECTS)
    (d / "tracklet_labels.xml").write_text(f"<b><tracklets><count>6</count>{items}</tracklets></b>")
    return d


def test_box_fusion_against_a_second_implementation(drive):
    P2, R0, Tr = load_calib(drive)
    res, sign = box_fusion.run(drive, drive)
    assert res["min_lidar_points"] == 20 and res["instances_by_type"] == {"Car": 6, "Van": 3}      # truck, pole and cyclist are skipped

    def rows(T):
        out = []
        for _, vp in frame_paths(drive):
            pts = read_velodyne(vp)
            pts = pts[pts[:, 0] > 0.5]
            for o in OBJECTS[:3]:
                own = in_box(pts, *o[1:])
                h, w, l, x, y, z, rz = o[1:]
                cn = np.array([[sx * l / 2, sy * w / 2, sz * h] for sx in (1, -1) for sy in (1, -1) for sz in (0, 1)])
                cn = np.c_[np.cos(rz) * cn[:, 0] - np.sin(rz) * cn[:, 1] + x, np.sin(rz) * cn[:, 0] + np.cos(rz) * cn[:, 1] + y, cn[:, 2] + z, np.zeros(8)]
                c = project(cn, P2, R0, Tr, 1e9, 1e9)[0].clip(0, [W - 1, H - 1])
                true = project(pts, P2, R0, Tr, W, H)[2] & own
                cam = (R0 @ Tr @ np.c_[pts[:, :3], np.ones(len(pts))].T)[2]
                uv, zk, k = project(pts, P2, R0, T, W, H)
                hit = np.zeros(len(pts), bool)
                hit[k] = ((uv >= c.min(0)) & (uv <= c.max(0))).all(1)
                depth = np.full(len(pts), np.nan)
                depth[k] = zk
                z0 = np.median(cam[true])
                foreign = depth[hit & ~own] - z0
                out.append([z0, (hit & true).sum() / true.sum(), np.median(depth[hit]) - z0, np.mean(foreign < -1), np.mean(foreign > 1)])
        return np.array(out)

    for name, rot, trans, T in (("none", 0, 0, Tr), ("yaw", 1.0, 0, perturb(Tr, "y", 1.0)), ("ty", 0, -0.2, perturb(Tr, "y", 0, -0.2))):
        ref = rows(T)
        for lo, near in ((0, ref[:, 0] < 20), (20, ref[:, 0] >= 20)):
            r, s = (next(q for q in x["results"] if (q["name"], q["rot_deg"], q["trans_m"], q["range_m"][0]) == (name, rot, trans, lo)) for x in (res, sign))
            a = ref[near]
            assert r["n"] == len(a) > 0
            assert [r["hit_mean"], r["hit_p10"]] == pytest.approx([a[:, 1].mean(), np.percentile(a[:, 1], 10)], abs=6e-5)
            assert [r["depth_err_median_m"], r["depth_err_p90_m"]] == pytest.approx([np.median(abs(a[:, 2])), np.percentile(abs(a[:, 2]), 90)], abs=6e-4)
            assert s["depth_err_signed_median_m"] == pytest.approx(np.median(a[:, 2]), abs=6e-4)
            assert (s["n_too_short"], s["n_too_long"]) == ((a[:, 2] < 0).sum(), (a[:, 2] > 0).sum())
            assert [s["foreign_nearer_mean"], s["foreign_farther_mean"]] == pytest.approx([a[:, 3].mean(), a[:, 4].mean()], abs=6e-5)


def test_sensitivity_against_a_second_implementation(drive):
    P2, R0, Tr = load_calib(drive)
    res = calib_sensitivity.run(drive, drive, 1)["results"]
    pick = lambda name, rot: next(r for r in res if (r["name"], r["rot_deg"]) == (name, rot))
    T1 = perturb(Tr, "y", 2.0)
    score, disp = [], []
    for ip, vp in frame_paths(drive):
        pts, d = read_velodyne(vp), edge_distance_map(read_image(ip))
        edge = depth_edge_mask(pts) & (pts[:, 0] > 0.5)
        score.append([edge_score(project(pts[edge], P2, R0, T, W, H)[0], d) for T in (Tr, T1)])
        pts = pts[pts[:, 0] > 0.5]
        (_, _, k0), (_, _, k1) = (project(pts, P2, R0, T, W, H) for T in (Tr, T1))
        uv0, z, _ = project(pts[k0 & k1], P2, R0, Tr, W, H)
        move = np.linalg.norm(project(pts[k0 & k1], P2, R0, T1, W, H)[0] - uv0, axis=1)
        disp.append([move[(z >= lo) & (z < hi)].mean() for lo, hi in ((0, 10), (10, 20), (20, 40), (40, 1e9))])
    s, r, none = np.array(score), pick("yaw", 2.0), pick("none", 0.0)
    assert [none["edge_score_mean"], r["edge_score_mean"]] == pytest.approx(s.mean(0), abs=6e-5)
    assert r["edge_rise_pct_mean"] == pytest.approx(100 * (s[:, 1] / s[:, 0] - 1).mean(), abs=6e-3)
    assert r["frac_frames_score_worse"] == pytest.approx((s[:, 1] > s[:, 0]).mean(), abs=6e-5)
    assert none["frac_frames_score_worse"] == 0.0 and none["disp_px_mean_by_depth"] == [0.0] * 4      # equal is not worse
    assert r["disp_px_mean_by_depth"] == pytest.approx(np.mean(disp, 0), abs=6e-4)


def test_recovery_load_applies_each_option(drive):
    raw = [(read_image(i), read_velodyne(v)) for i, v in frame_paths(drive)]
    front = lambda p: p[:, 0] > 0.5
    same = lambda a, b: a.shape == b.shape and len(a) > 0 and np.allclose(a, b)
    one = lambda **kw: [(f[0][0][0], f[0]) for f in recover_calib.load(drive, 1, **kw)]
    img, p = raw[1]
    ring, cross = depth_edge_mask(p) & front(p), cross_ring_edge_mask(p) & front(p)
    assert len(one()) == 3 and same(one()[1][0], p[ring])
    assert same(recover_calib.load(drive, 2, 1)[0][0][0][0], p[ring]) and len(recover_calib.load(drive, 2, 1)) == 1      # frames start, start + step, ...
    assert same(one(edges="both")[1][0], p[ring | cross]) and (cross & ~ring).any()
    assert same(one(max_range=15)[1][0], p[ring & (np.linalg.norm(p[:, :3], axis=1) < 15)])
    assert same(one(min_height=0.3)[1][0], p[ring & (height_above(p, fit_ground_plane(p)) > 0.3)])
    for spin in (1, -1):
        q = deskew(p, OXTS[1][0], OXTS[1][2], spin=spin)
        assert same(one(spin=spin)[1][0], q[depth_edge_mask(q) & front(q)])
    (a, da), (b, db) = one(edges="oriented")[1][1]
    dv, dh = oriented_distance_maps(img)
    assert same(a, p[ring]) and same(b, p[cross]) and (da == dv).all() and (db == dh).all() and (dv != dh).any()


def test_recovery_search_turns_yaw_first_and_weighs_frames_equally(monkeypatch):
    seen = []
    monkeypatch.setattr(recover_calib, "GRID", np.array([0.0, 2.0]))
    monkeypatch.setattr(recover_calib, "mean_score", lambda frames, P, R0, T: seen.append(T) or float(len(seen)))
    recover_calib.search(None, None, None, TR)
    assert np.allclose(seen[3], perturb(I4, "x", 2.0) @ perturb(I4, "y", 2.0) @ TR) and not np.allclose(seen[3], perturb(I4, "y", 2.0) @ perturb(I4, "x", 2.0) @ TR)
    monkeypatch.undo()
    monkeypatch.setattr(recover_calib, "frame_score", lambda pairs, *a: pairs)
    assert recover_calib.mean_score([(1.0, W, H), (2.0, W, H), (9.0, W, H)], P, I4, TR) == 4.0


# ---------- scripts/pitch_check.py ----------

def test_pitch_scores_against_a_second_implementation(drive):
    P2, R0, Tr = load_calib(drive)
    settings = [("ring", None, None), ("both", 3, None), ("both", 12, 13)]
    got = pitch_check.scores(drive, (P2, R0, Tr), settings)
    errors = [("x", 0), ("y", 1), ("y", -1), ("x", 1), ("x", -1), ("z", 1), ("z", -1)]
    assert pitch_check.NAMES == ["yaw +1", "yaw -1", "pitch +1", "pitch -1", "roll +1", "roll -1"]
    for f, (ip, vp) in enumerate(frame_paths(drive)):
        p, d = read_velodyne(vp), edge_distance_map(read_image(ip))
        ring, both = depth_edge_mask(p), depth_edge_mask(p) | cross_ring_edge_mask(p)
        for s, m, dm in zip(settings, (ring, both, both), (d, np.minimum(d, 3), local_contrast(np.minimum(d, 12), 13))):
            e = p[m & (p[:, 0] > 0.5)]
            assert got[s][f] == pytest.approx([edge_score(project(e, P2, R0, perturb(Tr, a, g), W, H)[0], dm) for a, g in errors], rel=1e-5)


def test_pitch_frame_leaves_out_points_behind_the_sensor(drive):
    pts, m, *_ = pitch_check.frame(*frame_paths(drive)[0], "ring")
    assert (depth_edge_mask(pts) & (pts[:, 0] <= 0.5)).any() and not (m & (pts[:, 0] <= 0.5)).any()


def _p(**change):
    p = {k: {"ci95": [-0.01, 0.02], "diff": 0.0} for k in pitch_check.NAMES + ["false_alarm_at_0"]}
    p["pitch -1"] = {"ci95": [0.1, 0.3], "diff": 0.2}
    return {**p, **{k.replace("_", " ") if "alarm" not in k else k: v for k, v in change.items()}}


def _s(flag, n=10):
    """n frames in which pitch -1 is flagged in the first `flag` frames, every other error always."""
    s = np.full((n, 7), 2.0)
    s[:, 0] = 1.0
    s[flag:, 4] = 0.5
    return s


def test_verdict_needs_every_condition():
    low, high = _s(2), _s(8)
    v = lambda p, new: pitch_check.verdict(p, "abc", [low] * 3, new)["passes"]
    assert v(_p(), [high, high, low])
    assert not v(_p(), [high, low, low])                                                        # 1 of 3 drives is no majority
    assert not v(_p(false_alarm_at_0={"ci95": [-0.1, 0.1], "diff": 0.01}), [high] * 3)
    assert not v({**_p(), "roll +1": {"ci95": [-0.2, 0.01], "diff": -0.06}}, [high] * 3)        # not significant, but more than 5 points
    assert v({**_p(), "roll +1": {"ci95": [-0.2, 0.01], "diff": -0.04}}, [high] * 3)
    assert not v({**_p(), "roll +1": {"ci95": [-0.04, -0.01], "diff": -0.02}}, [high] * 3)      # small, but significant


def test_confirm_limits():
    def flags(roll, alarm=0):
        s = _s(100, 100)
        s[:roll, 5] = 0.5                                     # roll +1 not flagged: also a false alarm
        s[:alarm, 6] = 0.5
        return s
    old = flags(0, 50)
    assert pitch_check.confirm(old, flags(4, 50))["passes"]
    c = pitch_check.confirm(old, flags(6, 50))                # roll +1 falls by 6 points, inside the frames that already alarm
    assert not c["passes"] and c["false alarm not higher"] and not c["no other direction falls by more than 5 points"]
    c = pitch_check.confirm(old, flags(0, 51))
    assert not c["passes"] and not c["false alarm not higher"] and c["no other direction falls by more than 5 points"]


def test_vote_is_a_majority_of_the_window():
    s = _s(6)
    w = pitch_check.windowed(s, 10, "vote")
    assert pitch_check.rates(w)[0].tolist() == [1.0] * 6      # 6 of 10 frames
    assert pitch_check.rates(pitch_check.windowed(_s(5), 10, "vote"))[0][3] == 0.0      # 5 of 10 are no majority


def test_paired_interval_redraws_blocks_of_both_checks_together():
    rng = np.random.default_rng(3)
    old = [np.c_[np.ones(60), np.repeat(rng.random((6, 6)) * 2, 10, axis=0)] for _ in range(2)]      # flags constant inside each second
    new = [np.c_[np.ones(60), np.repeat(rng.random((6, 6)) * 2, 10, axis=0)] for _ in range(2)]
    got = pitch_check.paired(old, new)
    f = lambda s: np.c_[s[:, 1:] > s[:, :1], (s[:, 1:] <= s[:, :1]).any(1)].astype(float)
    per_block = [(f(n) - f(o)).reshape(6, 10, 7).mean(1) for o, n in zip(old, new)]
    r = np.random.default_rng(11)                             # other draws: the interval must agree up to its own noise
    draws = np.mean([b[r.integers(6, size=(20000, 6))].mean(1) for b in per_block], 0)
    lo, hi = np.percentile(draws, [2.5, 97.5], axis=0)
    ci = np.array([v["ci95"] for v in got.values()])
    assert np.abs(ci - np.c_[lo, hi]).mean() < 0.012 and (hi - lo).mean() > 0.3
    same = pitch_check.paired(old, old)
    assert all(v["ci95"] == [0.0, 0.0] for v in same.values())


def test_diagnose_against_a_second_implementation(drive):
    P2, R0, Tr = load_calib(drive)
    got = pitch_check.diagnose(drive, (P2, R0, Tr))
    pitch = got["pitch_deg"]
    fixed, share, change = [], np.zeros(3), np.zeros((3, len(pitch)))
    for ip, vp in frame_paths(drive):
        p, d = read_velodyne(vp), edge_distance_map(read_image(ip))
        e = p[depth_edge_mask(p) & (p[:, 0] > 0.5)]
        e = e[np.all([project(e, P2, R0, perturb(Tr, "x", a), W, H)[2] for a in pitch], 0)]      # in the image at every pitch
        px = [project(e, P2, R0, perturb(Tr, "x", a), W, H)[0].astype(int) for a in pitch]
        dist = np.array([d[q[:, 1], q[:, 0]] for q in px])
        fixed.append(dist.mean(1))
        b = np.digitize(height_above(e, fit_ground_plane(p)), [0.3, 1.5])
        for i in range(3):
            share[i] += (b == i).sum()
            change[i] += (dist - dist[4])[:, b == i].sum(1)
    assert got["score_mean_fixed_points"] == pytest.approx(np.mean(fixed, 0), abs=6e-4)
    for i, g in enumerate(got["score_change_by_height_above_ground"].values()):
        assert g["share_of_points"] == pytest.approx(share[i] / share.sum(), abs=6e-4)
        assert g["px_per_point"] == pytest.approx(change[i] / share[i], abs=6e-4)


# ---------- scripts/spin_check.py ----------

def _room(rng, n=1500):
    """Three flat walls and a floor seen from the origin."""
    u = lambda lo, hi: rng.uniform(lo, hi, n)
    return np.vstack([np.c_[u(-15, 15), np.full(n, 8.0), u(-1.2, 4)], np.c_[u(-15, 15), np.full(n, -8.0), u(-1.2, 4)],
                      np.c_[np.full(n, 15.0), u(-8, 8), u(-1.2, 4)], np.c_[u(-15, 15), u(-8, 8), np.full(n, -1.73)]])


def test_registration_residual_is_capped_and_leaves_out_the_ground():
    rng = np.random.default_rng(0)
    dst, src = _room(rng), _room(rng)
    _, r, n = spin_check.register(src, dst, np.eye(4), iters=10)
    assert r < 1e-3 and n == pytest.approx(4500, abs=150)                                # the three walls, not the floor
    src[:450, 1] -= 0.8                                                                  # 10 % of the wall points stand 0.8 m off
    T, r, n = spin_check.register(src, dst, np.eye(4), iters=10)
    assert r == pytest.approx(0.3 * 450 / n, rel=0.1)                                    # each counts 0.3 m, not 0.8 m
    assert np.abs(T[:3, 3]).max() < 0.005                                                # and they do not pull the pose


def test_thin_keeps_3_to_50_m():
    assert spin_check.thin(np.c_[[2.0, 4.0, 49.0, 51.0], np.zeros((4, 3))])[:, 0].tolist() == [4.0, 49.0]


def test_pair_curve_corrects_each_scan_with_its_own_motion(monkeypatch):
    seen = []
    monkeypatch.setattr(spin_check, "register", lambda src, dst, x0: seen.append((src, dst)) or (x0, 0.0, 1))
    a, b = np.array([[0.0, 10, 0, 0]]), np.array([[0.0, -10, 0, 0]])
    spin_check.pair_curve(a, b, (4.0, 0), (8.0, 0), np.eye(4))
    for f, (src, dst) in zip(spin_check.FACTORS, seen):
        assert dst[0] == pytest.approx([-0.1035 * f, 10, 0]) and src[0] == pytest.approx([0.207 * f, -10, 0])      # a quarter of 0.1035 s before and after


def test_spin_summary_sign_and_interval():
    c = np.zeros((40, 7))
    c[:, 5] = -np.random.default_rng(0).normal(0.002, 0.004, 40)      # factor +1 (clockwise) leaves less
    c[:, 1] = 0.001
    s = spin_check.summarise(c)
    d = 1000 * c[:, 5]
    assert s["best_factor"] == 1.0 and s["cw_minus_none_mm"]["mean"] == pytest.approx(d.mean(), abs=6e-3)
    assert s["ccw_minus_none_mm"]["mean"] == 1.0 and s["cw_minus_ccw_mm"]["mean"] == pytest.approx(d.mean() - 1, abs=6e-3)
    lo, hi = s["cw_minus_none_mm"]["ci95"]
    assert (hi - lo) == pytest.approx(2 * 1.96 * d.std() / np.sqrt(40), rel=0.06)
