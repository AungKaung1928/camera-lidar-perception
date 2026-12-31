# camera-lidar-perception

[![ci](https://github.com/AungKaung1928/camera-lidar-perception/actions/workflows/ci.yml/badge.svg)](https://github.com/AungKaung1928/camera-lidar-perception/actions/workflows/ci.yml) [![license: MIT](https://img.shields.io/badge/license-MIT-blue)](LICENSE) [![Python 3.10](https://img.shields.io/badge/python-3.10-blue)](.github/workflows/ci.yml)

How much extrinsic calibration error does camera-LiDAR fusion tolerate, and can the data itself show the error without labels? Measured on real KITTI raw data (drive 2011_09_26_0005, all 154 frames, Velodyne HDL-64E into rectified camera 2).

In short:
- 1 deg of yaw or pitch error moves projected LiDAR points 12.6-15.6 px at every depth (roll: 3-6 px); 10 cm of sideways translation moves them about 10 px under 10 m and under 3 px at 20-40 m.
- With 1 deg of yaw error of either sign, objects 20 m or farther keep 82.4 % of their LiDAR points inside their camera box (+2 deg: 58.9 %, -2 deg: 56.9 %). The worst 1 deg case is pitch at -1 deg: 76.3 %.
- A label-free edge check gets worse in 100 % of the frames of drive 0005 at +1 deg of yaw and in 95 % at -1 deg. For pitch it depends on the sign: 93 % at +1 deg, 44 % at -1 deg, so a -1 deg pitch error goes unnoticed. Three repairs chosen on this drive [failed their rule on three others](#why--1-deg-of-pitch-is-missed); the third, a 1 s window of frames, passes on one fresh drive and still fails the rule. As a calibration estimator it recovers yaw within 0.11 deg on 3 of 5 drives (4 of 5 before the correction of 2026-12-31) and pitch within 0.3 deg on 2 of 5; all three pre-registered held-out drives fail in pitch, including one with an orientation-aware variant.

Correction (2026-12-23): until this date both sweeps injected positive errors only, and this README said the edge check flags 1 deg of yaw in every frame. That holds for +1 deg, not for -1 deg. Both signs are now in the run files; the positive rows did not change.

Correction (2026-12-31): the code that picks the LiDAR depth edges compared some points with the wrong neighbour. Four faults: object-top edges used the next point in azimuth on the laser above or below, not the nearest one; a ring was split at 180 deg of azimuth, but in the KITTI files it starts straight ahead; the lasers were sorted by an angle that close points can swap; and scan-order edges compared the last point of a ring with the first point of the next. All runs with edges were repeated with the same settings and the same decision rules. The three repairs still fail and all three held-out drives still fail in pitch, but yaw is within 0.11 deg of KITTI's on 3 of 5 drives, not 4, and today's check finds -1 deg of pitch in 47 % of the frames of the moving drives, not 55 %. Old and new numbers, and a second implementation as a check: [docs/OBJECT_TOP_CORRECTION.md](docs/OBJECT_TOP_CORRECTION.md). The pixel shifts, the object level and the spin check use no edges and did not change.

![calibration sensitivity](docs/calib_sensitivity.png)

## Result

Each row injects one error, with its sign, into the LiDAR-to-camera transform, expressed in the camera frame (x right, y down, z forward; pitch = about x, yaw = about y, roll = about z; +yaw moves points right in the image, +pitch moves them up). "Shift" is the mean pixel distance between each LiDAR point projected with the true and the perturbed calibration. "Edge score" is a label-free check: mean distance (px) from projected LiDAR depth edges (range jump > 0.5 m between scan neighbours) to Canny edges in the image, as a change relative to the true calibration (per frame, then averaged). "Frames worse" is the share of the 154 frames where the score got worse.

| error | size | shift, points < 10 m (px) | shift, points 20-40 m (px) | edge score change (%) | frames worse (%) |
|---|---|---|---|---|---|
| yaw | +1 deg | 15.5 | 14.3 | +36.3 | 100 |
| yaw | -1 deg | 15.6 | 14.4 | +22.2 | 95 |
| pitch | +1 deg | 13.1 | 12.6 | +16.6 | 93 |
| pitch | -1 deg | 13.1 | 12.6 | +3.6 | 44 |
| roll | +1 deg | 6.1 | 3.9 | +2.1 | 71 |
| roll | -1 deg | 6.1 | 3.9 | +4.4 | 72 |
| tx | +10 cm | 9.8 | 2.7 | +17.0 | 100 |
| tx | -10 cm | 9.8 | 2.7 | +7.9 | 88 |
| ty | +10 cm | 9.6 | 2.7 | +1.9 | 49 |
| ty | -10 cm | 9.8 | 2.7 | +4.6 | 92 |
| tz | +10 cm | 4.9 | 0.8 | +2.0 | 73 |
| tz | -10 cm | 4.9 | 0.8 | +4.1 | 82 |

All sizes (0.25-2 deg, 2-20 cm, both signs, per axis, per depth bin, spread over frames) are in `runs/calib_sensitivity.json`. `tests/test_readme.py` fails if this table drifts from that file.

What it says:
- Rotation error moves points by about f * tan(angle), nearly the same at every depth: 1 deg of pitch is 12.6 px = 721 px * tan(1 deg) (f from P_rect_02), and yaw is a bit more (14-16 px) because off-axis points move further. Translation error falls off as f * t / z, so a 10 cm error matters close up (~10 px under 10 m) and almost vanishes far away (< 3 px at 20-40 m). A far pedestrian is safe from a small translation error and not from a small rotation error.
- The edge score reacts most to yaw: worse in 100 % of frames at +1 deg and 95 % at -1 deg. For x-translation it is 100 % at +10 cm and 88 % at -10 cm. Roll changes the score by less than 5 % at 1 deg, with either sign.
- At these sizes, up-down errors are caught in one direction only. Points moved up (+1 deg of pitch, -10 cm of ty) make the score worse in 93 % and 92 % of frames; points moved down (-1 deg of pitch, +10 cm of ty) in 44 % and 49 %. The score's own pitch optimum on this drive is 1.0 deg off KITTI's on the negative side (recovery section below), so a negative pitch error moves toward it: the mean score falls from 6.10 px at the true calibration to 5.75 px at -1 deg. The table still shows a rise there because it averages the change per frame.
- The depth edges come from jumps along a horizontal scan ring, so they mark mostly vertical object boundaries; a vertical shift slides many points along those boundaries instead of off them. That fits the smaller change for pitch than for yaw.

## Why -1 deg of pitch is missed

Added 2026-12-24 (`scripts/pitch_check.py diagnose`, `runs/pitch_diagnose.json`). It is not a sign or crop error: the signs are tested, and points that stay in the image at every pitch from -2 to +2 deg give nearly the same curve (frames worse: at most 3 points apart). The score itself is biased on drive 0005:
- 18 % of the edge points lie more than 10 px from any image edge. They have no match, but they make up 59 % of the score.
- The pull comes from points more than 1.5 m above the ground (34 % of the points). At -1 deg they get 1.4 px closer to an image edge on average, at +1 deg 1.9 px farther. Lower points have their optimum at 0 deg.

I tried one repair: add object-top edges and count no point as farther than 3 px. It was chosen on drive 0005, where it flags -1 deg of pitch in 97 % of the frames instead of 44 %. The decision rule was written down before the other drives were scored ([docs/PITCH_PLAN.md](docs/PITCH_PLAN.md)). **It failed**, so the check above is unchanged. Share of frames flagged (%), mean of the three moving drives 0001, 0002 and 0013:

| error | today | object tops + 3 px cap | change (95 % interval) |
|---|---|---|---|
| yaw +1 deg | 80 | 88 | +8 (-2 to +17) |
| yaw -1 deg | 90 | 90 | -1 (-6 to +4) |
| pitch +1 deg | 84 | 34 | -51 (-62 to -41) |
| pitch -1 deg | 47 | 81 | +35 (+19 to +50) |
| roll +1 deg | 83 | 56 | -27 (-38 to -15) |
| roll -1 deg | 36 | 72 | +36 (+26 to +47) |
| false alarm at 0 deg | 89 | 88 | -1 (-9 to +8) |

"False alarm" here is the share of frames in which at least one of the six 1 deg errors scores no worse than the true calibration. Today's rule compares with the true calibration, so it cannot raise an alarm at 0 deg by itself. The intervals redraw 1 s blocks of frames, because neighbouring frames are not independent.

Per drive, flagged frames (%), today → repair:

| drive | pitch +1 deg | pitch -1 deg | false alarm |
|---|---|---|---|
| 0001 | 100 → 21 | 30 → 70 | 88 → 85 |
| 0002 | 100 → 69 | 18 → 74 | 94 → 86 |
| 0013 | 53 → 10 | 93 → 100 | 85 → 94 |
| 0060 (parked) | 100 → 100 | 0 → 94 | 100 → 6 |
| 0017 (parked) | 100 → 100 | 0 → 100 | 100 → 0 |

- The repair fixes -1 deg by losing +1 deg. The blind side moves to the other sign.
- Likely reason, looked at after the decision: on the three moving drives, 37-64 % of the edge points are less than 0.3 m above the ground (18 % on 0005), and with the capped score these points fit best at +2 deg on 0001 and 0013, the end of the range tried, and at +1.5 deg on 0002 (on 0005 also at +2 deg, but there they are few). This is a correlation, not a tested cause.
- It works on the two parked drives, but each of them is one scene.
- Today's check is weaker on other drives than on 0005: on the three moving drives at least one 1 deg error goes unnoticed in 85-94 % of the frames.

### Second repair: remove the edge-density trend

Added 2026-12-24 (`runs/pitch_tune_local.json`, `runs/pitch_decide_local.json`, rule in [docs/PITCH_PLAN_2.md](docs/PITCH_PLAN_2.md), written before the other drives were scored). **It failed too**, on one condition of three, so the check is still unchanged.

The idea comes from the two findings above. A point without a matching image edge measures how many edges are around it, and in a road scene that changes with the image row: empty sky, a busy band at the horizon, smooth road. A pitch error moves points along the rows, so the score follows the band. The repair scores each point with its distance minus the mean distance in a 27 px square around it (`clp.edges.local_contrast`), so a constant or linear trend cancels. Tuned on drive 0005 (both edge types, distance capped at 12 px, half window 13 px), it flags -1 deg of pitch in 100 % of the frames there, with a false alarm of 3.9 %. Same rule and drives as for the first repair, mean of 0001, 0002 and 0013:

| error | today | local contrast | change (95 % interval) |
|---|---|---|---|
| yaw +1 deg | 80 | 94 | +14 (+6 to +22) |
| yaw -1 deg | 90 | 93 | +3 (-2 to +8) |
| pitch +1 deg | 84 | 73 | -12 (-23 to -2) |
| pitch -1 deg | 47 | 84 | +37 (+25 to +50) |
| roll +1 deg | 83 | 65 | -17 (-29 to -5) |
| roll -1 deg | 36 | 75 | +39 (+30 to +50) |
| false alarm at 0 deg | 89 | 61 | -28 (-37 to -19) |

| drive | pitch +1 deg | pitch -1 deg | false alarm |
|---|---|---|---|
| 0001 | 100 → 63 | 30 → 86 | 88 → 66 |
| 0002 | 100 → 70 | 18 → 75 | 94 → 78 |
| 0013 | 53 → 85 | 93 → 91 | 85 → 40 |
| 0060 (parked) | 100 → 100 | 0 → 100 | 100 → 0 |
| 0017 (parked) | 100 → 100 | 0 → 100 | 100 → 0 |

- Condition 1 holds (pitch -1 deg rises, on 2 of 3 drives) and condition 3 holds (fewer false alarms). Condition 2 fails: pitch +1 deg and roll +1 deg fall by more than 5 points, and their intervals are below 0.
- It is closer than the first repair: the weaker pitch direction is at 73 % (today 47 %, first repair 34 %). But at least one 1 deg error still goes unnoticed in 61 % of the frames of a moving drive, so it is not a usable alarm on single frames.
- What this says about the cause: removing the density trend makes the two pitch signs more equal, so the trend is a real part of the bias. It does not create a strong pitch signal. Object tops are located only to about 0.4 deg (the spacing of the lasers, about 5 px), and that is close to the size of the error that should be detected.
- These drives were not fresh: the first repair had been scored on them before this one was designed.

### Third repair: one decision from a window of frames

Added 2026-12-24 (`runs/pitch_tune_window.json`, `runs/pitch_decide_window.json`, rule in [docs/PITCH_PLAN_3.md](docs/PITCH_PLAN_3.md), written before any drive other than 0005 was scored). **It failed as well**, on the same condition as the second repair, so the check is still unchanged.

The idea: what is left of the edge-density effect depends on the scene of each frame, and a calibration error is the same in every frame. So the scores of the second repair are averaged over 10 frames in a row (1 s at 10 Hz) before they are compared. On drive 0005 every window length from 5 to 20 frames gives 0 % false alarm, so 0005 could not choose the length; 10 frames was fixed without data before the other drives were scored. "Today" is the single-frame check in the frames in which the window has an answer. Mean of 0001, 0002 and 0013:

| error | today | window of 10 | change (95 % interval) |
|---|---|---|---|
| yaw +1 deg | 80 | 98 | +18 (+10 to +25) |
| yaw -1 deg | 90 | 100 | +10 (+6 to +13) |
| pitch +1 deg | 84 | 83 | -1 (-14 to +11) |
| pitch -1 deg | 47 | 90 | +44 (+30 to +57) |
| roll +1 deg | 81 | 68 | -13 (-26 to -1) |
| roll -1 deg | 35 | 80 | +45 (+34 to +58) |
| false alarm at 0 deg | 90 | 46 | -43 (-54 to -32) |

| drive | pitch +1 deg | pitch -1 deg | roll +1 deg | false alarm |
|---|---|---|---|---|
| 0001 | 100 → 70 | 32 → 89 | 97 → 85 | 87 → 41 |
| 0002 | 100 → 79 | 15 → 82 | 62 → 24 | 97 → 88 |
| 0013 | 53 → 100 | 93 → 100 | 84 → 96 | 85 → 10 |
| 0046 (fresh) | 49 → 100 | 82 → 100 | 51 → 93 | 91 → 7 |
| 0060 (parked) | 100 → 100 | 0 → 100 | 1 → 100 | 100 → 0 |
| 0017 (parked) | 100 → 100 | 0 → 100 | 0 → 100 | 100 → 0 |

- Part A (the rule of the first two repairs, on 0001, 0002 and 0013) fails on condition 2: roll +1 deg falls by more than 5 points and its interval is below 0. The cause is one drive. On 0002 the second repair's score prefers +1 deg of roll in most frames, and averaging a preference that is there in most frames makes it stronger: 62 → 24 %. Pitch -1 deg rises on 3 of 3 drives, pitch +1 deg no longer falls by more than its noise, and the false alarm drops from 90 to 46 %.
- Part B, a fresh drive: 0046 (125 frames, 3.7 m/s, same day and calibration) was downloaded for this test and chosen by file size before any of its frames were opened. No earlier score of this repo had been run on it. (The table shows the rerun of 2026-12-31; it passed in the first run too.) It passes all three of its conditions: every error is flagged in at least 93 % of the decisions, false alarm 91 → 7 %. Both parts were required, so the candidate fails.
- It is one fresh drive, and a slow one. The three faster drives still miss at least one 1 deg error in 46 % of the decisions.
- A window answers later: 10 frames at 10 Hz is 1 s before the first answer, and a sudden change of the calibration is seen with that delay.

The other window lengths were written to the same run file and do **not** decide (second repair's score, mean over the window; 1 frame = the second repair itself, all frames):

| frames | pitch +1 deg | pitch -1 deg | roll +1 deg | false alarm | false alarm, fresh 0046 |
|---|---|---|---|---|---|
| 1 | 73 | 84 | 65 | 61 | 20 |
| 5 | 79 | 88 | 66 | 54 | 12 |
| 10 | 83 | 90 | 68 | 46 | 7 |
| 20 | 84 | 97 | 68 | 44 | 0 |
| 30 | 94 | 100 | 67 | 43 | 0 |

A longer window lowers the false alarm, but roll +1 deg stays at about two thirds at every length: that part is a bias on drive 0002, and a bias does not average out.

## Object level

`scripts/box_fusion.py` uses the KITTI tracklet 3D boxes (668 object-frames from 14 of the drive's 15 tracked objects: 282 van, 211 car, 154 cyclist, 21 pedestrian; at least 20 LiDAR points each; frames where a box corner is behind the camera or left of or above the image are skipped, which leaves one car out entirely; so are frames where the 2D box is smaller than 100 px^2 or fewer than 20 of the object's points land in the image). The 2D box is the true-calibration projection of the 3D box, i.e. a perfect camera detector. "Points kept" = share of the object's own LiDAR points (those in the image at the true calibration) that still land inside its 2D box after the error.

| error | size | points kept, objects < 20 m | points kept, objects >= 20 m |
|---|---|---|---|
| yaw | +1 deg | 0.938 | 0.824 |
| yaw | -1 deg | 0.961 | 0.824 |
| pitch | +1 deg | 0.940 | 0.814 |
| pitch | -1 deg | 0.950 | 0.763 |
| yaw | +2 deg | 0.779 | 0.589 |
| yaw | -2 deg | 0.820 | 0.569 |
| tx | +10 cm | 0.987 | 0.995 |
| tx | -10 cm | 0.998 | 0.991 |
| ty | +20 cm | 0.957 | 0.943 |
| ty | -20 cm | 0.950 | 0.930 |

Correction (2026-12-29): until this date the share was taken over the object's points in the image after the error, so a point pushed out of the image was not counted as lost and a point that entered it was added. Largest change: +2 deg of yaw under 20 m, 0.822 before, 0.779 now. Objects at 20 m or more and the depth errors did not change.

Far objects are smaller in the image, so the same angular error pushes a larger share of their points out of the box: at 2 deg of yaw, 41 % (+2 deg) or 43 % (-2 deg) of a far object's points fall outside. This holds for both signs. The median depth from "LiDAR points inside the camera box" is 0.54 m off at the true calibration for far objects and 3.46 m off at +1 deg of pitch. The box also holds points that are not on the object. At the true calibration they are mixed for far objects: on average 56 % lie more than 1 m nearer than the object and 34 % more than 1 m farther. At +1 deg of pitch 83 % lie nearer, as expected when the points move up in the image and those in front of the object enter the box, and the depth is too short in all 201 far object-frames (11 objects). Under 20 m at the true calibration it is the other way round: 68 % lie farther and the depth is too long in 398 of 467. This median depends on the sign: at -1 deg of pitch it is 0.39 m for far objects, while for objects under 20 m it rises from 0.59 to 1.14 m. Rows are in `runs/box_fusion.json`, the signs in `runs/box_sign.json` (added 2026-12-28); the 668 object-frames are correlated (14 objects), so read them as 14 objects, not 668 samples.

## Recovering the error without labels

`scripts/recover_calib.py` injects a yaw/pitch error into the calibration, then grid-searches the correction (yaw x pitch, +-2.5 deg, 0.1 deg steps) that minimises the mean edge score over 16 frames (every 10th).

| injected yaw, pitch (deg) | yaw error after search (deg) | pitch error after search (deg) | pitch error, with object-top edges (deg) |
|---|---|---|---|
| 1.0, 0.0 | -0.1 | -1.0 | -0.2 |
| 0.0, 1.0 | -0.1 | -1.0 | -0.2 |
| -0.7, 0.5 | -0.1 | -1.0 | -0.2 |
| 2.0, -1.0 | -0.1 | -0.8 | -0.3 |

Errors are against KITTI's calibration. Yaw comes back to within 0.1 deg (one grid step) every time. In pitch, three of the four injections land 1.0 deg from KITTI's value, where the search on KITTI's own calibration lands too, and the fourth lands 0.8 deg off. So the search undoes the injected error to within 0.2 deg, but the edge score's optimum sits 1.0 deg off in pitch; with object-top edges added (last column, same 16 frames, yaw unchanged) it sits 0.2-0.3 deg off. About 70 s on one CPU thread.

### Is the pitch offset KITTI's error or the score's?

Is that offset KITTI's error or the score's? `scripts/score_optimum.py` finds the score optimum on 10 disjoint frame subsets of three drives that share one calibration file:

Scan-order edges only (the score used above):

| drive | speed (m/s) | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|---|
| 0005 | 4.5 | -0.11 +- 0.03 | -0.95 +- 0.11 |
| 0002 | 10.4 | 0.43 +- 0.65 | -1.27 +- 0.21 |
| 0060 | 0.0 | 0.10 +- 0.00 | -2.30 +- 0.00 |

Plus object-top edges (`--edges both`: a non-ground point more than 0.5 m closer than the nearest point on the laser above or below it):

| drive (both) | speed (m/s) | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|---|
| 0005 | 4.5 | -0.11 +- 0.03 | -0.22 +- 0.04 |
| 0002 | 10.4 | -0.33 +- 0.73 | 0.01 +- 0.21 |
| 0060 | 0.0 | 0.09 +- 0.03 | -2.30 +- 0.00 |

(mean +- std over 10 disjoint frame subsets; 0060 is a parked car, so its subsets are one scene and its std says nothing.) With scan-order edges alone, one calibration gives three different pitch optima, so that offset is a bias of the score, not a KITTI calibration error. Adding horizontal edges moves the two driving sequences to within 0.3 deg of KITTI's pitch; a held-out drive below does not follow. Yaw does not agree across them: on 0002 nine of the ten subsets lie within 0.2 deg of KITTI's yaw and one lands at -2.5 deg, the end of the grid, where the score is almost as good (5.46 px against 5.49 px near 0). The parked scene stays at -2.3 deg pitch with either score; one static view, cause not found.

Where does the parked-scene offset come from? Keeping only edge points closer than 15 m (`--max-range 15`, both edge types):

| drive (both, < 15 m) | speed (m/s) | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|---|
| 0005 | 4.5 | -0.18 +- 0.06 | 0.06 +- 0.05 |
| 0002 | 10.4 | -0.17 +- 0.10 | -1.31 +- 0.43 |
| 0060 | 0.0 | 0.00 +- 0.00 | -0.20 +- 0.00 |

Near points alone put the parked scene and drive 0005 within 0.2 deg of KITTI's calibration, so in those scenes the far edge points (hedges, trees) caused the offset. On the fast drive 0002 near-only is worse: pitch is 1.3 deg off and scatters by 0.4 deg between subsets (yaw stays at -0.17 +- 0.10 deg). That drive is not short of near edge points (in the image, 304 per frame vs 188 in 0060 on every 10th frame, 252 vs 176 over all frames; `runs/drive_stats.json`).

Is it LiDAR motion distortion? At 10 m/s the car moves about 1 m during one 0.1 s sweep, and KITTI raw scans are not motion-compensated. `--spin 1` moves every point to the scan stamp (scanner facing forward) using the OXTS forward speed and yaw rate (Velodyne spinning clockwise); `--spin -1` is the same correction with the wrong spin, as a control. Drive 0002, both edge types:

| deskew on 0002 | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|
| all ranges, clockwise | -0.18 +- 0.78 | 0.01 +- 0.20 |
| all ranges, wrong spin | -0.39 +- 0.69 | 0.02 +- 0.22 |
| < 15 m, clockwise | 0.28 +- 0.51 | -1.30 +- 0.40 |
| < 15 m, wrong spin | -0.47 +- 0.33 | -1.34 +- 0.38 |

With all ranges these runs show no effect of deskew: the yaw spread is 0.73 deg without it, 0.78 deg clockwise and 0.69 deg with the wrong spin, each time because of the same one subset. Deskew does not rescue the near-only score on 0002, so motion distortion is not why near-only fails there. Cause open.

Which inputs does the deskew use? Three were checked on 2026-12-31 ([plan](docs/DESKEW_INPUTS_PLAN.md), `runs/time_check.json`). The sideways speed of OXTS is left out, because scan pairs of the five moving drives fit worse with it. A sweep lasts 0.1035 s (start to end stamp), not 0.1 s. The points go to the scan stamp, not to the stamp of camera 2, which is 10.5 ms later. The two turning drives (0005, 0046) decide this: their depth edges lie closest to the image edges at 0 ms, and with the next image, one sweep later, at 105 and 100 ms. Moving the points on by the 10.5 ms puts the depth edges 0.08 and 0.10 px further away on these two. The three straight drives cannot tell the time. Correction 2026-12-31: this text first said that the control over all five drives passed (86 ms on average, limit 83 to 123) and that 10.5 ms was worse on 5 of 5 drives. On the straight drives the best time with the next image is the first one tried (60 ms). On 0001 the best time with its own image is also the first one tried (-40 ms), so the 100 ms between the two come from the ranges, not from the images. Without 0001 the average is 82.5 ms and the control fails, so the plan's rule over five drives decides nothing. The target stays the scan stamp, as the plan says for that case. The new inputs move the four rows above by at most 0.03 deg and change no conclusion (before: `runs/before_deskew_inputs/`).

Which way does the scanner spin? The readme of KITTI's raw-data devkit says counter-clockwise, and the runs above do not decide it, so the scans were asked directly, with the [rule written first](docs/SPIN_PLAN.md) (2026-12-27). Two scans about 5 m of driving apart are corrected the same way and registered onto each other; the right correction leaves the smallest mean distance between them (20 pairs per drive, `runs/spin_check.json`):

| drive | speed (m/s) | yaw rate (rad/s) | clockwise (mm) | none (mm) | counter-clockwise (mm) | clockwise minus none, 95 % | clockwise minus counter-clockwise, 95 % |
|---|---|---|---|---|---|---|---|
| 0002 | 10.4 | 0.04 | 48.4 | 49.2 | 51.6 | -0.8 (-1.3 to -0.3) | -3.2 (-4.7 to -1.9) |
| 0001 | 9.7 | 0.01 | 41.3 | 41.8 | 42.8 | -0.5 (-0.7 to -0.4) | -1.5 (-1.9 to -1.1) |
| 0013 | 11.7 | 0.02 | 51.7 | 52.9 | 55.5 | -1.1 (-1.5 to -0.8) | -3.7 (-5.1 to -2.5) |
| 0046 | 3.7 | 0.19 | 40.0 | 63.2 | 85.2 | -23.1 (-33.2 to -13.8) | -45.1 (-60.2 to -30.8) |
| 0005 | 4.5 | 0.15 | 61.2 | 69.6 | 81.1 | -8.4 (-12.6 to -4.9) | -19.9 (-29.1 to -12.4) |
| 0060 | 0.0 | 0.00 | 19.3 | 19.3 | 19.3 | +0.0 (-0.0 to +0.1) | +0.0 (-0.1 to +0.1) |
| 0017 | 0.0 | 0.00 | 22.8 | 22.8 | 22.8 | -0.0 (-0.0 to +0.0) | -0.0 (-0.0 to +0.0) |

Clockwise fits best on all four deciding drives (0002, 0001, 0013, 0046), so both statements above hold: the scans are not motion-compensated, and seen from above the azimuth falls with time (x forward, y left). Correcting by half or by 1.5 times the sweep fits worse than the full correction on each of them. Drive 0005 was the trial drive and does not decide; the last two are parked cars, where the correction must not matter and does not. On the straight, fast drives clockwise beats no correction by only about 1 mm in a residual of 41 to 52 mm; the turning drive 0046 shows it clearly.

### Held-out drives

Held-out test. Before downloading drive 2011_09_26_0001 (108 frames, 9.7 m/s, same calibration file) I wrote down the setting (both edge types, all ranges, no deskew) and the prediction: yaw within 0.2 deg and pitch within 0.3 deg of KITTI's calibration. The prediction failed:

| held-out drive | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|
| 0001, both edge types (pre-registered) | -0.85 +- 0.73 | -2.50 +- 0.00 |
| 0001, scan-order edges only | 1.69 +- 0.85 | -2.48 +- 0.04 |
| 0017, both edge types (pre-registered, parked car) | 0.10 +- 0.00 | -1.90 +- 0.00 |

Pitch sits at the -2.5 deg end of the search grid in every subset, so the score has no usable optimum on this drive. In pitch, adding object tops held on 2 of the 4 drives (0005, 0002) and failed on the held-out one; in yaw 0002 is no longer within 0.2 deg. A second held-out drive, 0017 (a parked car, so one scene), fails the same way in pitch (-1.90 deg) while yaw lands at 0.10 deg. Over all five drives with both edge types, yaw is within 0.11 deg of KITTI's calibration on three (0005, 0060, 0017), pitch within 0.3 deg on two (0005, 0002).

Why 0001 fails: in its first frame, edge points sit at the right calibration (overlay checked by eye), but most of them lie on the gravel and grass of a tram track beside the road, and moving them down onto the textured gravel lowers the score. The share of edge points within 0.3 m of a RANSAC ground plane follows the failures (0005: 0.13, 0060: 0.28, 0002: 0.33, 0001: 0.66; every 20th frame, `scripts/ground_share.py`). Removing those points (`--min-height 0.3`) made things worse, not better (pitch on 0060 -2.50, on 0001 -2.49, yaw on 0002 -1.81 +- 0.89 deg; `runs/score_optimum_both_ground03.json`), so ground texture is part of the story but dropping the ground is not the fix.


Last idea, orientation-aware matching (`--edges oriented`): scan-order LiDAR edges mark vertical boundaries, so they are scored only against vertical image edges; object-top edges only against horizontal ones. On the five drives above:

| drive (oriented) | speed (m/s) | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|---|
| 0005 | 4.5 | -0.10 +- 0.00 | -0.10 +- 0.00 |
| 0002 | 10.4 | -0.05 +- 0.08 | 0.17 +- 0.10 |
| 0060 | 0.0 | 0.00 +- 0.00 | -0.77 +- 0.41 |
| 0001 | 9.7 | -0.55 +- 0.77 | -2.15 +- 0.76 |
| 0017 | 0.0 | 0.00 +- 0.00 | -0.04 +- 0.08 |

Compared with both edge types, pitch moves toward KITTI on four drives (worse on 0002: 0.01 to 0.17 deg) and is within 0.3 deg on three (0005, 0002, 0017). It still misses by 0.8 to 0.9 deg on 0060 (eight or nine of ten subsets at -0.6 or -0.7, the others at -2.0; two implementations) and by 2.2 deg on 0001. Pre-registered on a fresh drive, 0013 (144 frames, 11.7 m/s), with the same prediction as before:

| held-out 0013 (oriented, pre-registered) | yaw optimum (deg) | pitch optimum (deg) |
|---|---|---|
| 0013 | -0.05 +- 0.05 | 2.19 +- 0.18 |

Yaw passes; pitch fails, this time by +2.2 deg. Three held-out drives, three pitch failures.

As built, the edge score detects a 1 deg yaw error of either sign on drive 0005 (worse in 95 to 100 % of frames, table at the top) and estimates yaw on most drives. It misses a -1 deg pitch error there, and it is not a reliable pitch estimator across scenes.

## Reproduce

Python 3.10 (the CI version) with its venv module (Ubuntu: `sudo apt install python3-venv`), plus `curl` and `unzip` for the data.

```bash
git clone https://github.com/AungKaung1928/camera-lidar-perception && cd camera-lidar-perception
python3 -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
./verify.sh                                  # unit tests, synthetic fixtures, no data needed
scripts/download_kitti.sh data/kitti         # drive 0005 + calib, 646 MB, sha256-checked
K=data/kitti/2011_09_26
PYTHONPATH=. python scripts/calib_sensitivity.py --drive $K/2011_09_26_drive_0005_sync --calib $K
PYTHONPATH=. python scripts/plot_sensitivity.py
PYTHONPATH=. python scripts/box_fusion.py --drive $K/2011_09_26_drive_0005_sync --calib $K   # ~1 min
PYTHONPATH=. python scripts/recover_calib.py --drive $K/2011_09_26_drive_0005_sync --calib $K  # ~70 s; add --edges both --out runs/recover_calib_both.json for the last column
```

The score-optimum tables need five more drives (2.2 GB of zips, same checksum check; `DRY_RUN=1` in front lists URLs and sizes without fetching). Each line writes the run file named in `--out`:

```bash
scripts/download_kitti.sh data/kitti 0002 0060 0001 0017 0013
D() { for d in "$@"; do printf '%s ' $K/2011_09_26_drive_${d}_sync; done; }
S() { PYTHONPATH=. python scripts/score_optimum.py --calib $K "$@"; }
S --drives $(D 0005 0002 0060)                                                      # runs/score_optimum.json, ~2 min
S --drives $(D 0005 0002 0060) --edges both --out runs/score_optimum_both.json      # ~5 min
S --drives $(D 0005 0002 0060) --edges both --max-range 15 --out runs/score_optimum_both_near15.json
S --drives $(D 0002) --edges both --spin 1 --out runs/deskew_0002_both_spin1.json
S --drives $(D 0002) --edges both --spin -1 --out runs/deskew_0002_both_spin-1.json
S --drives $(D 0002) --edges both --max-range 15 --spin 1 --out runs/deskew_0002_both_near15_spin1.json
S --drives $(D 0002) --edges both --max-range 15 --spin -1 --out runs/deskew_0002_both_near15_spin-1.json
S --drives $(D 0001) --edges both --out runs/heldout_0001_both.json
S --drives $(D 0001) --out runs/heldout_0001_ring.json
S --drives $(D 0017) --edges both --out runs/heldout_0017_both.json
S --drives $(D 0005 0002 0060 0001) --edges both --min-height 0.3 --out runs/score_optimum_both_ground03.json
S --drives $(D 0005 0002 0060 0001 0017) --edges oriented --out runs/score_optimum_oriented.json
S --drives $(D 0013) --edges oriented --out runs/heldout_0013_oriented.json
PYTHONPATH=. python scripts/ground_share.py --calib $K --drives $(D 0005 0060 0002 0001)  # runs/ground_share.json
PYTHONPATH=. python scripts/drive_stats.py --calib $K --drives $(D 0005 0002 0060 0001 0017 0013)  # runs/drive_stats.json: speeds, near edge point counts
```

The pitch section uses the same drives (about 1 min in total):

```bash
C() { PYTHONPATH=. python scripts/pitch_check.py "$@" --calib $K; }
C diagnose --drives $(D 0005 0001 0002 0013 0060 0017)                            # runs/pitch_diagnose.json
C tune --drives $(D 0005)                                                         # runs/pitch_tune.json
C decide --edges both --cap 3 --drives $(D 0001 0002 0013) --parked $(D 0060 0017)  # runs/pitch_decide.json
C tune --drives $(D 0005) --wins 13 25 38 --tag _local                              # runs/pitch_tune_local.json
C decide --edges both --cap 12 --win 13 --tag _local --drives $(D 0001 0002 0013) --parked $(D 0060 0017)  # runs/pitch_decide_local.json
scripts/download_kitti.sh data/kitti 0046                                         # the fresh drive of the third repair, 487 MB
C tune --drives $(D 0005) --windows 5 10 20 --tag _window                         # runs/pitch_tune_window.json
C decide --edges both --cap 12 --win 13 --window 10 --how mean --tag _window --drives $(D 0001 0002 0013) --fresh $(D 0046) --parked $(D 0060 0017)  # runs/pitch_decide_window.json, ~2 min
```

The spin check needs all seven drives (about 1 min on 5 processes), the time check the five moving ones (about 1 min on one):

```bash
PYTHONPATH=. python scripts/spin_check.py --drives $(D 0005 0002 0001 0013 0046 0060 0017) --jobs 5   # runs/spin_check.json
PYTHONPATH=. python scripts/time_check.py --calib $K --drives $(D 0001 0002 0005 0013 0046)   # runs/time_check.json
```

The sweep takes about 1 min on 2 CPU threads and rewrites `runs/calib_sensitivity.json`. No step is random (every frame or a fixed frame stride; the RANSAC ground fit uses a fixed seed), so reruns give the same numbers.

## Code

- `clp/project.py`: u ~ P_rect_02 · R_rect_00 · Tr_velo_to_cam · X, drops points behind the camera or outside the image; `perturb` left-multiplies an error in the camera frame.
- `clp/tracklets.py`: tracklet XML reader, point-in-3D-box, box corners.
- `clp/edges.py`: scan-order and cross-ring LiDAR edge masks, Canny distance maps (plain and split by edge orientation), edge score (after Levinson and Thrun, RSS 2013).
- `clp/ground.py`: RANSAC ground plane and height above it. `clp/deskew.py`: sweep motion compensation from OXTS speed and yaw rate.
- `scripts/recover_calib.py`, `scripts/score_optimum.py`: grid search over yaw x pitch; `scripts/ground_share.py`: ground-share diagnostic; `scripts/drive_stats.py`: the drive speeds and near edge point counts quoted above.
- `scripts/spin_check.py`: registers scan pairs under each sweep correction to find the spin direction. `scripts/time_check.py`: moves the scan's edge points on in time to see which moment the image shows.
- `scripts/pitch_check.py`: diagnosis, tuning and decision for the -1 deg pitch miss.
- `scripts/second_edges.py`: a second implementation of both edge masks; it runs any of the scripts above on its own masks (used in [the correction](docs/OBJECT_TOP_CORRECTION.md)).
- `tests/`: a hand-computed pixel for a known point, rectification rotation applied, yaw shift equals f · tan(angle), edge score on a synthetic step image, ground plane on a tilted synthetic road, deskew of a simulated moving sensor, edge cases (empty cloud, points behind the camera, image border, degenerate calibration), the grid search on a synthetic rectangle, the download checksum table against `data/MANIFEST.md`, and every README table checked against its JSON.

## Limits

- Sensitivity and object numbers come from one drive (residential, 154 frames); the score-optimum checks add drives 0002, 0060, 0001, 0017 and 0013. Other scenes, especially open roads with few vertical edges, may give different edge-score numbers.
- The KITTI calibration is the reference, so the true error is "relative to KITTI's calibration", which has its own residual error.
- One error axis at a time; combined errors are not measured.
- Synced and rectified data, camera 2 only. Sweep motion compensation (`clp/deskew.py`) is only used in the 0002 deskew check, the spin check and the time check, constant speed and yaw rate over the sweep.
- Recovery searches yaw and pitch only, on a 0.1 deg grid; roll and translation are not recovered. Pitch fails on all three held-out drives (0001, 0017, 0013).

## Data and licence

Code: MIT (LICENSE). Data: KITTI raw, CC BY-NC-SA 3.0, not redistributed here; download it from the source with the script above. Non-commercial use only.

A. Geiger, P. Lenz, C. Stiller, R. Urtasun. Vision meets Robotics: The KITTI Dataset. International Journal of Robotics Research (IJRR), 2013.
