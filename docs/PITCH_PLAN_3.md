# Pitch -1 deg: third candidate (a window of frames) and its rule (2026-12-24)

Written and committed before this candidate was scored on any drive other than 0005. The first two candidates failed their rule: [PITCH_PLAN.md](PITCH_PLAN.md) (object-top edges, 3 px cap), [PITCH_PLAN_2.md](PITCH_PLAN_2.md) (distance minus its local mean).

## Idea

Both earlier candidates decide in every single frame. The second one left a score in which the two pitch signs are about equal, but noisy: on three moving drives a 1 deg error is flagged in 67 to 93 % of the frames, and in 59 % of the frames at least one of the six errors is missed.

What is left of the edge-density effect changes with the scene: which rows are busy depends on what is in front of the car in that frame. A calibration error is the same in every frame. So one decision from N frames in a row should keep the error and average the scene part out.

This only helps where a direction is right in more than half of the frames. A direction that is wrong in most frames of a drive (second candidate: roll +1 deg on drive 0002, flagged in 38 %) gets worse with a window. That is the way this candidate can fail.

## Candidate

`windowed` in `scripts/pitch_check.py`. Two ways to join N frames:

- mean: average the score of each calibration over the window, then compare as before.
- vote: an error is flagged when more than half of the frames of the window flag it.

The window slides by one frame. A decision exists from frame N on.

Tuned on 0005 only (`runs/pitch_tune_window.json`): 2 scores (today's; the second candidate = both edge types, cap 12 px, half window 13 px, unchanged) x mean / vote x N = 5, 10, 20 frames. Choice rule as before: the lowest false alarm.

Result of the tuning: on today's score a window does not help (false alarm 68 to 76 %, single frame 77 %; pitch -1 deg stays at 39 to 45 %). That score is biased on 0005, and a bias does not average out. On the second candidate's score all six window settings give 0 % false alarm (single frame 4.5 %), so drive 0005 cannot choose between them.

The tie is broken without data, and this was written after the tie on 0005 was seen and before any other drive was scored: **second candidate's score, mean, N = 10 frames (1 s at 10 Hz)**. 10 frames is the block length this repo already uses for frames that depend on each other. A shorter window averages pictures that are nearly the same, a longer one answers later. Mean instead of vote, because the mean keeps how large the margin of a frame is. This is the only setting that is decided on. The other settings (N = 5, 10, 20, 30, mean and vote, both scores) are written to the run file under `not_deciding_other_settings` and do not decide.

## Fresh drive

All five other local drives were scored by the earlier candidates. One more drive of the same day and calibration is fetched for this plan: **2011_09_26_drive_0046** (486,623,395 bytes, the largest sync zip under 500 MB among the short drives 0035, 0046, 0048, 0052, 0079, 0113 of the public KITTI raw bucket; chosen by size, before any of its frames were opened). No score of this repo has been run on it. If its mean speed (OXTS) is below 1 m/s it counts as parked, is reported as such, and the next one by size (0079) is the fresh drive.

## Decision

Baseline = today's check (scan-order edges, plain distance, single frame), taken in the frames in which the window has an answer (from frame N on). So the "today" column differs a little from the earlier tables, which used all frames.

Part A, the same rule and code as plans 1 and 2 (`verdict`), on the mean of drives 0001, 0002 and 0013 (moving car, equal weight per drive; not fresh):

1. Pitch -1 deg rises: interval above 0, and it rises on at least 2 of the 3 drives.
2. None of the other five directions falls by more than its noise (interval completely below 0) or by more than 5 points.
3. The false-alarm share is not higher than today.

Interval: 95 %, 2,000 redraws of blocks inside each drive, today and new on the same frames. The block is max(10, N) frames, because window decisions that share frames are not independent. On the shortest drive (77 frames) this leaves 7 blocks, so the interval is rough.

Part B, the fresh drive on its own (`confirm`, point values, one drive is too short for an interval):

1. Pitch -1 deg is not flagged less often than today.
2. None of the other five directions falls by more than 5 points.
3. The false-alarm share is not higher than today.

The candidate passes only if A and B both hold. The parked drives 0060 and 0017 are reported and do not decide.

Pass: the result is published and the windowed check is offered as an option. The default of `calib_sensitivity.py` (single frame) is not changed in this step. Fail: the result is published as failed and nothing else changes.

Limit that holds in both cases: a window answers later. N frames at 10 Hz means the first answer after N / 10 s, and a sudden change of the calibration is seen with that delay.

Command (about 1 min):

```bash
C decide --edges both --cap 12 --win 13 --window 10 --how mean --tag _window --drives $(D 0001 0002 0013) --fresh $(D 0046) --parked $(D 0060 0017)   # runs/pitch_decide_window.json
```

Note (2026-12-31): this plan is left as it was written. The numbers above are the ones seen then; the LiDAR edge code had a fault at that time, see [OBJECT_TOP_CORRECTION.md](OBJECT_TOP_CORRECTION.md). The rule was not changed for the rerun.
