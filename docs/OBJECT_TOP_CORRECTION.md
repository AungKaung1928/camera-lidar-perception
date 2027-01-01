# Correction of the LiDAR edge masks (2026-12-31)

`clp/edges.py` picks the LiDAR points that are compared with image edges. Four faults were found by reading the code against real scans: the scanner has 64 lasers, the code counted 65 rings.

| fault | what it changed |
|---|---|
| object tops: the next point in azimuth on the laser above or below was used, not the nearest one, although the README says "nearest" | 19-31 % of the object-top points |
| a ring was split at 180 deg of azimuth; in the KITTI files every ring starts straight ahead, at 0 deg, so each ring number mixed two lasers | 0.02-7.1 % of the object-top points |
| the lasers were sorted by a median height angle, which points close to the car can swap; the storage order is right | 2.7 % of the object-top points on 0002, none on 0001 and 0005 |
| scan-order edges: the last point of a ring was compared with the first point of the next one, straight ahead | 1.4-3.4 % of the scan-order edge points in the image |

Shares of object-top points: drives 0001, 0002 and 0005, all scans, whole scan. The fixes are applied one after the other (ring split, laser order, nearest point); a share is the points added plus the points removed, divided by the points marked before that step. Share of scan-order edge points: all seven drives, all 800 scans, only points inside the image; here points are only removed.

The tests missed it because their made-up scans had the same wrong assumption as the code.

What was done: all 38 runs that use edges were repeated with the same settings and the same decision rules. No threshold and no setting was changed. "Pre-registered" and "written before" in the README describe the first runs; the numbers now are a rerun after a bug fix under the same rules, and drive 0046 was fresh only for its first run. The old run files are in `runs/before_fix/`.

As a check, all 38 runs were also made with a second implementation of both masks (`scripts/second_edges.py`; run files in `runs/second_implementation/`). It shares the scoring, the search and the decision scripts, so it checks the edge code, not the method.

## What changed

- Yaw with both edge types is within 0.11 deg of KITTI's on 3 of 5 drives, not 4. On 0002 one of ten frame subsets lands at the end of the grid (-2.5 deg).
- The deskew runs on 0002 show no effect. Before, the wrong spin seemed to double the yaw spread. The separate spin check uses no edges and still says clockwise.
- Today's check is weaker on the moving drives: it finds -1 deg of pitch in 47 % of the frames (55 % before) and +1 deg of yaw in 80 % (84 %).
- The recovery no longer lands on one point: three injections end 1.0 deg off in pitch, one 0.8 deg.
- With orientation-aware matching pitch is within 0.3 deg on three of five drives (two before). The fresh drive 0013 still fails, by 2.2 deg.
- In the first repair the condition "the false alarm does not rise" is met now (+1 before, -1 now). The repair still fails on its other condition.

What did not change: all three repairs fail their rule, 0046 passes its three conditions, the settings chosen on 0005 are the same, and all three held-out drives fail in pitch.

## Old and new numbers

"New" is what the code printed after these fixes, and what the README shows, except in the four deskew rows: later on the same day the inputs of the deskew changed ([plan](DESKEW_INPUTS_PLAN.md)), and the README shows that later run, at most 0.03 deg away from the values here (`runs/before_deskew_inputs/`). Optimum rows: yaw / pitch, mean +- std over ten subsets, in deg. Repair rows: yaw +1 / yaw -1 / pitch +1 / pitch -1 / roll +1 / roll -1 / false alarm, mean of 0001, 0002 and 0013.

| result | before | new | second implementation |
|---|---|---|---|
| drive 0005, frames worse at yaw +1 / -1, pitch +1 / -1, roll +1 / -1 deg (%) | 100.0 / 94.8 / 92.9 / 44.8 / 71.4 / 72.7 | 100.0 / 94.8 / 92.9 / 43.5 / 71.4 / 72.1 | 100.0 / 94.8 / 92.9 / 43.5 / 71.4 / 72.1 |
| today's check, single frames (%) | 84 / 90 / 84 / 55 / 83 / 35 / 87 | 80 / 90 / 84 / 47 / 83 / 36 / 89 | 80 / 90 / 84 / 47 / 82 / 36 / 89 |
| first repair (%) | 88 / 90 / 34 / 80 / 57 / 73 / 87 | 88 / 90 / 34 / 81 / 56 / 72 / 88 | 87 / 90 / 33 / 81 / 56 / 72 / 88 |
| second repair (%) | 93 / 91 / 70 / 84 / 67 / 78 / 59 | 94 / 93 / 73 / 84 / 65 / 75 / 61 | 94 / 93 / 71 / 85 / 65 / 75 / 61 |
| third repair (%) | 98 / 100 / 82 / 88 / 68 / 80 / 47 | 98 / 100 / 83 / 90 / 68 / 80 / 46 | 98 / 100 / 83 / 90 / 68 / 80 / 47 |
| recovery, pitch error, scan-order edges (deg) | -0.8, -0.8, -0.8, -0.8 | -1.0, -1.0, -1.0, -0.8 | -1.0, -1.0, -1.0, -0.8 |
| recovery, pitch error, with object tops (deg) | -0.4, -0.4, -0.4, -0.3 | -0.2, -0.2, -0.2, -0.3 | -0.2, -0.2, -0.2, -0.3 |
| scan-order edges, 0005 | -0.11 +- 0.03 / -0.93 +- 0.12 | -0.11 +- 0.03 / -0.95 +- 0.11 | -0.11 +- 0.03 / -0.95 +- 0.11 |
| scan-order edges, 0002 | 0.40 +- 0.60 / -1.18 +- 0.21 | 0.43 +- 0.65 / -1.27 +- 0.21 | 0.43 +- 0.65 / -1.27 +- 0.21 |
| scan-order edges, 0060 | 0.10 +- 0.00 / -2.30 +- 0.00 | 0.10 +- 0.00 / -2.30 +- 0.00 | 0.10 +- 0.00 / -2.30 +- 0.00 |
| scan-order edges, held out, 0001 | 1.80 +- 0.91 / -2.47 +- 0.06 | 1.69 +- 0.85 / -2.48 +- 0.04 | 1.69 +- 0.85 / -2.48 +- 0.04 |
| both edge types, 0005 | -0.11 +- 0.03 / -0.27 +- 0.10 | -0.11 +- 0.03 / -0.22 +- 0.04 | -0.11 +- 0.03 / -0.22 +- 0.04 |
| both edge types, 0002 | -0.11 +- 0.09 / 0.11 +- 0.14 | -0.33 +- 0.73 / 0.01 +- 0.21 | -0.33 +- 0.73 / 0.01 +- 0.21 |
| both edge types, 0060 | 0.09 +- 0.03 / -2.30 +- 0.00 | 0.09 +- 0.03 / -2.30 +- 0.00 | 0.09 +- 0.03 / -2.30 +- 0.00 |
| both edge types, held out, 0001 | -0.85 +- 0.73 / -2.50 +- 0.00 | -0.85 +- 0.73 / -2.50 +- 0.00 | -0.80 +- 0.79 / -2.50 +- 0.00 |
| both edge types, held out, 0017 | 0.10 +- 0.00 / -1.90 +- 0.00 | 0.10 +- 0.00 / -1.90 +- 0.00 | 0.10 +- 0.00 / -1.90 +- 0.00 |
| both, under 15 m, 0005 | -0.19 +- 0.05 / 0.07 +- 0.05 | -0.18 +- 0.06 / 0.06 +- 0.05 | -0.18 +- 0.06 / 0.06 +- 0.05 |
| both, under 15 m, 0002 | 0.01 +- 0.84 / -0.97 +- 0.48 | -0.17 +- 0.10 / -1.31 +- 0.43 | -0.17 +- 0.10 / -1.31 +- 0.43 |
| both, under 15 m, 0060 | 0.00 +- 0.00 / -0.20 +- 0.00 | 0.00 +- 0.00 / -0.20 +- 0.00 | 0.00 +- 0.00 / -0.20 +- 0.00 |
| both, deskew clockwise, 0002 | 0.03 +- 0.08 / 0.12 +- 0.13 | -0.19 +- 0.78 / 0.03 +- 0.21 | -0.17 +- 0.72 / 0.03 +- 0.21 |
| both, deskew wrong spin, 0002 | -0.16 +- 0.16 / 0.05 +- 0.14 | -0.36 +- 0.70 / 0.02 +- 0.22 | -0.36 +- 0.70 / 0.02 +- 0.22 |
| both, under 15 m, deskew clockwise, 0002 | 0.18 +- 0.83 / -0.95 +- 0.51 | 0.26 +- 0.52 / -1.29 +- 0.41 | 0.26 +- 0.52 / -1.32 +- 0.40 |
| both, under 15 m, deskew wrong spin, 0002 | -0.12 +- 0.85 / -0.99 +- 0.57 | -0.47 +- 0.34 / -1.34 +- 0.36 | -0.47 +- 0.34 / -1.34 +- 0.36 |
| both, ground removed, 0005 | -0.12 +- 0.04 / -0.25 +- 0.07 | -0.12 +- 0.04 / -0.23 +- 0.06 | -0.12 +- 0.04 / -0.23 +- 0.06 |
| both, ground removed, 0002 | -1.59 +- 1.07 / -1.35 +- 0.15 | -1.81 +- 0.89 / -1.38 +- 0.15 | -1.81 +- 0.89 / -1.38 +- 0.15 |
| both, ground removed, 0060 | 0.09 +- 0.03 / -2.50 +- 0.00 | 0.09 +- 0.03 / -2.50 +- 0.00 | 0.09 +- 0.03 / -2.50 +- 0.00 |
| both, ground removed, 0001 | 0.11 +- 1.67 / -2.49 +- 0.03 | 0.16 +- 1.68 / -2.49 +- 0.03 | 0.16 +- 1.68 / -2.49 +- 0.03 |
| oriented, 0005 | -0.11 +- 0.03 / -0.17 +- 0.05 | -0.10 +- 0.00 / -0.10 +- 0.00 | -0.10 +- 0.00 / -0.10 +- 0.00 |
| oriented, 0002 | -0.10 +- 0.08 / 0.24 +- 0.11 | -0.05 +- 0.08 / 0.17 +- 0.10 | -0.05 +- 0.08 / 0.17 +- 0.10 |
| oriented, 0060 | -0.11 +- 0.03 / -2.08 +- 0.12 | 0.00 +- 0.00 / -0.77 +- 0.41 | 0.00 +- 0.00 / -0.92 +- 0.54 |
| oriented, 0001 | -0.75 +- 0.69 / -2.07 +- 0.75 | -0.55 +- 0.77 / -2.15 +- 0.76 | -0.55 +- 0.77 / -2.15 +- 0.76 |
| oriented, 0017 | 0.00 +- 0.00 / -0.54 +- 0.68 | 0.00 +- 0.00 / -0.04 +- 0.08 | 0.00 +- 0.00 / -0.04 +- 0.08 |
| oriented, held out, 0013 | -0.04 +- 0.07 / 2.28 +- 0.13 | -0.05 +- 0.05 / 2.19 +- 0.18 | -0.05 +- 0.05 / 2.18 +- 0.19 |

## Beyond the limits set in advance

Before the second implementation ran, limits were fixed for how far the two may differ (0.1 deg per subset, 0.05 deg for a mean or spread, 2 frames for a flag rate, 1 point for a three-drive average). Of 1,313 comparisons 13 are beyond them:

| number | new | second implementation |
|---|---|---|
| 0060, oriented, subset 9, pitch | -0.6 deg | -2.0 deg |
| its mean and its spread (2 rows) | -0.77 +- 0.41 deg | -0.92 +- 0.54 deg |
| 0001, both, subset 6, yaw | -0.3 deg | 0.2 deg |
| its spread | 0.73 deg | 0.79 deg |
| 0002, deskew clockwise, subset 7, yaw | -2.5 deg | -2.3 deg |
| its spread | 0.78 deg | 0.72 deg |
| 0002, under 15 m, deskew clockwise, subset 5, pitch | -1.1 deg | -1.4 deg |
| first repair, 0060: pitch -1 deg found; false alarm (2 rows) | 94 %; 6 % | 88 %; 12 % |
| second repair, 0002: pitch +1 deg found | 70 % | 66 % |
| second repair, average: pitch +1 deg found; its change (2 rows) | 73 %; -12 points | 71 %; -13 points |

All are near ties. The four subsets have two optima whose scores differ by less than 0.01 px, and the frames that change sides in the two flag rates have margins below 0.02 px. Verdicts do not depend on them. A stricter line asked for identical results in the runs without object tops: the optimum and recovery runs are identical, in the main table two rows move by one frame each.

The README sentence about drive 0060 with orientation-aware matching ("eight or nine of ten subsets at -0.6 or -0.7, the others at -2.0") is a description written after both runs were seen, not a prediction.

Causes, both found after the comparison:

- KITTI stores heights in whole millimetres, and object tops must lie above -1.4 m. A point at exactly -1.400 m is dropped in 32 bit (this repo) and kept in 64 bit (second implementation). That is about 95 % of the 0.2 % of object-top points that differ. Running this repo's masks in 64 bit gives the second implementation's result for all four subsets and both flag rates.
- In 1.3 % of the ring starts (65 of 5,120) the last point of a laser lies just past 0 deg, and `ring_ids` gives it to the next ring. This is always one point. It changes about 10 of 548,003 edge points and is left as it is.

Cost of the fix: `depth_edge_mask` takes 3.7 to 4.1 ms per scan instead of 2.3 to 2.4 ms (`runs/bench_project.txt`, drive 0005, 2 CPU threads).
