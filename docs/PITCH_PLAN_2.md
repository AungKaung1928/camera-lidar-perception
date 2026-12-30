# Pitch -1 deg: second candidate and its rule (2026-12-24)

Written and committed before this candidate was scored on any drive other than 0005. The first candidate (object-top edges, 3 px cap) failed its rule: [PITCH_PLAN.md](PITCH_PLAN.md).

## The cause that is left

The score is the distance from a projected LiDAR edge point to the nearest image edge. For a point that lies on its own image edge this is an alignment error. For every other point it is a measure of how many image edges are around it.

In a road scene the number of image edges depends on the image row: empty sky at the top, a busy band of buildings, trees and cars around the horizon, smooth road at the bottom. It depends much less on the column. A pitch error moves every point along the rows, so it moves the unmatched points into a busier or an emptier band, and the score follows that band instead of the alignment. A yaw error moves points along the columns, where no such trend exists. This fits what was measured:

- drive 0005, plain distance: the pull to -1 deg comes from points more than 1.5 m above the ground. Moved down, they leave the sky and enter the busy band.
- three moving drives, 3 px cap: 37-64 % of the edge points are less than 0.3 m above the ground and fit best at +2 deg. Moved up, they leave the smooth road and enter the busy band. A cap does not remove the effect: the share of pixels within 3 px of an edge is still the edge density.

The signal that does carry pitch is small. Scan-order edges mark vertical object boundaries, and a vertical shift slides a point along such a boundary. Object tops carry pitch, but the lasers are about 0.4 deg apart in elevation (about 5 px) against 0.09 deg in azimuth (about 1 px), so a top is located five times more coarsely than a side. The density trend is as large as this signal or larger.

## Candidate

Remove the trend instead of capping it: score each point with the distance minus the mean distance in a square window around it (`clp.edges.local_contrast`). A constant or linear trend of the distance cancels in the difference. A point on its own edge stays clearly negative and loses that when it is shifted.

Tuned on 0005 only (`runs/pitch_tune_local.json`): 2 edge types x cap (none, 12 px) x half window (13, 25, 38 px = the shift of 1, 2 and 3 deg). The cap value 12 px is the shift of 1 deg and was fixed before tuning. Chosen by the lowest false alarm, the same choice rule as for the first candidate: **both edge types, cap 12 px, half window 13 px** (false alarm 4.5 % on 0005, today 76.6 %). This is the only candidate that is decided on.

## Decision

Same rule as in PITCH_PLAN.md, same code (`verdict` in `scripts/pitch_check.py`):

- Drives 0001, 0002 and 0013 decide: moving car, all frames, equal weight per drive. The parked drives 0060 and 0017 are reported and do not decide.
- These drives are not fresh. The first candidate was scored on them, and its per-drive result was known when this candidate was designed. This candidate was not scored on them.
- Flag rule: an error is flagged in a frame when its score is above the score of the true calibration. False alarm: the share of frames in which at least one of the six 1 deg neighbours scores no worse than the true calibration.
- Interval: 95 %, 2,000 redraws of 1 s blocks inside each drive, today and new on the same frames.

The candidate passes only if all three hold:

1. Pitch -1 deg rises: interval above 0, and it rises on at least 2 of the 3 drives.
2. None of the other five directions falls by more than its noise (interval completely below 0) or by more than 5 points.
3. The false-alarm share is not higher than today.

Pass: the result is published and the new score is offered as an option. The default of `calib_sensitivity.py` changes only if, in addition, no direction falls on any single drive of the five. Fail: the result is published as failed and nothing else changes.

Command (about 1 min, 4 threads):

```bash
C decide --edges both --cap 12 --win 13 --tag _local --drives $(D 0001 0002 0013) --parked $(D 0060 0017)   # runs/pitch_decide_local.json
```

Note (2026-12-31): this plan is left as it was written. The numbers above are the ones seen then; the LiDAR edge code had a fault at that time, see [OBJECT_TOP_CORRECTION.md](OBJECT_TOP_CORRECTION.md). The rule was not changed for the rerun.
