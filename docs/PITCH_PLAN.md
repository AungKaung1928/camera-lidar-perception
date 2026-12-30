# Pitch -1 deg: diagnosis, one candidate, and the rule (2026-12-24)

Written and committed before the candidate was scored on any drive other than 0005.

## Diagnosis on drive 0005 (`runs/pitch_diagnose.json`)

- Not a sign or crop bug. The sign convention is tested (`tests/test_edge_cases.py`), and points that stay in the image at every pitch from -2 to +2 deg give the same curve.
- The optimum is biased: the mean score is lowest at -1 deg (5.80 px against 6.13 px at 0).
- 18 % of the edge points are more than 10 px from any image edge, and they make up 60 % of the score. They have no matching edge, so their distance describes the image around them.
- The bias comes from points more than 1.5 m above the ground (34 % of the points): at -1 deg they get 1.4 px closer to an edge, at +1 deg 1.9 px farther. Points below 1.5 m have their optimum at 0.

## Candidate

Cap the distance of a point at a few pixels, so that a point without a match counts the same everywhere. A second option, already in the code, adds object-top edges, because a vertical shift is best seen on horizontal boundaries.

Tuned on 0005 only: 2 edge types x 7 caps (`runs/pitch_tune.json`). Chosen by the lowest false alarm: **both edge types, cap 3 px**. This is the only candidate that is decided on.

## Decision

- Drives 0001, 0002 and 0013: moving car, all frames, equal weight per drive. The parked drives 0060 and 0017 are one scene each. They are reported next to the others, but do not decide.
- These drives are not fresh: earlier scores of this repo were already tried on all of them. The capped score was not.
- Flag rule as today: an error is flagged in a frame when its score is above the score of the true calibration.
- False alarm at 0 deg: today's rule compares with the true calibration, so it is 0 at 0 deg by construction and says nothing. Used instead: the share of frames in which at least one of the six 1 deg neighbours scores no worse than the true calibration.
- Interval: 95 %, 2,000 redraws of 1 s blocks (10 frames) inside each drive, today and new on the same frames. Neighbouring frames are not independent.

The candidate passes only if all three hold:

1. Pitch -1 deg rises: interval above 0, and it rises on at least 2 of the 3 drives.
2. None of the other five directions falls by more than its noise (interval completely below 0) or by more than 5 points.
3. The false-alarm share is not higher than today.

If it fails, only the diagnosis is published.

Note (2026-12-31): this plan is left as it was written. The numbers above are the ones seen then; the LiDAR edge code had a fault at that time, see [OBJECT_TOP_CORRECTION.md](OBJECT_TOP_CORRECTION.md). The rule was not changed for the rerun.
