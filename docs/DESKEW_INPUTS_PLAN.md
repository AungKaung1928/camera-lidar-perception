# Which sideways speed, sweep length and target time should the deskew use? (plan, 2026-12-31)

Written and committed before any image score of section 3 was computed. Sections 1 and 2 use results that were already known; that is said there.

`clp/deskew.py` moves every point of a sweep to one moment. It takes three inputs from KITTI that were never tested here.

## 1. Sideways speed `vl` (OXTS field 9): already measured, no new rule

`dataformat.txt` calls it the leftward speed. Registration of scan pairs of the five moving drives (5 and 10 frames apart) was run before this plan, on 2026-12-31. Sideways shift left over in cm, scans 10 frames apart, when the car's path uses `vl` as leftward / not at all / as rightward:

| drive | leftward (the code) | not used | rightward |
|---|---|---|---|
| 0001 | 4.2 | 1.3 | 2.1 |
| 0002 | 3.9 | 2.7 | 1.9 |
| 0005 | 10.1 | 4.1 | 4.2 |
| 0013 | 6.6 | 1.0 | 6.9 |
| 0046 | 8.9 | 4.8 | 1.9 |

The code's reading is the worst or level with the worst on every drive. Rightward is no safe replacement (0013). Decision: `vl` is not used. This choice was made after seeing the table.

## 2. Sweep length: read from the time stamps

The start and end stamps are 103.2 to 103.6 ms apart (median per drive), the code uses 100 ms. Decision: 0.1035 s. No score decides this.

## 3. Target time: scan stamp or image stamp?

The code moves points to the scan stamp (scanner facing forward), the moment at which the cameras are triggered according to Geiger et al. 2013. The stamp of camera 2 is 10.5 ms later on all seven drives. The stamp of camera 0 is 16.7 ms later, although all cameras share one trigger, so at least one of the two stamps contains a delay that is not exposure.

Check (`scripts/time_check.py`): every scan is deskewed to the scan stamp, its edge points (both edge types) are selected once, and the points are then moved on by tau with the car's speed and yaw rate. Score: mean distance to the image edges with KITTI's calibration, over the points that are inside the image for every tau. All frames of the drives 0001, 0002, 0005, 0013 and 0046; tau from -40 to 60 ms in steps of 5 ms, and 10.5 ms.

Can the score see time at all? The same is done with the image of the next frame, tau from 60 to 160 ms. The next image is one period later, so its best tau must be about 103 ms larger.

Rule:

- Usable: over the five drives, the mean difference of the two best values is 103 +- 20 ms. Otherwise the score cannot decide and the target stays the scan stamp.
- Image stamp wins: the score at 10.5 ms is lower than at 0 ms with a 95 % interval below 0 over all frames (2,000 redraws of blocks of 10 frames), and the sign is the same in at least 4 of 5 drives.
- Scan stamp wins: the same with the opposite sign.
- Otherwise undecided: the target stays the scan stamp, and the README says that the 10.5 ms are open.

## Afterwards

The four deskew rows on drive 0002 and `runs/spin_check.json` are run again with the chosen inputs, and README, run files and tests follow, whatever comes out.

## Outcome (2026-12-31, after the runs)

Sections 1 and 2 as decided. Section 3: usable by the rule (86 ms, limit 83 to 123), but the three straight drives add little: their best time with the next image is the edge of the range that was tried. Scan stamp wins: +0.07 px at 10.5 ms (95 % 0.05 to 0.08), worse on 5 of 5 drives. The target stays the scan stamp. A second computation with its own deskew, projection and edge masks gives the same best times on every drive and the same differences to 0.0003 px.

Correction (2026-12-31, later): the control passed only because of drive 0001. Both of its best times are the edge of the range that was tried (-40 and 60 ms), so its 100 ms come from the choice of the ranges. Without it the mean is 82.5 ms, below the limit of 83. The rule therefore decides nothing, and the target stays the scan stamp by its first line. The two turning drives alone do see time: 0 ms on both, 105 and 100 ms with the next image.
