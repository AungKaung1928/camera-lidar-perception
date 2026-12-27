# Which way does the Velodyne spin, and are the synced scans already corrected? (plan, 2026-12-27)

Written and committed before the check was run on any real scan.

## Question

`clp/deskew.py` assumes a clockwise sweep seen from above, and the README says KITTI raw scans are not motion-compensated. The readme of KITTI's raw-data devkit agrees with the second statement and contradicts the first: "The velodyne rotates in counter-clockwise direction." The only evidence in this repo is the yaw spread on one drive (0002), which is weak. So three hypotheses are compared on the scans themselves:

- clockwise: the stored scans are distorted by the car's motion, and factor +1 of the correction removes it
- counter-clockwise: the same with factor -1
- none: the stored scans are already corrected (or the effect is too small to see), factor 0 fits best

## Check

`scripts/spin_check.py`. Two scans about 5 m of driving apart see the same walls at different azimuths, so a wrong correction bends them differently and they stop fitting on each other. Both scans get the same correction factor, then the second is registered onto the first (point-to-plane ICP, start pose from the OXTS speeds, a fresh registration for every factor). Residual: mean distance to the matched plane over points off the ground, capped at 0.3 m. Factors -1.5 to 1.5 in steps of 0.5; 20 pairs per drive, spread evenly.

`tests/test_spin_check.py`: on a synthetic street with a known spin the check returns +1, 0 and -1 correctly.

Drive 0005 is the trial drive: settings may be changed after looking at it, and it does not decide. The deciding drives are 0002, 0001 and 0013 (fast, 10 to 12 m/s) and 0046 (turning, mean yaw rate 0.19 rad/s). The parked drives 0060 and 0017 are a control: all three hypotheses must give the same residual there.

## Rule

A drive supports a hypothesis if its residual is the lowest of the three and the 95 % interval (2,000 redraws of the pairs) of the difference to each of the other two excludes 0. Pairs of one drive overlap in time, so the interval is somewhat too narrow.

Decided: at least 3 of the 4 deciding drives support the same hypothesis, none supports another one, and the lowest point of the whole factor curve lies on that hypothesis in those drives (not at half a correction). Otherwise: undecided, and the README text stays as it is.

Second evidence, independent of the registration: the unsynced package of drive 0002 (`_extract.zip`) stores the scans as text. If its points are in the order they were measured, the azimuth along the file shows the spin directly. If this contradicts the registration, the result is undecided.

- clockwise wins: the label stays and gets the evidence, with the devkit's sentence named.
- counter-clockwise wins: the label, the default of `deskew` and the README table labels are corrected.
- none wins: the README sentence "not motion-compensated" is corrected for the synced scans.

## Changes after the commit of the plan

- 2026-12-27, after a first pass over all seven drives: the neighbour search was OpenCV's randomised KD-tree, which missed about 0.5 % of the nearest neighbours, a different set on every run. The parked control showed it: factors that cannot matter there differed by up to 0.6 mm. Replaced by the exact KD-tree (`test_neighbour_search_is_exact`) and all drives run again. Factors, pairs, residual and rule are unchanged. The first pass had the same order of the three hypotheses on every moving drive.
- The unsynced scans of drive 0002 turned out to be stored laser by laser with the azimuth rising in each, like the synced ones. That is a storage order, not the order of measurement, so the second evidence does not exist.
