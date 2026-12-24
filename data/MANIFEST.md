# Data manifest

KITTI raw, CC BY-NC-SA 3.0, not in this repo. `scripts/download_kitti.sh` holds the same table and checks every file it fetches (`tests/test_download.py` compares the two):

| file | bytes | sha256 |
|---|---|---|
| 2011_09_26_calib.zip | 4068 | e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0 |
| 2011_09_26_drive_0005_sync.zip | 645940900 | eaa3635b6ad6a707a8bab53ca38567ada8c78eb743e96d558497872fa436c136 |
| 2011_09_26_drive_0005_tracklets.zip | 354450 | ae896496bcc762c4b0a489730b7d1b2a24513806f5e5bd4e2eeafffc86d486a4 |
| 2011_09_26_drive_0002_sync.zip | 319776816 | ebba5c778893e0d564c261699bcbf10093722df5a3c7e69ab7b7ddaa7637893d |
| 2011_09_26_drive_0060_sync.zip | 298725765 | ec2c400397df24cf6c6d26d0b4e3bbe17793f509d8e0aad775e20601f90455e9 |
| 2011_09_26_drive_0001_sync.zip | 458643963 | 7827a821ddc0a973bdf66de3a005a8825bd37c304aa9750f3c018f80d5b18458 |
| 2011_09_26_drive_0017_sync.zip | 469598656 | 792f24729601cf317c473f36b82d61307352bdbaef330f9941b51f9e3b5a65e8 |
| 2011_09_26_drive_0013_sync.zip | 630044598 | d95ebbda58ab7c4fc096a6393f557ff88455999d91dda2952c7296e6cb3c9faa |
| 2011_09_26_drive_0046_sync.zip | 486623395 | a41025711e945542a67f11da363c347ab973f55d86184f48169a1c917b0436a1 |

Drives 0002, 0060, 0001, 0017 and 0013 (77, 78, 108, 114 and 144 frames) are used only by scripts/score_optimum.py, scripts/ground_share.py and scripts/drive_stats.py. They are fetched on request: `scripts/download_kitti.sh data/kitti 0002 0060 0001 0017 0013`; the default is drive 0005 only.

Drive 0005 sync: 154 image_02 frames, 154 Velodyne scans.

Drive 0046 (125 frames) is used only by the third pitch repair (`scripts/pitch_check.py decide --fresh`, docs/PITCH_PLAN_3.md). Its checksum is the one of the file as downloaded on 2026-12-24; KITTI publishes none.
