# Data manifest

KITTI raw, CC BY-NC-SA 3.0, not in this repo. `scripts/download_kitti.sh` fetches and checks:

| file | bytes | sha256 |
|---|---|---|
| 2011_09_26_calib.zip | 4068 | e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0 |
| 2011_09_26_drive_0005_sync.zip | 645940900 | eaa3635b6ad6a707a8bab53ca38567ada8c78eb743e96d558497872fa436c136 |
| 2011_09_26_drive_0005_tracklets.zip | 354450 | ae896496bcc762c4b0a489730b7d1b2a24513806f5e5bd4e2eeafffc86d486a4 |
| 2011_09_26_drive_0002_sync.zip | 319776816 | ebba5c778893e0d564c261699bcbf10093722df5a3c7e69ab7b7ddaa7637893d |
| 2011_09_26_drive_0060_sync.zip | 298725765 | ec2c400397df24cf6c6d26d0b4e3bbe17793f509d8e0aad775e20601f90455e9 |

Drives 0002 and 0060 (77 and 78 frames) are used only by scripts/score_optimum.py and are not fetched by download_kitti.sh.

Drive 0005 sync: 154 image_02 frames, 154 Velodyne scans.
