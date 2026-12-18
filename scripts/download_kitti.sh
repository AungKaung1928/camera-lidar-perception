#!/usr/bin/env bash
# Fetch KITTI raw drive 2011_09_26_0005 (646 MB) + calib, check sha256, unzip into $1 (default data/kitti).
set -euo pipefail
OUT=${1:-data/kitti}
B=https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data
mkdir -p "$OUT"
cd "$OUT"
for f in 2011_09_26_calib.zip 2011_09_26_drive_0005/2011_09_26_drive_0005_sync.zip 2011_09_26_drive_0005/2011_09_26_drive_0005_tracklets.zip; do
  [ -f "$(basename "$f")" ] || curl -fL -O "$B/$f"
done
sha256sum -c <<'SUMS'
e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0  2011_09_26_calib.zip
eaa3635b6ad6a707a8bab53ca38567ada8c78eb743e96d558497872fa436c136  2011_09_26_drive_0005_sync.zip
ae896496bcc762c4b0a489730b7d1b2a24513806f5e5bd4e2eeafffc86d486a4  2011_09_26_drive_0005_tracklets.zip
SUMS
for z in *.zip; do unzip -qo "$z"; done
echo "frames: $(ls 2011_09_26/2011_09_26_drive_0005_sync/image_02/data | wc -l)"
