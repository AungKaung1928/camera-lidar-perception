#!/usr/bin/env bash
# Fetch KITTI raw 2011_09_26 calib + drives, check sha256, unzip.
#   scripts/download_kitti.sh [OUT] [DRIVE ...]     OUT default data/kitti, DRIVE default 0005 (646 MB)
#   scripts/download_kitti.sh data/kitti 0002 0060  the extra drives of scripts/score_optimum.py
#   DRY_RUN=1 scripts/download_kitti.sh data/kitti 0001   print URL, sha256 and bytes, fetch nothing
# Drive 0005 also gets its tracklets. Known drives and sizes: data/MANIFEST.md.
set -euo pipefail
OUT=${1:-data/kitti}
[ $# -gt 0 ] && shift
[ $# -gt 0 ] || set -- 0005
B=https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data
# sha256  bytes  file
SUMS='e0108cfd000cf802c14ed94fba38601185c792e5640abba015a34b7a85b812e0 4068 2011_09_26_calib.zip
eaa3635b6ad6a707a8bab53ca38567ada8c78eb743e96d558497872fa436c136 645940900 2011_09_26_drive_0005_sync.zip
ae896496bcc762c4b0a489730b7d1b2a24513806f5e5bd4e2eeafffc86d486a4 354450 2011_09_26_drive_0005_tracklets.zip
ebba5c778893e0d564c261699bcbf10093722df5a3c7e69ab7b7ddaa7637893d 319776816 2011_09_26_drive_0002_sync.zip
ec2c400397df24cf6c6d26d0b4e3bbe17793f509d8e0aad775e20601f90455e9 298725765 2011_09_26_drive_0060_sync.zip
7827a821ddc0a973bdf66de3a005a8825bd37c304aa9750f3c018f80d5b18458 458643963 2011_09_26_drive_0001_sync.zip
792f24729601cf317c473f36b82d61307352bdbaef330f9941b51f9e3b5a65e8 469598656 2011_09_26_drive_0017_sync.zip
d95ebbda58ab7c4fc096a6393f557ff88455999d91dda2952c7296e6cb3c9faa 630044598 2011_09_26_drive_0013_sync.zip
a41025711e945542a67f11da363c347ab973f55d86184f48169a1c917b0436a1 486623395 2011_09_26_drive_0046_sync.zip'

FILES=(2011_09_26_calib.zip)
for d in "$@"; do
  FILES+=("2011_09_26_drive_${d}_sync.zip")
  [ "$d" = 0005 ] && FILES+=(2011_09_26_drive_0005_tracklets.zip)
done
for f in "${FILES[@]}"; do
  grep -q " $f\$" <<<"$SUMS" || { echo "unknown drive, no checksum for $f (known: 0005 0002 0060 0001 0017 0013 0046)" >&2; exit 2; }
done
url() { case $1 in *_calib.zip) echo "$B/$1" ;; *) echo "$B/${1%_*}/$1" ;; esac; }

if [ -n "${DRY_RUN:-}" ]; then
  for f in "${FILES[@]}"; do
    echo "$(url "$f") $(grep " $f\$" <<<"$SUMS" | cut -d' ' -f2,1)"
  done
  exit 0
fi

mkdir -p "$OUT"
cd "$OUT"
for f in "${FILES[@]}"; do
  [ -f "$f" ] || curl -fL -O "$(url "$f")"
done
for f in "${FILES[@]}"; do
  grep " $f\$" <<<"$SUMS" | awk '{print $1 "  " $3}'
done | sha256sum -c
for f in "${FILES[@]}"; do unzip -qo "$f"; done
for d in "$@"; do
  echo "drive $d frames: $(ls "2011_09_26/2011_09_26_drive_${d}_sync/image_02/data" | wc -l)"
done
