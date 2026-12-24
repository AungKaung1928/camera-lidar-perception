"""scripts/download_kitti.sh: checksum table matches data/MANIFEST.md, dry run lists the right URLs,
a corrupt file fails the sha256 check. No network."""
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SH = ROOT / "scripts/download_kitti.sh"
BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"


def run(*args, dry=True):
    env = dict(os.environ, **({"DRY_RUN": "1"} if dry else {}))
    return subprocess.run(["bash", str(SH), *args], capture_output=True, text=True, env=env)


def manifest():
    rows = re.findall(r"^\| (\S+\.zip) \| (\d+) \| ([0-9a-f]{64}) \|$", (ROOT / "data/MANIFEST.md").read_text(), re.M)
    return {f: (sha, size) for f, size, sha in rows}


def test_script_checksums_match_manifest():
    table = re.findall(r"(?:^|')([0-9a-f]{64}) (\d+) (\S+\.zip)'?$", SH.read_text(), re.M)
    assert {f: (sha, size) for sha, size, f in table} == manifest() and len(table) == 9


def test_default_is_drive_0005_with_tracklets():
    r = run()
    assert r.returncode == 0
    assert [l.split()[0] for l in r.stdout.splitlines()] == [
        f"{BASE}/2011_09_26_calib.zip",
        f"{BASE}/2011_09_26_drive_0005/2011_09_26_drive_0005_sync.zip",
        f"{BASE}/2011_09_26_drive_0005/2011_09_26_drive_0005_tracklets.zip"]


def test_every_manifest_drive_is_downloadable():
    m = manifest()
    drives = sorted({re.search(r"drive_(\d{4})", f).group(1) for f in m if "drive" in f})
    r = run("out", *drives)
    assert r.returncode == 0
    got = {l.split()[0].rsplit("/", 1)[1]: tuple(l.split()[1:]) for l in r.stdout.splitlines()}
    assert got == m
    for d in drives:
        assert f"{BASE}/2011_09_26_drive_{d}/2011_09_26_drive_{d}_sync.zip" in r.stdout


def test_unknown_drive_refused():
    r = run("out", "0099")
    assert r.returncode == 2 and "no checksum" in r.stderr


def test_corrupt_file_fails_checksum_and_is_not_unzipped(tmp_path):
    for f in ("2011_09_26_calib.zip", "2011_09_26_drive_0005_sync.zip", "2011_09_26_drive_0005_tracklets.zip"):
        (tmp_path / f).write_text("truncated")              # present, so nothing is fetched
    r = run(str(tmp_path), dry=False)
    assert r.returncode != 0 and "FAILED" in r.stdout
    assert not (tmp_path / "2011_09_26").exists()
