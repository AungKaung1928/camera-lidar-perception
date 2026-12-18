"""Readers for the KITTI raw (synced + rectified) layout."""
from pathlib import Path

import cv2
import numpy as np


def read_calib_file(path):
    """Parse 'key: v1 v2 ...' lines; non-numeric values (calib_time) are skipped."""
    out = {}
    for line in Path(path).read_text().splitlines():
        if ":" not in line:
            continue
        key, val = line.split(":", 1)
        try:
            out[key.strip()] = np.array([float(x) for x in val.split()])
        except ValueError:
            pass
    return out


def load_calib(calib_dir, cam=2):
    """Return P (3x4 rectified projection of camera `cam`), R0 (4x4), Tr (4x4 velo->cam0)."""
    c2c = read_calib_file(Path(calib_dir) / "calib_cam_to_cam.txt")
    v2c = read_calib_file(Path(calib_dir) / "calib_velo_to_cam.txt")
    P = c2c[f"P_rect_{cam:02d}"].reshape(3, 4)
    R0 = np.eye(4)
    R0[:3, :3] = c2c["R_rect_00"].reshape(3, 3)
    Tr = np.eye(4)
    Tr[:3, :3] = v2c["R"].reshape(3, 3)
    Tr[:3, 3] = v2c["T"]
    return P, R0, Tr


def read_velodyne(path):
    """(N, 4) float32: x, y, z, reflectance in the Velodyne frame."""
    return np.fromfile(path, dtype=np.float32).reshape(-1, 4)


def read_image(path):
    img = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if img is None:
        raise FileNotFoundError(path)
    return img


def frame_paths(drive_dir, cam=2):
    """Sorted (image, velodyne) path pairs; raises if the two streams differ in length."""
    d = Path(drive_dir)
    imgs = sorted((d / f"image_{cam:02d}" / "data").glob("*.png"))
    velo = sorted((d / "velodyne_points" / "data").glob("*.bin"))
    if len(imgs) != len(velo) or not imgs:
        raise ValueError(f"{len(imgs)} images vs {len(velo)} scans in {d}")
    return list(zip(imgs, velo))
