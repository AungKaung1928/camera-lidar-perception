"""KITTI raw tracklet_labels.xml reader and 3D box helpers (boxes in the Velodyne frame)."""
import xml.etree.ElementTree as ET

import numpy as np


def read_tracklets(path):
    """List of dicts: type, h, w, l, first_frame, poses (K, 4) = tx, ty, tz (box bottom centre), rz."""
    out = []
    for it in ET.parse(path).getroot().find("tracklets").findall("item"):
        poses = [[float(p.find(k).text) for k in ("tx", "ty", "tz", "rz")]
                 for p in it.find("poses").findall("item")]
        out.append({"type": it.find("objectType").text, "h": float(it.find("h").text),
                    "w": float(it.find("w").text), "l": float(it.find("l").text),
                    "first_frame": int(it.find("first_frame").text), "poses": np.array(poses)})
    return out


def boxes_at(tracklets, frame):
    """(type, h, w, l, tx, ty, tz, rz) for every object present in `frame`."""
    res = []
    for t in tracklets:
        k = frame - t["first_frame"]
        if 0 <= k < len(t["poses"]):
            res.append((t["type"], t["h"], t["w"], t["l"], *t["poses"][k]))
    return res


def _to_box(points, tx, ty, tz, rz):
    c, s = np.cos(-rz), np.sin(-rz)
    d = points[:, :3] - [tx, ty, tz]
    return np.c_[c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1], d[:, 2]]


def in_box(points, h, w, l, tx, ty, tz, rz):
    p = _to_box(points, tx, ty, tz, rz)
    return (np.abs(p[:, 0]) <= l / 2) & (np.abs(p[:, 1]) <= w / 2) & (p[:, 2] >= 0) & (p[:, 2] <= h)


def corners(h, w, l, tx, ty, tz, rz):
    """(8, 3) box corners in the Velodyne frame."""
    x, y, z = np.meshgrid([-l / 2, l / 2], [-w / 2, w / 2], [0, h])
    c, s = np.cos(rz), np.sin(rz)
    x, y, z = x.ravel(), y.ravel(), z.ravel()
    return np.c_[c * x - s * y + tx, s * x + c * y + ty, z + tz]
