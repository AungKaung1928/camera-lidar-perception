"""scripts/box_fusion.py on a made-up drive: points that leave or enter the image under an error."""
import cv2
import numpy as np
import pytest
from test_edge_cases import H, W, cam_pts
from test_project import write_calib

from scripts.box_fusion import run

ITEM = ("<item><objectType>Car</objectType><h>{h}</h><w>{w}</w><l>0.2</l><first_frame>0</first_frame><poses><count>1</count>"
        "<item><tx>{x}</tx><ty>{y}</ty><tz>{z}</tz><rx>0</rx><ry>0</ry><rz>0</rz></item></poses></item>")


def _at(u, z):
    """10 points at depth z in pixel column u, rows 170 to 190."""
    return cam_pts(np.c_[np.full(10, (u - 600) * z / 700), (np.linspace(170, 190, 10) - 180) * z / 700, np.full(10, z)])


def test_points_kept_follows_the_same_points_across_the_image_border(tmp_path):
    write_calib(tmp_path, T=(0, 0, 0))
    (tmp_path / "calib_cam_to_cam.txt").write_text(f"R_rect_00: {' '.join(map(str, np.eye(3).ravel()))}\nP_rect_02: 700 0 600 0 0 700 180 0 0 0 1 0\n")
    for d in ("image_02/data", "velodyne_points/data"):
        (tmp_path / d).mkdir(parents=True)
    cv2.imwrite(str(tmp_path / "image_02/data/0000000000.png"), np.zeros((H, W, 3), np.uint8))
    # near object, 2D box from column 1000 to past the right border (W = 1242); 1 deg of yaw moves these columns by 17 to 23 px
    near = [_at(u, 10.0) for u in (1005, 1100, W - 5, W + 10)]        # the last 10 points are outside the image
    far = [_at(u, 30.0) for u in (590, 600, 610)]
    np.concatenate(near + far).astype(np.float32).tofile(tmp_path / "velodyne_points/data/0000000000.bin")
    y0, y1 = (-(u - 600) * 10 / 700 for u in (1000, 1300))
    items = ITEM.format(h=1, w=y0 - y1, x=10, y=(y0 + y1) / 2, z=-0.5) + ITEM.format(h=4, w=4, x=30, y=0, z=-2)
    (tmp_path / "tracklet_labels.xml").write_text(f"<b><tracklets><count>2</count>{items}</tracklets></b>")

    kept = {r["rot_deg"]: r["hit_mean"] for r in run(tmp_path, tmp_path)[0]["results"]
            if r["name"] in ("none", "yaw") and r["range_m"][0] == 0}
    assert kept[0] == 1.0
    assert kept[1.0] == pytest.approx(20 / 30, abs=1e-4)      # the 10 points at the border leave the image: lost, not left out
    assert kept[-1.0] == pytest.approx(20 / 30, abs=1e-4)     # 10 leave the box on the left; the 10 that enter the image do not count
