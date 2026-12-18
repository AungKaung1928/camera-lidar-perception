import numpy as np

from clp.tracklets import boxes_at, corners, in_box, read_tracklets

XML = """<?xml version="1.0"?><boost_serialization><tracklets><count>1</count>
<item><objectType>Car</objectType><h>1.5</h><w>2</w><l>4</l><first_frame>3</first_frame>
<poses><count>2</count>
<item><tx>10</tx><ty>0</ty><tz>-1.7</tz><rx>0</rx><ry>0</ry><rz>0</rz></item>
<item><tx>11</tx><ty>0</ty><tz>-1.7</tz><rx>0</rx><ry>0</ry><rz>1.5707963267948966</rz></item>
</poses></item></tracklets></boost_serialization>"""


def test_read_and_frame_lookup(tmp_path):
    (tmp_path / "t.xml").write_text(XML)
    tr = read_tracklets(tmp_path / "t.xml")
    assert boxes_at(tr, 2) == [] and len(boxes_at(tr, 3)) == 1
    assert boxes_at(tr, 4)[0][4] == 11 and boxes_at(tr, 5) == []


def test_in_box_respects_yaw():
    pts = np.array([[11.0, 1.8, -1.0], [12.8, 0.0, -1.0], [11.0, 0, -2.0]])
    # rz = 90 deg: length (4 m) now along y, so (11, 1.8) inside, (12.8, 0) outside; below bottom outside
    assert in_box(pts, 1.5, 2, 4, 11, 0, -1.7, np.pi / 2).tolist() == [True, False, False]


def test_corners_are_inside_on_boundary():
    c = corners(1.5, 2, 4, 10, 1, -1.7, 0.3)
    assert c.shape == (8, 3) and in_box(c * (1 - 1e-9) + np.array([10, 1, -1.7]) * 1e-9, 1.5, 2, 4, 10, 1, -1.7, 0.3).all()
