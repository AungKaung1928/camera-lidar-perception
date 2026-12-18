"""README result table must match runs/calib_sensitivity.json."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_readme_table_matches_json():
    res = json.loads((ROOT / "runs/calib_sensitivity.json").read_text())["results"]
    rows = re.findall(r"^\| (\w+) \| ([\d.]+) (deg|cm) \| ([\d.]+) \| ([\d.]+) \| ([+-][\d.]+) \| (\d+) \|$",
                      (ROOT / "README.md").read_text(), re.M)
    assert len(rows) == 6
    for name, size, unit, near, far, edge, worse in rows:
        d, t = (float(size), 0.0) if unit == "deg" else (0.0, float(size) / 100)
        r = next(x for x in res if x["name"] == name and x["rot_deg"] == d and abs(x["trans_m"] - t) < 1e-9)
        assert f'{r["disp_px_mean_by_depth"][0]:.1f}' == near
        assert f'{r["disp_px_mean_by_depth"][2]:.1f}' == far
        assert f'{r["edge_rise_pct_mean"]:+.1f}' == edge
        assert f'{r["frac_frames_score_worse"] * 100:.0f}' == worse
