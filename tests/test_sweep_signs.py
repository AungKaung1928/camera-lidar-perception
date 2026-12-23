"""Both sweeps inject every error size with both signs, and the run files hold both."""
import json
from pathlib import Path

import pytest

from scripts import box_fusion, calib_sensitivity

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("cfgs", [list(calib_sensitivity.configs()), box_fusion.CFGS], ids=["calib_sensitivity", "box_fusion"])
def test_sweep_covers_both_signs(cfgs):
    err = [(k, ax, d, t) for k, ax, d, t in cfgs if k != "none"]
    assert len(set(err)) == len(err) and {(k, ax) for k, ax, _, _ in err} == {(k, ax) for k in ("rot", "trans") for ax in "xyz"}
    assert {(k, ax, -d, -t) for k, ax, d, t in err} == set(err)


@pytest.mark.parametrize("name", ["calib_sensitivity", "box_fusion"])
def test_run_file_holds_both_signs(name):
    rows = json.loads((ROOT / f"runs/{name}.json").read_text())["results"]
    err = {(r["name"], r["rot_deg"], r["trans_m"]) for r in rows if r["kind"] != "none"}
    cfgs = list(calib_sensitivity.configs()) if name == "calib_sensitivity" else box_fusion.CFGS
    assert len(err) == len(cfgs) - 1 and {(n, -d, -t) for n, d, t in err} == err
