"""The CH1 check (operator 2026-11-25, as LabVIEW's "sensor CH1 check"): at the computed CH1 point
the microscope sees CH1's pad (a step cut into one corner, slanted pads next to it); a silicon
placed turned shows something else there."""
import numpy as np
import pytest

from pygantry import components as C
from pygantry.gantry import Gantry


def _ch1_picture(shift_px=(0, 0), seed=0):
    """A microscope-like picture of CH1: grainy bright metal, a dark pad with a step cut into one
    corner, and slanted dark pads below it (live pictures 2026-11-25, pos 1)."""
    import cv2
    rng = np.random.RandomState(seed)
    img = (200 + 25 * rng.randn(1944, 2592)).clip(0, 255).astype(np.uint8)
    dx, dy = shift_px
    pad = np.array([[740, 0], [2440, 0], [2440, 1040], [2370, 1040], [2370, 1500], [740, 1500]]) + [dx, dy]
    cv2.fillPoly(img, [pad.astype(np.int32)], 80)
    for x0 in (740, 1000):                                          # the slanted pads below
        q = np.array([[x0, 1740], [x0 + 1400, 1740], [x0 + 1400, 1944], [x0 + 150, 1944]]) + [dx, dy]
        cv2.fillPoly(img, [q.astype(np.int32)], 80)
    return img


@pytest.fixture
def ref_dir(tmp_path, monkeypatch):
    monkeypatch.setattr(C, "CH1_REF_DIR", str(tmp_path / "ch1"))
    return tmp_path


def test_ch1_matches_its_reference_either_position_and_not_another_view():
    ref = _ch1_picture()
    near = C.ch1_match(_ch1_picture((60, -40), seed=1), ref)             # 0.03 mm off: CH1
    assert near["score"] > 0.9 and abs(near["shift_mm"][0] - 60 * 0.00044246) < 0.01
    turned = np.ascontiguousarray(_ch1_picture(seed=2)[::-1, ::-1])      # the part at the other position
    assert C.ch1_match(turned, ref, turned=True)["score"] > 0.9
    assert C.ch1_match(turned, ref, turned=False)["score"] < 0.5          # ... not turned: no
    metal = (200 + 25 * np.random.RandomState(3).randn(1944, 2592)).clip(0, 255).astype(np.uint8)
    assert C.ch1_match(metal, ref)["score"] < 0.5                          # off the pad (live: 0.04)


def _sim_result(g):
    p = g.positions()
    return {"kind": "LD Full sensor", "slot": "pos 2", "component_tray": "1",
            "CH1": [p["x"] + 1.0, p["y"] + 1.0, p["z"], 0.0], "center": [p["x"] + 5.0, p["y"] + 5.0, p["z"], 0.0]}


def _gantry(cfg):
    g = Gantry.simulated(cfg, dry_run=False, scene=np.zeros((1944, 2592), np.uint8),
                         mm_per_px=0.00044246 * np.eye(2))
    g.arm(); g.enable(); g.home()
    g.move(z=0.0); g.move(x=50.0, y=50.0)
    return g


def test_ch1_check_passes_on_ch1_and_asks_otherwise(cfg, ref_dir, monkeypatch, tmp_path):
    from pygantry import fiducials
    g = _gantry(cfg)
    r = _sim_result(g)
    assert C.check_ch1(g, r) is None and "ch1_check" not in r          # no reference picture: skipped
    assert C.ch1_status(r) == ""
    C.set_ch1_reference("LD Full sensor", _ch1_picture(), 0, source="test")
    assert C.ch1_status(r) == "CH1 check: not done yet"
    seen = {"img": np.ascontiguousarray(_ch1_picture(seed=4)[::-1, ::-1])}   # pos 2: turned
    monkeypatch.setattr(fiducials, "_fresh_frame", lambda gg, exp, settle_s=0.3: seen["img"])
    asked = []
    assert C.check_ch1(g, r, ask=lambda t, x: asked.append(x) or False) is True
    assert not asked and r["ch1_check"]["ok"] and r["ch1_check"]["how"] == "auto"
    assert abs(g.positions()["x"] - r["CH1"][0]) < 1e-6                 # the camera went to CH1
    assert C.ch1_status(r).startswith("CH1 check: OK (automatic")
    # something else at CH1 (the part placed turned): the operator decides; Cancel stops
    seen["img"] = _ch1_picture(seed=5)
    assert C.check_ch1(g, r, ask=None) is None                           # no one to ask: undecided
    with pytest.raises(C.ComponentError, match="CH1 check failed"):
        C.check_ch1(g, r, ask=lambda t, x: asked.append(x) or False)
    assert "OK: this is CH1" in asked[-1] and not r["ch1_check"]["ok"] and "FAILED" in C.ch1_status(r)
    assert C.check_ch1(g, r, ask=lambda t, x: True) is True and r["ch1_check"]["how"] == "operator"
    assert C.check_ch1(g, {"kind": "Hexaboard"}) is None                # hexaboards: not yet
