"""The hexaboard's ID from its label's Data Matrix (operator 2026-11-24)."""
import os

import numpy as np
import pytest

from pygantry import components, hbcode, webcam
from pygantry.gantry import Gantry

HERE = os.path.dirname(os.path.abspath(__file__))
# C922 pictures of comp tray 2 pos 1's hexaboard at Z 0 (crops 400 x 400 of the 21:36 reference)
LEFT = os.path.join(HERE, "data", "webcam_c922_hb_label_20261124.png")      # label at ~(252, 200)
FD2 = os.path.join(HERE, "data", "webcam_c922_hb_label_fd2_20261124.png")   # label at ~(244, 200)
# Gary's close-up: head X 1248 Y 691.7 Z 40, focus 55 (crop of rows 361.., columns 1520..)
Z40 = os.path.join(HERE, "data", "webcam_c922_hb_label_z40_20261124.png")   # label at ~(285, 200)
FIDS = {"FD1": [1064.2209548460119, 838.6685184279198, 63.67691814053534],
        "FD5": [1224.2817243708787, 840.7184768556068, 63.59123924629132],
        "FD2": [1065.103681251712, 768.6177675503848, 63.80303638644021],
        "FD4": [1225.1604745370287, 770.6842377379924, 63.71751746530862]}
CAL = webcam.WebcamCalibration([[0.10966571901855397, -0.0010997492302915468],
                                [0.0012037941908005223, 0.10957111192538263]],
                               (-106.03320089230368, 87.01097481835905), (960, 540), (1920, 1080),
                               mark={"name": "tray 2 TF", "z": 80.49952606384421})


def test_ids():
    assert hbcode.valid("320XLF4CQH00281")
    for bad in ("32mLF4KQH00281", "320XLF4CQH0028", "320PLF4CQH00281", "", None):   # a misread seen at Z 0
        assert not hbcode.valid(bad)
    assert hbcode.agreed(["320XLF4CQH00281"]) is None                          # one read is not enough
    assert hbcode.agreed(["320XLF4CQH00281", "320XLF4CQH00281"]) == "320XLF4CQH00281"
    assert hbcode.agreed(["320XLF4CQH00281", "320XLF4CQH00282"] * 2) is None   # two IDs: neither


def test_decode_real_label():
    pytest.importorskip("pylibdmtx")
    import cv2
    for path, near in ((LEFT, (252, 200)), (FD2, (244, 200)), (Z40, (285, 200))):
        got = hbcode.decode_label(cv2.imread(path), near)
        assert got and got[0][0] == "320XLF4CQH00281", path
        assert np.hypot(got[0][1][0] - near[0], got[0][1][1] - near[1]) < 25


def test_label_position_and_head(monkeypatch):
    # pictures of the 11-24 mount: its tilt (the remount of 12-03 has its own, webcam.TRACK)
    monkeypatch.setitem(webcam.TRACK, "foe_px", (975.0, 405.0))
    monkeypatch.setitem(webcam.TRACK, "camera_height_mm", 159.0)
    xy = hbcode.label_xy(FIDS)
    assert xy == pytest.approx([1203.23, 774.92], abs=0.05)
    # the 21:36 pictures: where the label was found (full-picture px)
    assert hbcode.pixel_of(CAL, (1229.204, 716.428), xy, 63.7) == pytest.approx([1772, 256], abs=10)
    assert hbcode.pixel_of(CAL, (1228.736, 681.401), xy, 63.7) == pytest.approx([1764, 610], abs=20)
    # lowered to Z 40: centred when reachable; comp tray 2 needs X ~1309, clipped to 1248 (X max 1250)
    free = hbcode.head_for(CAL, xy, 63.7, 40.0)
    assert hbcode.pixel_of(CAL, free, xy, 63.7, 40.0) == pytest.approx([960, 540], abs=1e-6)
    h = hbcode.head_for(CAL, xy, 63.7, 40.0, xlim=(0.0, 1250.0))
    assert h[0] == pytest.approx(1248.0) and free[0] > 1300
    p = hbcode.pixel_of(CAL, h, xy, 63.7, 40.0)
    assert 1700 < p[0] < 1880 and abs(p[1] - 540) < 15                         # still in the picture
    assert hbcode.pixel_of(CAL, (1248.0, 691.7), xy, 63.7, 40.0) == pytest.approx([1805, 561], abs=25)   # Gary: found there
    # a board turned 180 deg (position 2): the label follows the FDs
    turned = {k: [2 * 1144.0 - v[0], 2 * 804.0 - v[1], v[2]] for k, v in FIDS.items()}
    assert hbcode.label_xy(turned) == pytest.approx([2 * 1144.0 - xy[0], 2 * 804.0 - xy[1]], abs=1e-6)


def test_read_on_the_simulator(cfg):
    """The motions: over the label (X clipped), Z down to 40, back to Z 0; the simulator's webcam
    shows no label: not read, and nothing kept."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    cam = webcam.SimWebcam(lambda: (g.positions()["x"], g.positions()["y"]), [])
    zs = []
    real = g.travel_to
    g.travel_to = lambda x, y, z=None, **kw: (zs.append(z), real(x, y, z, **kw))[1]
    said = []
    res = hbcode.read(g, cam, CAL, FIDS, say=said.append, xlim=(0.0, 1250.0))
    assert res["id"] is None and res["head"][0] == pytest.approx(1248.0) and res["z"] == 40.0
    assert 40.0 in zs                                         # went down to Z 40 ...
    assert g.positions()["z"] == pytest.approx(0.0)           # ... and back up
    assert any("not read" in m for m in said)
    # a label out of the picture even from the nearest head: refused before any motion
    far = {k: [v[0] + 200, v[1], v[2]] for k, v in FIDS.items()}
    p0 = dict(g.positions())
    with pytest.raises(hbcode.HBCodeError, match="out of reach"):
        hbcode.read(g, cam, CAL, far, xlim=(0.0, 1250.0))
    assert g.positions() == p0


def test_keep_the_id(cfg, tmp_path):
    g = Gantry.simulated(cfg, dry_run=False)
    r = {"component_tray": "2", "slot": "pos1", "kind": "LD Full hexaboard"}
    k = components.set_hexaboard_id(g, r, "320xlf4cqh-00281", "x.png")
    assert r["hexaboard_id"]["id"] == "320XLF4CQH00281" and k["image"] == "x.png"


def test_decode_labels_the_white_patch_misses():
    """Gary's 4 boards 2026-11-24: a grey label on a black board (320XLF4DME01103) and a bright label
    run into a pale board at the picture's right edge (00281) were not found as white patches; the
    windows around where the label should be read them, also 25 px off."""
    pytest.importorskip("pylibdmtx")
    import cv2
    black = cv2.imread(os.path.join(HERE, "data", "webcam_c922_hb_label_black_board_20261124.png"))
    pale = cv2.imread(os.path.join(HERE, "data", "webcam_c922_hb_label_pale_edge_20261124.png"))
    for img, near, want in ((black, (200, 200), "320XLF4DME01103"), (pale, (310, 200), "320XLF4CQH00281")):
        for dx, dy in ((0, 0), (25, -25), (-25, 25)):
            got = hbcode.decode_label(img, (near[0] + dx, near[1] + dy))
            assert got and got[0][0] == want, (want, dx, dy)
