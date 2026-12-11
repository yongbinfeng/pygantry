"""The webcam on the gantry head: the tray fiducial, the calibration, the tab and the jobs (simulator)."""
import json
import math
import os
import time

import numpy as np
import pytest

from pygantry import tray, webcam
from pygantry.gantry import Gantry

HERE = os.path.dirname(os.path.abspath(__file__))
# raw webcam frames (before orient(), which turns them 180 degrees)
BF = os.path.join(HERE, "data", "webcam_tray1_bf_20261121.jpg")          # head X 543.504 Y 1061.088 Z 0
NO_FID = os.path.join(HERE, "data", "webcam_no_fiducial_20261121.jpg")   # head on tray 1 BF (microscope)
GOLD = os.path.join(HERE, "data", "webcam_tray_dot_20261120.jpg")        # a gold dot: not the fiducial


C922_TF = os.path.join(HERE, "data", "webcam_c922_tray2_tf_20261124.jpg")         # oriented; head X 857.255 Y 621.614
C922_TF_Y661 = os.path.join(HERE, "data", "webcam_c922_tray2_tf_y661_20261124.jpg")  # the same, head Y 661.614


def test_tray_fiducial_c922(c922_1124_mark):
    """The C922 (2026-11-24, its first mount; its templates): tray 2 TF's chip found where the operator confirmed it; 40 mm of head
    Y later ~377 px higher (about 0.106 mm/px); the other chip in the picture is not taken for it."""
    import cv2
    m = webcam.detect_mark(cv2.imread(C922_TF))
    assert m is not None and math.hypot(m[0] - 855, m[1] - 466) < 2 and m[2] > 0.95
    m = webcam.detect_mark(cv2.imread(C922_TF_Y661))
    assert m is not None and math.hypot(m[0] - 848, m[1] - 89) < 4
    assert webcam.detect_mark(cv2.imread(C922_TF), near=(1465, 425)) is None    # the other chip
    # BF's chip looks different (lines meeting at the other corner): its own template (MARK["more"])
    m = webcam.detect_mark(cv2.imread(os.path.join(HERE, "data", "webcam_c922_tray2_bf_20261124.jpg")))
    assert m is not None and math.hypot(m[0] - 963, m[1] - 484) < 2 and m[2] > 0.95    # the thin lines' crossing


C922_1203_TF = os.path.join(HERE, "data", "webcam_c922_tray1_tf_20261203.jpg")            # head X 543.6 Y 666.4
C922_1203_TF_DIAG = os.path.join(HERE, "data", "webcam_c922_tray1_tf_x563_y646_20261203.jpg")  # head X 563.6 Y 646.4


def test_tray_fiducial_c922_remounted():
    """The C922 after the remount of 2026-12-03: tray 1 TF's chip at the picture's centre, found by
    the new template; 20 mm of head X later ~182 px to -u (0.110 mm/px). The 11-24 template, from
    the old mount's angle, does not take it (it matched 0.60-0.75)."""
    import cv2
    im = cv2.imread(C922_1203_TF)
    m = webcam.detect_mark(im)
    assert m is not None and math.hypot(m[0] - 965, m[1] - 489.0) < 1 and m[2] > 0.95
    old = os.path.join(os.path.dirname(webcam.MARK["template"]), "webcam_tray_fiducial_c922_1124.png")
    assert webcam.detect_mark(im, tpl=webcam.template(old), ref=(62.0, 36.0)) is None
    # the calibration's weakest picture (at the view's corner: 0.77, under min_score; a calibration
    # uses the other 8), but the best match is still the chip
    m = webcam.detect_mark(cv2.imread(C922_1203_TF_DIAG), min_score=0.7)
    assert m is not None and math.hypot(m[0] - 783, m[1] - 672.5) < 4


@pytest.fixture()
def c922_1124_mark(monkeypatch):
    """The C922's template of its first mount (2026-11-24) for its own pictures."""
    monkeypatch.setitem(webcam.MARK, "template", os.path.join(os.path.dirname(webcam.MARK["template"]),
                                                              "webcam_tray_fiducial_c922_1124.png"))
    monkeypatch.setitem(webcam.MARK, "ref_px", (62.0, 36.0))
    monkeypatch.setitem(webcam.MARK, "more", [(os.path.join(os.path.dirname(webcam.MARK["template"]),
                                                            "webcam_tray_fiducial_bf_c922_1124.png"), (64.8, 124.2))])


def test_tray_bf_c922_remounted():
    """Tray 1 BF after the remount (2026-12-03): the head put by the new calibration so the
    microscope's BF is at the picture's centre; its template finds it there. The TF template alone
    does not take the BF chip, nor the BF template a TF picture."""
    import cv2
    im = cv2.imread(os.path.join(HERE, "data", "webcam_c922_tray1_bf_20261203.jpg"))
    m = webcam.detect_mark(im)
    assert m is not None and math.hypot(m[0] - 960, m[1] - 532.5) < 1 and m[2] > 0.95
    assert webcam.detect_mark(im, tpl=webcam.template(), ref=webcam.MARK["ref_px"]) is None
    bf, ref = webcam.MARK["more"][0][:2]
    assert webcam.detect_mark(cv2.imread(C922_1203_TF), tpl=webcam.template(bf), ref=ref) is None
    # (with both templates the TF picture gives TF's point: test_tray_fiducial_c922_remounted)


def test_tray_chip_at_any_angle():
    """Operator 2026-12-03: every tray's chip is the same, only turned otherwise in the webcam. Tray
    2's chips (~45 deg from tray 1's) are not taken by tray 1's templates as cut, but the any-angle
    search finds them at the point the corrected calibration puts the microscope's TF and BF: the
    thin lines' crossing, (960, 532.5) with the head at mark - offset. Nothing near on pictures
    without a chip."""
    import cv2
    for name in ("webcam_c922_tray2_tf_20261203.jpg", "webcam_c922_tray2_bf_20261203.jpg"):
        im = cv2.imread(os.path.join(HERE, "data", name))
        assert webcam.detect_mark(im, near=(960, 540)) is None, name
        m = webcam.detect_chip(im, near=(960, 540))
        assert m is not None and math.hypot(m[0] - 960, m[1] - 532.5) < 2.5, (name, m)
        # the turn found before (operator 2026-12-03: 8.6 s -> 0.4 s per mark): the same chip
        h = webcam.detect_chip(im, near=(960, 540), hint={"chip": m[4], "angle": m[3]})
        assert h is not None and math.hypot(h[0] - m[0], h[1] - m[1]) < 0.5 and h[4] == m[4], (name, h)
    m = webcam.detect_chip(cv2.imread(C922_1203_TF), near=(960, 540))     # tray 1: as cut, not turned
    assert m is not None and math.hypot(m[0] - 965, m[1] - 489.0) < 1 and (m[3] < 2 or m[3] > 358)
    for p in (NO_FID, GOLD):
        assert webcam.detect_chip(cv2.imread(p), near=(960, 540)) is None, p
    # a hint from another turn: not there, so every chip and angle (the same chip found)
    m2 = webcam.detect_chip(cv2.imread(C922_1203_TF), near=(960, 540), hint={"chip": m[4], "angle": 90.0})
    assert m2 is not None and math.hypot(m2[0] - m[0], m2[1] - m[1]) < 0.5


def test_tray_marks_learn_the_webcams_usual_error(tmp_path):
    """Operator 2026-12-04: tray 2 BF "always fail ... the same wrong position": the webcam put it
    0.41-0.49 mm off in Y every run (the microscope sees +/-0.35 mm). Each mark keeps record - webcam
    guess; the next guess adds the median of the newest 8 (none below 3 samples); a sample over
    1.5 mm off is a wrong match, not kept; a new calibration sets them aside."""
    path = str(tmp_path / "bias.json")
    k = "tray 2 BF"
    assert webcam.tray_bias(k, path) == (0.0, 0.0, 0)
    for d in ((0.103, -0.409), (-0.037, -0.431)):
        assert webcam.add_tray_bias(k, d[0], d[1], path)
    assert webcam.tray_bias(k, path) == (0.0, 0.0, 2)                # too few yet
    for d in ((-0.098, -0.416), (0.105, -0.490), (0.104, -0.481)):
        webcam.add_tray_bias(k, d[0], d[1], path)
    bx, by, n = webcam.tray_bias(k, path)
    assert (round(bx, 3), round(by, 3), n) == (0.103, -0.431, 5)
    assert not webcam.add_tray_bias(k, 1.9, 0.95, path)              # the blurred run's wrong match
    assert webcam.tray_bias(k, path)[2] == 5 and webcam.tray_bias("tray 3 BF", path)[2] == 0
    for i in range(20):                                              # only the newest 8 count
        webcam.add_tray_bias(k, 0.0, -0.2, path)
    assert webcam.tray_bias(k, path) == (0.0, -0.2, 8)
    assert len(webcam.load_tray_bias(path)[k]) == 16
    old = webcam.set_aside_observations(path)                        # a new mount
    assert old and os.path.exists(old) and webcam.tray_bias(k, path) == (0.0, 0.0, 0)


def test_new_tray_borrows_the_other_trays_error(tmp_path):
    """Operator 2026-12-10: tray 1, new to the webcam, missed TF and BF in its first 3 runs. A mark with
    fewer than 3 samples of its own takes the median of the other trays' corrections of the same mark
    (TF from TFs, BF from BFs); trays still below 3 samples don't count."""
    path = str(tmp_path / "bias.json")
    assert webcam.tray_bias_from_others("tray 1 TF", path) == (0.0, 0.0, 0)
    for _ in range(3):
        webcam.add_tray_bias("tray 2 TF", -0.05, -0.27, path)
        webcam.add_tray_bias("tray 3 TF", -0.11, -0.74, path)
        webcam.add_tray_bias("tray 3 BF", 0.5, 0.5, path)            # the other mark: not used
    webcam.add_tray_bias("tray 4 TF", 1.0, 1.0, path)                 # one sample: not used
    webcam.add_tray_bias("tray 1 TF", 0.2, -0.77, path)               # its own: one, not enough
    bx, by, n = webcam.tray_bias_from_others("tray 1 TF", path)
    assert (round(bx, 3), round(by, 3), n) == (-0.08, -0.505, 2)


def test_new_mount_sets_aside_what_the_webcam_learned(tmp_path):
    """After a webcam calibration (a new mount) the part types' learned webcam corrections (the
    hexaboard's centre offset, the silicon's corner offsets, the outline bias) are set aside, kept,
    and start again from zero."""
    from pygantry import partmodel
    path = str(tmp_path / "models.json")
    partmodel.save({"kind": "LD Full hexaboard", "center_samples": [{"d": [-0.2, 0.3]}], "center_corr": [-0.2, 0.3],
                    "bias_samples": [{"xy": [0.07, 0.03], "turn_deg": -0.1}], "bias_xy": [0.07, 0.03]}, path)
    partmodel.save({"kind": "LD Full sensor", "corner_bias_samples": [{"d": [-0.07, 0.47], "centred": False}],
                    "corner_corr": [-0.07, 0.47], "corner_corr_centred": [-0.07, 0.47]}, path)
    partmodel.save({"kind": "other", "W": 1.0}, path)
    done = partmodel.set_aside_mount_corrections(path=path, note="test")
    assert done == {"LD Full hexaboard": ["center_samples", "bias_samples"], "LD Full sensor": ["corner_bias_samples"]}
    h, s = partmodel.load("LD Full hexaboard", path), partmodel.load("LD Full sensor", path)
    assert h["center_corr"] == [0.0, 0.0] and h["bias_xy"] == [0.0, 0.0] and h["center_samples"] == []
    assert h["mount_set_aside"][0]["center_samples"] == [{"d": [-0.2, 0.3]}]
    assert s["corner_corr"] == s["corner_corr_centred"] == [0.0, 0.0] and s["corner_bias_samples"] == []
    assert s["mount_set_aside"][0]["corner_corr"] == [-0.07, 0.47]
    assert partmodel.corner_corr(s, True).tolist() == [0.0, 0.0] and partmodel.center_corr(h).tolist() == [0.0, 0.0]
    assert partmodel.load("other", path) == {"kind": "other", "W": 1.0}


@pytest.fixture()
def brio_mark(monkeypatch):
    """The Brio's template (2026-11-21) for its own pictures."""
    monkeypatch.setitem(webcam.MARK, "template", os.path.join(os.path.dirname(webcam.MARK["template"]),
                                                              "webcam_tray_fiducial_brio.png"))
    monkeypatch.setitem(webcam.MARK, "ref_px", (63.0, 107.0))
    monkeypatch.setitem(webcam.MARK, "more", [])


def test_tray_fiducial_on_real_pictures(brio_mark):
    """Tray 1 BF's dark square (operator 2026-11-21) in the webcam: found where it is, also blurred,
    shifted or 5% scaled; not found in pictures without it (the gold dot is not the fiducial)."""
    import cv2
    im = webcam.orient(cv2.imread(BF))
    X, Y = 1919 - 989, 1079 - 401             # the lines' crossing: (989, 401) in the raw frame
    m = webcam.detect_mark(im)
    assert m is not None and math.hypot(m[0] - X, m[1] - Y) < 2 and m[2] > 0.95
    assert webcam.detect_mark(cv2.GaussianBlur(im, (0, 0), 3)) is not None
    sh = cv2.warpAffine(im, np.float32([[1, 0, 150], [0, 1, -120]]), (1920, 1080), borderMode=cv2.BORDER_REFLECT)
    m = webcam.detect_mark(sh, near=(X + 100, Y - 100))
    assert m is not None and math.hypot(m[0] - (X + 150), m[1] - (Y - 120)) < 2
    sc = cv2.resize(im, None, fx=1.05, fy=1.05)
    m = webcam.detect_mark(sc)
    assert m is not None and math.hypot(m[0] - X * 1.05, m[1] - Y * 1.05) < 3
    assert webcam.detect_mark(im, near=(1700, 150)) is None         # nothing like it there
    for p in (NO_FID, GOLD):
        assert webcam.detect_mark(webcam.orient(cv2.imread(p))) is None, p
    assert webcam.detect_mark(np.full_like(im, 150)) is None


SILICON = os.path.join(HERE, "data", "webcam_silicon_20261121")


@pytest.fixture()
def brio_height(monkeypatch):
    """The Brio's pictures (2026-11-21): its camera height (121 mm; the C922's is 159 mm)."""
    monkeypatch.setitem(webcam.TRACK, "camera_height_mm", 121.0)


def test_locate_silicon_on_real_pictures(brio_height):
    """Component tray 1 pos 1 (2026-11-21): the silicon placed, then nudged by hand (1.5-3.6 mm,
    0.67 deg). From the 4 webcam picture pairs alone, the fiducials are predicted within 0.3 mm of
    the microscope's measurement, although the silicon mirrors the gantry head in 2 of them."""
    import cv2
    t = json.load(open(os.path.join(SILICON, "truth.json")))
    cal = webcam.WebcamCalibration(t["webcam_A_mm_per_px"], t["webcam_offset_mm"], (960, 540), (1920, 1080))
    pairs = [(t["heads"][k], cv2.imread(os.path.join(SILICON, "ref_%s.jpg" % k)),
              cv2.imread(os.path.join(SILICON, "new_%s.jpg" % k))) for k in "ABCD"]
    ref = t["ref_fiducials"]
    c0 = np.mean([p[:2] for p in ref.values()], axis=0)
    z = float(np.mean([p[2] for p in ref.values()]))
    m = webcam.locate(pairs, cal, c0, part_z=z)
    assert m["moved"] and m["patches"] >= 20
    assert m["scale"] == pytest.approx(1 - (80.6 - z) / 121.0, abs=1e-6)   # 4.8 mm above the calibration plane
    pred = webcam.move_points(ref, m, c0)
    for name, p in t["new_fiducials"].items():
        assert math.hypot(pred[name][0] - p[0], pred[name][1] - p[1]) < 0.2, name   # 0.09-0.16 mm
        assert pred[name][2] == ref[name][2]                       # Z kept
    assert webcam.height_scale(cal, 64.1) == pytest.approx(0.864, abs=0.001)   # a hexaboard: 16.5 mm higher
    webcam.TRACK["camera_height_mm"] = 159.0                                   # the C922
    assert webcam.height_scale(cal, 64.1) == pytest.approx(0.896, abs=0.001)
    webcam.TRACK["camera_height_mm"] = 121.0
    # a picture against itself: nothing moved
    m0 = webcam.locate([(h, r, r) for h, r, _ in pairs[:2]], cal, c0)
    assert not m0["moved"] and m0["shift_mm"] == [0.0, 0.0]


MOVED = os.path.join(HERE, "data", "webcam_silicon_camera_moved_20261121")


def test_locate_when_the_webcam_itself_moved(brio_height):
    """Component tray 1 pos 2 (2026-11-21): between the reference (16:06) and now (19:34) the webcam
    was bumped (~5 px in every picture). Without correcting for it the locate followed the camera
    (1.4-1.7 mm misses); measuring the camera's shift on the tray around the part fixes it."""
    import cv2
    t = json.load(open(os.path.join(MOVED, "truth.json")))
    cal = webcam.WebcamCalibration(t["webcam_A_mm_per_px"], t["webcam_offset_mm"], (960, 540), (1920, 1080))
    pairs = [(t["heads"][k], cv2.imread(os.path.join(MOVED, "ref_%s.jpg" % k)),
              cv2.imread(os.path.join(MOVED, "new_%s.jpg" % k))) for k in t["heads"]]
    ref = t["ref_fiducials"]
    c0 = np.mean([p[:2] for p in ref.values()], axis=0)
    z = float(np.mean([p[2] for p in ref.values()]))
    m = webcam.locate(pairs, cal, c0, part_z=z, part_points=list(ref.values()))
    assert m["moved"] and m["camera_moved"]
    assert all(abs(c[1] + 5.0) < 1.0 for c in m["camera_shift_px"])          # ~(-1, -5) px in every picture
    pred = webcam.move_points(ref, m, c0)
    for name, p in t["new_fiducials"].items():
        assert math.hypot(pred[name][0] - p[0], pred[name][1] - p[1]) < 0.2, name   # 0.07-0.12 mm
    old = webcam.locate(pairs, cal, c0, part_z=z)                                    # without the correction
    pred = webcam.move_points(ref, old, c0)
    assert math.hypot(pred["CH1"][0] - t["new_fiducials"]["CH1"][0], pred["CH1"][1] - t["new_fiducials"]["CH1"][1]) > 1.0


def test_locate_synthetic_part_under_a_fixed_reflection():
    """A textured part on a textured table, shifted and turned by a known amount, with a bright
    'reflection' fixed in the picture over it: the motion is recovered, the reflection ignored."""
    import cv2
    rng = np.random.RandomState(3)
    H, W = 1080, 1920

    def texture(h, w, s):
        n = cv2.GaussianBlur(rng.normal(0, 1, (h, w)).astype(np.float32), (0, 0), s)
        return n / n.std()

    table = 120 + 25 * texture(H, W, 6)
    part_tex = 140 + 30 * texture(2 * H, 2 * W, 5)
    refl = np.zeros((H, W), np.float32)
    refl[200:700, 1100:1700] = 60 * (1 + texture(500, 600, 20))     # moves with the camera, not the part
    A = np.array([[0.08, 0.0], [0.0, 0.08]])
    cal = webcam.WebcamCalibration(A, (0.0, 0.0), (960, 540), (W, H))
    head = (0.0, 0.0)

    def picture(dx_mm, dy_mm, turn_deg):
        # the part covers x > 700 px; it is moved by (dx, dy) mm and turned about pixel (1300, 540)
        M = cv2.getRotationMatrix2D((1300.0, 540.0), -turn_deg, 1.0)
        M[0, 2] += dx_mm / 0.08
        M[1, 2] += dy_mm / 0.08
        big = part_tex[H // 2:H // 2 + H, W // 2:W // 2 + W]
        mask = np.zeros((H, W), np.float32)
        mask[:, 700:] = 1
        p = cv2.warpAffine(big, M, (W, H), borderMode=cv2.BORDER_REFLECT)
        mk = cv2.warpAffine(mask, M, (W, H))
        img = table * (1 - mk) + p * mk + refl
        return cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)

    ref, new = picture(0, 0, 0), picture(2.4, -1.6, 0.5)
    center = cal.to_gantry(head, (1300.0, 540.0))
    m = webcam.locate([(head, ref, new)], cal, center)
    assert m["moved"]
    assert m["shift_mm"] == pytest.approx([2.4, -1.6], abs=0.1)
    assert math.degrees(m["turn_rad"]) == pytest.approx(0.5, abs=0.05)


def test_reference_heads_and_store(tmp_path, monkeypatch):
    cal = webcam.WebcamCalibration([[0.081, 0], [0, 0.0816]], (-117.5, 18.7), (960, 540), (1920, 1080))
    fids = {"CH1": [164.25, 841.53, 75.8], "CH191": [330.25, 842.78, 75.8],
            "CH8": [164.81, 765.53, 75.8], "CH197": [330.81, 766.79, 75.8]}
    heads = webcam.reference_heads(fids, cal, xlim=(0, 1250))
    assert heads["CH191"] == pytest.approx([330.25 + 117.5, 842.78 - 18.7])
    assert heads["CH1"] == pytest.approx([164.25 + 117.5 + 60, 841.53 - 18.7])       # left side: +60 mm
    far = {k: [p[0] + 900, p[1], p[2]] for k, p in fids.items()}                     # tray 2: right pair unreachable
    h2 = webcam.reference_heads(far, cal, xlim=(0, 1250))
    assert sorted(h2) == ["CH1", "CH8", "left"]           # operator: left, top left, bottom left
    assert h2["left"] == pytest.approx([(h2["CH1"][0] + h2["CH8"][0]) / 2, (h2["CH1"][1] + h2["CH8"][1]) / 2], abs=1e-3)
    assert "left" not in heads                            # tray 1: all four reachable, no extra picture
    monkeypatch.setattr(webcam, "REF_DIR", str(tmp_path))
    img = np.full((1080, 1920, 3), 100, np.uint8)
    webcam.save_reference("LD Full sensor", "1", 1, fids, heads, {k: img for k in heads})
    ref = webcam.load_reference("LD Full sensor", "1", 1)
    assert ref["fiducials"]["CH1"] == fids["CH1"] and all(os.path.exists(p) for p in ref["images"].values())
    assert webcam.load_reference("LD Full sensor", "1", 2) is None


def test_fit_recovers_scale_rotation_and_offset():
    th = math.radians(-3.0)
    A = 0.055 * np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]]) * [[1, 0], [0, -1]]
    off = np.array([-38.0, 21.0])
    mark = np.array([428.45, 715.40])
    c = np.array([960.0, 540.0])
    heads = [(390.0, 690.0), (402.0, 690.0), (378.0, 690.0), (390.0, 702.0), (390.0, 678.0)]
    pix = [c + np.linalg.solve(A, mark - np.array(h) - off) for h in heads]
    cal = webcam.fit(heads, pix, mark, c, (1920, 1080))
    assert np.allclose(cal.A, A, atol=1e-9) and np.allclose(cal.offset, off, atol=1e-6) and cal.rms_mm < 1e-6
    assert np.allclose(cal.to_gantry(heads[2], pix[2]), mark)
    assert np.allclose(cal.head_for(mark, pix[3]), heads[3])
    assert "mirrored" in cal.describe()


def _sim(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    tf, bf = tray.read_last_fiducials("3")
    cam = webcam.SimWebcam(lambda: (g.positions()["x"], g.positions()["y"]), [tf[:2], bf[:2]])
    return g, cam, tf


def test_calibration_on_a_tray_fiducial(cfg):
    """The head where the webcam sees TF, at the travel height: 9 pictures (here, +/- 20 mm, diagonals);
    the fit gives the simulated webcam's scale, rotation and offset."""
    g, cam, tf = _sim(cfg)
    true = webcam.WebcamCalibration(cam.A, cam.offset, (960, 540), (1920, 1080))
    start = true.head_for(tf[:2], px=(900, 600))                 # TF a little off the middle
    g.travel_to(start[0], start[1], 0.0)
    said = []
    cal = webcam.calibrate(g, cam, tf[:2], "tray 3 TF", say=said.append, save=False)
    assert cal.n == 9 and cal.rms_mm < 0.05
    assert abs(cal.mm_per_px / true.mm_per_px - 1) < 0.01
    assert np.allclose(cal.offset, cam.offset, atol=0.15)
    p = g.positions()
    assert (p["x"], p["y"]) == pytest.approx(tuple(start)) and p["z"] == 0.0     # back where it started
    # a point at the edge of the view lands within 0.3 mm
    px = (1700.0, 200.0)
    assert np.linalg.norm(cal.to_gantry((p["x"], p["y"]), px) - true.to_gantry((p["x"], p["y"]), px)) < 0.3
    # the mark not in view: refused, with what to do
    g.travel_to(start[0] + 200, start[1], 0.0)
    with pytest.raises(webcam.WebcamError, match="seen in only"):
        webcam.calibrate(g, cam, tf[:2], "tray 3 TF", save=False)


def test_webcam_tab_and_jobs(cfg, monkeypatch, tk_root, tmp_path):
    import tkinter as tk
    from pygantry.apps import jogcam
    from test_jobs import _app, _wait
    g, cam, tf = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        app.webcam = cam
        app.wc_live.set(True)                                    # the corner's live picture
        end = time.time() + 5
        while app.wc_shown is None and time.time() < end:
            root.update(); time.sleep(0.05)
        assert app.wc_shown is not None                          # the live picture, while Live is ticked
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        _, job = b.submit("webcam_snapshot", {})
        _wait(app, root, job)
        snap = json.loads(job.result)
        assert job.state == "done" and os.path.exists(snap["image"]) and snap["image_size"] == [1920, 1080]
        true = webcam.WebcamCalibration(cam.A, cam.offset, (960, 540), (1920, 1080))
        start = true.head_for(tf[:2], px=(1000, 500))
        g.travel_to(start[0], start[1], 0.0)
        monkeypatch.setattr(webcam, "save_calibration", lambda cal, path=None: None)
        _, job = b.submit("webcam_calibrate", {"tray": "3", "fiducial": "TF"})
        _wait(app, root, job)
        assert job.state == "done", (job.error, job.messages[-3:])
        assert "mm/px" in job.result and app.wc_cal is not None and abs(app.wc_cal.mm_per_px - 0.06) < 0.001
        end = time.time() + 1.0                                  # shown at the GUI's next refresh
        while time.time() < end and "mm/px" not in app.wc_info.cget("text"):
            root.update(); time.sleep(0.05)
        assert "mm/px" in app.wc_info.cget("text")
        _, job = b.submit("webcam_snapshot", {})
        _wait(app, root, job)
        assert json.loads(job.result)["calibration"]["n_points"] == 9
        # component references and locate (the simulator's webcam scene does not change: no movement)
        real_refs = webcam.REF_DIR
        P = {"kind": "LD Full sensor", "tray": "1", "position": 1}
        _, job = b.submit("webcam_locate", P)
        _wait(app, root, job)
        assert job.state == "done" and json.loads(job.result)["located"] is False      # no reference yet
        _, job = b.submit("webcam_reference", P)
        _wait(app, root, job)
        assert job.state == "done" and "webcam reference saved" in job.result, (job.error, job.result)
        assert webcam.load_reference("LD Full sensor", "1", 1, base=app._webcam_refs()) is not None
        assert app._webcam_refs() != real_refs                       # the simulator never uses the real ones
        _, job = b.submit("webcam_locate", P)
        _wait(app, root, job)
        r = json.loads(job.result)
        assert job.state == "done" and r["located"] and r["moved"] is False and r["start_positions"] == "last record"
        assert g.positions()["z"] == 0.0                                                # pictures at the travel height
        # the 2026-12-03 experiment: a tray's TF and BF from the webcam only, against the last record;
        # head_z / focus per job, checked (the simulator's pictures stay at Z 0)
        focus_set = webcam.TRACK["refine_focus"]
        _, job = b.submit("webcam_locate", {"kind": "assembly tray", "tray": "3", "head_z": 60, "focus": "sweep"})
        _wait(app, root, job)
        r = json.loads(job.result)
        assert job.state == "done" and r["located"] and r["head_z"] == 0.0, (job.error, job.result)
        assert r["marks"]["TF"]["vs_last_mm"] < 0.3 and webcam.TRACK["refine_focus"] == focus_set
        for bad in ({"kind": "assembly tray", "tray": "3", "head_z": 80},
                    {"kind": "assembly tray", "tray": "3", "focus": 300},
                    {"kind": "LD Full hexaboard", "tray": "2", "position": 1, "head_z": 65}):
            _, job = b.submit("webcam_locate", bad)
            _wait(app, root, job)
            assert job.state == "failed" and ("head_z" in job.error or "focus" in job.error), (bad, job.error)
    finally:
        app.release_ui()
        root.destroy()


def test_locate_tray_marks_with_the_webcam_first(cfg, monkeypatch, tmp_path):
    """Operator 2026-11-24: the tray's TF and BF located with the webcam before the microscope. A
    tray put back 2 mm off: both found within 0.3 mm; a chip far from where it was is not taken."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    tf, bf = tray.read_last_fiducials("3")
    shift = np.array([2.0, -1.5])
    cam = webcam.SimWebcam(lambda: (g.positions()["x"], g.positions()["y"]),
                           [np.asarray(tf[:2]) + shift, np.asarray(bf[:2]) + shift])
    cal = webcam.WebcamCalibration(cam.A, cam.offset, (960, 540), (1920, 1080))
    said = []
    got = webcam.locate_marks(g, cam, cal, {"TF": tf[:2], "BF": bf[:2]}, xlim=(0, 1250), say=said.append)
    assert set(got) == {"TF", "BF"}
    # key: how each mark was found is kept and tried first next time (2026-12-03: the any-angle search
    # took 20-50 s per tray); a mark turned last time goes straight to the chip at that turn
    hint_file = str(tmp_path / "hints.json")
    monkeypatch.setattr(webcam, "CHIP_HINTS_FILE", hint_file)
    webcam.locate_marks(g, cam, cal, {"TF": tf[:2]}, xlim=(0, 1250), key="tray 3")
    assert webcam.load_chip_hints()["tray 3 TF"]["how"] == "template"
    chip = os.path.basename(webcam.chip_list()[0][0])
    webcam.save_chip_hint("tray 3 TF", "any angle", (0, 0, 0.9, 0.0, chip))
    called = []
    real = webcam.detect_chip
    monkeypatch.setattr(webcam, "detect_chip", lambda *a, **k: called.append(k.get("hint")) or real(*a, **k))
    r = webcam.locate_marks(g, cam, cal, {"TF": tf[:2]}, xlim=(0, 1250), key="tray 3")
    assert called and called[0]["angle"] == 0.0 and r["TF"]["how"] == "any angle", (called, r)
    assert np.hypot(*(np.asarray(r["TF"]["xy"]) - (np.asarray(tf[:2]) + shift))) < 0.3
    assert webcam.load_chip_hints()["tray 3 TF"]["chip"] == chip
    monkeypatch.setattr(webcam, "detect_chip", real)
    for n, p in (("TF", tf), ("BF", bf)):
        assert np.hypot(*(np.asarray(got[n]["xy"]) - (np.asarray(p[:2]) + shift))) < 0.3, n
        assert abs(got[n]["shift_mm"] - 2.5) < 0.3
    assert g.positions()["z"] == pytest.approx(0.0)
    # max_shift_mm: a mark 2.5 mm away is refused with a 1 mm limit (it would be "another chip")
    got = webcam.locate_marks(g, cam, cal, {"TF": tf[:2]}, max_shift_mm=1.0, say=said.append)
    assert got == {} and any("not taken" in m for m in said)
    # the tray session then searches 2 rings around both
    s = tray.TraySession("3")
    assert s._search_rings() == 1
    s.guess = {"TF": list(tf), "BF": list(bf)}
    s.guess_from = "webcam"
    assert s._search_rings() == 2
    s.measured["TF"] = list(tf)
    assert s._search_rings() == 2                      # BF too (its webcam point is ~1 mm off)


CAMERA = {"tx": -103.51, "ty": 77.64, "tz": -84.53, "rx": 0.0554, "ry": 0.0155, "rz": -0.0133, "f": 1497.4,
          "k1": 0.1326, "k2": -0.4304, "p1": -0.0159, "p2": 0.0006}       # the C922's fit on 2026-11-24


def test_camera_model_round_trip_and_fit(tmp_path):
    """The C922 as a pinhole camera with tilt and lens distortion (2026-11-24: the affine
    calibration was off by up to ~2 mm toward the picture's edges at a hexaboard's height)."""
    cam = webcam.Camera(CAMERA)
    rng = np.random.RandomState(0)
    obs = []
    for i in range(40):
        head = np.array([300 + 900 * rng.rand(), 600 + 450 * rng.rand(), 0.0])
        z = 63.6 if i % 2 else 80.5                                  # a hexaboard's FDs, a tray's TF
        px = np.array([60 + 1800 * rng.rand(), 60 + 960 * rng.rand()])
        xy = cam.backproject(head, [px], z)[0]
        assert np.allclose(cam.project(head, [[xy[0], xy[1], z]])[0], px, atol=1e-6)     # round trip
        obs.append({"head": head.tolist(), "world": [xy[0], xy[1], z],
                    "px": (px + rng.normal(0, 0.5, 2)).tolist()})
    fit, e = webcam.fit_camera(obs)
    assert fit.rms_px < 0.8 and e.max() < 2.5
    test_px = [[100.0, 100.0], [1820.0, 980.0], [960.0, 540.0]]
    for z in (63.6, 80.5):
        a = cam.backproject((800, 800, 0), test_px, z)
        b = fit.backproject((800, 800, 0), test_px, z)
        assert np.abs(a - b).max() < 0.1                              # within 0.1 mm over the picture
    # kept with the calibration; to_gantry / head_for / project use it
    cal = webcam.WebcamCalibration([[0.11, 0], [0, 0.11]], (-106, 87), (960, 540), (1920, 1080), mark={"z": 80.5})
    cal.camera = cam
    d = webcam.WebcamCalibration.from_dict(cal.to_dict())
    assert d.camera is not None and d.camera.p["f"] == pytest.approx(1497.4)
    xy = d.to_gantry((800.0, 700.0), (300.0, 900.0))
    assert d.project((800.0, 700.0), [xy])[0] == pytest.approx([300.0, 900.0], abs=1e-6)
    h = d.head_for(xy)
    assert d.project(h, [xy])[0] == pytest.approx([960.0, 540.0], abs=1e-6)
    # refit from kept observations (one outlier left out)
    path = str(tmp_path / "obs.json")
    bad = dict(obs[0], px=[obs[0]["px"][0] + 40, obs[0]["px"][1]])
    webcam.add_observations(obs[1:] + [bad], path=path)
    cam2, e2, dropped = webcam.refit_camera(cal, path=path)
    assert len(dropped) == 1 and cam2.rms_px < 0.8
    with pytest.raises(webcam.WebcamError, match="only"):
        webcam.refit_camera(cal, path=str(tmp_path / "none.json"))


# ---- the lowered pictures (operator 2026-12-03: a Z 0 estimate, a closer picture from it, then the microscope)
def test_lowered_head_maps_and_zooms():
    """With the head lowered to Z 60 a tray mark (Z 80.5) looks 1.62x larger (the C922's height
    model: 156.4 / (156.4 - 60)); project and to_gantry agree, head_for puts it at the centre."""
    cal = webcam.WebcamCalibration([[0.1097, -0.0011], [0.0012, 0.1096]], (-106.03, 87.01), (960, 540),
                                   (1920, 1080), mark={"name": "tray 2 TF", "z": 80.5})
    h = webcam.TRACK["camera_height_mm"]
    assert webcam.zoom(cal, 80.5, 60.0) == pytest.approx(h / (h - 60.0), rel=1e-6)
    assert webcam.zoom(cal, 80.5, 40.0) == pytest.approx(h / (h - 40.0), rel=1e-6)
    assert webcam.zoom(cal, 80.5) == pytest.approx(1.0)
    head = (400.0, 650.0)
    for xy in ((439.8, 699.0), (380.0, 640.0)):
        px = cal.project(head, [xy], 80.5, head_z=60.0)[0]
        assert np.allclose(cal.to_gantry(head, px, 80.5, head_z=60.0), xy, atol=1e-6)
    t = (439.789, 699.022)
    hf = cal.head_for(t, z=80.5, head_z=60.0)
    assert np.allclose(cal.project(hf, [t], 80.5, head_z=60.0)[0], (960, 540), atol=1e-3)
    # operator 2026-12-04: trays at Z 0 (the 12-03/04 height experiment), hexaboards at Z 40 (the
    # hexaboard check), the lowered pictures at focus 65; 2026-12-06: the silicon's corners at Z 60
    # (at Z 0, 4 of 18 centred corner pairs had one corner read outward on component tray 1)
    assert all(webcam.refine_head_z(k) == 0.0 for k in ("tray", "other"))
    assert webcam.refine_head_z("LD Full sensor") == 60.0
    assert webcam.refine_head_z("LD Full hexaboard") == 40.0 and webcam.TRACK["refine_focus"] == 65
    old = dict(webcam.TRACK["refine_head_z"])
    webcam.TRACK["refine_head_z"] = {"tray": 60.0, "LD Full hexaboard": 40.0}
    try:
        assert webcam.refine_head_z("tray") == 60.0 and webcam.refine_head_z("LD Full hexaboard") == 40.0
        assert webcam.refine_head_z("LD Full sensor") == 0.0
    finally:
        webcam.TRACK["refine_head_z"] = old


def test_lowered_pictures_z_only_then_back_up(cfg):
    """take_pictures(head_z): each picture with the head at Z head_z, Z back up at the end."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    z0 = g.positions()["z"]
    zs = []

    class Cam:
        def grab(self):
            zs.append(g.positions()["z"])
            return np.zeros((1080, 1920), np.uint8)
    out = webcam.take_pictures(g, Cam(), {"a": (300.0, 700.0), "b": (320.0, 720.0)}, head_z=60.0)
    assert set(out) == {"a", "b"} and zs == [pytest.approx(60.0)] * 2
    zt = getattr(g.cfg, "travel_z", None)
    assert g.positions()["z"] == pytest.approx(z0 if zt is None else zt)


def test_centring_pictures_stay_lowered(cfg, monkeypatch):
    """take_pictures(stay_low=True), as the centring does (operator 2026-12-04: each 0.5-1 mm centring
    move went Z 60 -> 0 -> 60): the next picture up to TRACK["lowered_step_mm"] away straight there at
    Z 60, its focus kept; farther ones and Z 0 pictures go up first; back_up() lifts the head and
    puts Z 0's focus back."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    monkeypatch.setattr(webcam, "LOWERED", {})
    monkeypatch.setitem(webcam.TRACK, "refine_focus", 65)
    zt = float(g.cfg.travel_z)
    moves, seen = [], []
    real = g._move_now
    monkeypatch.setattr(g, "_move_now", lambda t, *a, **k: moves.append(dict(t)) or real(t, *a, **k))

    class Cam:
        focus = 35
        sets = 0

        def set_focus(self, v):
            self.focus, self.sets = int(v), self.sets + 1

        def grab(self):
            seen.append((g.positions()["z"], self.focus))
            return np.zeros((1080, 1920), np.uint8)
    cam = Cam()
    webcam.take_pictures(g, cam, {"corner": (300.0, 700.0)}, head_z=60.0, stay_low=True)
    assert seen[-1] == (pytest.approx(60.0), 65) and g.positions()["z"] == pytest.approx(60.0) and webcam.LOWERED
    del moves[:]
    sets = cam.sets
    webcam.take_pictures(g, cam, {"corner": (300.8, 699.4)}, head_z=60.0, stay_low=True)    # 1 mm: straight there
    assert moves == [pytest.approx({"x": 300.8, "y": 699.4})] and cam.sets == sets, moves
    assert seen[-1] == (pytest.approx(60.0), 65)
    del moves[:]
    webcam.take_pictures(g, cam, {"corner": (310.0, 699.4)}, head_z=60.0, stay_low=True)    # 9 mm: up, over, down
    assert moves[0] == pytest.approx({"z": zt}) and moves[-1] == pytest.approx({"z": 60.0}), moves
    webcam.back_up(g, cam)
    assert g.positions()["z"] == pytest.approx(zt) and cam.focus == 35 and not webcam.LOWERED
    del moves[:]
    webcam.back_up(g, cam)                                       # not down: nothing
    assert moves == []
    # a Z 0 picture after one left down: up first, at Z 0's focus
    webcam.take_pictures(g, cam, {"corner": (300.0, 700.0)}, head_z=60.0, stay_low=True)
    webcam.take_pictures(g, cam, {"a": (300.0, 700.0)})
    assert seen[-1] == (pytest.approx(zt), 35) and not webcam.LOWERED


def test_scaled_templates_find_the_mark_in_a_closer_picture():
    """The same chip in a picture 1.62x larger (as at Z 60): the scaled templates find it at the
    scaled pixel, by the tray template and at any angle."""
    import cv2
    im = cv2.imread(C922_1203_TF)
    m0 = webcam.detect_mark(im)
    zm = 1.62
    big = cv2.resize(im, None, fx=zm, fy=zm, interpolation=cv2.INTER_CUBIC)
    want = (np.asarray(m0[:2]) + 0.5) * zm - 0.5
    m = webcam.detect_mark(big, near=tuple(want + (20, -15)), zoom=zm)
    assert m is not None and math.hypot(*(np.asarray(m[:2]) - want)) < 1.5 and m[2] > 0.9, m
    c = webcam.detect_chip(big, near=tuple(want + (20, -15)), zoom=zm)
    assert c is not None and math.hypot(*(np.asarray(c[:2]) - want)) < 2.5, c


def test_lowered_pictures_refocus_then_back(cfg, monkeypatch):
    """TRACK["refine_focus"]: the lowered pictures at their own focus (a number, or the sharpest of a
    sweep, kept for the next lowered pictures), the Z 0 focus back after; Z 0 pictures untouched."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    monkeypatch.setitem(webcam.TRACK, "refine_focus", 80)
    seen = []

    class Cam:
        focus = 35
        sweeps = 0

        def set_focus(self, v):
            self.focus = int(v)

        def focus_sweep(self, lo, hi, step):
            self.sweeps += 1
            self.focus = 95
            return [(90, 1.0), (95, 2.0)], 95

        def grab(self):
            seen.append(self.focus)
            return np.zeros((1080, 1920), np.uint8)
    cam = Cam()
    webcam.take_pictures(g, cam, {"a": (300.0, 700.0), "b": (310.0, 700.0)}, head_z=60.0)
    assert seen[-2:] == [80, 80] and cam.focus == 35
    del seen[:]
    webcam.take_pictures(g, cam, {"a": (300.0, 700.0)})                   # Z 0: as it is
    assert seen == [35]
    webcam.TRACK["refine_focus"] = "sweep"
    del seen[:]
    webcam.take_pictures(g, cam, {"a": (300.0, 700.0)}, head_z=70.0)
    webcam.take_pictures(g, cam, {"a": (300.0, 700.0)}, head_z=70.0)
    assert cam.sweeps == 1 and webcam.TRACK["refine_focus"] == 95 and set(seen) == {95} and cam.focus == 35
