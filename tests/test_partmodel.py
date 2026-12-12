"""One outline model per part type, found in webcam pictures (operator 2026-11-24)."""
import math

import numpy as np
import pytest

from pygantry import partmodel, webcam

CAL = webcam.WebcamCalibration([[0.1097, -0.0011], [0.0012, 0.1096]], (-106.03, 87.01), (960, 540), (1920, 1080),
                               mark={"name": "tray 2 TF", "z": 80.5})
KIND = "LD Full hexaboard"


def _fids(o, th_deg, w=160.0, h=70.0, z=63.6):
    """A hexaboard's FDs (FD1 top-left, FD5 top-right, FD2 bottom-left, FD4 bottom-right, as on
    position 1) with the part frame at o turned th_deg."""
    t = math.radians(th_deg)
    c, s = math.cos(t), math.sin(t)
    loc = {"FD1": (-w / 2, h / 2), "FD5": (w / 2, h / 2), "FD2": (-w / 2, -h / 2), "FD4": (w / 2, -h / 2)}
    return {k: [o[0] + c * a - s * b, o[1] + s * a + c * b, z] for k, (a, b) in loc.items()}


def _picture(head, o, th_deg, model, z=63.6):
    """A dark hexagon (the board) on a bright tray, seen by the C922 model from head at Z 0."""
    import cv2
    img = np.full((1080, 1920), 200, np.uint8)
    W = model["W"]
    r = W / math.sqrt(3.0)
    V = np.array([(model.get("cu", 0) + r * math.cos(math.radians(30 + 60 * k)),
                   model.get("cv", 0) + r * math.sin(math.radians(30 + 60 * k))) for k in range(6)])
    xy = partmodel.from_frame(V, o, math.radians(th_deg))
    px = partmodel._project(CAL, head, xy, z)
    cv2.fillPoly(img, [np.round(px * 8).astype(np.int32)], 60, shift=3)
    rng = np.random.RandomState(1)
    return np.clip(img.astype(np.float32) + rng.normal(0, 4, img.shape), 0, 255).astype(np.uint8)


def test_frame_round_trip():
    f = _fids((1144.0, 804.0), 0.7)
    o, th = partmodel.frame(f, KIND)
    assert o == pytest.approx([1144.0, 804.0]) and math.degrees(th) == pytest.approx(0.7)
    loc = partmodel.to_frame(f, KIND)
    assert loc["FD5"] == pytest.approx((80.0, 35.0)) and loc["FD2"] == pytest.approx((-80.0, -35.0))
    back = partmodel.from_frame([loc[k] for k in f], o, th)
    assert np.allclose(back, [f[k][:2] for k in f])
    # position 2: the board turned 180 deg -> its frame too (FD1 on the right, the same local layout)
    f2 = _fids((246.5, 1006.6), 180.0 - 2.6)
    assert partmodel.to_frame(f2, KIND)["FD5"] == pytest.approx((80.0, 35.0))


def test_outline_is_a_hexagon_with_its_corners_left_out():
    P, N = partmodel.outline({"W": 165.0}, step_mm=1.0, corner_mm=8.0)
    a = 165.0 / 2
    side = (P[:, 0] > a - 1e-6)                         # the +u flat
    assert side.any() and np.allclose(N[side], [1.0, 0.0])
    assert np.abs(P[side, 1]).max() <= 165.0 / math.sqrt(3) / 2 - 8.0 + 1e-6
    assert np.allclose(np.linalg.norm(N, axis=1), 1.0)


@pytest.mark.parametrize("o,th,heads_x", [((246.6, 804.5), 0.6, (332.0, 432.0)), ((1144.6, 804.7), 0.7, (1229.2,))])
def test_locate_a_moved_board(o, th, heads_x):
    """A board 4 mm and 1.5 deg from where it was last: found within 0.3 mm (fiducials), from all
    4 pictures (tray 1) or the 3 left ones (component tray 2: X max)."""
    model = {"W": 165.6, "cu": 0.0, "cv": 0.0}
    truth = _fids(o, th)
    prior = _fids((o[0] - 4.0, o[1] + 3.0), th - 1.5)
    heads = [(x, y) for x in heads_x for y in (o[1] - 87.0 - 35.0, o[1] - 87.0, o[1] - 87.0 + 35.0)]
    pairs = [(h, _picture(h, o, th, model)) for h in heads]
    L = partmodel.locate(KIND, model, prior, pairs, CAL, part_z=63.6)
    for k in truth:
        assert math.hypot(L["fiducials"][k][0] - truth[k][0], L["fiducials"][k][1] - truth[k][1]) < 0.3, k
    assert L["turn_deg"] == pytest.approx(1.5, abs=0.15) and L["contrast"] > partmodel.SEARCH["min_contrast"]


def test_teach_finds_the_outline_and_nothing_found_is_refused():
    model = {"W": 166.0, "cu": 0.6, "cv": -0.8}
    o, th = (246.6, 804.5), 0.6
    f = _fids(o, th)
    heads = [(332.0, 717.5), (432.0, 717.5), (332.0, 682.5), (432.0, 752.5)]
    pairs = [(h, _picture(h, o, th, model)) for h in heads]
    m = partmodel.teach(KIND, f, pairs, CAL, part_z=63.6, width_range=(160.0, 172.0))
    # the outline stays centred on the fiducials; where the pictures put it off is the webcam's bias
    assert m["W"] == pytest.approx(166.0, abs=0.3) and m["cu"] == 0.0 and m["cv"] == 0.0
    assert m["bias_xy"] == pytest.approx([0.6, -0.8], abs=0.15) and m["bias_n"] == 1
    # with that bias, a moved board is found where it is
    truth = _fids((o[0] + 3.0, o[1] - 2.0), th + 1.0)
    pairs2 = [(h, _picture(h, (o[0] + 3.0, o[1] - 2.0), th + 1.0, model)) for h in heads]
    L = partmodel.locate(KIND, m, f, pairs2, CAL, part_z=63.6)
    for k in truth:
        assert math.hypot(L["fiducials"][k][0] - truth[k][0], L["fiducials"][k][1] - truth[k][1]) < 0.3, k
    blank = [(h, np.full((1080, 1920), 200, np.uint8)) for h in heads]
    with pytest.raises(partmodel.PartModelError):
        partmodel.locate(KIND, model, f, blank, CAL, part_z=63.6)


def test_models_file(tmp_path):
    p = str(tmp_path / "m.json")
    partmodel.save({"kind": KIND, "W": 165.6, "cu": 0.0, "cv": 0.0}, path=p)
    assert partmodel.load(KIND, path=p)["W"] == 165.6 and partmodel.load("other", path=p) is None


def test_bias_nearest_weighs_most():
    m = {"kind": KIND, "W": 165.0, "bias_samples": []}
    partmodel.add_bias(m, {"xy": [0.8, -0.9], "turn_deg": 0.2, "at": [246.0, 804.0]})
    partmodel.add_bias(m, {"xy": [0.0, -1.8], "turn_deg": 0.0, "at": [1144.0, 804.0]})
    assert m["bias_n"] == 2 and m["bias_xy"] == pytest.approx([0.4, -1.35])
    (bx, by), bt = partmodel.bias_at(m, (1144.0, 1006.0))        # component tray 2, position 2
    assert abs(bx) < 0.15 and abs(by + 1.8) < 0.15
    (bx, by), bt = partmodel.bias_at(m, (246.0, 804.0))
    assert bx == pytest.approx(0.8, abs=0.05)
    for k in range(30):                                          # only the newest are kept
        partmodel.add_bias(m, {"xy": [0.0, 0.0], "turn_deg": 0.0, "at": [600.0, 800.0]})
    assert m["bias_n"] == 24 and m["bias_xy"] == pytest.approx([0.0, 0.0])


def test_fds_found_from_their_dots():
    """Operator 2026-11-24: find the hexaboard's FDs themselves in the webcam (backlit holes: bright
    dots). The outline alone is ~1 mm off (the board edge vs its FDs); the dots put them within 0.2 mm."""
    import cv2
    model = {"W": 165.6, "cu": 0.0, "cv": 0.0}
    o, th = (246.6, 804.5), 0.6
    truth = _fids(o, th)
    edge_off = (0.9, -0.7)                                   # the board's edge 0.9, -0.7 mm off its FDs
    heads = [(332.0, 717.5), (432.0, 717.5), (332.0, 682.5), (432.0, 752.5)]
    pairs = []
    for h in heads:
        img = _picture(h, (o[0] + edge_off[0], o[1] + edge_off[1]), th, model)
        for v in truth.values():
            px = CAL.project(h, [v[:2]], v[2])[0]
            cv2.circle(img, (int(round(px[0] * 8)), int(round(px[1] * 8))), 4 * 8, 250, -1, shift=3)
        pairs.append((h, img))
    prior = _fids((o[0] - 3.0, o[1] + 2.0), th - 1.0)
    L = partmodel.locate(KIND, model, prior, pairs, CAL, part_z=63.6)
    assert len(L["dots"]) == 4
    for k in truth:
        assert math.hypot(L["fiducials"][k][0] - truth[k][0], L["fiducials"][k][1] - truth[k][1]) < 0.2, k
    # without dots (another part type): the outline's ~1 mm
    old = partmodel.SEARCH["dot_kinds"]
    partmodel.SEARCH["dot_kinds"] = ()
    try:
        L = partmodel.locate(KIND, model, prior, pairs, CAL, part_z=63.6)
        worst = max(math.hypot(L["fiducials"][k][0] - truth[k][0], L["fiducials"][k][1] - truth[k][1]) for k in truth)
        assert 0.6 < worst < 1.6
    finally:
        partmodel.SEARCH["dot_kinds"] = old


TRUE_CAM = {"tx": -103.51, "ty": 77.64, "tz": -84.53, "rx": 0.0554, "ry": 0.0155, "rz": -0.0133, "f": 1497.4,
            "k1": 0.1326, "k2": -0.4304, "p1": -0.0159, "p2": 0.0006}


class _DotCam:
    """A webcam that shows bright dots at the FDs (a true camera model), head from the gantry."""

    def __init__(self, g, cam, fids):
        self.g, self.cam, self.fids, self.grabs = g, cam, fids, 0

    def grab(self):
        import cv2
        self.grabs += 1
        p = self.g.positions()
        img = np.full((1080, 1920), 70, np.uint8)
        for v in self.fids.values():
            q = self.cam.project((p["x"], p["y"], 0.0), [v[:3]])[0]
            if 0 <= q[0] < 1920 and 0 <= q[1] < 1080:
                cv2.circle(img, (int(round(q[0] * 8)), int(round(q[1] * 8))), 4 * 8, 250, -1, shift=3)
        return img


def test_center_the_webcam_on_two_fds(cfg):
    """Operator 2026-11-24: with a tilted webcam, centre it on an FD's dot (1-2 moves) where the lens
    and tilt don't matter; two FDs and the layout give all four. The GUI's camera model here has the
    wrong lens distortion: centred, the FDs still come out within 0.05 mm."""
    from pygantry.gantry import Gantry
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    truth = _fids((246.6, 804.5), 0.6)
    real = webcam.Camera(TRUE_CAM)
    cam = _DotCam(g, real, truth)
    cal = webcam.WebcamCalibration(CAL.A, CAL.offset, CAL.center, CAL.size, mark={"z": 80.5})
    cal.camera = webcam.Camera(dict(TRUE_CAM, k1=0.0, k2=0.0, p1=0.0, p2=0.0))   # the lens left out
    est = {k: [v[0] + 0.6, v[1] - 0.5, v[2]] for k, v in truth.items()}            # the outline's estimate
    # read off-centre with the wrong lens: wrong near the picture's corner
    head = (truth["FD2"][0] + 150.0, truth["FD2"][1] - 120.0)
    g.travel_to(head[0], head[1], 0.0)
    q = real.project((head[0], head[1], 0.0), [truth["FD2"][:3]])[0]
    assert q[0] < 600 and q[1] > 850
    off = cal.to_gantry(head, q, 63.6)
    assert math.hypot(off[0] - truth["FD2"][0], off[1] - truth["FD2"][1]) > 0.15
    # centred: right
    r = partmodel.center_on(g, cam, cal, est["FD1"][:2], 63.6, xlim=(0, 1250))
    assert r["centred"] and r["moves"] <= 2
    assert math.hypot(r["xy"][0] - truth["FD1"][0], r["xy"][1] - truth["FD1"][1]) < 0.05
    # the two FDs on the left (operator: the same everywhere), the layout for the rest
    layout = partmodel.to_frame(truth, KIND)
    assert sorted(partmodel.pick_pair(cal, est, 63.6, (0, 1250))) == ["FD1", "FD2"]
    turned = _fids((246.5, 1006.6), 180.0 - 2.6)                        # position 2: turned 180 deg
    assert sorted(partmodel.pick_pair(cal, turned, 63.6, (0, 1250))) == ["FD4", "FD5"]
    said = []
    out, got = partmodel.center_fds(g, cam, cal, KIND, est, layout, 63.6, say=said.append, xlim=(0, 1250))
    assert len(got) == 2
    for k in truth:
        assert math.hypot(out[k][0] - truth[k][0], out[k][1] - truth[k][1]) < 0.12, k      # 70 mm apart
    assert any("centred in" in m for m in said)
    # component tray 2 (X max): only the -X side can be centred -> FD1 and FD2
    far = {k: [v[0] + 898.0, v[1], v[2]] for k, v in truth.items()}
    assert sorted(partmodel.pick_pair(cal, far, 63.6, (0, 1250))) == ["FD1", "FD2"]
    # a learned centre offset is added
    m = {"kind": KIND}
    partmodel.add_center_sample(m, (0.2, -0.1))
    partmodel.add_center_sample(m, (0.4, -0.3))
    assert m["center_corr"] == pytest.approx([0.3, -0.2])


def test_the_webcam_offset_stays_with_the_table():
    """2026-11-25: the silicon's outline-vs-CH-marks offset (~1.9 mm) stayed in table coordinates at
    position 2 (turned 180 deg): (+1.14, -1.32) mm there vs (+0.60, -1.92) at position 1. Learned at
    position 1, it must be taken off as is at position 2 (a part-frame offset was 3.5 mm off)."""
    model = {"W": 165.6, "bias_samples": [{"xy": [0.0, -1.9], "uv": [0.0, -1.9], "turn_deg": 0.0, "at": [246, 804]}]}
    cal = webcam.WebcamCalibration(CAL.A, CAL.offset, CAL.center, CAL.size, mark={"z": 80.5})
    cal.camera = webcam.Camera(TRUE_CAM)
    for o, th in (((246.6, 804.5), 0.6), ((246.5, 1006.6), 180.0 - 2.6)):
        truth = _fids(o, th)
        # the outline seen 1.9 mm toward -Y of the fiducials' centre, whichever way the part turns
        out_o = (o[0], o[1] - 1.9)
        heads = [(332.0 + (o[0] - 246.6), 717.5 + (o[1] - 804.5)), (432.0 + (o[0] - 246.6), 717.5 + (o[1] - 804.5)),
                 (332.0 + (o[0] - 246.6), 682.5 + (o[1] - 804.5))]
        pairs = []
        for h in heads:
            img = np.full((1080, 1920), 200, np.uint8)
            import cv2
            r = 165.6 / math.sqrt(3.0)
            V = np.array([(r * math.cos(math.radians(30 + 60 * k)), r * math.sin(math.radians(30 + 60 * k))) for k in range(6)])
            px = cal.project(h, partmodel.from_frame(V, out_o, math.radians(th)), 63.6)
            cv2.fillPoly(img, [np.round(px * 8).astype(np.int32)], 60, shift=3)
            pairs.append((h, img))
        prior = _fids((o[0] + 2.0, o[1] - 1.5), th + 0.8)
        old = partmodel.SEARCH["dot_kinds"]
        partmodel.SEARCH["dot_kinds"] = ()
        try:
            L = partmodel.locate(KIND, model, prior, pairs, cal, part_z=63.6)
        finally:
            partmodel.SEARCH["dot_kinds"] = old
        for k in truth:
            # (turning the offset with the part would be ~3.8 mm off; 3 partial views fit to ~0.4 mm)
            assert math.hypot(L["fiducials"][k][0] - truth[k][0], L["fiducials"][k][1] - truth[k][1]) < 0.6, (th, k)


# ------------------------------------------------------------------ the silicon's corners
SI = "LD Full sensor"


def _ch(o, th_deg, z=75.8):
    """A silicon's CH marks (CH1 -u +v, CH191 +u +v, CH8 -u -v, CH197 +u -v) at o turned th_deg."""
    t = math.radians(th_deg)
    c, s = math.cos(t), math.sin(t)
    loc = {"CH1": (-83.0, 38.0), "CH191": (83.0, 38.0), "CH8": (-83.0, -38.0), "CH197": (83.0, -38.0)}
    return {k: [o[0] + c * a - s * b, o[1] + s * a + c * b, z] for k, (a, b) in loc.items()}


def _cut_hexagon(W, cut_mm=8.0):
    """The silicon's outline (part frame): the hexagon with each corner cut cut_mm along both flats."""
    V = partmodel.hexagon(W, (0.0, 0.0), 0.0)
    P = []
    for k in range(6):
        p, q, r = V[(k - 1) % 6], V[k], V[(k + 1) % 6]
        P.append(q + (p - q) / np.linalg.norm(p - q) * cut_mm)
        P.append(q + (r - q) / np.linalg.norm(r - q) * cut_mm)
    return np.array(P)


def _si_picture(head, o, th_deg, z=75.8, tape_mm=1.5, head_z=0.0):
    """The silicon (dark, cut corners) in its pocket: the tape band tape_mm wide around it (a
    stronger edge, further out) on the bright strip, seen from head at Z head_z."""
    import cv2
    up = 4                                    # drawn 4x finer, then averaged down: edges where they are
    img = np.full((1080 * up, 1920 * up), 250, np.uint8)
    th = math.radians(th_deg)
    for W, val in ((partmodel.CORNER["W"] + 2 * tape_mm, 150), (None, 95)):
        P = _cut_hexagon(W) if W else _cut_hexagon(partmodel.CORNER["W"])
        px = (CAL.project(head, partmodel.from_frame(P, o, th), z, head_z) + 0.5) * up - 0.5
        cv2.fillPoly(img, [np.round(px * 8).astype(np.int32)], val, shift=3)
    img = cv2.resize(img, (1920, 1080), interpolation=cv2.INTER_AREA)
    rng = np.random.RandomState(2)
    return np.clip(img.astype(np.float32) + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)


def test_corner_centring_search_reaches_an_estimate_2_75_mm_off():
    """2026-12-03: the outline's estimate 1.2-2.75 mm off (comp tray 2, silicon 100296). Centring
    looks +/- CORNER["center_search_mm"] (3 mm) around it: the corner found in every direction, the
    pocket's tape (1.5 mm further out) not taken for it."""
    o, th = (246.3, 804.2), 0.4
    V_true = partmodel.hexagon(partmodel.CORNER["W"], o, math.radians(th))
    assert partmodel.CORNER["center_search_mm"] >= 3.0
    for k in partmodel.CORNER["use"]:
        head = V_true[int(k)] - partmodel.center_offset(CAL, 75.8)
        img = _si_picture(head, o, th).astype(np.float32)
        for a in range(0, 360, 45):
            d = 2.75 * np.array([math.cos(math.radians(a)), math.sin(math.radians(a))])
            r = partmodel.find_corner(img, CAL, head, 75.8, V_true + d, int(k),
                                      search_mm=partmodel.CORNER["center_search_mm"])
            assert r is not None, (k, a)
            assert math.hypot(*(np.asarray(r["xy"]) - V_true[int(k)])) < 0.06, (k, a, r)


@pytest.mark.parametrize("th", [0.4, 180.0 - 0.6])
def test_silicon_corners_found_past_the_cut_and_inside_the_tape(th):
    """2026-11-25: the CH marks sit at the silicon's cut corners. The corner (the flats' crossing,
    past the cut) is found to ~0.05 mm though the estimate is 1 mm off and the pocket's tape makes a
    stronger edge 1.5 mm further out; the CH marks follow from two corners."""
    o = (246.3, 804.2)
    truth = _ch(o, th)
    V_true = partmodel.hexagon(partmodel.CORNER["W"], o, math.radians(th))
    V_est = partmodel.hexagon(partmodel.CORNER["W"], (o[0] + 0.8, o[1] - 0.6), math.radians(th + 0.3))
    model = {"W": 166.0, "fiducials": partmodel.to_frame(truth, SI)}
    got = {}
    for k in partmodel.CORNER["use"]:
        head = V_true[int(k)] - partmodel.center_offset(CAL, 75.8)
        r = partmodel.find_corner(_si_picture(head, o, th).astype(np.float32), CAL, head, 75.8, V_est, int(k))
        assert r is not None, k
        assert math.hypot(*(np.asarray(r["xy"]) - V_true[int(k)])) < 0.06, (k, r)
        got[k] = r["xy"]
    left = sorted(got, key=lambda k: got[k][0])[:2]
    out, res = partmodel.fids_from_corners(SI, model, {k: got[k] for k in left}, _ch((o[0] + 2, o[1]), th + 1))
    for n in truth:
        assert math.hypot(out[n][0] - truth[n][0], out[n][1] - truth[n][1]) < 0.1, n


def test_centre_the_webcam_on_two_silicon_corners():
    """The webcam centred on the two corners on the -X side (as the hexaboard's left FDs), the
    learned corner offset taken off: the CH marks to < 0.1 mm."""
    o, th = (1144.6, 1005.2), 180.0 + 0.5
    truth = _ch(o, th)
    model = {"W": 166.0, "fiducials": partmodel.to_frame(truth, SI), "corner_bias_samples": []}
    est = _ch((o[0] - 0.7, o[1] + 0.5), th - 0.4)
    heads = []

    def take(h):
        heads.append(list(h))
        return _si_picture(h, o, th)
    said = []
    out, got = partmodel.center_corners(None, None, CAL, SI, model, est, 75.8, say=said.append, take=take)
    assert len(got) == 2 and all(r["centred"] for r in got.values()), said
    assert {r["corner"] for r in got.values()} == {"0", "5"}           # turned 180 deg: 0 and 5 on the left
    for n in truth:
        assert math.hypot(out[n][0] - truth[n][0], out[n][1] - truth[n][1]) < 0.1, n
    assert len(heads) <= 2 * (partmodel.CENTER["max_moves"] + 1)


def test_the_second_corner_is_searched_from_the_first():
    """2026-12-03, comp tray 1 pos 1: the outline's estimate was ~2.5 mm off. Corner 3 was centred
    (0.09 mm from where the CH marks put it), but corner 2 was looked for at the estimate, past the
    2 mm search, and the run went on from the outline's estimate. The second corner is now looked for
    from where the first one is; with only one corner the estimate is moved onto it."""
    o, th = (244.8, 802.4), 0.45
    truth = _ch(o, th)
    model = {"W": 166.0, "fiducials": partmodel.to_frame(truth, SI), "corner_bias_samples": []}
    est = _ch((o[0] + 1.7, o[1] - 0.2), th - 1.3)
    V_est = partmodel.hexagon(partmodel.CORNER["W"], partmodel.frame(est, SI)[0], partmodel.frame(est, SI)[1])
    V_true = partmodel.hexagon(partmodel.CORNER["W"], o, math.radians(th))
    off = {k: math.hypot(*(V_est[k] - V_true[k])) for k in (2, 3)}
    assert off[3] < 2.0 < off[2], off                    # as on 12-03: the second corner past the search

    def take(h):
        return _si_picture(h, o, th)
    said = []
    out, got = partmodel.center_corners(None, None, CAL, SI, model, est, 75.8, say=said.append, take=take)
    assert {r["corner"] for r in got.values()} == {"2", "3"}, said
    for n in truth:
        assert math.hypot(out[n][0] - truth[n][0], out[n][1] - truth[n][1]) < 0.1, n
    # the second corner not seen at all: the estimate moved onto the first (its turn kept)
    c3 = V_true[3] - partmodel.center_offset(CAL, 75.8)
    blank = np.full_like(take(c3), 128)
    out, got = partmodel.center_corners(None, None, CAL, SI, model, est, 75.8, say=said.append,
                                        take=lambda h: take(h) if abs(h[1] - c3[1]) < 20 else blank)
    assert [r["corner"] for r in got.values()] == ["3"] and "one corner centred" in said[-1], said
    d = np.subtract(out["CH8"][:2], truth["CH8"][:2])
    assert math.hypot(*d) < 0.3                           # CH8 is near corner 3 (the 1.3 deg turn error carries)


def test_a_missed_first_corner_is_tried_again_from_the_second():
    """2026-12-03 13:37, comp 1 pos 2: the outline's estimate put the first corner 2.75 mm off, past
    the search, and the second corner was never tried. Every corner is tried, and a missed one again
    from where a found one puts the part. (The +/- 3 mm search now reaches that estimate: the first
    corner's first picture is blank here, as one with the corner out of it.)"""
    o, th = (244.8, 1008.2), 180.0 + 1.06
    truth = _ch(o, th)
    model = {"W": 166.0, "fiducials": partmodel.to_frame(truth, SI), "corner_bias_samples": []}
    est = _ch((o[0] + 1.7, o[1] + 0.1), th - 1.0)            # corner 5 ~3 mm off, corner 0 ~1.8 mm
    said, n = [], [0]

    def take(h):
        n[0] += 1
        return np.full((1080, 1920), 250, np.uint8) if n[0] == 1 else _si_picture(h, o, th)
    out, got = partmodel.center_corners(None, None, CAL, SI, model, est, 75.8, say=said.append, take=take)
    assert any("corner 5 not found" in t for t in said), said    # first try: past the search
    assert {r["corner"] for r in got.values()} == {"0", "5"}, said
    for n in truth:
        assert math.hypot(out[n][0] - truth[n][0], out[n][1] - truth[n][1]) < 0.1, n


def test_corner_centring_stays_lowered(cfg, monkeypatch):
    """Operator 2026-12-03: the silicon's corners centred with the head at Z 60 (the picture 1.62x
    larger), from an estimate 2 mm off: both found, the CH marks within 0.1 mm, each corner at the
    picture's centre. On the gantry (operator 2026-12-04): the head goes down once per corner, the
    centring moves are made at Z 60, and it goes up again after each corner."""
    from pygantry.gantry import Gantry
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    monkeypatch.setattr(webcam, "LOWERED", {})
    o, th = (244.8, 1008.2), 180.0 + 0.6
    truth = _ch(o, th)
    model = {"W": 166.0, "fiducials": partmodel.to_frame(truth, SI), "corner_bias_samples": []}
    est = _ch((o[0] + 1.5, o[1] - 1.2), th - 0.4)
    zs, shots = [], []
    real = g._move_now
    monkeypatch.setattr(g, "_move_now", lambda t, *a, **k: (zs.append(t["z"]) if set(t) == {"z"} else None)
                        or real(t, *a, **k))

    class Cam:
        def grab(self):
            p = g.positions()
            shots.append(p["z"])
            return _si_picture((p["x"], p["y"]), o, th, head_z=p["z"])
    out, got = partmodel.center_corners(g, Cam(), CAL, SI, model, est, 75.8, head_z=60.0)
    assert {r["corner"] for r in got.values()} == {"0", "5"}
    assert all(r["head_z"] == 60.0 for r in got.values())
    for n in truth:
        assert math.hypot(out[n][0] - truth[n][0], out[n][1] - truth[n][1]) < 0.1, n
    # centred: the corner at the picture's centre with the head lowered, not at Z 0's
    for r in got.values():
        c = CAL.project(r["head"], [r["xy"]], 75.8, 60.0)[0] if "head" in r else None
        if c is not None:
            assert math.hypot(c[0] - 960, c[1] - 540) < 40 * webcam.zoom(CAL, 75.8, 60.0), r
    zt = float(g.cfg.travel_z)
    assert len(shots) > 2 and all(z == pytest.approx(60.0) for z in shots), shots   # centring moves, all at Z 60
    assert zs == [pytest.approx(v) for v in (60.0, zt, 60.0, zt)], zs
    assert g.positions()["z"] == pytest.approx(zt) and not webcam.LOWERED


def test_learned_corrections_per_head_height():
    """The centre and corner corrections learned at one head height are not used at another
    (2026-12-03: the lowered pictures have their own); none at a height -> zero."""
    m = {}
    partmodel.add_center_sample(m, (0.3, -0.2))
    partmodel.add_center_sample(m, (0.1, 0.4), head_z=40.0)
    assert np.allclose(partmodel.center_corr(m), (0.3, -0.2))
    assert np.allclose(partmodel.center_corr(m, 40.0), (0.1, 0.4))
    assert np.allclose(partmodel.center_corr(m, 60.0), (0.0, 0.0))
    m = {"corner_bias_samples": []}
    partmodel.add_corner_bias(m, (0.2, 0.1), True, (240, 1000))
    partmodel.add_corner_bias(m, (-0.3, 0.05), True, (240, 1000), head_z=60.0)
    partmodel.add_corner_bias(m, (0.5, 0.5), False, (240, 1000))
    assert np.allclose(partmodel.corner_corr(m, True), (0.2, 0.1))
    assert np.allclose(partmodel.corner_corr(m, True, 60.0), (-0.3, 0.05))
    assert np.allclose(partmodel.corner_corr(m, True, 40.0), (0.0, 0.0))
    assert np.allclose(partmodel.corner_corr(m, False), (0.5, 0.5))


def test_outline_pictures_are_kept(tmp_path, monkeypatch):
    """Operator 2026-12-12: every part's outline pictures are kept, one folder per part, each
    picture named by its fiducial and head position."""
    import os
    monkeypatch.setattr(webcam, "IMG_DIR", str(tmp_path))
    imgs = {"FD1": np.zeros((20, 30, 3), np.uint8), "FD5": np.full((20, 30, 3), 255, np.uint8)}
    heads = {"FD1": [429.219, 935.375], "FD5": [329.156, 936.259]}
    folder = partmodel.keep_outline_pictures("component tray 1 pos 2 hexaboard", heads, imgs)
    assert folder and os.path.dirname(folder) == str(tmp_path)
    assert folder.endswith("_outline_component_tray_1_pos_2_hexaboard")
    assert sorted(os.listdir(folder)) == ["FD1_X429.219_Y935.375.jpg", "FD5_X329.156_Y936.259.jpg"]


def test_one_switch_stops_the_debug_pictures_but_not_the_misses(tmp_path, monkeypatch):
    """Operator 2026-12-12: webcam.KEEP_DEBUG_PICTURES stops the pictures kept only to look at
    (here a centring picture); a miss's picture is kept either way, and the result is the same."""
    import os

    class Cal:                                   # 0.1 mm per px, the picture's centre at (100, 100)
        center = np.array([100.0, 100.0])
        camera = None

        def to_gantry(self, h, px, z, head_z=0.0):
            return (h[0] + (px[0] - 100.0) * 0.1, h[1] + (px[1] - 100.0) * 0.1)

        def project(self, h, pts, z, head_z=0.0):
            return [np.array([100.0 + (p[0] - h[0]) * 10.0, 100.0 + (p[1] - h[1]) * 10.0]) for p in pts]

    class G:
        is_simulated = False

    def dot_at(px):
        img = np.zeros((200, 200, 3), np.uint8)
        if px is not None:
            import cv2
            cv2.circle(img, (int(px[0]), int(px[1])), 4, (255, 255, 255), -1)
        return img
    monkeypatch.setattr(webcam, "IMG_DIR", str(tmp_path))
    results = {}
    for keep in (True, False):
        monkeypatch.setattr(webcam, "KEEP_DEBUG_PICTURES", keep)
        for f in os.listdir(tmp_path):
            os.remove(os.path.join(tmp_path, f))
        r = partmodel.center_on(G(), None, Cal(), (10.0, 20.0), 60.0, take=lambda h: dot_at((100, 100)))
        results[keep] = r["xy"]
        kept = os.listdir(tmp_path)
        assert any("dot_move0" in f for f in kept) == keep
        assert partmodel.center_on(G(), None, Cal(), (10.0, 20.0), 60.0, take=lambda h: dot_at(None)) is None
        assert any("missed_dot" in f for f in os.listdir(tmp_path))
    assert results[True] == results[False]
