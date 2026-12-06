"""Phase 3, step 1b: component (LD Full sensor / hexaboard) fiducials and center (simulation)."""
import math
import os

import numpy as np
import pytest

from pygantry import components, config
from pygantry.gantry import Gantry

A_TTU = 0.00044246 * np.eye(2)
CROSS = (1295.5, 971.5)
SIM_FEATURE = "Assembly Tray Circle"      # the simulated scene shows the tray dot at each fiducial


def _cal():
    from fiducial_vision.calibration import Calibration
    return Calibration(A_TTU, list(CROSS), [2592, 1944], rms_um=0.1, n_points=2)


def _sim(cfg, kind="LD Full sensor", tray_id="1", slot=0, shift=(0.2, -0.1), swap=False):
    """The part was placed again: all 4 fiducials moved by `shift` from the last record."""
    import cv2
    from pygantry.fiducials import fv_config, fv_detect
    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    d = fv_detect(scene, fv_config.get_feature(SIM_FEATURE))
    off = A_TTU.dot(np.array([d.x, d.y]) - np.array(CROSS))
    last = components.read_last(tray_id, kind, slot)
    truth = {n: [p[0] + shift[0], p[1] + shift[1], p[2]] for n, p in last.items()}
    if swap:                                             # two fiducials that are really elsewhere
        names = list(truth)
        truth[names[1]][0] += 0.3
    z = list(last.values())[0][2]
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=A_TTU,
                         scene_origin=[np.array(t[:2]) - off for t in truth.values()], focus_z=z)
    g.arm(); g.enable(); g.home()
    return g, truth


def test_types_files_and_order():
    s = components.TYPES["LD Full sensor"]
    assert s["names"] == ("CH1", "CH191", "CH8", "CH197") and s["size_mm"] == (165.98, 75.999)
    h = components.TYPES["LD Full hexaboard"]
    assert h["names"] == ("FD1", "FD5", "FD2", "FD4") and h["size_mm"] == (160.0, 70.0)
    for kind in components.TYPES:
        assert "1" in components.tray_ids(kind)
        for slot in (0, 1):
            pts = list(components.read_last("1", kind, slot).values())
            (a1, a2), (b1, b2) = components.spacing(pts)
            na, nb = components.TYPES[kind]["size_mm"]
            assert max(abs(a1 - na), abs(a2 - na), abs(b1 - nb), abs(b2 - nb)) < 0.1   # TTU's own records


def test_center_is_ttu_function():
    pts = list(components.read_last("1", "LD Full sensor", 0).values())
    r = components.calculate_center(pts, 0)
    mean = [sum(p[i] for p in pts) / 4 for i in range(3)]
    assert all(abs(r["center"][i] - mean[i]) < 1e-9 for i in range(3))      # center = mean of the 4
    assert abs(math.degrees(r["center"][3])) < 15 and len(r["CH1"]) == 4 and len(r["ID"]) == 4


@pytest.mark.parametrize("kind", ["LD Full sensor", "LD Full hexaboard"])
def test_measure_four_fiducials_and_center(cfg, kind):
    g, truth = _sim(cfg, kind=kind)
    s = components.ComponentSession("1", kind, 0, feature=SIM_FEATURE, cal=_cal())
    with pytest.raises(components.ComponentError, match="record"):
        s.compute(g)
    for name in s.NAMES:
        s.go_to(g, name)
        s.align(g, name)
        m = s.record(g, name)
        t = truth[name]
        assert 1000 * math.hypot(m[0] - t[0], m[1] - t[1]) < 3.0, (name, m, t)
    r = s.compute(g, save=False)
    expect = components.calculate_center([truth[n] for n in s.NAMES], 0)
    assert 1000 * math.hypot(r["center"][0] - expect["center"][0], r["center"][1] - expect["center"][1]) < 3.0
    assert abs(r["spacing_mm"]["worst_diff_um"]) < 150
    assert "center" in components.summary(r)


def test_wrong_spacing_stops(cfg):
    g, truth = _sim(cfg, swap=True)                      # CH191 really 0.3 mm off: spacing wrong
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    for name in s.NAMES:
        s.go_to(g, name)
        s.align(g, name, focus=False)
        s.record(g, name)
    with pytest.raises(components.ComponentError, match="spacing"):
        s.compute(g, save=False)


def test_record_by_eye_when_not_detected(cfg):
    g, truth = _sim(cfg)
    s = components.ComponentSession("1", "LD Full sensor", 0, feature="Hexaboard FD", cal=_cal())
    s.go_to(g, "CH1")
    with pytest.raises(components.ComponentError, match="not found"):
        s.record(g, "CH1")                               # the hexaboard-hole detector sees no hole here
    m = s.record(g, "CH1", manual=True)
    assert "CH1" in s.manual and m == [g.positions()[k] for k in ("x", "y", "z")]


def test_gui_component_tab(cfg, monkeypatch, tk_root):
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, truth = _sim(cfg, kind="LD Full hexaboard")
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append(title) or True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None

    def idle():
        end = time.time() + 60
        while time.time() < end:
            root.update()
            time.sleep(0.02)
            if not app.busy and app.jobs.empty():
                return
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        app.cal = _cal()
        app.comp_kind.set("LD Full hexaboard"); app.comp_tray.set("1"); app.comp_slot.set("1")
        app.show_comp()
        assert app.comp_rows[0][0].cget("text") == "FD1" and "folder 0" in app.comp_info.cget("text")
        assert app.comp_rows[0][1].cget("text").startswith("last X ") and " Z " in app.comp_rows[0][1].cget("text")
        app._comp_session().feature = SIM_FEATURE        # the simulated scene shows a circle
        app.measure_comp(); idle()
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "measure component tray 1 pos 1 hexaboard: done" in log and "center" in log, log
        assert asked[0] == "Component tray 1 pos 1 hexaboard: go to FD1" and "Focus" in asked
        end = time.time() + 0.5                           # one display tick refreshes the labels
        while time.time() < end:
            root.update()
            time.sleep(0.02)
        assert app.comp_rows[3][1].cget("text").startswith("rec  X ") and " Z " in app.comp_rows[3][1].cget("text")
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_prediction_with_rotation_after_two_fiducials(cfg):
    """The part is turned 0.3 deg and shifted: after CH1 and CH191 are recorded, CH8 and CH197
    are predicted with the rotation."""
    kind, tray_id, slot = "LD Full sensor", "1", 0
    last = components.read_last(tray_id, kind, slot)
    names = components.TYPES[kind]["names"]
    t = math.radians(0.3)
    cx, cy = last[names[0]][0], last[names[0]][1]
    truth = {n: [cx + 0.15 + math.cos(t) * (p[0] - cx) - math.sin(t) * (p[1] - cy),
                 cy - 0.1 + math.sin(t) * (p[0] - cx) + math.cos(t) * (p[1] - cy), p[2]]
             for n, p in last.items()}
    s = components.ComponentSession(tray_id, kind, slot, feature=SIM_FEATURE, cal=_cal())
    s.measured[names[0]] = truth[names[0]]
    x, y, _, how = s.predicted(names[2])
    assert "shifted like" in how
    s.measured[names[1]] = truth[names[1]]
    for n in names[2:]:
        x, y, _, how = s.predicted(n)
        assert "fitted" in how and "0.300 deg" in how
        assert 1000 * math.hypot(x - truth[n][0], y - truth[n][1]) < 1.0, (n, x, y, truth[n])


def test_go_to_computed_points_for_checking(cfg):
    g, truth = _sim(cfg, kind="LD Full sensor")
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    with pytest.raises(components.ComponentError, match="Finish & save first"):
        s.go_to_point(g, "center")
    for n in s.NAMES:
        s.measured[n] = truth[n]
    r = s.compute(g, save=False)
    asked = []
    g.confirm_fn = lambda title, text: asked.append((title, text)) or True
    for which in components.POINTS:
        s.go_to_point(g, which)
        p = g.positions()
        assert abs(p["x"] - r[which][0]) < 1e-9 and abs(p["y"] - r[which][1]) < 1e-9
        assert abs(p["z"] - r["center"][2]) < 1e-9
    assert [t for t, _ in asked] == ["Component tray 1 pos 1 sensor: go to %s (check)" % w for w in components.POINTS]
    assert "Z down" in asked[0][1]                       # from the top: down only
    assert "Z up" in asked[1][1] and "Z down" in asked[1][1]   # then up, across, down


def test_wrong_row_record_warns_and_clear_undoes_it(cfg):
    """FD5's Record pressed while on FD2: recorded as FD5 (the operator's choice) with a WARNING;
    Clear FD5 removes it and the predictions follow; then FD2 is recorded. Any order works."""
    kind = "LD Full hexaboard"
    g, truth = _sim(cfg, kind=kind, shift=(0.3, -0.2))
    said = []
    s = components.ComponentSession("1", kind, 0, feature=SIM_FEATURE, cal=_cal(), say=said.append)
    s.go_to(g, "FD2")                                    # start with FD2, not FD1
    s.align(g, "FD2", focus=False)
    s.record(g, "FD5")                                   # wrong button: still recorded as FD5
    assert "FD5" in s.measured and "FD5" in s.warned
    assert any(m.startswith("WARNING") and "FD2" in m and "Clear" in m for m in said), said
    bad = s.predicted("FD1")[:2]                         # predictions now use the wrong FD5
    s.clear(g, "FD5")
    assert "FD5" not in s.measured and "FD5" not in s.warned
    assert s.predicted("FD1")[:2] != bad                 # back to the last record
    s.record(g, "FD2")
    assert "FD2" not in s.warned
    for n in ("FD4", "FD1", "FD5"):                      # predictions from FD2 land on each
        x, y, _, _ = s.predicted(n)
        assert 1000 * math.hypot(x - truth[n][0], y - truth[n][1]) < 5.0, n
        s.go_to(g, n)
        s.align(g, n, focus=False)
        s.record(g, n)
    r = s.compute(g, save=False)
    assert r["spacing_mm"]["worst_diff_um"] < 200       # the file's own records are ~90 um off nominal
    s.clear(g, "FD1")
    assert s.result is None                             # a computed result no longer matches


def test_record_refused_between_fiducials(cfg):
    kind = "LD Full sensor"
    g, truth = _sim(cfg, kind=kind)
    s = components.ComponentSession("1", kind, 0, feature=SIM_FEATURE, cal=_cal())
    name, dist, sure = s.identify((truth["CH1"][0] + truth["CH191"][0]) / 2, truth["CH1"][1])
    assert not sure                                      # halfway between two fiducials
    name, dist, sure = s.identify(truth["CH8"][0], truth["CH8"][1])
    assert name == "CH8" and sure


def test_go_to_flags_a_far_prediction(cfg):
    kind = "LD Full sensor"
    g, truth = _sim(cfg, kind=kind)
    s = components.ComponentSession("1", kind, 0, feature=SIM_FEATURE, cal=_cal())
    s.measured["CH1"] = [truth["CH1"][0] + 12.0, truth["CH1"][1], truth["CH1"][2]]  # 12 mm off in X
    asked = []
    g.confirm_fn = lambda title, text: asked.append(text) or False                    # look, then cancel
    from pygantry.safety import Cancelled
    with pytest.raises(Cancelled):
        s.go_to(g, "CH8")
    assert "!! WARNING: +12.2 mm in X" in asked[0]          # 12 mm wrong record + 0.2 mm reseat
    asked.clear()
    s.measured["CH1"] = [truth["CH1"][0] + 8.0, truth["CH1"][1] - 9.0, truth["CH1"][2]]   # within 10 mm each
    with pytest.raises(Cancelled):
        s.go_to(g, "CH8")
    assert "WARNING" not in asked[0]


def test_align_sets_the_part_exposure_before_focus(cfg):
    g, truth = _sim(cfg, kind="LD Full sensor")
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    g.set_camera(exposure_us=50000)                       # left over from a hexaboard
    seen = []
    real_climb = components.FiducialSession.align.__globals__["fiducials"].focus_climb
    def climb(gg, *a, **k):
        seen.append(gg.camera_settings()["exposure_us"])
        return real_climb(gg, *a, **k)
    import pygantry.fidsession as fs
    old = fs.fiducials.focus_climb
    fs.fiducials.focus_climb = climb
    try:
        s.feature = "LD Sensor Fiducial"                  # the part's own feature (5 ms since 2026-12-03)
        s.go_to(g, "CH1")
        try:
            s.align(g, "CH1")
        except components.ComponentError:
            pass                                          # the simulated scene is a tray dot
    finally:
        fs.fiducials.focus_climb = old
    assert seen[0] == 5000.0                              # switched to 5 ms before focusing


def test_last_measurement_is_the_next_start():
    """One file per component tray, position and part, overwritten; read back as the start."""
    import os
    names = components.TYPES["LD Full hexaboard"]["names"]
    pts = {n: [100.0 + i, 800.0, 64.0] for i, n in enumerate(names)}
    r = {"component_tray": "2", "slot": "pos 2", "kind": "LD Full hexaboard", "time": "t1",
         "dry_run": False, "simulated": False, "measured": pts}
    path = components._save(r)
    assert os.path.basename(path) == "comp2_pos2_hexaboard.json"
    last, src = components.last_record("2", "LD Full hexaboard", 1)
    assert last == pts and src == "last measured t1"
    assert components.last_record("2", "LD Full hexaboard", 0)[1].startswith("FiducialsLDFullHB.txt")
    assert components.last_record("2", "LD Full sensor", 1)[1].startswith("FiducialsLDFullSensor.txt")
    components._save(dict(r, time="t2"))
    assert os.listdir(os.path.dirname(path)) == ["comp2_pos2_hexaboard.json"]


def test_sensor_and_hexaboard_starts_are_kept_apart():
    """The silicon (protomodule) and the hexaboard (module) sit at different heights: each part
    type has its own last measurement, even on the same component tray and position."""
    def save(kind, z):
        names = components.TYPES[kind]["names"]
        components._save({"component_tray": "1", "slot": "pos 1", "kind": kind, "time": kind,
                          "dry_run": False, "simulated": False,
                          "measured": {n: [200.0 + i, 800.0, z] for i, n in enumerate(names)}})

    save("LD Full sensor", 75.8)
    save("LD Full hexaboard", 64.2)
    sensor, src_s = components.last_record("1", "LD Full sensor", 0)
    hexb, src_h = components.last_record("1", "LD Full hexaboard", 0)
    assert {p[2] for p in sensor.values()} == {75.8} and src_s == "last measured LD Full sensor"
    assert {p[2] for p in hexb.values()} == {64.2} and src_h == "last measured LD Full hexaboard"
    assert set(sensor) == {"CH1", "CH191", "CH8", "CH197"} and set(hexb) == {"FD1", "FD5", "FD2", "FD4"}


def test_focus_steps_until_worse(cfg, monkeypatch):
    """Focus steps until the image gets worse (operator 2026-11-16: fewer Z moves): already in
    focus, 3 images; a little off, a few more; the first fiducial coarse then fine; still sharper
    at the last step: the careful 13-image sweep. On the simulated camera (blur grows with the
    distance from the focus Z)."""
    import pygantry.fidsession as fs
    from pygantry import fiducials
    g, truth = _sim(cfg, kind="LD Full sensor")
    t = truth["CH1"]
    zf = t[2]
    g.travel_to(t[0], t[1], zf)
    zb, pts, limit = fiducials.focus_climb(g, step_mm=0.05, max_steps=4)
    assert len(pts) == 3 and not limit and abs(zb - zf) < 0.03
    g.move(z=zf + 0.12)
    zb, pts, limit = fiducials.focus_climb(g, step_mm=0.05, max_steps=4)
    assert 4 <= len(pts) <= 6 and not limit and abs(zb - zf) < 0.03
    g.move(z=zf + 0.9)
    _, pts, limit = fiducials.focus_climb(g, step_mm=0.05, max_steps=4)
    assert limit                                          # far off (flat): the caller sweeps wider
    # the session: first fiducial coarse then fine; the others fine; far off: the careful sweep
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    calls = []
    real = fiducials.focus_climb
    monkeypatch.setattr(fs.fiducials, "focus_climb", lambda gg, **k: calls.append(k["step_mm"]) or real(gg, **k))
    sweeps = []
    monkeypatch.setattr(fs.fiducials, "focus_sweep", lambda gg, **k: sweeps.append(k) or (zf, []))
    g.move(z=zf + 0.03)
    s.focus(g, "CH1")
    assert calls == [0.10, 0.05] and not sweeps
    s.measured["CH1"] = list(t)
    calls.clear()
    g.move(z=zf - 0.02)
    s.focus(g, "CH1")
    assert calls == [0.05] and not sweeps
    g.move(z=zf - 0.8)
    s.focus(g, "CH1")
    assert sweeps and sweeps[0]["n"] == 13
    # located by the webcam: the first fiducial's Z is the last part's at this position -> fine steps only
    s.measured.clear()
    s.guess = {n: list(p) for n, p in s.last.items()}
    s.guess_from = "webcam"
    calls.clear()
    del sweeps[:]
    g.move(z=zf + 0.02)
    s.focus(g, "CH1")
    assert calls == [0.05] and not sweeps


def test_focus_climb_accepts_a_clear_peak():
    """Live 2026-11-21: 797 / 879 / 790 at 0.05 mm steps is a peak (10% spread, below the 15%
    flat limit), not 'not settled' (which sent it to the 19-image careful sweep)."""
    class G:
        def __init__(self, curve):
            self.z, self.curve = 75.8, curve

        def positions(self):
            return {"x": 0.0, "y": 0.0, "z": self.z, "u": 0.0}

        def move(self, z=None, speed=None):
            self.z = z

        def grab(self):
            return self.z

        def confirm(self, *a):
            pass
    peak = {75.75: 797.0, 75.8: 879.0, 75.85: 790.0}
    flat = {75.75: 860.0, 75.8: 879.0, 75.85: 855.0}                  # 2-3% lower: not clear
    for curve, settled in ((peak, True), (flat, False)):
        g = G(curve)
        import pygantry.fiducials as fmod
        old = fmod.focus_score
        fmod.focus_score = lambda z, c=curve: c[min(c, key=lambda k: abs(k - z))]
        try:
            zb, pts, limit = fmod.focus_climb(g, step_mm=0.05, max_steps=4, confirm=False)
        finally:
            fmod.focus_score = old
        assert len(pts) == 3 and limit == (not settled)
        assert abs(zb - 75.8) < 0.01


HB_FOCUS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "hexaboard_fd_focus_20261121")


def test_hexaboard_ring_sharpness_on_real_pictures():
    """Hexaboard FD1 (2026-11-21): the backlit hole's edge is sharp at the operator's focus (Z
    64.348) and soft 0.6 mm above, where the whole-image sharpness was higher (scratches)."""
    import cv2
    import numpy as np
    from pygantry import fiducials
    off = cv2.imread(os.path.join(HB_FOCUS, "fd1_z63.748_off0.6.jpg"), cv2.IMREAD_GRAYSCALE)
    on = cv2.imread(os.path.join(HB_FOCUS, "fd1_z64.348_focus.jpg"), cv2.IMREAD_GRAYSCALE)
    s_on, s_off = fiducials.ring_sharpness(on), fiducials.ring_sharpness(off)
    assert s_on > 5 * s_off > 0
    blurred = [fiducials.ring_sharpness(cv2.GaussianBlur(on, (0, 0), s)) for s in (8, 16, 32, 64)]
    assert all(a > b for a, b in zip([s_on] + blurred, blurred))           # softer edge, lower score
    assert fiducials.ring_sharpness(np.full_like(on, 80)) == 0.0
    assert fiducials.focus_setup("Hexaboard FD")["score"] is fiducials.ring_sharpness
    assert fiducials.focus_setup("LD Sensor Fiducial")["score"] is fiducials.focus_score


def test_hexaboard_focus_found_from_0p6_mm_off():
    """The live case: the record's Z 0.6 mm above the FD's focus. The hexaboard focus (ring edge,
    longer coarse steps, wider sweep) gets there; the first fiducial and a later one."""
    import cv2
    from pygantry import fiducials
    on = cv2.imread(os.path.join(HB_FOCUS, "fd1_z64.348_focus.jpg"), cv2.IMREAD_GRAYSCALE)
    zf = 64.348

    class G:
        def __init__(self, z):
            self.z = z
            self.log = type("L", (), {"info": staticmethod(lambda *a, **k: None)})()

        def positions(self):
            return {"x": 0.0, "y": 0.0, "z": self.z, "u": 0.0}

        def move(self, z=None, speed=None, **k):
            self.z = z

        def grab(self):
            s = 100.0 * abs(self.z - zf)                    # ~60 px blur at 0.6 mm, like the live picture
            return on if s < 0.3 else cv2.GaussianBlur(on, (0, 0), s)

        def confirm(self, *a):
            pass
    for first in (True, False):
        for off in (-0.6, 0.3, -0.05):
            g = G(zf + off)
            zb, images, how = fiducials.focus_auto(g, first=first, feature="Hexaboard FD")
            assert abs(zb - zf) < 0.04, (first, off, zb, how)
            assert how == "steps" and images <= (12 if abs(off) > 0.1 else 6), (first, off, images, how)


def test_measure_all_keeps_the_ones_recorded_by_hand():
    """Record the first fiducials by hand, then Measure all does the rest. After a Compute,
    Measure all starts again with all of them, from the last measured positions."""
    s = components.ComponentSession("1", "LD Full sensor", 0, cal=None)
    names = list(s.NAMES)
    order = ["CH1", "CH8", "CH191", "CH197"]          # after the first, the nearest (the short side)
    assert s.start_measure_all() == (order, [])
    s.measured[names[0]] = [100.0, 200.0, 64.0]
    s.measured[names[1]] = [266.0, 200.0, 64.1]
    assert s.start_measure_all() == (names[2:], names[:2])
    s.result = {"center": [0, 0, 0, 0]}                       # computed: a finished measurement
    todo, kept = s.start_measure_all()
    # all again, CH1 first, then the nearest to CH1's new start (the made-up CH191, 166 mm away)
    assert (todo, kept) == (["CH1", "CH191", "CH8", "CH197"], []) and s.measured == {} and s.result is None
    assert s.last[names[0]] == [100.0, 200.0, 64.0]           # the next start


# ---------------------------------------------------------------- silicon checks (2026-11-14)
def _sensor_result(**kw):
    pts = list(components.read_last("1", "LD Full sensor", 0).values())
    r = {"kind": "LD Full sensor", "component_tray": "1", "slot": "pos 1"}
    r.update(components.calculate_center(pts, 0))
    r.update(kw)
    return r


def test_diagonals_catch_lookalike_fiducials(cfg):
    """Both CH1 and CH191 measured on their look-alikes (3 mm along the long side): the sides
    barely change, the diagonals do."""
    g = Gantry.simulated(cfg, dry_run=False)
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    last = dict(s.last)
    ux, uy = np.subtract(last["CH191"][:2], last["CH1"][:2]) / np.hypot(*np.subtract(last["CH191"][:2],
                                                                                    last["CH1"][:2]))
    moved = {n: list(p) for n, p in last.items()}
    for n in ("CH1", "CH191"):
        moved[n][0] += 3.0 * ux
        moved[n][1] += 3.0 * uy
    pts = [moved[n] for n in s.NAMES]
    (a1, a2), (b1, b2) = components.spacing(pts)
    na, nb = components.TYPES["LD Full sensor"]["size_mm"]
    assert max(abs(a1 - na), abs(a2 - na), abs(b1 - nb), abs(b2 - nb)) < 0.2 + 0.07   # sides alone: missed
    s.measured = moved
    with pytest.raises(components.ComponentError, match="look-alike"):
        s.compute(g, save=False)
    s.measured = {n: list(p) for n, p in last.items()}                  # the real ones: fine
    r = s.compute(g, save=False)
    assert len(r["spacing_mm"]["diagonal"]) == 2 and r["spacing_mm"]["worst_diff_um"] < 200


def test_center_check_silicon_only(cfg, monkeypatch, tmp_path):
    monkeypatch.setattr(components, "SIM_CENTER_DIR", str(tmp_path))
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    asked = []
    hb = {"kind": "LD Full hexaboard", "center": [300.0, 800.0, 64.0, 0.0]}
    n0 = len(g.motion.history)
    assert components.check_center(g, hb, ask=lambda t, x: asked.append(t) or True) is None
    assert len(g.motion.history) == n0 and asked == []                  # a hexaboard: nothing
    r = _sensor_result()
    assert components.check_center(g, r, ask=lambda t, x: asked.append(t) or True) is True
    pos = g.positions()
    assert (pos["x"], pos["y"], pos["z"]) == pytest.approx(tuple(r["center"][:3]))
    assert asked == ["Silicon center check"] and r["center_checks"][-1]["ok"] is True
    with pytest.raises(components.ComponentError, match="center check failed"):
        components.check_center(g, r, ask=lambda t, x: False)
    assert r["center_checks"][-1]["ok"] is False


def test_id_scan_points_mosaic_and_valid_id():
    r = _sensor_result()
    pts = components.id_scan_points(r, "x", half_span_mm=1.0, step_mm=0.5)
    assert len(pts) == 5 and pts[2] == pytest.approx(tuple(r["ID"][:2]))
    assert pts[0][0] == pytest.approx(r["ID"][0] - 1.0) and pts[0][1] == pytest.approx(r["ID"][1])
    ys = components.id_scan_points(r, "y", half_span_mm=1.0, step_mm=0.5)
    assert ys[-1][1] == pytest.approx(r["ID"][1] + 1.0)
    # two 100x80 images 0.0221 mm apart along X: the second is 50 px to the side (A = 0.442 um/px)
    a = np.full((80, 100), 50, np.uint8)
    b = np.full((80, 100), 200, np.uint8)
    m = components.mosaic([a, b], [(10.0, 5.0), (10.0 + 50 * 0.00044246, 5.0)], _cal(), scale=1.0)
    assert m.shape == (80, 150, 3) and m[40, 10, 0] == 50 and m[40, 140, 0] == 200
    assert components.valid_id("100296") == "" and components.valid_id(" 101253 ") == ""
    assert "digits" in components.valid_id("1002a6") and "6 digits" in components.valid_id("1002960")


def test_gui_sensor_finish_then_center_check_and_read_id(cfg, monkeypatch, tk_root, tmp_path):
    """Measure all on a sensor goes on to the center check and the ID right after the 4 fiducials
    (operator 2026-11-16); both are also their own buttons. A failed center check drops the result."""
    import os as _os
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, truth = _sim(cfg, kind="LD Full sensor")
    monkeypatch.setattr(components, "SIM_CENTER_DIR", str(tmp_path))
    asked, answers, ids = [], {}, []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k:
                        asked.append(title) or answers.get(title, True))
    monkeypatch.setattr(jogcam, "ask_id", lambda parent, title, text, image, on_done, value="", **k:
                        ids.append((image.shape, value, text)) or "100296")
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None

    def idle():
        end = time.time() + 90
        while time.time() < end:
            root.update()
            time.sleep(0.02)
            if not app.busy and app.jobs.empty():
                return
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        app.cal = _cal()
        app.comp_kind.set("LD Full sensor"); app.comp_tray.set("1"); app.comp_slot.set("1")
        app.show_comp()
        app._comp_session().feature = SIM_FEATURE
        app.dbv["ass_type"].set("proto")
        app.tg_run["ctray"][1].set("1")                     # slot 1 takes comp tray 1: its record gets the ID
        app.measure_comp(); idle()
        end = time.time() + 1.0                             # the DB tab is filled in the UI thread
        while time.time() < end:
            root.update(); time.sleep(0.02)
        r = app.comp_session.result
        assert r is not None and r["center_checks"][-1]["ok"] and "Silicon center check" in asked
        assert r["sensor_id"]["id"] == "100296" and app.dbv["top_layer_id"].get() == "100296_0"
        n_checks = len(r["center_checks"])
        app.comp_center_check(); idle()                     # the button: once more
        assert len(r["center_checks"]) == n_checks + 1
        assert r["center_checks"][-1]["ok"] and "Silicon center check" in asked
        assert r["center_check"]["how"] == "operator"     # the simulated view has no 'Y': by eye
        app._show_comp_records()
        assert app.comp_check_lbl.cget("text").startswith("center check: COMPLETE (by eye")
        img = r["center_checks"][-1]["image"]
        assert img and img.endswith("_ok.png") and _os.path.exists(img)          # kept for later
        app.comp_read_id(); idle()
        assert r["sensor_id"]["id"] == "100296" and len(ids) == 2 and ids[0][0][0] > ids[0][0][1]
        # the simulated scan shows no ID boxes: nothing filled in, the operator types it
        assert ids[0][1] == "" and "could not be read" in ids[0][2]
        assert r["sensor_id"]["read_by"] == "typed by the operator"
        # the triangle is off: the result is dropped (pick and place refuses it)
        answers["Silicon center check"] = False
        app.comp_center_check(); idle()
        app._drain_messages()
        assert app.comp_session.result is None and "center check failed" in app.msg.get("1.0", "end")
        assert r["center_checks"][-1]["image"].endswith("_fail.png")
        app._show_comp_records()
        assert "FAILED" in app.comp_check_lbl.cget("text")
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()



CENTER_IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "center_y_20261114.jpg")


def _real_center(dx=0, dy=0):
    """The live center image (2026-11-14), shifted by (dx, dy) px; light gray outside."""
    import cv2
    im = cv2.imread(CENTER_IMG, 0)
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(im, M, (im.shape[1], im.shape[0]), borderValue=230)


def test_center_mark_with_lines_meeting_25px_apart():
    """Gloria's run 2026-11-17: a clean junction at the crosshair, its three fitted lines meeting
    25 px apart (the operator OK'd it by eye): passes automatically."""
    import cv2
    im = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data",
                                 "center_y_20261117_spread.jpg"), 0)
    r = components.center_offset(im, _cal())
    assert r["ok"] and r["off_um"] < 30, r.get("text")


def test_center_mark_found_on_the_live_image():
    """The three lines meet 2 um from the crosshair; a shift is measured; no junction in view,
    one arm, or speckle alone: not passed."""
    r = components.center_offset(_real_center(), _cal())
    assert r["ok"] and r["off_um"] < 5 and r["resid_px"] < 6
    s = components.center_offset(_real_center(100, -60), _cal())
    assert s["ok"] and s["off_um"] == pytest.approx(0.44246 * np.hypot(100, 60), abs=4)
    assert not components.center_offset(_real_center(300, 0), _cal())["ok"]   # 133 um: by eye
    for dx, dy in ((-1400, 0), (-900, 0), (900, 700)):                  # a look-alike: 1.5 mm off
        assert not components.center_offset(_real_center(dx, dy), _cal())["ok"]
    im = _real_center()
    speckle = np.tile(im[0:300, 1900:2400], (7, 6))[:1944, :2592]
    assert not components.center_offset(speckle, _cal())["ok"]
    blank = np.full((1944, 2592), 200, np.uint8)
    assert not components.center_offset(blank, _cal())["ok"]


def test_center_check_automatic_or_by_eye(cfg, monkeypatch, tmp_path):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    monkeypatch.setattr(components, "SIM_CENTER_DIR", str(tmp_path))
    monkeypatch.setattr(components, "_cal_or_none", _cal)
    frames = {"now": _real_center()}
    monkeypatch.setattr(components, "_center_image", lambda g, r: (frames["now"], None))
    asked = []
    r = _sensor_result()
    assert components.check_center(g, r, ask=lambda t, x: asked.append(x) or True) is True
    assert asked == [] and r["center_check"]["how"] == "auto"            # matched: no question
    assert r["center_check"]["mark"]["off_um"] < 5
    assert components.center_status(r).startswith("center check: COMPLETE (automatic, 2 um off")
    frames["now"] = _real_center(-1400, 0)                               # a look-alike: by eye
    with pytest.raises(components.ComponentError):
        components.check_center(g, r, ask=lambda t, x: asked.append(x) or False)
    assert "automatic: no center lines found" in asked[-1] and not r["center_check"]["ok"]
    assert "FAILED" in components.center_status(r)
    assert components.check_center(g, r, ask=None) is None               # no one to ask: undecided
    assert components.check_center(g, r, ask=lambda t, x: True) is True  # by eye: OK
    assert r["center_check"]["how"] == "operator"


ID_IMG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "sensor_id_100296_20261114.jpg")
ID_PX = 0.00044246 / components.ID_SCAN["scale"]           # mm per px of the joined scan


def test_sensor_id_read_from_the_boxes():
    """The live scan of sensor 100296 (2026-11-14, operator 2026-11-16): 24 boxes, groups of 4,
    a burn mark = 1, the first box of a group the lowest bit, the last group first."""
    import cv2
    im = cv2.imread(ID_IMG, 0)
    r = components.decode_id(im, ID_PX)
    assert r["ok"] and r["id"] == "100296", r["message"]
    assert "".join(map(str, r["bits"])) == "011010010100000000001000"
    assert [b[3] for b in r["boxes"]].count(True) == 6 and r["image"].shape[:2] == im.shape
    # the strip the other way round (the sensor turned 180 deg): the same ID
    t = components.decode_id(cv2.rotate(im, cv2.ROTATE_180), ID_PX)
    assert t["ok"] and t["id"] == "100296"
    # a mark missed (box 1 cleaned): a different number, still 6 digits (the operator checks it)
    x, y, side = r["boxes"][1][:3]
    clean = im.copy()
    m = int(0.2 * side)
    clean[y + m:y + side - m, x + m:x + side - m] = int(np.median(im[y + m:y + side - m, x + m:x + side - m]))
    assert components.decode_id(clean, ID_PX)["id"] == "100294"
    # the same sensor scanned again on 2026-11-16, brighter and more speckled (some boxes matched
    # at only 0.42, the old cutoff: "found 16 ID boxes"): read, either way round
    bright = cv2.imread(ID_IMG.replace("20261114", "20261116_bright"), 0)
    for img in (bright, cv2.rotate(bright, cv2.ROTATE_180), cv2.rotate(im, cv2.ROTATE_180)):
        assert components.decode_id(img, ID_PX)["id"] == "100296"
    # no boxes in view: not read, and why
    blank = np.full_like(im, 160)
    b = components.decode_id(blank, ID_PX)
    assert not b["ok"] and b["id"] == "" and "found 0 ID boxes" in b["message"]


def test_id_boxes_chain_skips_a_scratch_between_boxes():
    """2026-11-25 (101375, scratched): a scratch matched better (0.49, 1.53 pitches on) than the
    next box (0.44, 1 pitch on); the chain took the scratch and broke at 20 boxes. The next box is
    the one whose gap is a box's or a group's."""
    pitch, peaks, y = 114.0, [], 0.0
    for k in range(24):
        peaks.append((600.0, y, 0.45))
        y += pitch if (k + 1) % 4 else 1.39 * pitch
    s = peaks[17]
    peaks.append((600.0, s[1] + 1.53 * pitch, 0.49))           # the scratch after box 17
    row, longest = components._id_row(components._box_chains(peaks, pitch, "y"), "y")
    assert row is not None and [p[1] for p in row] == [p[1] for p in peaks[:24]]


def test_nothing_in_view_keeps_the_predicted_z(cfg):
    """Gloria's run 2026-11-17: off the part, the careful sweep chose its end (0.3 mm too high)
    and the look-around ran there. Now: sharpest at the sweep's end = nothing in view, back to
    the predicted Z; the look-around runs at that Z."""
    g, truth = _sim(cfg, kind="LD Full sensor")
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    t = truth["CH1"]
    g.travel_to(t[0] + 3.0, t[1] + 3.0, t[2] + 0.02)              # 4 mm off: nothing in view
    z0 = g.positions()["z"]
    said = []
    s.say = said.append
    s.focus(g, "CH1")
    assert s._focus_how == "nothing" and abs(g.positions()["z"] - z0) < 1e-9
    assert any("nothing to focus on" in m for m in said)
    with pytest.raises(components.ComponentError, match="nor in the images around"):
        s.align(g, "CH1")
    assert abs(g.positions()["z"] - z0) < 1e-9                    # the look-around ran at the predicted Z


def test_sweep_goes_on_when_sharper_at_its_end(cfg):
    """Live 2026-12-06: a hexaboard FD 1.1 mm from its predicted Z; the careful sweep's last images
    got sharper (0, ..., 0, 20.4, 24.4, 27.8, 37.0 at its end) yet it was called "nothing in view"
    and the operator had to help. Now a clear climb at the end: the sweep goes on that way, while
    the images get sharper, and finds the focus. Flat, noisy or empty ends still mean nothing."""
    from pygantry import fiducials
    g, truth = _sim(cfg, kind="LD Full sensor")
    t = truth["CH1"]
    zf = t[2]
    z0 = zf - 0.45                                                # the focus 0.15 mm past the sweep's end
    g.travel_to(t[0], t[1], z0)
    said = []
    zb, sc, empty = fiducials.careful_sweep(g, z0, say=said.append)
    assert not empty and abs(zb - zf) < 0.03 and abs(g.positions()["z"] - zb) < 1e-6
    assert len(sc) > 13 and not any("nothing to focus on" in m for m in said)
    live = [0.0] * 15 + [20.4, 24.4, 27.8, 37.0]
    assert fiducials._climbing_at_end(list(enumerate(live))) == 1
    assert fiducials._climbing_at_end(list(enumerate(live[::-1]))) == -1
    assert fiducials._climbing_at_end(list(enumerate([5.0, 5.1, 5.0, 5.2, 5.1, 5.3]))) == 0   # noise
    assert fiducials._climbing_at_end(list(enumerate([5.0] * 4 + [5.1, 5.2, 5.3]))) == 0      # hardly sharper
    assert fiducials._climbing_at_end(list(enumerate([0.0] * 19))) == 0                      # nothing


def test_start_z_not_plausible_for_the_kind(tmp_path, monkeypatch):
    """LabVIEW's start file of component tray 1 has sensor-like Zs (~74.7) for the hexaboard
    (real: ~64.1): the newest pygantry measurement of a hexaboard gives the Z instead."""
    import json as _json
    monkeypatch.setattr(components, "OUT_DIR", str(tmp_path))
    rec = {"FD1": [165.0, 840.0, 74.7], "FD5": [325.0, 840.0, 74.6], "FD2": [165.0, 770.0, 74.6],
           "FD4": [325.0, 770.0, 74.7]}
    fixed, note = components.check_start_z(rec, "LD Full hexaboard")
    assert note and all(abs(p[2] - 64.25) < 1e-9 for p in fixed.values())        # the middle of 62.5-66.0
    (tmp_path / "comp2_pos1_hexaboard.json").write_text(_json.dumps(
        {"time": "2026-11-17T20:51:39", "measured": {"FD1": [1, 2, 64.2], "FD5": [1, 2, 64.0]}}))
    fixed, note = components.check_start_z(rec, "LD Full hexaboard")
    assert all(abs(p[2] - 64.1) < 1e-9 for p in fixed.values()) and "newest hexaboard" in note
    assert fixed["FD1"][:2] == [165.0, 840.0]                                    # X, Y unchanged
    ok = {n: [p[0], p[1], 64.1] for n, p in rec.items()}
    assert components.check_start_z(ok, "LD Full hexaboard") == (ok, "")
    # the real file: component tray 1's hexaboard record is corrected, tray 2's is kept
    assert all(62.5 <= p[2] <= 66 for p in components.read_last("1", "LD Full hexaboard", 1).values())
    src = components.last_record("2", "LD Full hexaboard", 1)[1]
    assert "!!" not in src


def test_look_around_needs_a_score_like_the_parts_own(cfg):
    """Gary_the_gantry's module run 2026-11-17: a look-alike hole (score 0.77) was taken for FD5.
    Now a match found by looking around must score at least 90% of this part's best."""
    from pygantry import fiducials as F
    g, truth = _sim(cfg, kind="LD Full sensor", shift=(0.2, -0.1))
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    t = truth["CH1"]
    g.travel_to(t[0] + 0.6, t[1], t[2])                           # 0.6 mm off: in an image around
    s.scores = {"CH191": 2.0}                                     # an impossibly good reference
    assert s._search_near(g, "CH1") is None                       # every match is too weak
    s.scores = {}
    g.travel_to(t[0] + 0.6, t[1], t[2])
    det = s._search_near(g, "CH1")
    assert det is not None and det.found


def test_look_around_takes_a_second_look_at_a_part_seen_match(cfg, monkeypatch):
    """Gary_the_gantry 2026-11-25: CH1 lay between two look-around images, cut by both edges (scores
    0.56 and 0.64, 0.8 needed), and the run gave up. Now the head moves onto the best weak match and
    detects again there."""
    import types
    from pygantry import fiducials as F
    g, truth = _sim(cfg, kind="LD Full sensor", shift=(0.0, 0.0))
    cal = _cal()
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=cal)
    t = truth["CH1"]
    Ainv = np.linalg.inv(np.asarray(cal.A, float))
    c = np.asarray(cal.crosshair_px, float)

    def fake_detect(gg, feature, fallbacks=True):
        p = gg.positions()
        d = np.array([t[0] - p["x"], t[1] - p["y"]])
        if np.hypot(*d) < 0.05:
            px, sc = c, 0.95                                       # centred: a full match
        elif abs(d[0]) < 0.5 and abs(d[1]) < 0.4:
            px, sc = c + Ainv.dot(d), 0.6                          # in view near the edge: part of it
        else:
            return types.SimpleNamespace(found=False, score=0.0, x=0.0, y=0.0, extra={}, message="none"), None
        return types.SimpleNamespace(found=True, score=sc, x=float(px[0]), y=float(px[1]), extra={}, message=""), None
    monkeypatch.setattr(F, "detect", fake_detect)
    said = []
    s.say = said.append
    g.travel_to(t[0] + 0.9, t[1] + 0.35, t[2])                    # no ring image centres on it
    det = s._search_near(g, "CH1", rings=1)
    assert det is not None and det.score >= 0.8
    p = g.positions()
    assert abs(p["x"] - t[0]) < 0.05 and abs(p["y"] - t[1]) < 0.05
    assert any("second look" in m for m in said)


def test_look_around_two_rings_after_the_webcam(cfg):
    """C922 on the tray fiducials 2026-11-24: ~1 mm off far from where it was calibrated (BF ~1-1.6 mm
    in Y), repeatable. Operator: ~1 mm is good enough if the microscope looks around. The part's
    first fiducial where the webcam put it gets 2 rings (24 images); others keep 1 ring."""
    g, truth = _sim(cfg, kind="LD Full sensor", shift=(0.0, 0.0))
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    t = truth["CH1"]
    assert s._search_rings() == 1                                 # from the last record: 1 ring
    s.guess = {n: list(p) for n, p in s.last.items()}
    s.guess_from = "webcam"
    assert s._search_rings() == 2                                 # first fiducial, webcam: 2 rings
    g.travel_to(t[0], t[1] - 1.6, t[2])                           # the webcam's guess 1.6 mm off in Y
    assert s._search_near(g, "CH1", rings=1) is None              # outside the 8 images around
    g.travel_to(t[0], t[1] - 1.6, t[2])
    moves = []
    real_move = g.move
    g.move = lambda **kw: (moves.append(dict(g.positions())), real_move(**kw))[1]
    det = s._search_near(g, "CH1")
    assert det is not None and det.found
    p = g.positions()
    assert abs(p["y"] - t[1]) < 0.8 and abs(p["x"] - t[0]) < 0.8       # stopped near the fiducial
    steps = [max(abs(b["x"] - a["x"]), abs(b["y"] - a["y"])) for a, b in zip(moves, moves[1:])]
    assert steps and max(steps) < 2.0                             # neighbouring images only, no Z travel
    s.measured["CH1"] = list(t)
    assert s._search_rings() == 1                                 # later fiducials: 1 ring


def test_measure_all_goes_to_the_short_side_second():
    """Gary's hexaboard 2026-11-24: turned ~0.6 deg, FD5 (160 mm from FD1) predicted 1.7 mm off from
    FD1 alone, and the look-around took a neighbouring hole. Now the second fiducial measured is the
    nearest to the first (FD2, 70 mm); with two, the turn is known for the far ones."""
    h = components.ComponentSession("2", "LD Full hexaboard", 0, cal=None)
    assert h.start_measure_all() == (["FD1", "FD2", "FD5", "FD4"], [])
    h.measured["FD1"] = list(h.last["FD1"])                       # FD1 recorded by hand
    assert h.start_measure_all() == (["FD2", "FD5", "FD4"], ["FD1"])
    h.measured["FD5"] = list(h.last["FD5"])                       # two known: as listed
    assert h.start_measure_all() == (["FD2", "FD4"], ["FD1", "FD5"])


def test_gui_operator_takes_over_when_a_fiducial_is_not_found(cfg, monkeypatch, tk_root):
    """Operator 2026-11-24: when the program does not find a fiducial, the operator takes over
    (jog, Align, Record) and hands back; the measurement goes on from there. Remote jobs are
    refused while the operator has control."""
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, truth = _sim(cfg, kind="LD Full hexaboard", shift=(3.0, 0.0))     # FD1 3 mm off: not in view
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None

    def until(cond, t=90):
        end = time.time() + t
        while time.time() < end and not cond():
            root.update()
            time.sleep(0.02)
        return cond()
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        app.cal = _cal()
        app.comp_kind.set("LD Full hexaboard"); app.comp_tray.set("1"); app.comp_slot.set("1")
        app.show_comp()
        s = app._comp_session()
        s.feature = SIM_FEATURE
        app.measure_comp()
        assert until(lambda: app.op_waiting), "the run did not hand over"
        assert app.op_control.is_set() and "FD1" in app.op_reason and app.busy
        assert app._help_open()                          # an agent may help until the operator acts
        assert until(lambda: "YOU HAVE CONTROL" in app.op_lbl.cget("text"))
        assert app.op_back_btn.cget("state") == "normal" and app.op_stop_btn.cget("state") == "normal"

        class Job:                                       # a remote job while the operator has control
            kind, params, state, error = "jog", {}, "queued", None

            def fail(self, why, state="failed"):
                self.state, self.error = state, why
        app.jobboard.enabled = True                      # remote jobs on (the Remote jobs tick)
        from pygantry import jobs                        # an agent starts helping (2026-12-04) ...
        j = jobs.Job("snapshot", {})
        app.jobboard.pending.put(j)
        app._process_jobs()
        assert until(lambda: j.state == "done") and app.help_by == "agent"
        assert until(lambda: "AN AGENT IS HELPING" in app.op_lbl.cget("text"))
        assert app.op_take_btn.cget("state") == "normal"
        # ... the operator takes over: onto FD1 (here: a move), Align, Record -- run by the waiting worker
        t = truth["FD1"]
        assert app.submit("operator move", lambda: g.travel_to(t[0] + 0.05, t[1] - 0.04, t[2]))
        assert app.help_by == "operator" and not app._help_open()
        j = Job()
        app._start_job(j)                                # the operator acted: an agent's job is refused
        assert j.state == "refused" and "operator has control" in j.error
        app.comp_step("align", 0)
        app.comp_step("record", 0)
        assert until(lambda: "FD1" in s.measured and app.op_jobs.empty())
        assert app.op_waiting                             # still the operator's until Resume
        app.hand_back()
        assert until(lambda: not app.busy)
        assert set(s.measured) == set(s.NAMES) and s.result is not None
        assert abs(s.measured["FD1"][0] - t[0]) < 0.01 and abs(s.measured["FD1"][1] - t[1]) < 0.01
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "OPERATOR CONTROL" in log and "resumed" in log and "done" in log
        assert not app.op_control.is_set() and until(lambda: app.op_take_btn.cget("state") == "normal")
        # Take control while nothing runs: only refuses remote jobs; Stop run: the run ends there
        app.take_control()
        j = Job(); app._start_job(j)
        assert j.state == "refused"
        app.hand_back()
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_an_agent_helps_the_run_like_an_operator(cfg, monkeypatch, tk_root):
    """2026-12-04: when the run asks for help (a fiducial not found), an agent's snapshot, jog, align,
    record and hand_back run inside the waiting run, as a person's clicks. It records only what is
    detected (no by-eye record). (The person taking over from an agent: the test above.)"""
    import time
    import tkinter as tk
    from pygantry import jobs
    from pygantry.apps import jogcam
    g, truth = _sim(cfg, kind="LD Full hexaboard", shift=(3.0, 0.0))     # FD1 3 mm off: not in view
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None

    def until(cond, t=90):
        end = time.time() + t
        while time.time() < end and not cond():
            root.update()
            time.sleep(0.02)
        return cond()

    def job(kind, **params):                         # as GET/POST /jobs: picked up by the UI thread
        j = jobs.Job(kind, params)
        app.jobboard.pending.put(j)
        app._process_jobs()
        assert until(lambda: j.state in ("done", "failed", "refused")), (kind, j.state)
        return j
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        app.cal = _cal()
        app.jobboard.enabled = True
        app.comp_kind.set("LD Full hexaboard"); app.comp_tray.set("1"); app.comp_slot.set("1")
        app.show_comp()
        s = app._comp_session()
        s.feature = SIM_FEATURE
        app.measure_comp()
        assert until(lambda: app.op_waiting), "the run did not ask for help"
        assert app._help_open() and app.help_ctx["fiducial"] == "FD1"
        assert until(lambda: app._status_cache.get("operator_control", {}).get("agent_may_help"))
        assert job("home").state == "refused"                         # only the help steps
        j = job("record")                                             # not on the crosshair: no record by eye
        assert j.state == "failed" and "FD1" not in s.measured and app.op_waiting
        assert app.help_by == "agent" and until(lambda: "AN AGENT IS HELPING" in app.op_lbl.cget("text"))
        assert job("snapshot").state == "done"
        t = truth["FD1"]
        for _ in range(6):                                            # jogs of at most 1 mm onto FD1
            p = g.positions()
            dx, dy = t[0] + 0.05 - p["x"], t[1] - 0.04 - p["y"]
            d = math.hypot(dx, dy)
            if d < 0.01:
                break
            f = min(1.0, 0.95 / d)
            j = job("jog", dx=dx * f, dy=dy * f)
            assert j.state == "done", j.error
        assert job("align").state == "done"
        j = job("record")
        assert j.state == "done" and "FD1" in s.measured, j.error
        j = job("hand_back")
        assert j.state == "done" and '"FD1"' in j.result
        assert until(lambda: not app.busy)
        assert set(s.measured) == set(s.NAMES) and s.result is not None
        assert abs(s.measured["FD1"][0] - t[0]) < 0.01 and abs(s.measured["FD1"][1] - t[1]) < 0.01
        assert not app.op_control.is_set() and app.help_ctx is None
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_take_control_stops_a_look_around_and_queues_the_operators_steps(cfg, monkeypatch, tk_root):
    """2026-11-25 (Gary's report): Take control during a look-around did not stop it (24 images at
    5 exposures each, ~4 min) and the operator's jog was refused as "busy". Now the look-around stops
    at its next image, and the operator's steps are queued until the run pauses (or ends)."""
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, truth = _sim(cfg, kind="LD Full sensor", shift=(0.0, 0.0))
    s = components.ComponentSession("1", "LD Full sensor", 0, feature=SIM_FEATURE, cal=_cal())
    t = truth["CH1"]
    g.travel_to(t[0] + 4.0, t[1], t[2])                          # 4 mm off: a long look-around
    moves = []
    real = g.move
    g.move = lambda **kw: (moves.append(1), real(**kw))[1]
    said = []
    s.say = said.append
    s.interrupt = lambda: len(moves) >= 2                         # the operator takes control after 2 images
    assert s._search_near(g, "CH1", rings=2) is None
    assert len(moves) == 3 and any("look-around stopped" in m for m in said)    # 2 images, then back
    g.move = real
    # the GUI: an operator step while a run has not paused yet is queued, then run (not refused)
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        ran = []
        app.submit("a long step", lambda: time.sleep(0.6))
        app.take_control()
        assert app.submit("operator jog", lambda: ran.append("jog")) is True
        end = time.time() + 10
        while time.time() < end and not ran:
            root.update(); time.sleep(0.02)
        assert ran == ["jog"]                                       # the run ended without pausing: run then
        app._drain_messages()
        assert "runs as soon as the measurement pauses" in app.msg.get("1.0", "end")
        # handed back before the pause: a queued step is dropped
        app.submit("another long step", lambda: time.sleep(0.6))
        app.submit("operator jog 2", lambda: ran.append("jog2"))
        app.hand_back()
        end = time.time() + 5
        while time.time() < end and app.busy:
            root.update(); time.sleep(0.02)
        assert ran == ["jog"]
        app._drain_messages()
        assert "1 queued step(s) not run" in app.msg.get("1.0", "end")
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()
