"""Phase 3, step 1: measure an assembly tray's fiducials and compute baseplate centers (simulation)."""
import math
import os

import numpy as np
import pytest

from pygantry import config, tray
from pygantry.gantry import Gantry
from pygantry.safety import SafetyError

A_TTU = 0.00044246 * np.eye(2)          # TTU calibration (0.442 um/px, no rotation)
CROSS = (1295.5, 971.5)


def _cal():
    from fiducial_vision.calibration import Calibration
    return Calibration(A_TTU, list(CROSS), [2592, 1944], rms_um=0.1, n_points=2)


def _dot_px():
    import cv2
    from pygantry.fiducials import fv_config, fv_detect
    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    d = fv_detect(scene, fv_config.get_feature("Assembly Tray Circle"))
    return scene, np.array([d.x, d.y])


def _truth(tray_id, shift=(0.12, -0.05), turn_deg=0.002, bf_extra=(0.0, 0.0)):
    """The tray was reseated: both fiducials moved from the last record (shift + a small turn about TF)."""
    tf, bf = tray.read_last_fiducials(tray_id)
    t = math.radians(turn_deg)
    vx, vy = bf[0] - tf[0], bf[1] - tf[1]
    tf_t = np.array([tf[0] + shift[0], tf[1] + shift[1]])
    bf_t = tf_t + [vx * math.cos(t) - vy * math.sin(t), vx * math.sin(t) + vy * math.cos(t)]
    bf_t = bf_t + bf_extra
    return tf_t, bf_t, tf[2], bf[2]


FOCUS_Z = 80.75                         # simulated focus plane, between TF's and BF's recorded Z


def _sim_tray(cfg, tray_id, dry_run=False, **kw):
    scene, dot = _dot_px()
    tf_t, bf_t, _, _ = _truth(tray_id, **kw)
    off = A_TTU.dot(dot - np.array(CROSS))       # gantry offset of the dot from the view center
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=A_TTU,
                         scene_origin=[tf_t - off, bf_t - off], focus_z=FOCUS_Z)
    g.arm(); g.enable(); g.home()
    if dry_run:
        g.dry_run = True
    return g, tf_t, bf_t


def test_reads_ttu_tray_files():
    assert "3" in tray.tray_ids()
    rel = tray.read_relative(3)
    assert rel["TF"] == [428.522, 715.281, 0.0] and len(rel["syringe"]) == 3
    tf, bf = tray.read_last_fiducials(3)
    assert abs(tf[0] - 428.474585) < 1e-9 and abs(bf[1] - 1087.192525) < 1e-9   # TTU LabVIEW, 2026-11-12


def test_centers_match_ttu_function_on_its_own_example():
    # the example at the bottom of TTU's "Calculate Baseplate Center.py"
    g = [[307.718862, 711.788142, 87.816139], [542.773550, 713.175350, 87.827960]]
    rows = [[307.438794, 711.870437, 2.64547], [542.491252, 713.161998, 2.67095],
            [450.447703, 820.194211, -15.84009], [375.522343, 820.147342, -15.84009],
            [399.548444, 1010.653689, -15.98344], [474.502936, 1010.686598, -15.98344],
            [430.514852, 1106.008988, -0.66237]]
    c = tray.calculate_centers(g[0], g[1], dict(zip(tray.OGP_ROWS, rows)))
    assert abs(c["pos1"][0] - 450.6836878) < 1e-6 and abs(c["pos2"][1] - 1010.6088439) < 1e-6
    assert len(c["pos1"]) == 4 and len(c["syringe"]) == 4


def test_measure_tray_finds_both_fiducials_and_centers(cfg):
    """Both fiducials and the centers; every motion asked first, with its target."""
    g, tf_t, bf_t = _sim_tray(cfg, 3)
    asked = []
    g.confirm_fn = lambda title, text: asked.append((title, text)) or True
    r = tray.measure(g, 3, cal=_cal(), save=False)
    titles = [t for t, _ in asked]
    assert titles[:3] == ["Tray 3: go to TF", "Focus", "Center (move 1)"], titles
    assert "Tray 3: go to BF" in titles and titles[-1].startswith("Center")
    go_bf = dict(asked)["Tray 3: go to BF"]
    assert "shifted like TF" in go_bf and "Z up" in go_bf and "Z down" in go_bf   # predicted from TF; Z up, XY, Z down
    for name, truth in (("TF", tf_t), ("BF", bf_t)):
        m = r["measured"][name]
        assert 1000 * math.hypot(m[0] - truth[0], m[1] - truth[1]) < 3.0, (name, m, truth)
    assert abs(r["tf_bf_distance_mm"]["diff_um"]) < 20
    rel = tray.read_relative(3)
    expect = tray.calculate_centers(list(tf_t) + [r["measured"]["TF"][2]], list(bf_t) + [r["measured"]["BF"][2]], rel)
    for k in ("pos1", "pos2"):
        assert 1000 * math.hypot(r["centers"][k][0] - expect[k][0], r["centers"][k][1] - expect[k][1]) < 5.0
    assert "pos1" in tray.summary(r)


def test_dry_run_plans_travel_only(cfg):
    g, _, _ = _sim_tray(cfg, 3, dry_run=True)
    n = len(g.motion.history)
    r = tray.measure(g, 3, cal=_cal(), save=False)
    assert r["dry_run"] and len(g.motion.history) == n          # nothing sent
    assert any(p[0] == "move" for p in g.plan)


def test_wrong_distance_stops(cfg):
    g, _, _ = _sim_tray(cfg, 3, bf_extra=(0.0, 0.35))        # BF 0.35 mm off: wrong tray / wrong data
    with pytest.raises(tray.TrayError, match="distance"):
        tray.measure(g, 3, cal=_cal(), save=False)


def test_abort_stops_travel(cfg):
    g, _, _ = _sim_tray(cfg, 3)
    g.abort()
    with pytest.raises(SafetyError):
        tray.measure(g, 3, cal=_cal(), save=False)


def test_gui_measure_tray(cfg, monkeypatch, tk_root):
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, tf_t, _ = _sim_tray(cfg, 3)
    monkeypatch.setattr(jogcam.messagebox, "askyesno", lambda *a, **k: True)
    monkeypatch.setattr(jogcam, "ask_move", lambda *a, **k: True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        app.cal = _cal()
        app.tray.set("3")
        app.measure_tray()
        end = time.time() + 60
        while time.time() < end:
            root.update()
            time.sleep(0.02)
            if not app.busy and app.jobs.empty() and time.time() > end - 59:
                break
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "measure tray 3: done" in log and "pos1" in log, log
        p = g.positions()
        assert abs(p["z"] - FOCUS_Z) < 0.03                                  # Focus found the sharp Z
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_measure_tray_cancel_stops_before_moving(cfg):
    from pygantry.safety import Cancelled
    g, _, _ = _sim_tray(cfg, 3)
    g.confirm_fn = lambda title, text: False
    n = len(g.motion.history)
    with pytest.raises(Cancelled):
        tray.measure(g, 3, cal=_cal(), save=False)
    assert len(g.motion.history) == n


def test_tray_preview_lists_targets():
    lines = tray.preview(3, here={"x": 0.0, "y": 0.0})
    assert "TF  X 428.475" in lines[1] and "mm away" in lines[1] and "BF" in lines[2]


def test_gui_confirms_moves_previews_tray_and_resizes(cfg, monkeypatch, tk_root):
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, _, _ = _sim_tray(cfg, 3)
    g.move(z=40.0)
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append((title, text)) or True)
    root = tk.Toplevel(tk_root)
    app = None

    def pump(s=0.3):
        end = time.time() + s
        while time.time() < end:
            root.update()
            time.sleep(0.02)

    def idle():
        end = time.time() + 30
        while (app.busy or not app.jobs.empty()) and time.time() < end:
            pump(0.05)
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        assert app.tray_rec["TF"].cget("text").startswith("last X 428.4746")   # where it will go, shown
        app.step.set("0.1"); app.jog("x", 1); idle()
        assert asked == []                                              # fine jog: no question
        app.step.set("5"); app.jog("x", 1); idle()
        assert asked == []                                              # 5 mm: still no Z travel (2026-11-16)
        app.step.set("10"); app.jog("x", 1); idle()
        assert asked and asked[-1][0] == "Jog X +10 mm" and "Z up" in asked[-1][1]
        assert g.positions()["z"] == 40.0                               # back down after the travel
        for k, v in (("x", "60"), ("y", "30"), ("z", "")):
            app.goto[k].delete(0, "end"); app.goto[k].insert(0, v)
        app.go_to(); idle()
        assert asked[-1][0] == "Go to" and "XY 54.000 mm" in asked[-1][1] and "steps" not in asked[-1][1]
        p = g.positions()
        assert (round(p["x"], 6), round(p["y"], 6), p["z"]) == (60.0, 30.0, 40.0)
        root.geometry("1200x800"); pump(1.0)
        app.frame = np.zeros((1944, 2592), np.uint8)
        w1, l1 = app._view_width(), app.left.winfo_width()
        root.geometry("1600x1000"); pump(1.0)
        app.frame = np.zeros((1944, 2592), np.uint8)
        assert app.left.winfo_width() > l1 and app._view_width() > w1, (l1, w1)   # the view grows with the window
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_session_step_by_step_like_the_operator(cfg):
    """go to -> align (Focus, Detect, Center) -> record, for TF then BF, then compute."""
    g, tf_t, bf_t = _sim_tray(cfg, 3, shift=(0.3, 0.2))     # reseated 0.36 mm: still in view
    s = tray.TraySession(3, cal=_cal())
    with pytest.raises(tray.TrayError, match="record TF and BF first"):
        s.compute(g)
    s.go_to(g, "TF")
    with pytest.raises(tray.TrayError, match="refused"):
        s.record(g, "TF")                                    # not centered yet: refused
    s.align(g, "TF")
    assert abs(g.positions()["z"] - FOCUS_Z) < 0.03         # focused
    m = s.record(g, "TF")
    assert 1000 * math.hypot(m[0] - tf_t[0], m[1] - tf_t[1]) < 3.0
    s.go_to(g, "BF")
    s.align(g, "BF")
    s.record(g, "BF")
    r = s.compute(g, save=False)
    assert "pos1" in r["centers"] and r["fiducials_txt_line"].count(chr(9)) == 5


def test_align_when_not_in_view_says_what_to_do(cfg):
    g, _, _ = _sim_tray(cfg, 3, shift=(1.5, 0.0))           # reseated 1.5 mm: outside the 1.15 mm view
    s = tray.TraySession(3, cal=_cal())
    s.go_to(g, "TF")
    p = g.positions()
    with pytest.raises(tray.TrayError, match="Jog"):
        s.align(g, "TF", focus=False)
    assert (g.positions()["x"], g.positions()["y"]) == (p["x"], p["y"])   # no XY move
    # the operator jogs onto it, then Align works
    g.move(x=p["x"] + 1.5)
    s.align(g, "TF", focus=False)
    s.record(g, "TF")


def test_gui_tray_step_buttons(cfg, monkeypatch, tk_root):
    """The operator's flow with the buttons: TF Go to / Align / Record, BF the same, Compute."""
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, tf_t, _ = _sim_tray(cfg, 3, shift=(0.3, 0.2))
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
        app.tray.set("3")
        app.show_tray()
        for name in ("TF", "BF"):
            for step in ("go_to", "align", "record"):
                app.tray_step(step, name); idle()
        root.update()
        assert app.tray_rec["TF"].cget("text").startswith("rec  X 428.7")       # recorded, shown with Z
        assert " Z " in app.tray_rec["TF"].cget("text")
        app.tray_step("compute", None); idle()
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "tray 3 record TF: done" in log and "tray 3 compute: done" in log and "pos1" in log, log
        assert asked[:4] == ["Tray 3: go to TF", "Focus", "Center (move 1)", "Tray 3: go to BF"] or \
            asked[:3] == ["Tray 3: go to TF", "Focus", "Center (move 1)"], asked
        m = app.session.measured["TF"]
        assert 1000 * math.hypot(m[0] - tf_t[0], m[1] - tf_t[1]) < 3.0
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_prediction_after_first_fiducial_finds_the_second(cfg):
    """Tray reseated 0.72 mm (outside the 1.15 x 0.86 mm view): Align finds TF by looking
    around (2026-11-17), then BF's Go to uses TF's shift and lands on BF. Farther off than the
    images around reach: Align stops and asks for a jog."""
    shift = (0.6, -0.4)
    g, tf_t, bf_t = _sim_tray(cfg, 3, shift=shift, turn_deg=0.0)
    s = tray.TraySession(3, cal=_cal())
    assert s.predicted("BF")[3] == "last record"
    s.go_to(g, "TF")
    s.align(g, "TF", focus=False)                        # not in view at the last record: found around
    s.record(g, "TF")
    assert abs(g.positions()["x"] - tf_t[0]) < 0.005 and abs(g.positions()["y"] - tf_t[1]) < 0.005
    far = tray.TraySession(3, cal=_cal())
    p = g.positions()
    g.move(x=p["x"] + 3.0, y=p["y"])                     # 3 mm off: beyond the images around
    with pytest.raises(tray.TrayError, match="nor in the images around"):
        far.align(g, "TF", focus=False)
    x, y, z, how = s.predicted("BF")
    assert how == "last record shifted like TF"
    assert 1000 * math.hypot(x - bf_t[0], y - bf_t[1]) < 5.0
    s.go_to(g, "BF")
    from pygantry import fiducials
    det, _ = fiducials.detect(g, s.feature)
    dx, dy = _cal().offset_mm(det.x, det.y)
    assert det.found and 1000 * math.hypot(dx, dy) < 5.0  # already on BF: no search needed


def test_gui_vacuum_and_camera_controls(cfg, monkeypatch, tk_root):
    import time
    import tkinter as tk
    from pygantry.apps import jogcam
    g, _, _ = _sim_tray(cfg, 3)
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append(title) or True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None

    def idle():
        end = time.time() + 30
        while time.time() < end:
            root.update()
            time.sleep(0.02)
            if not app.busy and app.jobs.empty():
                return
    try:
        app = jogcam.JogCamApp(root, g, allow_live=True)
        idle()
        app.set_valve(True, "Tool Primary Valve"); idle()
        assert g.valves()["Tool Primary Valve"] is True and app.valve_text == "ON: Tool Primary Valve"
        g.io.sensor_state["Tool Primary Sensor"] = True     # the line holds vacuum
        end = time.time() + 2                               # the poller reads every 0.5 s
        while time.time() < end:
            root.update(); time.sleep(0.05)
        vl, sl, sensor = app.vac_rows["Tool Primary Valve"]
        assert sensor == "Tool Primary Sensor" and vl.cget("fg") == jogcam.GREEN and sl.cget("fg") == jogcam.GREEN
        assert app.vac_rows["Region Valves [0]"][0].cget("fg") == jogcam.GRAY
        g.disarm()
        app.all_valves_off(); idle()                      # works without Arm, asks first
        assert asked[-1] == "All valves OFF" and not any(g.valves().values())
        assert app.valve_text.startswith("all ") and app.valve_text.endswith(" valves off")
        app.exp_entry.delete(0, "end"); app.gain_entry.delete(0, "end")     # pre-filled with the defaults
        app.exp_entry.insert(0, "40"); app.gain_entry.insert(0, "2")
        app.set_camera(); idle()
        assert g.cam_settings == {"exposure_us": 40000.0, "gain": 2.0}
    finally:
        if app is not None:
            app.release_ui()
        root.destroy()


def test_last_measurement_is_the_next_start(tmp_path):
    """Like LabVIEW: one file per tray, overwritten by each real measurement, and read back as
    the starting point next time; until then the LabVIEW-format Fiducials.txt."""
    tf0, bf0, src = tray.last_record(3)
    assert src.startswith("Fiducials.txt") and abs(tf0[0] - 428.474585) < 1e-9
    r = {"tray": "3", "time": "t1", "dry_run": False, "simulated": False,
         "measured": {"TF": [428.5, 715.6, 80.8], "BF": [425.3, 1087.2, 80.6]}}
    path = tray._save(r)
    assert os.path.basename(path) == "tray3.json"
    assert tray.read_last_fiducials(3) == ([428.5, 715.6, 80.8], [425.3, 1087.2, 80.6])
    r2 = dict(r, time="t2", measured={"TF": [428.6, 715.6, 80.8], "BF": [425.4, 1087.2, 80.6]})
    tray._save(r2)                                              # overwritten, not added
    assert os.listdir(os.path.dirname(path)) == ["tray3.json"]
    assert tray.last_record(3)[0][0] == 428.6 and tray.last_record(3)[2] == "last measured t2"
    assert tray.TraySession(3).last["TF"] == [428.6, 715.6, 80.8]
    tray._save(dict(r2, simulated=True))                        # a simulated result is never a start
    assert tray.last_record(3)[2].startswith("Fiducials.txt")


def test_gui_finish_and_save_waits_for_all_fiducials(cfg, tk_root):
    """Finish & save stays greyed out until every fiducial is recorded."""
    import tkinter as tk
    from pygantry.apps.jogcam import JogCamApp
    from pygantry.gantry import Gantry
    g = Gantry.simulated(cfg, dry_run=True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True, start_threads=False)
    try:
        s = app._tray_session()
        app._show_tray_records()
        assert app.tray_finish.instate(["disabled"])
        s.measured["TF"] = [1.0, 2.0, 3.0]
        app._show_tray_records()
        assert app.tray_finish.instate(["disabled"])
        s.measured["BF"] = [4.0, 5.0, 3.0]
        app._show_tray_records()
        assert not app.tray_finish.instate(["disabled"])
        app._show_comp_records()
        assert app.comp_finish.instate(["disabled"])             # no part fiducial recorded
    finally:
        app.release_ui()
        root.destroy()


def test_a_mark_found_by_the_webcam_keeps_its_own_guess(cfg):
    """2026-12-03: each tray mark is found in its own webcam picture, so TF's error says nothing about
    BF's (tray 2: BF 41 um from the webcam, 271 um after TF's shift, which then failed to detect).
    A mark the webcam found keeps its own guess (Z still follows TF); one it did not is shifted."""
    s = tray.TraySession(3, cal=_cal())
    tf, bf = list(s.last["TF"]), list(s.last["BF"])
    s.guess = {"TF": [tf[0] + 0.1, tf[1], tf[2]], "BF": [bf[0] + 0.2, bf[1] - 0.1, bf[2]]}
    s.guess_from = "webcam"
    s.own_guess = {"TF", "BF"}
    s.measured["TF"] = [tf[0] + 0.3, tf[1] + 0.2, tf[2] + 0.05]
    x, y, z, how = s.predicted("BF")
    assert (x, y) == (bf[0] + 0.2, bf[1] - 0.1) and abs(z - (bf[2] + 0.05)) < 1e-9 and how == "webcam (its own)"
    s.own_guess = {"TF"}                                   # BF not found: its guess is the last record, shifted
    x, y, z, how = s.predicted("BF")
    assert how == "webcam shifted like TF" and abs(x - (bf[0] + 0.2 + 0.2)) < 1e-9
    s.new_placement()
    assert s.own_guess == set()


def test_measure_all_refuses_a_wrong_record_and_a_far_target(cfg):
    """2026-12-03 (comp tray 2 pos 2): after a hand-back, FD2 was recorded where the operator had left
    the head (on FD5), then FD4's fit was 62 mm / 71 mm off its webcam guess and the head went there.
    Strict (Measure all): a record that is clearly another fiducial's is refused, and so is a target
    past the 10 mm limit from where the webcam located the part. The buttons (not strict) still warn."""
    g, tf_t, bf_t = _sim_tray(cfg, 3, shift=(0.0, 0.0), turn_deg=0.0)
    s = tray.TraySession(3, cal=_cal())
    s.go_to(g, "TF", strict=True)
    s.align(g, "TF", focus=False)
    with pytest.raises(tray.TrayError, match="record refused: this is TF"):
        s.record(g, "BF", strict=True)                     # on TF: not recorded as BF
    assert "BF" not in s.measured
    s.record(g, "BF")                                      # the Record button: kept, with a warning
    assert "BF" in s.measured and "BF" in s.warned
    s = tray.TraySession(3, cal=_cal())
    tf, bf = list(s.last["TF"]), list(s.last["BF"])
    s.guess, s.guess_from, s.own_guess = {"TF": tf, "BF": bf}, "webcam", set()
    s.measured["TF"] = [tf[0] + 12.0, tf[1], tf[2]]       # a wrong TF: BF shifted 12 mm from its webcam guess
    p = g.positions()
    with pytest.raises(tray.TrayError, match="not moving"):
        s.go_to(g, "BF", strict=True)
    assert g.positions() == p


def test_a_weak_first_match_gets_a_second_look(cfg, monkeypatch):
    """2026-12-03, hexaboard FD1: the disc ~0.3 mm off the centre scored 0.49 (min 0.60), and the
    look-around's images never showed it whole. A weak first match is moved onto and detected again;
    nothing there: back where it was."""
    from types import SimpleNamespace
    from pygantry import fidsession
    g, tf_t, _ = _sim_tray(cfg, 3, shift=(0.0, 0.0), turn_deg=0.0)
    s = tray.TraySession(3, cal=_cal())
    g.move(x=float(tf_t[0]), y=float(tf_t[1]))
    p0 = g.positions()
    px = (CROSS[0] + 450, CROSS[1] - 450)                  # ~0.2 mm in X and Y off the centre
    weak = SimpleNamespace(found=False, score=0.49, message="score 0.49 below min_score 0.60", x=px[0], y=px[1],
                           extra={})
    good = SimpleNamespace(found=True, score=0.9, message="ok", x=CROSS[0], y=CROSS[1], extra={})
    seen = []
    monkeypatch.setattr(fidsession.fiducials, "detect", lambda g, f, **k: seen.append(g.positions()) or (good, None))
    det = s._weak_first(g, "TF", weak)
    dx, dy = _cal().offset_mm(*px)
    assert det is good and abs(seen[-1]["x"] - (p0["x"] + dx)) < 1e-3 and abs(seen[-1]["y"] - (p0["y"] + dy)) < 1e-3
    bad = SimpleNamespace(found=False, score=0.2, message="nothing", x=0, y=0, extra={})
    monkeypatch.setattr(fidsession.fiducials, "detect", lambda g, f, **k: (bad, None))
    g.move(x=p0["x"], y=p0["y"])
    assert s._weak_first(g, "TF", weak) is weak
    assert abs(g.positions()["x"] - p0["x"]) < 1e-3 and abs(g.positions()["y"] - p0["y"]) < 1e-3
    low = SimpleNamespace(found=False, score=0.3, message="score 0.30 below min_score 0.60", x=px[0], y=px[1], extra={})
    assert s._weak_first(g, "TF", low) is low                # too weak: not moved onto
