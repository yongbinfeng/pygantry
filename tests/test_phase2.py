"""Phase 2: fiducial operations and the jog/camera tool, all in simulation."""
import csv
import os
import time

import numpy as np
import pytest

from pygantry import config
from pygantry.gantry import Gantry
from pygantry.safety import SafetyError

A_TRUE = 0.00044246 * np.eye(2)       # TTU new camera: 0.442 um/px, no rotation (TTU LabVIEW calibration)
ORIGIN = (0.15, 0.1)                   # tray dot about 0.18 mm from home: in the 1.15 x 0.86 mm view


@pytest.fixture()
def simcam(cfg):
    import cv2
    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=A_TRUE, scene_origin=ORIGIN, focus_z=0.12)
    g.arm(); g.enable(); g.home()
    return g


def truth_xy():
    """Gantry XY that puts the tray dot under the crosshair (1296, 972)."""
    from pygantry.fiducials import fv_config, fv_detect
    import cv2
    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    d = fv_detect(scene, fv_config.get_feature("Assembly Tray Circle"))
    return np.array(ORIGIN) + A_TRUE.dot([d.x - 1296.0, d.y - 972.0])


def sim_cal():
    from fiducial_vision.calibration import Calibration
    return Calibration(A_TRUE, [1296.0, 972.0], [2592, 1944], rms_um=0.1, n_points=9)


def test_detect_does_not_move(simcam):
    from pygantry import fiducials
    before = simcam.positions()
    det, img = fiducials.detect(simcam, "Assembly Tray Circle")
    assert det.found and img.shape == (1944, 2592)
    assert simcam.positions() == before


def test_calibrate_recovers_camera_and_returns(simcam):
    """The calibration recovered, the head back where it started, and nothing saved (save=False)."""
    from pygantry import fiducials
    path = os.path.join(config.FIDUCIAL_VISION_DIR, "config", "calibration.json")
    before = open(path).read()
    tx, ty = truth_xy()
    simcam.move(x=tx, y=ty)                            # dot under the crosshair
    start = simcam.positions()
    cal, resid = fiducials.calibrate(simcam, "Assembly Tray Circle", save=False)   # 0.1 mm grid
    assert open(path).read() == before
    assert np.allclose(cal.A, A_TRUE, atol=2e-6)
    assert cal.rms_um < 1.0 and abs(cal.um_per_px - 0.4425) < 0.002
    end = simcam.positions()
    assert (end["x"], end["y"]) == (start["x"], start["y"])


def test_center_puts_dot_under_crosshair(simcam):
    from pygantry import fiducials
    r = fiducials.center(simcam, "Assembly Tray Circle", cal=sim_cal())
    assert r["ok"] and r["iterations"] <= 3
    p = simcam.positions()
    assert 1000 * np.hypot(p["x"] - truth_xy()[0], p["y"] - truth_xy()[1]) < 3.0


def test_center_refuses_large_correction(simcam):
    from pygantry import fiducials
    before = simcam.positions()
    with pytest.raises(fiducials.FiducialError, match="refused"):
        fiducials.center(simcam, "Assembly Tray Circle", cal=sim_cal(), max_move_mm=0.1)
    assert simcam.positions() == before


def test_center_needs_calibration(simcam):
    from pygantry import fiducials
    from fiducial_vision.calibration import Calibration
    uncal = Calibration([[0, 0], [0, 0]], [1296, 972], [2592, 1944], calibrated=False)
    with pytest.raises(RuntimeError, match="not calibrated"):
        fiducials.center(simcam, "Assembly Tray Circle", cal=uncal)


def test_focus_sweep_finds_focus_plane(simcam):
    from pygantry import fiducials
    simcam.move(z=0.3)                                 # Z+ is down; the sweep must stay below home (Z >= 0)
    zb, scores = fiducials.focus_sweep(simcam, half_range_mm=0.3, n=13)
    assert abs(zb - 0.12) < 0.03
    assert abs(simcam.positions()["z"] - zb) < 1e-9


def test_record_appends_csv(simcam, tmp_path):
    from pygantry import fiducials
    path = str(tmp_path / "pos.csv")
    fiducials.record(simcam, "TL", path, feature="Assembly Tray Circle")
    simcam.move(x=0.2)
    fiducials.record(simcam, "TR", path)
    rows = list(csv.DictReader(open(path)))
    assert [r["label"] for r in rows] == ["TL", "TR"] and float(rows[1]["x"]) == 0.2


def test_jog_and_joystick_rules(simcam):
    simcam.jog("x", +0.1)
    assert abs(simcam.positions()["x"] - 0.1) < 1e-12
    with pytest.raises(SafetyError):
        simcam.jog("x", -5.0)                          # X low limit is 0
    simcam.joystick_on()
    with pytest.raises(SafetyError, match="joystick"):
        simcam.jog("x", +0.1)
    simcam.joystick_off()
    simcam.jog("x", +0.1)


def test_joystick_refused_when_not_homed(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable()
    with pytest.raises(SafetyError, match="not enabled and homed"):
        g.joystick_on()


def test_render_and_ppm():
    from pygantry.fiducials import fv_config, fv_detect
    from pygantry.view import render, to_ppm
    import cv2
    img = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    det = fv_detect(img, fv_config.get_feature("Assembly Tray Circle"))
    out = render(img, [1296, 972], det, 960, ["test"])
    assert out.shape == (720, 960, 3)
    assert to_ppm(out).startswith(b"P6 960 720 255\n")


def test_gui_smoke(simcam, tmp_path, monkeypatch, tk_root):
    """Build the GUI on the simulator, run a few actions, save a snapshot of the view."""
    import tkinter as tk
    import cv2
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    from pygantry.view import render
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append((title, text)) or True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    try:
        app = JogCamApp(root, simcam, allow_live=True)
        app.cal = sim_cal()

        def pump(seconds):
            end = time.time() + seconds
            while time.time() < end:
                root.update()
                time.sleep(0.02)

        def wait_idle(timeout=30):
            end = time.time() + timeout
            while (app.busy or not app.jobs.empty()) and time.time() < end:
                pump(0.05)

        pump(0.5)
        app.step.set("0.1"); app.jog("x", 1); wait_idle()
        app.detect(); wait_idle()
        app.center(); wait_idle()
        pump(0.5)
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "jog x +0.1: done" in log, log
        assert "detect: done" in log and "center: done -> OK" in log, log
        # Center showed its target and asked before moving
        assert any(t.startswith("Center") and "now " in x and "->" in x for t, x in asked), asked
        p = simcam.positions()
        assert 1000 * np.hypot(p["x"] - truth_xy()[0], p["y"] - truth_xy()[1]) < 3.0
        snap = render(app.frame, app.crosshair, app.det, 960, ["center: OK"])
        out = os.path.join(config.PYGANTRY_DIR, "out", "gui_snapshot_sim.png")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        cv2.imwrite(out, snap)
        u0 = simcam.positions()["u"]
        app.step_u.set("5"); app.jog_u(1); wait_idle()
        app.goto_u.insert(0, str(u0 + 10)); app.go_to_u(); wait_idle()
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "jog u +5 deg: done" in log and "go to u=%g deg: done" % (u0 + 10) in log, log
        assert abs(simcam.positions()["u"] - (u0 + 10)) < 1e-6
        app.abort()
        assert not simcam.armed
    finally:
        app.release_ui()
        root.destroy()


def test_camera_settings_per_feature_and_manual(simcam):
    """Each feature's own camera settings: hexaboard 50 ms gain 2, tray 15 ms gain 1, silicon 5 ms.
    Operator sets exposure/gain by hand (camera corner Set): Detect/Align keep them (e.g. gain 2
    for a hexaboard hole that needs it) until Auto; then each feature's own settings again."""
    g = simcam
    g.camera_manual = False
    assert g.apply_camera_for("Hexaboard FD")["exposure_us"] == 50000       # like LabVIEW 'HB circ'
    assert g.camera_settings()["exposure_us"] == pytest.approx(50000, rel=0.01)
    assert g.camera_settings()["gain"] == pytest.approx(2.0)   # hexaboard default (operator 2026-11-14)
    assert g.apply_camera_for("LD Sensor Fiducial")["exposure_us"] == 5000   # silicon: 5 ms (operator, 12-03)
    assert g.set_camera(exposure_us=30000, gain=3.0) == {"exposure_us": 30000.0, "gain": 3.0}
    assert g.cam_settings["gain"] == 3.0
    g.camera_manual = True
    g.apply_camera_for("Hexaboard FD")                         # what Detect/Align call first
    assert g.camera_settings()["gain"] == pytest.approx(3.0)
    g.apply_camera_for("Assembly Tray Circle")
    assert g.camera_settings()["gain"] == pytest.approx(3.0)    # kept for any feature while manual
    g.camera_manual = False                                    # Auto
    g.apply_camera_for("Hexaboard FD")
    assert g.camera_settings() == {"exposure_us": 50000.0, "gain": 2.0}
    assert g.apply_camera_for("Assembly Tray Circle")["exposure_us"] == 15000           # tray: 15 ms
    assert g.camera_settings() == {"exposure_us": 15000.0, "gain": 1.0}
    g.camera_manual = False
