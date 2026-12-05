"""Read-only GUI check on the real gantry (PYGANTRY_HW=1, LabVIEW closed). DRY-RUN: nothing moves."""
import os
import time

import pytest

from pygantry import config


@pytest.mark.hardware
def test_gui_on_hardware_dry_run(tk_root):
    import tkinter as tk
    import cv2
    from pygantry.apps.jogcam import JogCamApp
    from pygantry.gantry import Gantry
    from pygantry.view import render
    g = Gantry.hardware(dry_run=True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = None
    try:
        before = g.motion.positions()
        enabled_before = {k: s.enabled for k, s in g.motion.status().items()}
        app = JogCamApp(root, g, allow_live=False)

        def pump(seconds):
            end = time.time() + seconds
            while time.time() < end:
                root.update()
                time.sleep(0.02)

        def wait_idle(timeout=30):
            end = time.time() + timeout
            while (app.busy or not app.jobs.empty()) and time.time() < end:
                pump(0.05)

        pump(2.0)
        assert app.frame is not None and app.frame.shape == (1944, 2592)
        app.step.set("0.1"); app.jog("x", 1); wait_idle()
        app.detect(); wait_idle()
        pump(0.5)
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "jog x +0.1: DRY-RUN planned" in log, log
        assert "detect:" in log, log
        assert str(app.live_btn["state"]) == "disabled"            # no --live: cannot leave dry-run
        after = g.motion.positions()
        assert all(abs(after[k] - before[k]) < 0.005 for k in before)   # encoder noise only
        assert {k: s.enabled for k, s in g.motion.status().items()} == enabled_before   # dry-run changed nothing
        out = os.path.join(config.PYGANTRY_DIR, "out", "gui_snapshot_hardware.png")
        cv2.imwrite(out, render(app.frame, app.crosshair, app.det, 960, ["hardware, dry-run"]))
    finally:
        if app is not None:
            app.release_ui()
            time.sleep(0.3)
        root.destroy()
        g.close()
