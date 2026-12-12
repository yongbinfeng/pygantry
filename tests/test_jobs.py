"""The GUI's local job interface (pygantry.jobs) and the client script."""
import json
import math
import os
import sys
import time
import urllib.error
import urllib.request

import pytest

from pygantry import jobs
from pygantry import pickplace as pp
from test_assembly import fast, quick_glue, physics  # noqa: F401  (fixtures)
from test_pickplace import HB, TRAY3, _sim

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "scripts"))
import gantry_job  # noqa: E402


@pytest.fixture()
def server():
    board = jobs.JobBoard()
    aborted = []
    board.status_fn = lambda: {"armed": False}
    board.abort_fn = lambda: aborted.append(1)
    srv = jobs.serve(board, port=0)                      # a free port
    base = "http://127.0.0.1:%d" % srv.server_address[1]
    try:
        yield board, base, aborted
    finally:
        srv.shutdown()
        srv.server_close()


def test_local_only_and_off_by_default(server):
    board, base, aborted = server
    assert base.startswith("http://127.0.0.1:")
    code, out = gantry_job.call(base + "/jobs", "POST", {"job": "measure_tray", "tray": "3"})
    assert code == 403 and "OFF" in out["error"] and board.pending.empty()
    assert gantry_job.call(base + "/abort", "POST", {})[0] == 403 and not aborted
    code, out = gantry_job.call(base + "/status")
    assert code == 200 and out == {"armed": False, "remote_jobs": False}


def test_jobs_when_enabled(server):
    board, base, aborted = server
    board.enabled = True
    code, out = gantry_job.call(base + "/jobs", "POST", {"job": "move_anywhere"})
    assert code == 400 and "unknown job" in out["error"]                 # only the listed jobs
    code, out = gantry_job.call(base + "/jobs", "POST", {"job": "measure_tray", "tray": "3"})
    assert code == 202 and out["state"] == "queued"
    job = board.pending.get_nowait()
    assert (job.kind, job.params) == ("measure_tray", {"tray": "3"})
    job.done("saved")
    code, out = gantry_job.call("%s/jobs/%d" % (base, job.id))
    assert code == 200 and out["state"] == "done" and out["result"] == "saved"
    assert gantry_job.call(base + "/jobs/9999")[0] == 404
    assert gantry_job.call(base + "/abort", "POST", {})[0] == 200 and aborted == [1]
    assert gantry_job.main(["--url", "http://127.0.0.1:1", "status"]) == 2     # no GUI there


def _app(cfg, monkeypatch, tk_root, g):
    import tkinter as tk
    from pygantry.apps import jogcam
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append(title) or True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = jogcam.JogCamApp(root, g, allow_live=True)
    return app, root, asked


def _wait(app, root, job, timeout=90):
    end = time.time() + timeout
    while (job.state in ("queued", "running") or app.busy) and time.time() < end:
        app._process_jobs()
        root.update()
        time.sleep(0.02)


def test_gui_runs_jobs_through_its_own_handlers(cfg, fast, quick_glue, monkeypatch, tk_root):  # noqa: F811
    """A job does what the GUI's button does, in the GUI's worker; every confirmation still
    goes through the GUI's dialogs (the operator)."""
    from pygantry import components
    g, w = _sim(cfg)
    comp_valve, _ = pp.region_lines(cfg, 2, 1)
    g.valve(comp_valve, True)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        b = app.jobboard
        params = {"type": "Module LD Full", "slot": "1", "position": "1", "tray": "3", "thickness": "0.3",
                  "comp_trays": "1", "measure": "false"}
        code, job = b.submit("plan_assembly", params)
        assert code == 403                                            # off until the operator ticks it
        app.remote_var.set(True); app.toggle_remote()
        code, job = b.submit("plan_assembly", params)
        _wait(app, root, job)
        assert job.state == "failed" and "measured" in job.error      # nothing measured yet
        # measured on the measurement tabs (as the tests of the Assembly tab do)
        app.tray.set("3")
        app._tray_session().result = dict(TRAY3)
        cs = components.ComponentSession("1", "LD Full hexaboard", 0, cal=None)
        cs.result = dict(HB)
        app.comp_sessions[("LD Full hexaboard", "1", 0)] = cs
        _, job = b.submit("plan_assembly", params)
        _wait(app, root, job)
        assert job.state == "done" and "1 glue: 26 lines" in job.result and not asked   # no motion
        assert (app.tg_asm["tray"][1].get(), app.tray.get(), app.comp_kind.get()) == ("3", "3", "LD Full hexaboard")
        # (a run_assembly job: test_safe_mode_off_skips_motion_dialogs_only; the Assembly tab's run with
        # its confirmations: test_assembly.test_gui_assembly_tab)
        # bad parameters: failed with the reason, nothing started
        _, job = b.submit("measure_component", {"kind": "LD Full nothing", "tray": "1", "position": "1"})
        _wait(app, root, job)
        assert job.state == "failed" and "kind must be one of" in job.error
        app._update_status()
        st = b.status_fn()
        assert st["trays_measured"] == {"3": TRAY3["time"]} and st["busy"] is False
        # turned off again: refused
        app.remote_var.set(False); app.toggle_remote()
        assert b.submit("plan_assembly", params)[0] == 403
    finally:
        app.release_ui()
        root.destroy()


def test_safe_mode_is_off_at_start(cfg, monkeypatch, tk_root):
    """Operator 2026-12-12: the GUI starts with safe mode OFF (the tests set it ON), shown in the
    warning colour; the label check stays off until ticked."""
    from pygantry.apps import jogcam
    monkeypatch.setattr(jogcam.JogCamApp, "SAFE_MODE_AT_START", False)
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        assert not app.safe_mode and not app.safe_var.get()
        assert app.safe_chk.cget("text") == "Safe mode OFF: motions go WITHOUT asking"
        assert not app.run_labels.get()
    finally:
        app.release_ui()
        root.destroy()


def test_safe_mode_off_skips_motion_dialogs_only(cfg, fast, quick_glue, monkeypatch, tk_root):  # noqa: F811
    """Safe mode is ON at start. OFF: motions go without the Move dialog (their waypoints are in
    the messages), while the operator's own steps (checklist, Assembly done) still ask."""
    from pygantry import components
    g, w = _sim(cfg)
    comp_valve, _ = pp.region_lines(cfg, 2, 1)
    g.valve(comp_valve, True)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        assert app.safe_mode and app.safe_var.get()
        app._update_status()
        assert app.jobboard.status_fn()["safe_mode"] is True
        app.safe_var.set(False); app.toggle_safe()
        app._update_status()
        assert app.jobboard.status_fn()["safe_mode"] is False
        app.tray.set("3")
        app._tray_session().result = dict(TRAY3)
        cs = components.ComponentSession("1", "LD Full hexaboard", 0, cal=None)
        cs.result = dict(HB)
        app.comp_sessions[("LD Full hexaboard", "1", 0)] = cs
        physics(g, w, thickness=0.3)
        app.remote_var.set(True); app.toggle_remote()
        params = {"type": "Module LD Full", "slot": "1", "position": "1", "tray": "3", "thickness": "0.3",
                  "comp_trays": "1", "measure": "false"}
        _, job = app.jobboard.submit("run_assembly", params)
        _wait(app, root, job)
        assert job.state == "done", (job.error, job.messages[-5:])
        assert "contacts PUT" in job.result
        assert set(asked) == {"Secure syringe", "Remove syringe", "Check o-ring", "Assembly done"}   # no motion dialogs;
        #                       no checklist either with safe mode OFF (operator 2026-11-17)
        #                       (Pick and place: Check o-ring, an operator step)
        assert any("Pick up PUT 1 (safe mode OFF, not asked)" in m for m in job.messages)
        assert any("Place on tray 3 pos 1 (safe mode OFF" in m for m in job.messages)
        # ticked again: motions ask again
        app.safe_var.set(True); app.toggle_safe()
        del asked[:]
        assert app._confirm_motion("Go", "somewhere") is True and asked == ["Go"]
    finally:
        app.release_ui()
        root.destroy()


def _until(root, cond, timeout=30):
    end = time.time() + timeout
    while not cond() and time.time() < end:
        root.update()
        time.sleep(0.02)
    return cond()


def test_abort_is_a_full_give_up(cfg, monkeypatch, tk_root):
    """2026-12-06 live: ABORT while the run read a hexaboard label (no motion for ~50 s), Arm
    pressed, and the run went on. Operator: "abort should be a full give up". The run ends at its
    next gantry command, Arm or not; a paused run ends at once; the next step runs again."""
    import threading
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    reached, release, went_on = threading.Event(), threading.Event(), []

    def run():
        g.move(x=10)
        reached.set()
        release.wait(30)                          # "reading the label": no gantry command
        g.move(x=20)
        went_on.append(1)

    def paused_run():
        app._op_wait("the program needs the operator")
        g.move(x=30)
        went_on.append(2)
    try:
        assert app.submit("run", run) and reached.wait(30)
        app.abort()
        app.arm()                                 # at once, as on 12-06
        assert g.armed                            # the GUI's thread: armed for the next step
        release.set()
        assert _until(root, lambda: not app.busy)
        assert not went_on and app.step_state["last"].startswith("run: REFUSED")
        assert app.submit("next", lambda: g.move(x=5) or "ok")
        assert _until(root, lambda: not app.busy) and app.step_state["last"].startswith("next: done")
        # a run waiting for the operator (or paused) ends too
        assert app.submit("paused run", paused_run)
        assert _until(root, lambda: app.op_waiting)
        app.abort()
        app.arm()
        assert _until(root, lambda: not app.busy)
        assert not went_on and app.step_state["last"].startswith("paused run: FAILED")
        assert not app.op_control.is_set() and g.positions()["x"] == pytest.approx(5)
    finally:
        release.set()
        app.release_ui()
        root.destroy()


def test_home_asks_only_in_safe_mode(cfg, monkeypatch, tk_root):
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        def idle():
            end = time.time() + 30
            while (app.busy or not app.jobs.empty()) and time.time() < end:
                root.update()
                time.sleep(0.02)
        app.home(); idle()
        assert asked == ["Home"]                                  # safe mode: asked
        app.safe_var.set(False); app.toggle_safe()
        n0 = len([c for c in g.motion.history if c[0] == "home"])
        app.home(); idle()
        app._drain_messages()
        assert asked == ["Home"] and "Home (safe mode OFF, not asked)" in app.msg.get("1.0", "end")
        assert len([c for c in g.motion.history if c[0] == "home"]) > n0       # and it homed
    finally:
        app.release_ui()
        root.destroy()


def test_component_vacuum_button(cfg, monkeypatch, tk_root):
    """Pick & place and Assembly tabs: Component vacuum ON for the chosen slot and position."""
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        def idle():
            end = time.time() + 30
            while (app.busy or not app.jobs.empty()) and time.time() < end:
                root.update()
                time.sleep(0.02)
        app.run_type.set("Protomodule LD Full")                  # silicons: each line waits for its seal
        app.pp_slot.set("2"); app.pp_position.set("1")
        moves = len([c for c in g.motion.history if c[0] == "move_abs"])
        app.comp_vacuum_on("pp"); idle()
        v3, _ = pp.region_lines(cfg, 2, 3)                       # slot 2, position 1 -> line 3
        assert g.io.valve_state[v3] and asked == []
        assert len([c for c in g.motion.history if c[0] == "move_abs"]) == moves      # no motion
        app.tg_asm["use"][(1, 1)].set(False); app.tg_asm["use"][(1, 2)].set(True)
        app.comp_vacuum_on("asm"); idle()
        assert g.io.valve_state[pp.region_lines(cfg, 2, 2)[0]]
        app._drain_messages()
        assert "component vacuum line 2: sealed" in app.msg.get("1.0", "end")
        # hexaboards (operator 2026-12-04): ON and go, the seal not checked (this one never seals)
        app.run_type.set("Module LD Full")
        v4, s4 = pp.region_lines(cfg, 2, 4)
        w.stuck.add(s4)
        app.pp_slot.set("2"); app.pp_position.set("2")
        t0 = time.time()
        app.comp_vacuum_on("pp"); idle()
        assert g.io.valve_state[v4] and not g.sensors()[s4] and time.time() - t0 < 10
        app._drain_messages()
        assert "component vacuum line 4 (%s): ON (hexaboard: the seal is not checked)" % v4 in app.msg.get("1.0", "end")
    finally:
        app.release_ui()
        root.destroy()


def test_small_jobs_find_a_fiducial_like_the_operator(cfg, monkeypatch, tk_root):
    """An agent's steps: snapshot (where is the fiducial in the image?), jog (at most 1 mm, Z
    unchanged), align, record; then measure_component does the rest; read_id / set_sensor_id."""
    import math
    from test_components import SIM_FEATURE, _cal, _sim as comp_sim
    from pygantry.apps import jogcam
    g, truth = comp_sim(cfg, kind="LD Full sensor", shift=(0.2, -0.1))
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    monkeypatch.setattr(jogcam, "ask_id", lambda *a, **k: "100296")      # Measure all reads the ID now
    try:
        app.cal = _cal()
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        app.comp_kind.set("LD Full sensor"); app.show_comp(quiet=True)
        app.comp_tray.set("1"); app.comp_slot.set("1"); app.show_comp(quiet=True)
        app._comp_session().feature = SIM_FEATURE         # the simulated scene shows the tray dot
        part = {"kind": "LD Full sensor", "tray": "1", "position": "1"}
        t = truth["CH1"]
        g.travel_to(t[0] + 0.3, t[1] + 0.2, t[2])            # CH1 in view, off the crosshair
        z0 = g.positions()["z"]
        _, job = b.submit("snapshot", {"feature": SIM_FEATURE})
        _wait(app, root, job)
        snap = json.loads(job.result)
        assert os.path.exists(snap["image"]) and snap["image_size"] == [2592, 1944] and not asked
        d = snap["detection"]
        assert d["found"] and math.hypot(d["move_mm"][0] + 0.3, d["move_mm"][1] + 0.2) < 0.01
        # too far in one jog: refused, nothing moved
        _, job = b.submit("jog", {"dx": "1.5", "dy": "0"})
        _wait(app, root, job)
        assert job.state == "failed" and "longer than 1 mm" in job.error
        _, job = b.submit("jog", {"dx": d["move_mm"][0], "dy": d["move_mm"][1]})
        _wait(app, root, job)
        p = g.positions()
        assert job.state == "done" and abs(p["z"] - z0) < 1e-9 and "Remote jog" in asked[-1]
        assert math.hypot(p["x"] - t[0], p["y"] - t[1]) < 0.01
        for kind in ("align", "record"):
            _, job = b.submit(kind, dict(part, fiducial="CH1"))
            _wait(app, root, job)
            assert job.state == "done", (job.error, job.messages[-3:])
        rec = json.loads(job.result)
        assert 1000 * math.hypot(rec["recorded"][0] - t[0], rec["recorded"][1] - t[1]) < 3.0
        assert rec["missing"] == ["CH191", "CH8", "CH197"]
        _, job = b.submit("measure_component", part)        # keeps CH1, predicts the others
        _wait(app, root, job)
        assert job.state == "done", (job.error, job.messages[-3:])
        s = app.comp_session
        assert s.result is not None and "CH1" in s.result["measured"]
        _, job = b.submit("align", dict(part, fiducial="CH2"))
        _wait(app, root, job)
        assert job.state == "failed" and "fiducial must be one of" in job.error
        # the ID: the simulated scan has no boxes: nothing read, nothing kept
        kept = dict(s.result["sensor_id"])                 # Measure all read it (2026-11-16)
        _, job = b.submit("read_id", part)
        _wait(app, root, job)
        out = json.loads(job.result)
        assert job.state == "done" and out["id"] == "" and "found 0 ID boxes" in out["message"]
        assert s.result["sensor_id"] == kept                # read_id keeps nothing
        _, job = b.submit("set_sensor_id", dict(part, id="10029"))
        _wait(app, root, job)
        assert job.state == "failed" and "6 digits" in job.error
        _, job = b.submit("set_sensor_id", dict(part, id="100296"))
        _wait(app, root, job)
        assert job.state == "done" and s.result["sensor_id"]["id"] == "100296"
        assert s.result["sensor_id"]["read_by"] == "remote job (agent)"
    finally:
        app.release_ui()
        root.destroy()


def test_dispense_job_glue_run(cfg, monkeypatch, tk_root):
    """The Dispense tab's GLUE run as a remote job, on a fake clock (the timing a real-time run
    reports: test_dispense.test_run_measures_when_the_tip_really_moves). glue=true is required:
    there is no dry run (operator 2026-12-03); so is the thickness."""
    from pygantry import dispense
    from test_dispense import FakeClock, TRAY3 as T3
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim_plain(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        app.tray.set("3")
        app._tray_session().result = dict(T3)
        params = {"type": "Protomodule LD Full", "tray": "3", "position": "1", "thickness": "1.6", "clearance": "10",
                  "measure": "false"}                   # tray 3 measured above (this session)
        _, job = b.submit("dispense", params)               # no glue=true: refused, nothing moves
        _wait(app, root, job)
        assert job.state == "failed" and "glue=true" in job.error
        params["glue"] = "true"
        _, job = b.submit("dispense", dict(params, thickness=""))
        _wait(app, root, job)
        assert job.state == "failed" and "thickness is required" in job.error
        _, job = b.submit("dispense", params)
        _wait(app, root, job, timeout=120)
        assert job.state == "done", (job.error, job.messages[-5:])
        assert sum(c.startswith("DI") for c in g.dispenser.t.commands) == 2 * 12   # on and off, 12 lines
        assert app.disp_type.get() == "Protomodule LD Full" and app.disp_clear.get() == "10"
    finally:
        app.release_ui()
        root.destroy()


def _sim_plain(cfg):
    from pygantry.gantry import Gantry
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    return g


def test_vacuum_jobs_and_status(cfg, monkeypatch, tk_root):
    """The agent reads every valve and sensor (GET /status) and switches them: vacuum_hold (the
    Vacuum ON button: trays + part, each sealed), one valve by name, all valves off."""
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        _, job = b.submit("vacuum_hold", {"slot": "1", "position": "1"})
        _wait(app, root, job)
        assert job.state == "done", (job.error, job.messages[-3:])
        on = json.loads(job.result)["valves_on"]
        ring, _ = pp.region_lines(cfg, 2, 1)                       # component line 1
        assert {"Region Valves [0]", "Region Valves [1]", ring} <= set(on)
        _, job = b.submit("valve", {"name": "Region 1 pos 1 o ring vac", "on": "true"})
        _wait(app, root, job)
        assert job.state == "done" and "Region 1 pos 1 o ring vac" in json.loads(job.result)["valves_on"]
        _, job = b.submit("valve", {"name": "the base plate", "on": "true"})
        _wait(app, root, job)
        assert job.state == "failed" and "unknown" in job.error
        end = time.time() + 3                                          # the poller (0.5 s) feeds /status
        while time.time() < end and not (app.io_state and app.io_state[0].get("Region Valves [0]")):
            root.update(); time.sleep(0.05)
        app._update_status()
        st = b.status_fn()
        assert st["valves"]["Region Valves [0]"] is True and "Region Sensors [0]" in st["sensors"]
        _, job = b.submit("all_valves_off", {})
        _wait(app, root, job)
        assert job.state == "done" and json.loads(job.result)["valves_on"] == []
    finally:
        app.release_ui()
        root.destroy()


def test_press_read_gui_and_answer(cfg, monkeypatch, tk_root):
    """Any GUI button by name (fields set first), the GUI's fields and info lines, and a question
    a job asks (safe mode ON here) answered remotely."""
    import tkinter as tk
    from pygantry.apps import jogcam
    from test_dispense import TRAY3 as T3
    g = _sim_plain(cfg)
    pending = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, ok_text="Move", on_done=None,
                        opened=None: pending.append(title) or (opened(tk.Toplevel(parent)) if opened else None))
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = jogcam.JogCamApp(root, g, allow_live=True)
    try:
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        # a button that answers at once: Show plan, after setting the Dispense tab's fields
        app.tray.set("3")
        app._tray_session().result = dict(T3)
        _, job = b.submit("press", {"button": "dispense_show", "disp_type": "Protomodule LD Full",
                                    "disp_s1_tray": "3", "disp_s1p1_use": "true", "disp_s1p1_thickness": "1.6",
                                    "disp_measure": "false"})
        _wait(app, root, job)
        assert job.state == "done", job.error
        assert "glue Z" in json.loads(job.result)["info"]["disp_info"]
        for bad, why in (({"button": "go_live"}, "not available remotely"), ({"button": "arm"}, "not available"),
                         ({"button": "db_push"}, "not available"), ({"button": "tray_step", "step": "go_to"}, "needs"),
                         ({"button": "dispense_show", "no_such_field": "1"}, "no field")):
            _, job = b.submit("press", bad)
            _wait(app, root, job)
            assert job.state == "failed" and why in job.error, (bad, job.error)
        _, job = b.submit("read_gui", {})
        _wait(app, root, job)
        st = json.loads(job.result)
        assert st["fields"]["disp_s1p1_thickness"] == "1.6" and "go_to" in st["buttons"] and "arm" not in st["buttons"]
        # a button that moves: Go to; safe mode ON, so it asks: answered remotely
        app.safe_var.set(True); app.toggle_safe()
        _, job = b.submit("press", {"button": "go_to", "goto_x": "5", "goto_y": "7", "goto_z": "0"})
        end = time.time() + 20
        while not app.questions and time.time() < end:
            app._process_jobs(); root.update(); time.sleep(0.02)
        app._update_status()
        qs = b.status_fn()["questions"]
        assert len(qs) == 1 and qs[0]["kind"] == "ok_cancel" and pending
        _, ans = b.submit("answer", {"id": qs[0]["id"], "answer": "true"})
        _wait(app, root, ans)
        _wait(app, root, job)
        assert ans.state == "done" and job.state == "done", (ans.error, job.error)
        p = g.positions()
        assert (round(p["x"], 3), round(p["y"], 3)) == (5.0, 7.0) and not app.questions
        _, job = b.submit("answer", {"id": qs[0]["id"], "answer": "true"})
        _wait(app, root, job)
        assert job.state == "failed" and "no open question" in job.error
    finally:
        app.release_ui()
        root.destroy()


def test_jog_checks_and_tray_align_and_home_message(cfg, monkeypatch, tk_root):
    """Gloria's run 2026-11-17: a jog that states where it starts is refused when the head moved;
    a Z-only jog; Align / Record on the assembly tray (TF), Align without focus; Home says what
    it did."""
    from test_tray import _cal as tray_cal, _sim_tray
    g, tf_t, bf_t = _sim_tray(cfg, 3, shift=(0.3, -0.2), turn_deg=0.0)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        app.cal = tray_cal()
        b = app.jobboard
        app.remote_var.set(True); app.toggle_remote()
        p = g.positions()
        _, job = b.submit("jog", {"dx": "0.2", "dy": "0", "from_x": p["x"] + 0.5, "from_y": p["y"]})
        _wait(app, root, job)
        assert job.state == "failed" and "the head moved" in job.error and g.positions()["x"] == p["x"]
        _, job = b.submit("jog", {"dx": "0.2", "dy": "0", "from_x": p["x"], "from_y": p["y"]})
        _wait(app, root, job)
        assert job.state == "done" and abs(g.positions()["x"] - p["x"] - 0.2) < 1e-6
        z = g.positions()["z"]
        for bad in ("0.8", "0"):
            _, job = b.submit("jog_z", {"dz": bad})
            _wait(app, root, job)
            assert job.state == "failed" and "at most" in job.error
        _, job = b.submit("jog_z", {"dz": "0.05", "from_z": z})
        _wait(app, root, job)
        assert job.state == "done" and abs(g.positions()["z"] - z - 0.05) < 1e-6
        # the assembly tray: go to TF (the tray moved 0.36 mm), Align without focus, Record
        app.tray.set("3")
        s = app._tray_session()
        s.go_to(g, "TF")
        _, job = b.submit("align", {"kind": "assembly tray", "tray": "3", "fiducial": "TF", "focus": "false"})
        _wait(app, root, job)
        assert job.state == "done", (job.error, job.messages[-4:])
        _, job = b.submit("record", {"kind": "assembly tray", "tray": "3", "fiducial": "TF"})
        _wait(app, root, job)
        rec = json.loads(job.result)
        assert job.state == "done" and 1000 * math.hypot(rec["recorded"][0] - tf_t[0], rec["recorded"][1] - tf_t[1]) < 3
        assert rec["missing"] == ["BF"]
        _, job = b.submit("home", {})
        _wait(app, root, job)
        assert job.state == "done" and "all axes homed" in job.result
    finally:
        app.release_ui()
        root.destroy()


def test_measure_all_takes_fresh_webcam_pictures_of_each_part(cfg, monkeypatch, tk_root):
    """Operator 2026-12-04: one part at a time, the webcam then the microscope, for hexaboards as
    for silicons; an earlier guess (Locate, a webcam_locate job) is never reused (15:13's guess,
    taken while a silicon sat there, sent the 15:57 hexaboard's FD1 3.4 mm off). A fiducial
    already recorded by hand: no pictures (the operator's start stands)."""
    from pygantry import webcam
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        s = app._comp_session()
        s.guess, s.guess_from = {n: [1.0, 2.0, 3.0] for n in s.NAMES}, "webcam"     # an old guess
        seen = []
        monkeypatch.setitem(webcam.TRACK, "before_measure", True)
        monkeypatch.setattr(app, "_webcam_guess", lambda s: seen.append((dict(s.guess), s.guess_from)))

        class Stop(Exception):
            pass

        def stop(*a, **k):
            raise Stop()
        monkeypatch.setattr(s, "go_to", stop)
        with pytest.raises(Stop):
            app._measure_comp_steps(s, False, "y")
        assert seen == [({}, "edge search")]                    # cleared, then fresh pictures
        s.measured[s.NAMES[0]] = [1.0, 2.0, 3.0]                # recorded by hand first
        with pytest.raises(Stop):
            app._measure_comp_steps(s, False, "y")
        assert len(seen) == 1
    finally:
        app.release_ui()
        root.destroy()


def test_handover_after_the_webcam_sets_the_parts_exposure(cfg, monkeypatch, tk_root):
    """2026-12-06 17:55: the webcam could not find a silicon's corners and the run handed it over with
    the camera still at the assembly tray's 15 ms; the operator set the silicon's 5 ms by hand. The
    part's own exposure is set before the handover."""
    from pygantry import webcam
    from test_components import _sim as comp_sim
    g, _ = comp_sim(cfg)                                       # a simulator with a microscope camera
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        s = app._comp_session()
        want = g.camera_for(s.feature)["exposure_us"]
        g.set_camera(exposure_us=want + 10000.0, gain=1.0)     # left by the feature before
        monkeypatch.setitem(webcam.TRACK, "before_measure", True)
        monkeypatch.setattr(app, "_webcam_guess", lambda s: setattr(s, "webcam_unconfirmed", "no corners"))

        class Stop(Exception):
            pass
        at_handover = []

        def op_wait(why=None, **k):
            if why:
                at_handover.append(g.camera_settings()["exposure_us"])
                raise Stop()
        monkeypatch.setattr(app, "_op_wait", op_wait)
        with pytest.raises(Stop):
            app._measure_comp_steps(s, False, "y")
        assert at_handover and abs(at_handover[0] - want) < 1.0
    finally:
        app.release_ui()
        root.destroy()


def test_hexaboard_id_not_read_asks_to_check_the_rotation(cfg, monkeypatch, tk_root):
    """Operator 2026-12-06: a hexaboard label's code not found or not read can mean the board is
    turned (e.g. 180 deg); the operator checks the rotation and confirms (OK goes on, Cancel stops).
    Read: no question."""
    from pygantry import components, hbcode
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        s = app._comp_session_for("LD Full hexaboard", "1", 0)
        app.wc_cal = object()                                  # calibrated (hbcode.read is faked)
        monkeypatch.setattr(app, "_comp_finish", lambda s, save, axis: setattr(s, "result", {"measured": dict(s.measured)})
                            or "computed")
        monkeypatch.setattr(app, "_webcam_reference", lambda s: "reference kept")
        monkeypatch.setattr(app, "_webcam", lambda: None)
        monkeypatch.setattr(components, "set_hexaboard_id", lambda *a, **k: None)
        reads = {"id": None, "reads": [], "image": None}
        monkeypatch.setattr(hbcode, "read", lambda *a, **k: dict(reads))
        questions, answer = [], [True]
        monkeypatch.setattr(app, "_ask_ok", lambda title, text: questions.append((title, text)) or answer[0])
        def measure():                                         # the 4 FDs recorded: no motion
            s.measured, s.result = {n: [100.0, 800.0, 63.5] for n in s.NAMES}, None
            return app._measure_comp_steps(s, True, "y")
        out = measure()
        assert "hexaboard ID not read" in out and len(questions) == 1
        assert "rotation" in questions[0][0] and "no code found where the label should be" in questions[0][1]
        answer[0] = False                                      # Cancel: stops there
        with pytest.raises(components.ComponentError, match="rotation"):
            measure()
        reads.update(id="320XLF4CQH00281", reads=["320XLF4CQH00281"] * 2)
        del questions[:]
        out = measure()
        assert "hexaboard ID 320XLF4CQH00281" in out and not questions
    finally:
        app.release_ui()
        root.destroy()


def test_status_line_shows_the_step_and_who_it_waits_for(cfg, monkeypatch, tk_root):
    """Operator 2026-12-04: "a status bar saying the current step ... so that we can know where it
    is and why it gets stuck", and log them. The running job, its latest message and how long on
    it (amber after STEP_SLOW_S); an open question: waiting for the operator; then idle with the
    last job's outcome. The same in GET /status and read_gui ("step"), and each step in the log."""
    import threading
    g, w = _sim(cfg)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    from pygantry.apps import jogcam
    monkeypatch.setattr(jogcam, "ask_move", lambda *a, **k: None)     # the question stays open
    logged = []
    monkeypatch.setattr(g.log, "info", lambda msg, *a: logged.append(msg % a if a else msg))
    gate, asked_q = threading.Event(), threading.Event()

    def pump(cond, timeout=10):
        end = time.time() + timeout
        while not cond() and time.time() < end:
            app._process_asks()
            app._show_step()
            root.update()
            time.sleep(0.02)
        assert cond()
    try:
        assert app.step_state["status"] is None or app.step_state["status"]["state"] == "idle"

        def job():
            app.say("pick&place: PUT 1")
            gate.wait(10)
            asked_q.set()
            app._ask_from_worker("Secure syringe: tray 3 syringe spot", "Loosen the syringe first.", ok_text="OK")
            raise RuntimeError("the head's vacuum did not read ON")
        app.STEP_SLOW_S = 0.3
        app.submit("assembly slot 1 pos 1", job)
        pump(lambda: (app.step_state.get("status") or {}).get("state") == "slow")
        st = app.step_state["status"]
        assert st["job"] == "assembly slot 1 pos 1" and "pick&place: PUT 1" in st["text"]
        assert st["text"].index("on this step") < st["text"].index("pick&place")    # the time first
        assert app.step_lbl.cget("bg") == app.STEP_COLOURS["slow"][0]
        gate.set()
        pump(lambda: app.step_state["status"]["state"] == "operator")
        assert app.step_state["status"]["text"].startswith("WAITING FOR THE OPERATOR")
        assert "Secure syringe" in app.step_state["status"]["text"]
        for q in list(app.questions.values()):
            q["finish"](True)
        pump(lambda: app.step_state["status"]["state"] == "idle" and not app.busy)
        assert "FAILED at" in app.step_state["status"]["text"]
        assert any(l.startswith("step [assembly slot 1 pos 1]: started") for l in logged)
        assert any("step [assembly slot 1 pos 1]: pick&place: PUT 1" in l for l in logged)
        assert any(l.startswith("step: WAITING FOR THE OPERATOR") for l in logged)
        app._update_status()
        assert app._status_cache["step"]["state"] == "idle"
    finally:
        app.release_ui()
        root.destroy()


def test_oring_clock_asks_then_releases(cfg, monkeypatch, tk_root):
    """Operator 2026-12-10: after an assembly's home, the o-ring clock on the status line (protomodule 5 min,
    module 20 min); when it runs out a window asks, and only OK turns the o-ring vacuum off. The clock is
    part of the assembly: ABORT (or the next run) stops it, and stopping it never touches the vacuum. Its
    window counts down ("4:30 until release o-ring") and becomes the question; closing it means the operator
    times it themselves."""
    g = _sim_plain(cfg)
    ring, _ = pp.region_lines(cfg, 1, 1)
    g.valve(ring, True)
    app, root, asked = _app(cfg, monkeypatch, tk_root, g)
    try:
        info = {"valves": [ring], "minutes": 5, "where": "slot 1 pos 1 (tray 3)", "type": "Protomodule LD Full"}
        app._oring_start(dict(info, homed_at=time.time() - 200))
        app._show_step()
        assert "o-ring slot 1 pos 1 (tray 3): release in 1:" in app.step_lbl.cget("text")
        app._oring_check()
        t = app.oring_timers[0]
        assert not t["asked"] and t["win"].winfo_exists()                # 1 min to go: the countdown window
        assert t["lbl"].cget("text").startswith("1:") and t["lbl"].cget("text").endswith("until release o-ring")
        app.oring_timers[0]["due"] = time.time() - 1
        end = time.time() + 10
        while g.io.valve_state[ring] and time.time() < end:
            app._oring_check(); app._process_asks(); app._process_ui_calls(); root.update()
            time.sleep(0.02)
        assert asked == ["Release the o-ring?"] and not g.io.valve_state[ring] and not app.oring_timers
        assert t["win"] is None                                          # it became the question
        app._oring_start(dict(info, homed_at=time.time()))
        w = app.oring_timers[0]["win"]
        app._oring_stop("window closed: the operator times it")         # Close: the operator's own clock
        assert not app.oring_timers and not w.winfo_exists() and not g.io.valve_state[ring]
        g.valve(ring, True)
        app._oring_start(dict(info, homed_at=time.time() - 400))         # due: but ABORT first
        app.abort()
        for _ in range(20):
            app._oring_check(); app._process_asks(); app._process_ui_calls(); root.update()
        assert asked == ["Release the o-ring?"] and g.io.valve_state[ring] and not app.oring_timers
    finally:
        app.release_ui()
        root.destroy()


def test_long_question_scrolls_and_keeps_its_buttons(tk_root):
    """Operator 2026-12-11: the DB push question for 4 records ran off the screen, with no way to
    its buttons. ask_move scrolls a long text and keeps Push / Cancel in view."""
    import tkinter as tk
    from tkinter import ttk
    from pygantry.apps import jogcam
    got = []
    text = "\n".join("line %d %s" % (i, "x" * (200 if i == 3 else 10)) for i in range(170))
    jogcam.ask_move(tk_root, "Push to the database", text, ok_text="Push", on_done=got.append)
    top = [w for w in tk_root.winfo_children() if isinstance(w, tk.Toplevel)
           and w.title() == "Push to the database"][-1]
    try:
        top.update()

        def all_of(w):
            for c in w.winfo_children():
                yield c
                yield from all_of(c)
        widgets = list(all_of(top))
        bars = [w for w in widgets if isinstance(w, ttk.Scrollbar)]
        assert {str(b.cget("orient")) for b in bars} == {"vertical", "horizontal"}
        push = [w for w in widgets if isinstance(w, ttk.Button) and w.cget("text") == "Push"][0]
        # the buttons' row is packed before the text (so it keeps its room), and the window fits
        assert top.pack_slaves()[1] is push.master
        assert top.winfo_reqheight() < top.winfo_screenheight()
        push.invoke()
        assert got == [True]
    finally:
        if top.winfo_exists():
            top.destroy()
