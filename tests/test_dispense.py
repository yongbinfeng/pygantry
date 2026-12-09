"""Glue dispensing, part 1: TTU's patterns and their placement (no motion)."""
import math

import pytest

from pygantry import dispense

MODULE_GLUE_SPEED = dispense.SETTINGS["Module LD Full"]["glue_speed"]     # tells a glue line from the others


def test_labview_settings_module_and_protomodule():
    assert set(dispense.SETTINGS) == {"Module LD Full", "Protomodule LD Full"}
    s = dispense.SETTINGS["Module LD Full"]
    assert (s["line_pressure"], s["tip_adjust_mm"], s["glue_speed"]) == (19.5, -0.35, 20.0)    # operator
    #                      (module glue speed 20 mm/s, LabVIEW 15: operator 2026-12-09)
    assert (s["z_height_mm"], s["z_speed"], s["on_lead_ms"], s["off_lead_ms"]) == (30.0, 14.0, 450.0, 0.0)
    #                      (module: no early glue stop, operator 2026-11-17)
    s = dispense.SETTINGS["Protomodule LD Full"]
    assert (s["line_pressure"], s["tip_adjust_mm"], s["glue_speed"], s["move_speed"]) == (12.5, -0.15, 20.0, 300.0)
    #                      (protomodule tip 0.2 mm lower than LabVIEW's -0.35: operator 2026-12-09)
    assert (s["z_height_mm"], s["z_speed"], s["on_lead_ms"], s["off_lead_ms"]) == (30.0, 14.0, 450.0, 100.0)


def test_protomodule_pattern_and_timing():
    lines = dispense.read_lines("Protomodule LD Full")
    t = dispense.read_timing("Protomodule LD Full")
    assert len(lines) == 12 and lines[0] == (-8.677, -84.924, -69.495, -49.811)
    assert (t["speed"], t["file"], len(t["pairs"])) == (20.0, "20.300.30.txt", 12)
    p = dispense.plan(TRAY3, 1, 1.4, pattern="Protomodule LD Full")
    assert p["settings"]["line_pressure"] == 12.5 and len(p["lines"]) == 12
    # the edges are whole lines (the module's are broken into pieces: 26 lines)
    assert len(dispense.read_lines("Module LD Full")) == 26
    with pytest.raises(dispense.DispenseError, match="choose the assembly type"):
        dispense.plan(TRAY3, 1, 1.4, pattern="")
    # the protomodule correction file of tray 3 is used, not the module one
    corr = dispense.read_corrections(3, "Protomodule LD Full")
    assert p["center"][0] == pytest.approx(TRAY3["centers"]["pos1"][0] + corr.get(1, (0,))[0])


def test_thickness_must_be_entered():
    with pytest.raises(dispense.DispenseError, match="enter the thickness"):
        dispense.plan(TRAY3, 1, "")


def test_syringe_spot_does_not_depend_on_the_parts():
    """Operator 2026-11-16: LabVIEW secures the syringe at about 65.5 on tray 3 whatever the parts;
    the tip is set against the fixed pedestal, so a thicker part raises the glue height by its
    thickness (the gap above the part stays the same). The spot: the tray's syringe row + the tip
    offset (no thickness, no pedestal)."""
    x, y, z_s = dispense.syringe_spot(TRAY3)
    assert (x, y) == pytest.approx((594.9428997753633 + 167.526, 1101.3901675468014 + 127.408))
    assert z_s == pytest.approx(75.71965071189497 - 10.103) and z_s == pytest.approx(65.617, abs=0.001)
    for t in (0.3, 1.6, 1.9):
        p = dispense.plan(TRAY3, 1, t)
        assert p["syringe"][2] == pytest.approx(z_s)
        assert p["glue_z"] - z_s == pytest.approx(dispense.plan(TRAY3, 1, 0.0)["glue_z"] - z_s - t)
    # LabVIEW's protomodule numbers (base plate 1.6 mm): glue 83.609, wait 53.609 (30 above);
    # pygantry on tonight's tray 3 measurement: glue 83.804 (0.195 lower, within precision), and
    # 0.2 lower again since the protomodule tip stops 0.15 mm short (operator 2026-12-09)
    p = dispense.plan(TRAY3, 1, 1.6, pattern="Protomodule LD Full")
    assert p["glue_z"] == pytest.approx(83.609 + 0.2, abs=0.25) and p["wait_z"] == pytest.approx(p["glue_z"] - 30)


def test_protomodule_tip_0_2_mm_lower_than_labview():
    """Operator 2026-12-09: "for protomodule, lower the dispensing by 200 micron more, increase the
    z": the tip stops 0.15 mm short of the surface (LabVIEW 0.35), Z+ down. The module keeps 0.35,
    and the syringe spot (Secure syringe) doesn't move."""
    proto = dispense.plan(TRAY3, 1, 1.6, pattern="Protomodule LD Full")
    module = dispense.plan(TRAY3, 1, 1.6, pattern="Module LD Full", silicon=0)
    assert proto["glue_z"] == pytest.approx(proto["tip_z"] + 0.2 - 0.35)          # 0.2 mm lower
    assert module["glue_z"] == pytest.approx(module["tip_z"] - 0.35)
    assert proto["wait_z"] == pytest.approx(proto["glue_z"] - 30.0)               # same 30 mm descent
    assert proto["syringe"] == module["syringe"]
    assert "tip 0.15 mm up" in dispense.describe(proto)


def test_timing_file_read():
    """The module's timing file, with its pattern (26 lines: test_protomodule_pattern_and_timing)."""
    lines = dispense.read_lines("Module LD Full")
    assert lines[0] == (8.39, 85.09, 15.4, 81.04)                   # first line of LD_Full_Module
    t = dispense.read_timing("Module LD Full")
    assert (t["speed"], t["move_speed"], t["z_height_mm"]) == (15.0, 300.0, 30.0)
    s = dispense.SETTINGS["Module LD Full"]       # the name's last two: LabVIEW's move speed and Z height
    assert (t["move_speed"], t["z_height_mm"]) == (s["move_speed"], s["z_height_mm"])
    assert len(t["pairs"]) == 26 and t["pairs"][0] == (2246.0, 576.0)
    # the second number is the line's drawing time at the file's speed (with acceleration)
    for (x1, y1, x2, y2), (_, ms) in zip(lines, t["pairs"]):
        assert 12 < math.hypot(x2 - x1, y2 - y1) / (ms / 1000.0) < 15.5


def test_module_timing_rescaled_to_its_glue_speed():
    """Operator 2026-12-09: the module glues at 20 mm/s; LabVIEW's file is for 15. Each line keeps
    the file's extra over its length and is redrawn at 20 mm/s; the time to go down is unchanged."""
    lines = dispense.read_lines("Module LD Full")
    t = dispense.read_timing("Module LD Full")
    p = dispense.plan(TRAY3, 1, 0.3)
    assert p["timing_speed"] == 15.0 and p["settings"]["glue_speed"] == 20.0
    for (x1, y1, x2, y2), (down, disp), (down2, disp2), line in zip(lines, t["pairs"], p["timing_pairs"], p["lines"]):
        length = math.hypot(x2 - x1, y2 - y1)
        assert down2 == down
        assert disp2 == pytest.approx(disp - 1000.0 * length / 15.0 + 1000.0 * length / 20.0, abs=0.1)
        assert disp2 - 1000.0 * length / 20.0 == pytest.approx(disp - 1000.0 * length / 15.0, abs=0.1)
        assert line["t_off_ms"] == pytest.approx(disp2, abs=0.1)        # module: no early stop
    assert p["timing_pairs"][0][1] == pytest.approx(441.1, abs=0.1)   # line 1: 8.096 mm, 576 ms at 15 mm/s
    assert "rescaled to 20 mm/s" in dispense.summary("Module LD Full")
    # the protomodule's file is for its own speed: used as it is
    pp = dispense.plan(TRAY3, 1, 1.4, pattern="Protomodule LD Full")
    assert pp["timing_pairs"] == dispense.read_timing("Protomodule LD Full")["pairs"]
    assert "rescaled" not in dispense.summary("Protomodule LD Full")


def test_tip_offset():
    assert dispense.tip_offset() == (167.526, 127.408, -10.103)


def test_place_translates_rotates_flips_and_adds_offset():
    lines = [(10.0, 0.0, 0.0, 20.0)]
    off = (1.0, 2.0, -3.0)
    # pos 1, no rotation: center + point + offset
    assert dispense.place(lines, [100.0, 200.0, 50.0, 0.0], 1, off) == [(111.0, 202.0, 101.0, 222.0)]
    # pos 2: the pattern is turned 180 deg first; so is pos 4 (pos 2 of the second tray), not 3
    assert dispense.place(lines, [100.0, 200.0, 50.0, 0.0], 2, off) == [(91.0, 202.0, 101.0, 182.0)]
    assert dispense.place(lines, [100.0, 200.0, 50.0, 0.0], 4, off) == [(91.0, 202.0, 101.0, 182.0)]
    assert dispense.place(lines, [100.0, 200.0, 50.0, 0.0], 3, off) == [(111.0, 202.0, 101.0, 222.0)]
    # +90 deg: (10, 0) -> (0, 10)
    (x1, y1, x2, y2), = dispense.place(lines, [0.0, 0.0, 0.0, math.radians(90)], 1, (0, 0, 0))
    assert abs(x1) < 1e-12 and abs(y1 - 10) < 1e-12 and abs(x2 + 20) < 1e-12 and abs(y2) < 1e-12


def test_place_keeps_line_lengths():
    lines = dispense.read_lines("Module LD Full")
    placed = dispense.place(lines, [450.0, 820.0, 75.0, math.radians(0.7)], 2)
    for (a, b, c, d), (p, q, r, s) in zip(lines, placed):
        assert abs(math.hypot(c - a, d - b) - math.hypot(r - p, s - q)) < 1e-9


def test_unknown_segment_type_refused(tmp_path, monkeypatch):
    d = tmp_path / "Arcs"
    (d / "Timing").mkdir(parents=True)
    (d / "Coordinates.txt").write_text("1\t1\t0\t0\t1\t2\t3\t4\n")
    monkeypatch.setattr(dispense, "PATTERN_DIR", str(tmp_path))
    with pytest.raises(dispense.DispenseError, match="not supported"):
        dispense.read_lines("Arcs")


# ---- part 2: glue height, plan, run (simulated gantry)
from pygantry.gantry import Gantry
from pygantry.safety import SafetyError

# tray 3 as measured on the gantry 2026-11-11, centers from TTU's Calculate_Centers (Z = TF Z +
# syringe row Z for all three)
TRAY3 = {"tray": "3", "time": "2026-11-11T23:39:47", "dry_run": False, "simulated": False,
         "centers": {"pos1": [570.5774631037178, 808.7791817349221, 75.71965071189497, -0.0001160130260704495],
                     "pos2": [519.8712387631247, 999.2659032514662, 75.71965071189497, 3.933841664807125e-06],
                     "syringe": [594.9428997753633, 1101.3901675468014, 75.71965071189497, 0]},
         "pedestal_heights": [-20.137, -20.167]}


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def monotonic(self):
        return self.t

    def time(self):                     # the glue timer's wall clock (same fake time)
        return self.t

    def sleep(self, s):
        self.t += s


def test_glue_height_chain():
    p = dispense.plan(TRAY3, 1, 0.3, silicon=0)
    # 75.7197 (TF + syringe row) + 20.137 (pedestal row -20.137) - 0.3 (thickness) - 10.103 (tip)
    assert abs(p["tip_z"] - (75.71965071189497 + 20.137 - 0.3 - 10.103)) < 1e-9
    # module: the glue goes on the silicon (operator 2026-11-24): its thickness raises the tip too,
    # default 300 um, and the 80 um tape under it (2026-12-06); a protomodule's glue is on the bare
    # base plate: neither
    assert dispense.plan(TRAY3, 1, 0.3)["tip_z"] == pytest.approx(p["tip_z"] - 0.380)
    assert dispense.plan(TRAY3, 1, 0.3, silicon="")["silicon_um"] == 300
    assert dispense.plan(TRAY3, 1, 0.3, silicon=200)["tip_z"] == pytest.approx(p["tip_z"] - 0.280)
    assert dispense.plan(TRAY3, 1, 0.3, silicon="120")["stack_mm"] == pytest.approx(0.50)
    assert dispense.plan(TRAY3, 1, 0.3, silicon=0)["tape_um"] == 0          # no silicon (a test): no tape
    assert "+ silicon 200 um + tape 80 um = 0.580 mm" in dispense.describe(dispense.plan(TRAY3, 1, 0.3, silicon=200))
    proto = dispense.plan(TRAY3, 1, 0.3, pattern="Protomodule LD Full", silicon=300)
    assert proto["silicon_um"] is None and proto["tape_um"] == 0 and proto["stack_mm"] == pytest.approx(0.3)
    # Secure syringe's height: the pedestal's, whatever the parts (2026-12-06, operator: the syringe is
    # always set against the pedestal; the glue height takes the parts off)
    assert dispense.plan(TRAY3, 1, 0.3, silicon=300)["syringe"] == proto["syringe"] == \
        dispense.plan(TRAY3, 1, 1.6, silicon=0)["syringe"]
    for bad in ("abc", -50, 5000):
        with pytest.raises(dispense.DispenseError, match="silicon"):
            dispense.plan(TRAY3, 1, 0.3, silicon=bad)
    p = dispense.plan(TRAY3, 1, 0.3, silicon=0)
    assert 80 < p["glue_z"] < 90                             # operator: ~8X while dispensing
    assert dispense.plan(TRAY3, 2, 0.3, silicon=0)["tip_z"] - p["tip_z"] == pytest.approx(0.030)   # pedestal 2: -20.167
    assert abs(p["glue_z"] - (p["tip_z"] - 0.35)) < 1e-9
    assert abs(p["wait_z"] - (p["glue_z"] - 30.0)) < 1e-9          # LabVIEW: 30 above the glue height
    # the corrections of tray 3 (Corrections_Module_LD_Full.txt) are applied to the center
    assert abs(p["center"][0] - (570.5774631037178 - 0.015)) < 1e-9
    # ... and shown (operator 2026-12-05): the row of this position, X Y and Theta (deg)
    corr = dispense.read_corrections(3, "Module LD Full")[1]
    assert p["corrections"] == list(corr) and p["corrections_file"] == "Corrections_Module_LD_Full.txt"
    assert ("tray corrections X %+.3f  Y %+.3f  U %+.4f deg (tray 3 Corrections_Module_LD_Full.txt, row 1)"
            % (corr[0], corr[1], corr[3])) in dispense.describe(p)
    assert "tray corrections: not applied" in dispense.describe(dispense.plan(TRAY3, 1, 0.3, corrections=False))
    # clearance only raises the tip (Z+ is down at TTU)
    assert abs(dispense.plan(TRAY3, 1, 0.3, clearance_mm=3, silicon=0)["glue_z"] - (p["glue_z"] - 3)) < 1e-9
    with pytest.raises(dispense.DispenseError):
        dispense.plan(TRAY3, 1, 0.3, clearance_mm=-1)
    with pytest.raises(dispense.DispenseError):
        dispense.plan(TRAY3, 3, 0.3)                       # 3/4 are 1/2 of the second tray
    with pytest.raises(dispense.DispenseError):
        dispense.plan(dict(TRAY3, simulated=True), 1, 0.3)


def test_timing_offsets_from_labview_delays():
    p = dispense.plan(TRAY3, 1, 0.3)
    # ON = TtGD - 450, OFF = TtD - 450 (operator 2026-11-14; was - 740, which gave 0 for line 1)
    assert p["lines"][0]["t_on_ms"] == 2246.0 - 450                  # the time to go down is not rescaled
    assert p["lines"][0]["t_off_ms"] == p["timing_pairs"][0][1]       # module: no early stop (at 20 mm/s)
    long_line = max(p["lines"], key=lambda l: l["t_off_ms"])
    assert long_line["t_off_ms"] > 0


def _sim(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    return g


def test_run_with_glue_toggles_on_and_off_each_line(cfg, monkeypatch):
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim(cfg)
    p = dispense.plan(TRAY3, 2, 0.3)
    dispense.run(g, p)
    di = [c for c in g.dispenser.t.commands if c.startswith("DI")]
    assert len(di) == 2 * 26 and not g.dispensing and not g.dispenser.t.dispensing
    # the module pressure is set first, as LabVIEW sends it: 19.5 -> PS 0195
    assert g.dispenser.t.commands[0] == "PS  0195" and g.dispenser.t.pressure_raw == 195
    moves = [e for e in g.motion.history if e[0] == "move_abs"]
    zs = [m[1]["Z"] for m in moves if set(m[1]) == {"Z"}]
    assert max(zs) == pytest.approx(p["glue_z"]) and zs.count(p["glue_z"]) == 26
    assert g.positions()["z"] == 0.0                         # back at the travel height


@pytest.mark.parametrize("abort", [True, False])
def test_failure_while_glue_is_on_turns_it_off(cfg, monkeypatch, abort):
    """A fault while a line is drawn with the glue on: the glue goes off (also after ABORT)."""
    g = _sim(cfg)
    real = g._move_now
    n = {"line": 0}

    def move(targets, speed=None, wait=True, **k):
        if set(targets) == {"x", "y"} and speed == MODULE_GLUE_SPEED:     # a glue line
            n["line"] += 1
            if n["line"] == 3:                               # line 3: the glue was just turned on
                assert g.dispensing
                if abort:
                    g.abort()                                # the GUI's ABORT
                raise RuntimeError("motion fault")
        return real(targets, speed=speed, wait=wait, **k)

    monkeypatch.setattr(g, "_move_now", move)
    p = dispense.plan(TRAY3, 1, 0.3)
    # real time, short waits: glue on at once, off 50 ms into lines 1-2; line 3 fails at its start
    p["lines"] = [dict(l, t_on_ms=0.0, t_off_ms=50.0) for l in p["lines"][:4]]
    with pytest.raises(RuntimeError):
        dispense.run(g, p)
    assert not g.dispensing and not g.dispenser.t.dispensing


def test_glue_timer_from_syringe_secured_to_last_line(cfg, monkeypatch):
    """Operator 2026-12-03: the time from the syringe secured to the last dispense line done
    (the glue on the last baseplate/silicon), said per position and at the end."""
    clock = FakeClock()
    monkeypatch.setattr(dispense, "time", clock)
    g = _sim(cfg)
    said = []
    plans = [dispense.plan(TRAY3, 1, 0.3), dispense.plan(TRAY3, 2, 0.3)]
    assert dispense.glue_clock_text(g) == ""
    dispense.run_many(g, plans, say=said.append, remove=False)
    c = g.glue_clock
    assert c["done"] is not None and c["stopped"] is None and c["done"] > c["secured"]
    lap = [m for m in said if "glue timer:" in m and "after the syringe" in m]
    end = [m for m in said if "to the last dispense line done" in m]
    assert len(lap) == 1 and "tray 3 pos 1" in lap[0], said            # the last one is the end
    assert len(end) == 1 and said.index(end[0]) > said.index(lap[0])
    secs = int(round(c["done"] - c["secured"]))
    assert "%d:%02d" % divmod(secs, 60) in end[0] and "(%d s)" % secs in end[0]
    text = dispense.glue_clock_text(g)
    assert "dispense done" in text and "%d:%02d" % divmod(secs, 60) in text
    clock.t += 300                                           # frozen once done
    assert dispense.glue_clock_text(g) == text
    # one plan, Secure syringe in run(): no lap, the end only
    del said[:]
    dispense.run(g, plans[0], say=said.append, remove=False)
    assert [m for m in said if "glue timer" in m] == [m for m in said if "last dispense line done" in m]
    assert len([m for m in said if "glue timer" in m]) == 1
    # no dry run (operator 2026-12-03): every run secures the syringe and dispenses
    with pytest.raises(TypeError):
        dispense.run_many(g, plans, glue=False)


def test_glue_positions_todo_busy_done_stopped(cfg, monkeypatch):
    """Operator 2026-12-03: each position's glue for the GUI's colours: to do, being dispensed,
    done; the one being dispensed when the run stops: stopped, the rest still to do."""
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim(cfg)
    plans = [dispense.plan(TRAY3, 1, 0.3, slot=1), dispense.plan(TRAY3, 2, 0.3, slot=1)]
    seen = []
    real = dispense.run
    monkeypatch.setattr(dispense, "run", lambda g, p, **k: seen.append(dict(g.glue_positions)) or real(g, p, **k))
    dispense.run_many(g, plans, remove=False)
    assert seen == [{(1, 1): "busy", (1, 2): "todo"}, {(1, 1): "done", (1, 2): "busy"}]
    assert g.glue_positions == {(1, 1): "done", (1, 2): "done"}
    calls = {"n": 0}

    def stop():
        calls["n"] += 1
        return calls["n"] == 4                     # during the first position's lines

    with pytest.raises(dispense.DispenseError):
        dispense.run_many(g, plans, stop=stop, remove=False)
    assert g.glue_positions == {(1, 1): "stopped", (1, 2): "todo"}


def test_glue_timer_running_then_stopped(cfg, monkeypatch):
    """The glue timer runs; a stop between lines (before line 4) ends the run with the glue off,
    and the timer shows it stopped."""
    clock = FakeClock()
    monkeypatch.setattr(dispense, "time", clock)
    g = _sim(cfg)
    dispense.glue_clock_start(g)
    clock.t += 75
    assert "1:15" in dispense.glue_clock_text(g) and "running" in dispense.glue_clock_text(g)
    calls = {"n": 0}

    def stop():
        calls["n"] += 1
        return calls["n"] == 4

    with pytest.raises(dispense.DispenseError, match="before line 4"):
        dispense.run(g, dispense.plan(TRAY3, 1, 0.3), stop=stop)
    assert not g.dispenser.t.dispensing
    assert g.glue_clock["stopped"] is not None and g.glue_clock["done"] is None
    assert "(stopped)" in dispense.glue_clock_text(g)


def test_abort_stops_the_glue_unarmed(cfg):
    g = _sim(cfg)
    g.toggle_dispense()
    assert g.dispensing and g.dispenser.t.dispensing
    g.abort()                                                # disarms, and still stops the glue
    assert not g.dispensing and not g.dispenser.t.dispensing
    with pytest.raises(SafetyError):
        g.toggle_dispense()                                  # starting glue needs Arm


def test_new_record_needs_compute_again(cfg):
    from pygantry import tray
    g = _sim(cfg)
    g.dry_run = True
    s = tray.TraySession(3)
    s.result = dict(TRAY3)
    s.record(g, "TF")
    assert s.result is None


def test_gui_dispense_tab(cfg, monkeypatch, tk_root):
    """Dispense tab on the simulator: Secure syringe, then Dispense with glue (confirmations
    answered yes), from the saved tray 3 measurement."""
    import time as _t
    import tkinter as tk
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append(title) or True)
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim(cfg)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        def wait_idle(timeout=30):
            end = _t.time() + timeout
            while (app.busy or not app.jobs.empty()) and _t.time() < end:
                root.update()
                _t.sleep(0.02)

        tg = app.tg_disp                                   # slot 1 position 2 on tray 3 (operator 2026-11-24)
        tg["use"][(1, 1)].set(False); tg["use"][(1, 2)].set(True)
        tg["tray"][1].set("3"); tg["thick"][(1, 2)].insert(0, "0.3")
        app.disp_measure.set(False)                        # this session's measurement
        # no type chosen (no default): refused
        app.dispense_show()
        assert "choose the assembly type" in app.disp_info.cget("text")
        app.disp_type.set("Module LD Full")
        # no TF/BF measurement of tray 3 in this session yet: refused, nothing moves
        app.dispense_show()
        assert "not measured yet" in app.disp_info.cget("text")
        n0 = len(g.motion.history)
        app.dispense_run(); wait_idle()
        assert not [e for e in g.motion.history[n0:] if e[0] == "move_abs"] and asked == []
        assert not hasattr(app, "secure_syringe")          # no separate button: part of the GLUE run
        # measured (Finish & save done on the Assembly tray tab)
        app.tray.set("3")
        s = app._tray_session()
        s.result = dict(TRAY3)
        app.dispense_show()
        assert "glue Z" in app.disp_info.cget("text")
        # Secure syringe cancelled: stops at the syringe spot, nothing dispensed
        answers = {"Secure syringe": False}
        monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k:
                            asked.append(title) or answers.get(title, True))
        app.dispense_run(); wait_idle()
        app._drain_messages()
        assert "syringe not secured" in app.msg.get("1.0", "end")
        assert not [c for c in g.dispenser.t.commands if c.startswith("DI")]
        x, y, z = dispense.plan(TRAY3, 2, 0.3)["syringe"]
        assert (g.positions()["x"], g.positions()["y"], g.positions()["z"]) == pytest.approx((x, y, z))
        # secured: the run goes on with the glue
        del asked[:]
        answers.clear()
        app.dispense_run(); wait_idle()
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "dispense slot 1 pos 2 GLUE: done" in log, log
        assert len([c for c in g.dispenser.t.commands if c.startswith("DI")]) == 52
        assert asked[:3] == ["Secure syringe: tray 3 syringe spot", "Secure syringe", "Dispense GLUE: Module LD Full, tray 3 pos 2"]
        # the end: over the syringe spot for Remove syringe (operator 2026-11-24), at the travel
        # height: no lowering (operator 2026-12-04: the height matters for Secure syringe only)
        # then the webcam's 3 pictures of the glue (operator 2026-12-06), at the travel height
        assert asked[-3:] == ["Remove syringe: tray 3 syringe spot", "Remove syringe", "Webcam pictures (3)"]
        assert "glue pictures slot 1 pos 2 (tray 3): 3 saved" in log, log
        assert any(e[0] == "move_abs" and e[1].get("X") == pytest.approx(x) and e[1].get("Y") == pytest.approx(y)
                   for e in g.motion.history)
        assert g.positions()["z"] == pytest.approx(cfg.travel_z)
        assert not any(e[0] == "move_abs" and e[1].get("Z") == pytest.approx(z + cfg.z_up_sign * 5.0)
                       for e in g.motion.history)
        # two positions in one run (operator 2026-11-24): measure the tray first, Secure syringe
        # once, the glue on both, Remove syringe once
        measured = []
        app._measure_tray_work = lambda s, save: measured.append(s.tray) or setattr(s, "result", dict(TRAY3))
        tg["use"][(1, 1)].set(True); tg["thick"][(1, 1)].insert(0, "0.3"); app.disp_measure.set(True)
        del asked[:]
        n_di = len([c for c in g.dispenser.t.commands if c.startswith("DI")])
        app.dispense_run(); wait_idle()
        app._drain_messages()
        log = app.msg.get("1.0", "end")
        assert "dispense slot 1 pos 1, slot 1 pos 2 GLUE: done" in log, log
        assert measured == ["3"]
        assert len([c for c in g.dispenser.t.commands if c.startswith("DI")]) - n_di == 2 * 52
        assert [a for a in asked if "syringe" in a.lower() or a.startswith("Dispense")] == [
            "Secure syringe: tray 3 syringe spot", "Secure syringe", "Dispense GLUE: Module LD Full, tray 3 pos 1",
            "Dispense GLUE: Module LD Full, tray 3 pos 2", "Remove syringe: tray 3 syringe spot", "Remove syringe"]
        # the glue timer (operator 2026-12-03): said at the end, shown on the Dispense tab (only: 2026-12-04)
        assert "to the last dispense line done" in log, log
        app._show_glue_clock()
        assert "dispense done" in app.disp_clock.cget("text")
        tg["use"][(1, 1)].set(False); app.disp_measure.set(False)
        assert "dispense_dry" not in app._buttons()          # no dry run (operator 2026-12-03)
        app.dispenser_check(); wait_idle()
        app._drain_messages()
        assert "dispenser check: done -> pressure 19.5" in app.msg.get("1.0", "end")
        assert g.dispenser.t.commands[0] == "PS  0195"
        g.dispenser = None                                   # refused when the dispenser is not connected
        app.dispense_run(); wait_idle()
        app._drain_messages()
        assert "dispenser is NOT CONNECTED" in app.msg.get("1.0", "end")
    finally:
        app.release_ui()
        root.destroy()


def test_glue_off_fires_during_a_blocking_line_move(cfg):
    """The A3200's coordinated XY move returns only when the line is done (seen live
    2026-11-12); the glue-off must still come TtD - 740 ms after the line starts, not after."""
    import time as _t
    g = _sim(cfg)
    events = []
    real_move = g.motion.move_abs

    def move_abs(targets, speed):
        if len(targets) > 1 and speed == MODULE_GLUE_SPEED:   # a glue line: blocks like the A3200
            events.append(("line start", _t.monotonic()))
            _t.sleep(0.8)
            real_move(targets, speed)
            events.append(("line end", _t.monotonic()))
        else:
            real_move(targets, speed)

    g.motion.move_abs = move_abs
    real_toggle = g.dispenser.toggle_dispense

    def toggle():
        events.append(("DI", _t.monotonic()))
        real_toggle()

    g.dispenser.toggle_dispense = toggle
    p = dispense.plan(TRAY3, 1, 0.3)
    p["lines"] = [dict(l, t_on_ms=0.0, t_off_ms=300.0) for l in p["lines"][:2]]
    dispense.run(g, p)
    names = [e[0] for e in events]
    assert names == ["DI", "line start", "DI", "line end"] * 2, names
    for k in (0, 4):
        start, off, end = events[k + 1][1], events[k + 2][1], events[k + 3][1]
        assert start < off < end and end - off > 0.2                  # off ~300 ms into an 800 ms line
    assert not g.dispensing


def test_first_move_and_speeds_as_labview(cfg, monkeypatch):
    """LabVIEW speeds: travel Z up 30 (Clear.vi 100, controller clamp 30), XY 300 (dispense Move
    Speed), U 25, Z down 15 (ClearXYZTheta Go); per line Z 14 down/up, glue 20 (LabVIEW 15; operator
    2026-12-09: 20 for the module too), between lines 300.
    The first move turns U like ClearXYZTheta Go: XY, then U to the pattern's angle (Straighten),
    then Z down to the waiting height; with the head at the top already, no Z up first."""
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim(cfg)
    g._move_now({"z": 70.0})                                 # start low, so the travel goes up first
    n0 = len(g.motion.history)
    p = dispense.plan(TRAY3, 1, 0.3)
    dispense.run(g, p, secure=False)                  # the moves to line 1 (no syringe spot first)
    moves = [(tuple(sorted(e[1])), e[2]) for e in g.motion.history[n0:] if e[0] == "move_abs"]
    assert moves[:4] == [(("Z",), 30.0), (("X", "Y"), 300.0), (("U",), 25.0), (("Z",), 15.0)]
    line = moves[4:8]
    assert line == [(("Z",), 14.0), (("X", "Y"), 20.0), (("Z",), 14.0), (("X", "Y"), 300.0)]
    assert moves[-1] == (("Z",), 30.0)                       # back up to the travel height
    # again from the top, the head turned away (U 90): XY, then U (Straighten), then Z down
    g._move_now({"u": 90.0})
    n0 = len(g.motion.history)
    dispense.run(g, p, secure=False)
    moves = [e for e in g.motion.history[n0:] if e[0] == "move_abs"]
    assert set(moves[0][1]) == {"X", "Y"} and moves[1][1] == {"U": pytest.approx(math.degrees(p["center"][3]))}
    assert moves[1][2] == 25.0 and moves[2][1] == {"Z": pytest.approx(p["wait_z"])} and moves[2][2] == 15.0


def test_dispenser_check_is_read_only(cfg):
    g = Gantry.simulated(cfg, dry_run=False)                 # not armed: a check needs no Arm
    g.dispenser.t.pressure_raw = 185
    r = g.dispenser_check()
    assert r["ok"] and r["pressure"] == 18.5
    assert [c[:2] for c in g.dispenser.t.commands] == ["UD", "EJ"]   # queries only
    assert not g.dispenser.t.dispensing and g.dispenser.t.pressure_raw == 185
    g.dispenser = None
    with pytest.raises(SafetyError, match="not connected"):
        g.dispenser_check()


def test_gui_dispenser_page(cfg, monkeypatch, tk_root):
    """Dispenser page: Set pressure, Glue ON/OFF, Shot, Toggle; ON needs Arm, OFF does not."""
    import time as _t
    import tkinter as tk
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    monkeypatch.setattr(jogcam, "ask_move", lambda *a, **k: True)
    g = _sim(cfg)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        def wait_idle(timeout=30):
            end = _t.time() + timeout
            while (app.busy or not app.jobs.empty()) and _t.time() < end:
                root.update()
                _t.sleep(0.02)

        def log():
            app._drain_messages()
            return app.msg.get("1.0", "end")

        t = g.dispenser.t
        app._dsp_paint()
        assert "connected on COM3" in app.dsp_state.cget("text")
        app.dsp_set_pressure(); wait_idle()
        assert t.pressure_raw == 195 and "pressure 19.5 sent (PS 0195)" in log()
        app.dsp_glue(True); wait_idle()
        assert t.dispensing and g.dispensing
        app.dsp_glue(False)
        assert not t.dispensing and not g.dispensing
        app.dsp_shot.delete(0, "end"); app.dsp_shot.insert(0, "50")
        app.dsp_shot_run(); wait_idle()
        assert [c[:2] for c in t.commands[-2:]] == ["DI", "DI"] and not t.dispensing
        app.dsp_toggle(); wait_idle()
        assert t.dispensing and not g.dispensing                 # raw DI: pygantry's state unchanged
        app.dsp_toggle(); wait_idle()
        assert not t.dispensing
        g.disarm()
        app.dsp_glue(True); wait_idle()
        assert "REFUSED" in log() and not t.dispensing
        g.dispenser = None
        app._dsp_paint()
        assert "NOT CONNECTED" in app.dsp_state.cget("text")
    finally:
        app.release_ui()
        root.destroy()


def test_line_starts_when_z_has_arrived(cfg, monkeypatch):
    """Glue on (TtGD - 450) is timed from the Z-down start, but the XY line starts only after Z
    has arrived (Go.vi starts it at glue-on; tried 2026-11-14, the bead start looked wrong, so
    pygantry waits for Z until the experts check)."""
    monkeypatch.setattr(dispense, "time", FakeClock())
    g = _sim(cfg)
    events = []
    real_wait, real_toggle, real_move = g.wait_done, g.toggle_dispense, g._move_now

    def wait_done(axes=("x", "y", "z"), timeout_s=120.0):
        events.append(("wait", tuple(axes)))
        return real_wait(axes, timeout_s)

    def toggle():
        events.append(("DI",))
        return real_toggle()

    def move(targets, speed=None, wait=True, **k):
        events.append(("move", tuple(sorted(targets)), wait))
        return real_move(targets, speed=speed, wait=wait, **k)

    monkeypatch.setattr(g, "wait_done", wait_done)
    monkeypatch.setattr(g, "toggle_dispense", toggle)
    monkeypatch.setattr(g, "_move_now", move)
    p = dispense.plan(TRAY3, 1, 0.3)
    p["lines"] = p["lines"][:1]
    dispense.run(g, p)
    i_down = next(i for i, e in enumerate(events) if e[0] == "move" and e[1] == ("z",) and e[2] is False)
    i_line = events.index(("move", ("x", "y"), False))
    i_zwait = events.index(("wait", ("z",)))
    i_on = events.index(("DI",))                    # the glue-on timer runs in its own thread
    assert i_down < i_zwait < i_line and i_on < i_line             # Z there and glue on, then the line
    assert sum(c.startswith("DI") for c in g.dispenser.t.commands) == 2 and not g.dispensing


def test_run_measures_when_the_tip_really_moves(cfg):
    """measure=True (the default): the position is sampled during each descent and line; the
    table says when Z / XY really moved and arrived, against glue ON / OFF. Simulated real-time
    motion at 10x speed."""
    import csv
    g = _sim(cfg)
    g.motion.realtime, g.motion.speed_scale = True, 10.0
    p = dispense.plan(TRAY3, 1, 1.6, pattern="Protomodule LD Full")
    said = []
    dispense.run(g, p, say=said.append)
    path = [t for t in said if "table" in t][0].split("table ")[1]
    rows = list(csv.DictReader(open(path)))
    assert len(rows) == 12
    for r, line in zip(rows, p["lines"]):
        length = math.hypot(line["end"][0] - line["start"][0], line["end"][1] - line["start"][1])
        assert float(r["xy_arrives_ms"]) == pytest.approx(1000 * length / (20 * 10), abs=150)   # a busy PC: margin
        assert float(r["z_arrives_ms"]) == pytest.approx(1000 * 30 / (14 * 10), abs=150)
        # glue OFF is the timer's real firing time (a few ms late on a busy PC)
        assert float(r["xy_moves_ms"]) < 150 and float(r["off_ms"]) == pytest.approx(line["t_off_ms"], abs=20)
        assert float(r["sample_ms"]) < 80
    assert any("glue OFF before the line's real end" in t for t in said)
