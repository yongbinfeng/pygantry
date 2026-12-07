"""Pick and place on the simulator: moves take time, the compression sensor trips when Z passes
the height of what is under the tool, vacuum sensors follow their valves."""
import math

import pytest

from pygantry import pickplace as pp
from pygantry.gantry import Gantry
from pygantry.safety import SafetyError

# tray 3 as measured 2026-11-11, centers from TTU's Calculate_Centers (Z = TF Z + syringe row)
TRAY3 = {"tray": "3", "time": "2026-11-11T23:39:47", "dry_run": False, "simulated": False,
         "centers": {"pos1": [570.5774631037178, 808.7791817349221, 75.71965071189497, -0.0001160130260704495],
                     "pos2": [519.8712387631247, 999.2659032514662, 75.71965071189497, 3.933841664807125e-06],
                     "syringe": [594.9428997753633, 1101.3901675468014, 75.71965071189497, 0]},
         "pedestal_heights": [-20.137, -20.167]}
HB = {"kind": "LD Full hexaboard", "component_tray": "1", "slot": "pos 1", "dry_run": False,
      "center": [245.937, 804.221, 64.2, math.radians(-0.347)]}
SI = dict(HB, kind="LD Full sensor")         # a silicon at the same place


SCALE = 4.0
# how far past the contact a stop may land: up to ~60 ms of polling/scheduling delay (busy PC)
TOL_LOWER = 2.0 * SCALE * 0.06           # lowering at 2 mm/s (on the gantry: 0.12 mm)
TOL_APPROACH = 15.0 * SCALE * 0.06       # approach at 15 mm/s


PUT_Z = 95.0 - 10.266                     # PUT fixture row Z + measured offset (2026-11-14)
PART_Z = 64.2 - 8.704                     # HB's fiducial focus Z + measured offset


@pytest.fixture()
def fast(monkeypatch):
    for k, v in (("wait_after_vacuum_ms", 0.0), ("delay_after_placing_ms", 0.0), ("poll_s", 0.001)):
        monkeypatch.setitem(pp.SETTINGS, k, v)


class World:
    """The simulator's physics: what is under the tool, and vacuum sensors that follow valves."""

    def __init__(self, g):
        self.g = g
        self.contact_z = None              # Z (TTU, down +) at which the tool gets pressed
        self.stuck = set()                 # sensors that never follow their valve (a leak)
        cfg = g.cfg
        pairs = [pp.TOOL["primary"], pp.TOOL["secondary"]]
        for region in (1, 2):
            pairs += [pp.region_lines(cfg, region, p) for p in (1, 2, 3, 4)]
        pairs += [pp.tray_lines(t, s) for t in ("assembly", "component") for s in (1, 2)]
        self.sensor_of_valve = {s: v for v, s in pairs}
        g.io.sensor_fn = self.read

    def read(self, name, stored):
        g = self.g
        if name == g.cfg.compression_sensor:
            z = g.motion.positions()["Z"]
            pressed = self.contact_z is not None and z >= self.contact_z - 1e-9
            return g.cfg.compression_pressed_state if pressed else (not g.cfg.compression_pressed_state)
        v = self.sensor_of_valve.get(name)
        if v is not None and name not in self.stuck:
            return g.io.valve_state[v]
        return stored


def _sim(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    g.motion.realtime = True
    g.motion.speed_scale = SCALE           # faster than real; lowering 2 x SCALE mm/s
    return g, World(g)


def test_targets_from_labview_files():
    assert pp.tool_offset() == (29.984, 117.424, -55.0)          # LabVIEW's, only X/Y used
    assert pp.put_target(1) == pytest.approx([270.071 + 29.984, 77.581 + 117.424, PUT_Z, 0.0])
    assert pp.component_target(HB)[2] == pytest.approx(PART_Z)
    t = pp.place_target(TRAY3, 1, 0.0)
    assert t[2] == pytest.approx(75.71965071189497 + 20.137 - 43.079)
    assert t[0] == pytest.approx(570.5774631037178 - 0.015 + 29.984)   # tray 3 correction dX -0.015


def test_full_sequence(cfg, fast):
    g, w = _sim(cfg)
    comp_valve, _ = pp.region_lines(cfg, 2, 1)
    g.valve(comp_valve, True)                                     # the hexaboard is held on its tray
    # 1. PUT: contact 0.3 mm below the expected height
    w.contact_z = PUT_Z + 0.3
    zc = pp.pick_up_put(g, 1)
    assert zc == pytest.approx(PUT_Z + 0.3, abs=TOL_LOWER)
    assert g.io.valve_state["Tool Primary Valve"] and g.positions()["z"] == 0.0
    # 2. hexaboard: expected at 64.2 - 55 = 9.2; up again, the part on the head, the operator checks
    #    the o-ring (operator 2026-12-05: as for a silicon; no separate Remove Paper)
    w.contact_z = PART_Z + 0.2
    asked = []
    zc = pp.pick_up_component(g, HB, 1, ask=lambda t, x: asked.append((t, x)) or True)
    assert zc == pytest.approx(PART_Z + 0.2, abs=TOL_LOWER) and [t for t, _ in asked] == ["Check o-ring"]
    assert "o-ring is placed correctly" in asked[0][1]
    assert "the hexaboard is held" in asked[0][1] and "paper" not in asked[0][1]
    assert g.io.valve_state["Tool Secondary Valve"] and not g.io.valve_state[comp_valve]
    assert g.positions()["z"] == 0.0
    assert g.positions()["u"] == pytest.approx(-0.347)            # turned to the part's angle
    # 3. place on tray 3 pos 2 in table slot 1 (o-ring line 2)
    t = pp.place_target(TRAY3, 2, 0.0)
    w.contact_z = t[2] + 0.4                                      # LabVIEW: contact just below the approach
    zc = pp.put_down(g, TRAY3, 2, 1, 0.0)
    assert zc == pytest.approx(t[2] + 0.4, abs=TOL_LOWER)
    ring, _ = pp.region_lines(cfg, 1, 2)
    assert g.io.valve_state[ring]                                 # the tray holds the PUT
    assert not g.io.valve_state["Tool Primary Valve"] and not g.io.valve_state["Tool Secondary Valve"]
    assert g.positions()["z"] == 0.0 and g.positions()["u"] == 0.0


def test_no_contact_stops_and_keeps_holding(cfg, fast, monkeypatch):
    """No contact on the part pick-up: it stops after max_lower_mm of lowering (5 mm here, to keep
    the test short; 50 mm past the Z limit: test_lowering_capped_at_the_z_limit), the PUT still held."""
    g, w = _sim(cfg)
    w.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g, 1)                                          # (with the default lowering limit)
    monkeypatch.setitem(pp.SETTINGS, "max_lower_mm", 5.0)
    w.contact_z = None                                            # nothing there
    with pytest.raises(pp.PickPlaceError, match="no contact"):
        pp.pick_up_component(g, HB, 1)
    assert g.io.valve_state["Tool Primary Valve"]                 # the PUT is still held
    z_end = min(PART_Z - pp.SETTINGS["approach_clearance_mm"] + pp.SETTINGS["max_lower_mm"], cfg.axes["z"].high)
    assert z_end < cfg.axes["z"].high
    assert g.positions()["z"] == pytest.approx(z_end, abs=0.01)  # lowered max_lower_mm, no further


def test_touch_during_approach_stops(cfg, fast):
    g, w = _sim(cfg)
    w.contact_z = 20.0                                            # something far above the expected height
    with pytest.raises(pp.PickPlaceError, match="during the approach"):
        pp.pick_up_put(g, 1)
    assert 20.0 <= g.positions()["z"] < 20.0 + TOL_APPROACH          # stopped right there
    assert not g.io.valve_state["Tool Primary Valve"]


def test_head_vacuum_keeps_checking_until_sealed(cfg, fast, monkeypatch):
    """Operator 2026-12-04 ("change the sensor check time to inf"): Tool Secondary on silicon
    101276 and Tool Primary on a module's PUT 1 read ON just after the 15 s limit had stopped the
    run. The head's vacuum is checked until it seals, the operator told every vacuum_timeout_s,
    then the pick-up carries on; ABORT stops the wait with the head down and nothing released.
    2026-12-06: the head never sealed on PUT 1 while two hexaboards leaked on their tray lines (one
    vacuum supply for every line). The not-sealed message names the lines that are ON but not
    sealed, first (the status line shows its first 240 characters); a sealed line, and the line
    being waited on, are not named (the PUT 1 pass that never seals)."""
    import threading
    monkeypatch.setitem(pp.SETTINGS, "vacuum_timeout_s", 0.2)
    for which in ("primary", "secondary"):
        valve, sensor = pp.TOOL[which]
        for late in (True, False):
            g, w = _sim(cfg)
            g.valve(pp.region_lines(cfg, 2, 1)[0], True)       # the part is held on its tray
            w.contact_z = PUT_Z + 0.3
            if which == "secondary":
                pp.pick_up_put(g, 1)
                w.contact_z = PART_Z + 0.2
            w.stuck.add(sensor)
            leak = which == "primary" and not late
            if leak:                                   # two more lines ON that leak (line 1 is sealed)
                for n in (3, 4):
                    g.valve(pp.region_lines(cfg, 2, n)[0], True)
                    w.stuck.add(pp.region_lines(cfg, 2, n)[1])
                assert pp.leaking_lines(g) == ["component tray 2 pos 1 (line 3)", "component tray 2 pos 2 (line 4)"]
            said = []
            then = (lambda: w.stuck.discard(sensor)) if late else g.abort
            real = g.valve
            monkeypatch.setattr(g, "valve", lambda n, on: (threading.Timer(0.7, then).start()
                                                           if n == valve and on else None) or real(n, on))
            if which == "primary":
                run = lambda: pp.pick_up_put(g, 1, say=said.append)
            else:
                run = lambda: pp.pick_up_component(g, HB, 1, say=said.append, ask=lambda t, x: True)
            if late:                                   # it seals after 0.7 s: the pick-up goes on
                run()
                assert any("not sealed after" in x and "still checking" in x for x in said), said
                assert any("sealed after" in x and "carrying on" in x for x in said), said
                assert g.io.valve_state[valve] and g.positions()["z"] == 0.0
            else:                                      # never: ABORT after 0.7 s stops it, nothing released
                with pytest.raises(pp.PickPlaceError, match="ABORT while waiting for its seal"):
                    run()
                assert g.io.valve_state[valve] and g.io.valve_state["Tool Primary Valve"]
                assert g.positions()["z"] == pytest.approx(w.contact_z, abs=TOL_LOWER)   # still down
                if leak:                               # the leaking lines named first, not line 1 nor the head
                    msg = [x for x in said if "not sealed after" in x]
                    assert msg and ("ON but not sealed: component tray 2 pos 1 (line 3), component tray 2 pos 2 "
                                    "(line 4)") in msg[0]
                    assert "(line 1)" not in msg[0] and "Tool Primary (" not in msg[0]
                    assert msg[0].index("weakens the vacuum") < 240 and "still checking" in msg[0], msg[0]


def test_vacuum_lines_cover_every_line(cfg):
    """The leak list knows every line with a sensor: the head (2), the hold-downs (4), the
    component lines and the o-ring lines (4 each), with the operator's tray/position names."""
    lines = pp.vacuum_lines(cfg)
    assert len(lines) == 14 and len({v for v, s, l in lines}) == 14
    labels = [l for v, s, l in lines]
    assert "component tray 1 pos 2 (line 2)" in labels and "o-ring slot 2 pos 1 (line 3)" in labels
    assert "component tray hold-down slot 2" in labels


def test_place_keeps_checking_the_o_ring_until_sealed(cfg, fast, monkeypatch):
    """Operator 2026-12-04 (tray 3 pos 1 sealed only after the 15 s timeout had stopped the run):
    the o-ring after a place is checked until it seals, the operator told every vacuum_timeout_s,
    and then the place carries on; ABORT stops the wait with nothing released."""
    import threading
    monkeypatch.setitem(pp.SETTINGS, "vacuum_timeout_s", 0.2)
    ring, ring_sensor = pp.region_lines(cfg, 1, 1)
    for late in (True, False):
        g, w = _sim(cfg)
        g.valve(pp.region_lines(cfg, 2, 1)[0], True)       # the part is held on its tray
        w.contact_z = PUT_Z + 0.3
        pp.pick_up_put(g, 1)
        w.contact_z = PART_Z + 0.2
        pp.pick_up_component(g, HB, 1, ask=lambda t, x: True)
        t = pp.place_target(TRAY3, 1, 0.0)
        w.contact_z = t[2] + 0.4
        w.stuck.add(ring_sensor)
        said = []
        then = (lambda: w.stuck.discard(ring_sensor)) if late else g.abort
        real = g.valve
        monkeypatch.setattr(g, "valve", lambda n, on: (threading.Timer(0.7, then).start() if n == ring and on else None)
                            or real(n, on))           # from the o-ring valve ON
        if late:                                   # it seals after 0.7 s: the place goes on
            pp.put_down(g, TRAY3, 1, 1, 0.0, say=said.append)
            assert any("not sealed after" in x and "still checking" in x for x in said), said
            assert any("sealed after" in x and "carrying on" in x for x in said), said
            assert g.io.valve_state[ring] and not g.io.valve_state["Tool Primary Valve"]
            assert not g.io.valve_state["Tool Secondary Valve"] and g.positions()["z"] == 0.0
        else:                                      # never: ABORT after 0.7 s stops it, nothing released
            with pytest.raises(pp.PickPlaceError, match="ABORT while waiting for its seal"):
                pp.put_down(g, TRAY3, 1, 1, 0.0, say=said.append)
            assert g.io.valve_state["Tool Primary Valve"] and g.io.valve_state["Tool Secondary Valve"]
            assert g.positions()["z"] == pytest.approx(t[2] + 0.4, abs=TOL_LOWER)


def test_order_is_enforced(cfg, fast):
    g, w = _sim(cfg)
    with pytest.raises(pp.PickPlaceError, match="pick up the PUT first"):
        pp.pick_up_component(g, HB, 1)
    with pytest.raises(pp.PickPlaceError, match="pick up the component first"):
        pp.put_down(g, TRAY3, 1, 1, 0.0)
    with pytest.raises(pp.PickPlaceError, match="measure the component"):
        pp.component_target(None)


def test_dry_run_plans_everything(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    pp.pick_up_put(g, 2)
    pp.pick_up_component(g, HB, 1)
    pp.put_down(g, TRAY3, 1, 2, 0.0)
    kinds = [a[0] for a in g.plan]
    # + the component vacuum ON + the slot's two tray hold-downs at each of the 3 steps (a dry run
    # plans them again each time; live, already held and sealed = skipped); a hexaboard's component
    # line ON and OFF without its sensor (operator 2026-12-04): 2 waits fewer than a silicon's
    assert kinds.count("valve") == 7 + 6 and kinds.count("wait_sensor") == 7 + 6 - 2
    g2 = Gantry.simulated(cfg, dry_run=True)
    pp.pick_up_put(g2, 2)
    pp.pick_up_component(g2, SI, 1)
    pp.put_down(g2, TRAY3, 1, 2, 0.0)
    assert [a[0] for a in g2.plan].count("wait_sensor") == 7 + 6
    ring, _ = pp.region_lines(cfg, 1, 3)                         # table slot 2, pos 1 -> o-ring line 3
    assert ("valve", ring, True) in g.plan
    assert pp.tray_lines("assembly", 1) == ("Region Valves [0]", "Region Sensors [0]")
    assert pp.tray_lines("component", 2) == ("Region Valves [3]", "Region Sensors [3]")
    for tray in ("assembly", "component"):
        assert ("valve", pp.tray_lines(tray, 1)[0], True) in g.plan      # PUT row 2: table slot 1
        assert ("valve", pp.tray_lines(tray, 2)[0], True) in g.plan      # place in slot 2
        assert ("valve", pp.tray_lines(tray, 1)[0], False) not in g.plan


def test_gui_pick_and_place_tab(cfg, fast, monkeypatch, tk_root):
    """The Pick & place tab on the simulator: refuses until the part and tray are measured,
    then Run 1-2-3 (confirmations answered yes); a silicon whose center check is not done: Pick up
    part refuses, Run 1-2-3 checks it before the PUT pick-up."""
    import time as _t
    import tkinter as tk
    from pygantry import components, tray
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    asked = []
    monkeypatch.setattr(jogcam, "ask_move", lambda parent, title, text, *a, **k: asked.append(title) or True)
    g, w = _sim(cfg)
    comp_valve, _ = pp.region_lines(cfg, 2, 1)
    g.valve(comp_valve, True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        def wait_idle(timeout=60):
            end = _t.time() + timeout
            while (app.busy or not app.jobs.empty()) and _t.time() < end:
                root.update()
                _t.sleep(0.02)

        def log():
            app._drain_messages()
            return app.msg.get("1.0", "end")

        app.pp_tray.set("3"); app.pp_thick.insert(0, "0")
        app.pp_step("all"); wait_idle()
        assert "no part measured at position 1" in log()
        # measured: tray 3 (Assembly tray tab) and a hexaboard (Component tab)
        app.tray.set("3")
        app._tray_session().result = dict(TRAY3)
        cs = components.ComponentSession("1", "LD Full hexaboard", 0, cal=None)
        cs.result = dict(HB)
        app.comp_sessions[("LD Full hexaboard", "1", 0)] = cs
        app.pp_show()
        assert "part: X" in app.pp_info.cget("text") and "place: X" in app.pp_info.cget("text")

        def physics(name, stored):                   # contact height follows where the head is
            x = g.motion.positions()["X"]
            if x < 300.1 + 1 and x > 299:            # PUT fixture pos 1
                w.contact_z = PUT_Z + 0.3
            elif x < 280:                            # the hexaboard
                w.contact_z = PART_Z + 0.2
            else:                                    # assembly tray 3
                w.contact_z = pp.place_target(TRAY3, 1, 0.0)[2] + 0.4
            return World.read(w, name, stored)

        g.io.sensor_fn = physics
        app.pp_step("all"); wait_idle()
        text = log()
        assert "pick&place all: done -> PUT contact Z" in text, text
        assert "placed, contact Z" in text
        assert {"Pick up PUT 1", "Pick up component", "Place on tray 3 pos 1", "Check o-ring"} <= set(asked)
        ring, _ = pp.region_lines(cfg, 1, 1)
        assert g.io.valve_state[ring] and not g.io.valve_state["Tool Primary Valve"]
        # a silicon whose center check is not done: Pick up part refuses (the PUT would be on the head);
        # Run 1-2-3 checks it before the PUT pick-up (2026-12-04: the check ran with PUT 2 on the head and
        # drove it into silicon 101276). The run is stopped at that PUT pick-up (the full Run 1-2-3: above)
        seen = []
        monkeypatch.setattr(components, "check_center",
                            lambda g_, r, ask=None, say=None: seen.append(("check", pp.put_on_head(g_))) or True)

        def put_stopped(g_, row, **k):
            seen.append(("PUT", row))
            raise pp.PickPlaceError("test: stopped at the PUT pick-up")
        monkeypatch.setattr(pp, "pick_up_put", put_stopped)
        si = components.ComponentSession("1", "LD Full sensor", 0, cal=None)
        si.result = dict(HB, kind="LD Full sensor")
        app.comp_sessions[("LD Full sensor", "1", 0)] = si
        app._pp_refresh()
        app.pp_comp.set("LD Full sensor, tray 1 pos 1")
        app.pp_step("comp"); wait_idle()
        assert "cannot be done with a PUT on the head" in log() and seen == []
        app.pp_step("all"); wait_idle()
        assert seen == [("check", False), ("PUT", 1)], seen          # the check first, no PUT on the head
        assert "pick&place all FAILED: PickPlaceError: test: stopped at the PUT pick-up" in \
            log().split("cannot be done")[-1]
    finally:
        app.release_ui()
        root.destroy()


def test_approach_starts_10mm_above_and_a_much_thicker_stack_stops_it(cfg, fast):
    """The slow lowering starts 10 mm above the expected contact. A stack more than 10 mm
    thicker than expected is touched during the 15 mm/s approach: pygantry stops there with an
    error and releases nothing."""
    assert pp.SETTINGS["approach_clearance_mm"] == 10.0
    g, w = _sim(cfg)
    w.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g, 1)
    w.contact_z = PART_Z + 0.2
    pp.pick_up_component(g, HB, 1)
    t = pp.place_target(TRAY3, 1, 0.0)
    w.contact_z = t[2] - 12.0                                     # 12 mm higher than expected
    with pytest.raises(pp.PickPlaceError, match="during the approach"):
        pp.put_down(g, TRAY3, 1, 1, 0.0)
    assert g.io.valve_state["Tool Primary Valve"] and g.io.valve_state["Tool Secondary Valve"]


def test_feedback_that_settles_off_target(cfg, fast):
    """A real servo stops a few um from the target: the approach must still finish (the
    controller's MoveDone ends it, not an exact position match)."""
    g, w = _sim(cfg)
    g.motion.settle_error = 0.004
    w.contact_z = PUT_Z + 0.3
    zc = pp.pick_up_put(g, 1)
    assert zc == pytest.approx(PUT_Z + 0.3, abs=TOL_LOWER + 0.01)


def test_gui_pick_and_place_status_lights(cfg, tk_root):
    """The Pick & place tab shows the compression sensor (PRESSED / free) and whether the PUT
    and the part are held (Tool Primary / Secondary vacuum sensors)."""
    import tkinter as tk
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    g = Gantry.simulated(cfg, dry_run=False)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        def paint():
            app.io_state = (g.io.read_valves(), g.io.read_sensors())
            app._paint_vacuum()

        paint()                                                   # at rest
        lt, lb, _ = app.pp_lights["compression"]
        assert lb.cget("text") == "compression free" and lt.cget("fg") == jogcam.GRAY
        assert app.pp_lights["put"][0].cget("fg") == jogcam.GRAY
        g.io.sensor_state[cfg.compression_sensor] = cfg.compression_pressed_state
        g.io.sensor_state["Tool Primary Sensor"] = True
        paint()
        assert lb.cget("text") == "compression PRESSED" and lt.cget("fg") == jogcam.ORANGE
        assert app.pp_lights["put"][0].cget("fg") == jogcam.GREEN
        assert app.pp_lights["part"][0].cget("fg") == jogcam.GRAY
    finally:
        app.release_ui()
        root.destroy()


def test_slot_rules():
    """Operator 2026-11-13: one table slot and one position for the PUT, the component and the
    assembly tray. Trays 1, 3, 5... usually sit in slot 1, 2, 4, 6... in slot 2 (a warning)."""
    assert [pp.put_row(1, 1), pp.put_row(1, 2), pp.put_row(2, 1), pp.put_row(2, 2)] == [1, 2, 3, 4]
    assert [pp.line(1, 1), pp.line(1, 2), pp.line(2, 1), pp.line(2, 2)] == [1, 2, 3, 4]
    sel = pp.selection(2, 1, {"component_tray": "2", "slot": "pos 1"}, assembly_tray="4")
    assert (sel["put_row"], sel["comp_line"], sel["ring_line"], sel["warnings"]) == (3, 3, 3, [])
    with pytest.raises(pp.PickPlaceError, match="positions must match"):
        pp.selection(1, 1, {"component_tray": "1", "slot": "pos 2"})
    with pytest.raises(pp.PickPlaceError):
        pp.put_row(1, 3)
    warn = pp.selection(1, 2, {"component_tray": "2", "slot": "pos 2"}, assembly_tray="3")["warnings"]
    assert warn == ["component tray 2 is usually in table slot 2, not 1: is the right tray in the slot?"]


def test_gui_slot_pairing(cfg, fast, monkeypatch, tk_root):
    """Slot 2, position 2: PUT row 4, component line 4, o-ring line 4; only parts measured at
    position 2 are offered; a tray numbered for the other slot gets a warning."""
    import tkinter as tk
    from pygantry import components
    from pygantry.apps import jogcam
    from pygantry.apps.jogcam import JogCamApp
    monkeypatch.setattr(jogcam, "ask_move", lambda *a, **k: True)
    g, w = _sim(cfg)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        for slot_name, k in (("pos 1", 0), ("pos 2", 1)):
            cs = components.ComponentSession("2", "LD Full hexaboard", k, cal=None)
            cs.result = dict(HB, component_tray="2", slot=slot_name)
            app.comp_sessions[("LD Full hexaboard", "2", k)] = cs
        app.pp_slot.set("2"); app.pp_position.set("2"); app.pp_tray.set("4")
        app._pp_refresh()
        assert list(app.pp_comp.cget("values")) == ["LD Full hexaboard, tray 2 pos 2"]  # the pos 2 part only
        assert app.pp_pairing.cget("text") == ("slot 2 position 2: PUT fixture row 4, component vacuum line 4, "
                                               "assembly o-ring line 4")
        app.pp_tray.set("3")                                     # tray 3 usually sits in slot 1
        app._pp_apply_pairing()
        assert "!! assembly tray 3 is usually in table slot 1, not 2" in app.pp_pairing.cget("text")
        app.pp_tray.set("4"); app.pp_thick.insert(0, "0")
        app.tray.set("4")
        app._tray_session().result = dict(TRAY3, tray="4")
        app.pp_show()
        assert "PUT position 2 of slot 2 (fixture row 4)" in app.pp_info.cget("text")
    finally:
        app.release_ui()
        root.destroy()


def test_typed_start_z(cfg, fast):
    """Operator 2026-11-13: LabVIEW's start height for the PUT (40) is far above the real contact;
    a typed start Z is used for the 15 mm/s approach, then the slow lowering finds contact."""
    assert pp.SETTINGS["max_lower_mm"] == 50.0
    g, w = _sim(cfg)
    w.contact_z = 62.0                                            # somewhere the default would not suit
    zc = pp.pick_up_put(g, 1, start_z=60.0)
    assert zc == pytest.approx(62.0, abs=TOL_LOWER)
    starts = [e[1]["Z"] for e in g.motion.history if e[0] == "move_abs" and set(e[1]) == {"Z"} and e[2] == 15.0]
    assert starts[0] == pytest.approx(60.0)                       # the approach went to the typed Z
    # (the default start, 10 mm above the expected contact: test_full_sequence)
    n0 = len(g.motion.history)
    with pytest.raises(pp.PickPlaceError, match="outside the Z range"):
        pp.pick_up_put(g, 1, start_z=120.0)
    assert not [e for e in g.motion.history[n0:] if e[0] == "move_abs"]          # refused before any motion


def test_lowering_capped_at_the_z_limit(cfg, fast):
    """50 mm of lowering from the place height (~41) would pass the Z limit (90): it stops at 90."""
    g, w = _sim(cfg)
    w.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g, 1)
    w.contact_z = PART_Z + 0.2
    pp.pick_up_component(g, HB, 1)
    w.contact_z = None                                            # nothing under the tool
    with pytest.raises(pp.PickPlaceError, match="no contact"):
        pp.put_down(g, TRAY3, 1, 1, 0.0)
    assert g.positions()["z"] == pytest.approx(cfg.axes["z"].high, abs=0.01)
    assert g.io.valve_state["Tool Primary Valve"] and g.io.valve_state["Tool Secondary Valve"]   # still held


def test_hold_component_turns_the_vacuum_on_and_checks_the_seal(cfg, monkeypatch):
    """Operator 2026-11-14: the component tray vacuum ON and sealed before the pick-up moves;
    a line that does not seal is checked until it does (operator 2026-12-04), nothing moving
    meanwhile; ABORT stops it with nothing moved (the valve stays ON)."""
    import threading
    g, w = _sim(cfg)
    valve, sensor = pp.region_lines(cfg, 2, 1)
    said = []
    assert not g.io.valve_state[valve]
    assert pp.hold_component(g, 1, say=said.append) is True
    assert g.io.valve_state[valve] and said[-1] == "component vacuum line 1: sealed"
    assert pp.hold_component(g, 1, say=said.append) and said[-1] == "component vacuum line 1: ON and sealed"
    valve2, sensor2 = pp.region_lines(cfg, 2, 2)
    w.stuck.add(sensor2)                                          # a leak: never seals
    monkeypatch.setitem(pp.SETTINGS, "vacuum_timeout_s", 0.2)
    n0 = len(g.motion.history)
    threading.Timer(0.7, g.abort).start()
    with pytest.raises(pp.PickPlaceError, match="line 2: ABORT while waiting for its seal"):
        pp.pick_up_component(g, dict(SI, slot="pos 2"), 2, say=said.append)
    assert any("line 2" in x and "not sealed after" in x and "still checking" in x for x in said), said
    assert len([c for c in g.motion.history[n0:] if c[0].startswith("move")]) == 0    # nothing moved
    assert g.io.valve_state[valve2]                                                    # still ON


def test_silicon_pick_up_stops_for_the_o_ring_check(cfg, fast):
    """Operator 2026-12-04: after picking up a silicon, the part hanging on the head, the operator
    confirms the o-ring is placed correctly (a badly placed o-ring keeps the place from sealing).
    A hexaboard stops the same way (operator 2026-12-05: no separate Remove Paper): test_full_sequence."""
    g, w = _sim(cfg)
    g.valve(pp.region_lines(cfg, 2, 1)[0], True)
    w.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g, 1)
    w.contact_z = PART_Z + 0.2
    asked = []
    pp.pick_up_component(g, SI, 1, ask=lambda t, x: asked.append((t, x)) or True)
    assert [t for t, _ in asked] == ["Check o-ring"] and g.positions()["z"] == 0.0
    assert g.io.valve_state["Tool Secondary Valve"]                     # held meanwhile
    assert "o-ring is placed correctly" in asked[0][1]
    assert "the silicon is held" in asked[0][1] and "paper" not in asked[0][1]


def test_hexaboard_component_vacuum_is_not_checked(cfg, fast, monkeypatch):
    """Operator 2026-12-04: hexaboards don't seal well: their component tray line is turned ON and
    OFF and the run goes on, its sensor not checked. Silicons seal: still checked both ways. The
    head's own vacuum (PUT, part) stays checked."""
    monkeypatch.setitem(pp.SETTINGS, "vacuum_timeout_s", 0.2)
    g, w = _sim(cfg)
    valve, sensor = pp.region_lines(cfg, 2, 1)
    read = w.read
    # the worst hexaboard: the line's sensor reads the opposite of its valve (never sealed while ON,
    # never off once OFF)
    g.io.sensor_fn = lambda n, v: (not g.io.valve_state[valve]) if n == sensor else read(n, v)
    said = []
    assert pp.hold_component(g, 1, say=said.append, kind="LD Full hexaboard") is True
    assert g.io.valve_state[valve] and "hexaboard: the seal is not checked" in said[-1]
    w.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g, 1)
    w.contact_z = PART_Z + 0.2
    g.valve(valve, False)
    pp.pick_up_component(g, HB, 1, ask=lambda t, x: True)        # ON and go, picked, OFF and go
    assert not g.io.valve_state[valve] and g.sensors()[sensor]    # released; its sensor still ON
    assert g.io.valve_state["Tool Secondary Valve"] and g.positions()["z"] == 0.0
    # a silicon whose line never reads off after the release: still checked
    g2, w2 = _sim(cfg)
    w2.contact_z = PUT_Z + 0.3
    pp.pick_up_put(g2, 1)
    w2.contact_z = PART_Z + 0.2
    w2.stuck.add(sensor)
    g2.io.sensor_state[sensor] = True
    with pytest.raises(SafetyError, match="did not read off"):
        pp.pick_up_component(g2, SI, 1)
    # a silicon (or no kind) on that worst line: checked until it seals, here never: ABORT stops it
    # (the silicon pick-up itself, sealed first with nothing moved: test_hold_component_turns_the_vacuum_on_...)
    import threading
    for args in (dict(kind="LD Full sensor"), {}):
        g3, w3 = _sim(cfg)
        g3.io.sensor_fn = lambda n, v, g3=g3, read=w3.read: (not g3.io.valve_state[valve]) if n == sensor else read(n, v)
        threading.Timer(0.5, g3.abort).start()
        with pytest.raises(pp.PickPlaceError, match="line 1: ABORT while waiting for its seal"):
            pp.hold_component(g3, 1, **args)
        assert g3.io.valve_state[valve]
