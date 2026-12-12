"""One assembly (glue, then pick and place) on the simulator, with one tray measurement."""
import math
import time

import pytest

from pygantry import assembly, dispense
from pygantry import pickplace as pp
from pygantry.gantry import Gantry
from test_dispense import FakeClock
from test_pickplace import HB, PART_Z, PUT_Z, TOL_LOWER, TRAY3, World, _sim

SENSOR = {"kind": "LD Full sensor", "component_tray": "1", "slot": "pos 1", "dry_run": False,
          "center": [245.937, 804.221, 64.2, math.radians(0.12)]}


@pytest.fixture()
def fast(monkeypatch):
    for k, v in (("wait_after_vacuum_ms", 0.0), ("delay_after_placing_ms", 0.0), ("poll_s", 0.001)):
        monkeypatch.setitem(pp.SETTINGS, k, v)


@pytest.fixture()
def quick_glue(monkeypatch):
    """The dispensing runs on a fake clock and without real-time motion (26 glue lines would
    take a minute); the pick and place keeps real-time motion for the compression sensor."""
    monkeypatch.setattr(dispense, "time", FakeClock())
    real = dispense.run

    def run(g, p, **kw):
        g.motion.realtime = False
        try:
            return real(g, p, **kw)
        finally:
            g.motion.realtime = True
    monkeypatch.setattr(dispense, "run", run)


def physics(g, w, tray=TRAY3, pos=1, thickness=0.3, pattern="Module LD Full"):
    """Contact height follows where the head is: PUT fixture row 1, the part, the tray."""
    place_z = pp.place_target(tray, pos, thickness, pattern)[2]

    def read(name, stored):
        x = g.motion.positions()["X"]
        if 299 < x < 301.1:
            w.contact_z = PUT_Z + 0.3
        elif x < 280:
            w.contact_z = PART_Z + 0.2
        else:
            w.contact_z = place_z + 0.4
        return World.read(w, name, stored)
    g.io.sensor_fn = read


def test_plan_checks_the_inputs():
    with pytest.raises(assembly.AssemblyError, match="needs a LD Full hexaboard"):
        assembly.plan(TRAY3, SENSOR, "Module LD Full", 1, 1, 0.3)
    with pytest.raises(assembly.AssemblyError, match="needs a LD Full sensor"):
        assembly.plan(TRAY3, HB, "Protomodule LD Full", 1, 1, 0.3)
    with pytest.raises(assembly.AssemblyError, match="positions must match"):
        assembly.plan(TRAY3, HB, "Module LD Full", 1, 2, 0.3)
    with pytest.raises(assembly.AssemblyError, match="enter the thickness"):
        assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, "")
    with pytest.raises(assembly.AssemblyError, match="measure the assembly tray"):
        assembly.plan(None, HB, "Module LD Full", 1, 1, 0.3)
    with pytest.raises(assembly.AssemblyError, match="measure the component"):
        assembly.plan(TRAY3, None, "Module LD Full", 1, 1, 0.3)
    sim = dict(TRAY3, simulated=True)
    with pytest.raises(assembly.AssemblyError, match="not measured on the gantry"):
        assembly.plan(sim, HB, "Module LD Full", 1, 1, 0.3)


def test_one_tray_measurement_for_glue_and_place():
    p = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3)
    assert p["glue"] == dispense.plan(TRAY3, 1, 0.3, pattern="Module LD Full", slot=1)
    assert p["place"] == pp.place_target(TRAY3, 1, 0.3, "Module LD Full")
    assert p["put"] == pp.put_target(1) and p["part"] == pp.component_target(HB)
    assert p["glue"]["settings"]["line_pressure"] == 19.5
    proto = assembly.plan(TRAY3, SENSOR, "Protomodule LD Full", 1, 1, 0.3)
    assert proto["glue"]["settings"]["line_pressure"] == 12.5
    assert proto["glue"]["pattern"] == "Protomodule LD Full"
    assert proto["place"] == pp.place_target(TRAY3, 1, 0.3, "Protomodule LD Full")
    # table slot 2: PUT fixture row 3, vacuum lines 3
    two = assembly.plan(TRAY3, HB, "Module LD Full", 2, 1, 0.3)
    assert two["put"] == pp.put_target(3) and two["selection"]["ring_line"] == 3
    assert any("usually in table slot 1" in w for w in two["selection"]["warnings"])     # tray 3 in slot 2
    text = assembly.describe(p)
    assert "1 glue: 26 lines" in text and "5 home" in text
    assert "tray corrections X " in text and "in the glue and the place" in text      # operator 2026-12-05


def test_full_assembly(cfg, fast, quick_glue):
    g, w = _sim(cfg)
    comp_valve, _ = pp.region_lines(cfg, 2, 1)
    g.valve(comp_valve, True)                                     # the hexaboard is held on its tray
    physics(g, w)
    asked = []
    p = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3)
    r = assembly.run(g, p, ask=lambda t, x: asked.append(t) or True)
    assert r["contact"]["put"] == pytest.approx(PUT_Z + 0.3, abs=TOL_LOWER)
    assert r["contact"]["place"] == pytest.approx(p["place"][2] + 0.4, abs=TOL_LOWER)
    assert asked == ["Assembly: before the glue", "Secure syringe", "Remove syringe", "Check o-ring", "Assembly done"]
    di = [c for c in g.dispenser.t.commands if c.startswith("DI")]
    assert len(di) == 2 * 26 and not g.dispenser.t.dispensing
    ring, _ = pp.region_lines(cfg, 1, 1)
    assert g.io.valve_state[ring] and not g.io.valve_state["Tool Primary Valve"]
    # the end: Z up, then home straight from the place, no park at X 625 Y 300 (operator 2026-11-21)
    pos = g.positions()
    assert (pos["x"], pos["y"], pos["z"]) == pytest.approx((0.0, 0.0, 0.0))
    assert all(st.homed for st in g.status().values())
    hist = g.motion.history
    assert not any(e[0] == "move_abs" and e[1].get("X") == pytest.approx(625.0) for e in hist)
    last_place_z = max(i for i, e in enumerate(hist) if e[0] == "move_abs" and set(e[1]) == {"X", "Y"}
                       and e[1]["X"] == pytest.approx(p["place"][0]))
    assert any(e[0] == "home" for e in hist[last_place_z:])                 # homed after the place
    # the glue comes before the PUT: every glue line is drawn before the first valve opens
    last_glue = max(i for i, e in enumerate(hist) if e[0] == "move_abs" and e[1].get("Z") == pytest.approx(
        p["glue"]["glue_z"]))
    first_put = min(i for i, e in enumerate(hist) if e[0] == "move_abs" and set(e[1]) == {"X", "Y"}
                    and e[1]["X"] == pytest.approx(p["put"][0]))
    assert last_glue < first_put
    # between them: over the syringe spot for Remove syringe (operator 2026-11-21), at the travel
    # height, no lowering (operator 2026-12-04)
    sx, sy, sz = p["glue"]["syringe"]
    spot = [i for i, e in enumerate(hist) if e[0] == "move_abs" and set(e[1]) == {"X", "Y"}
            and e[1]["X"] == pytest.approx(sx) and e[1]["Y"] == pytest.approx(sy)]
    i_spot = next(i for i in spot if last_glue < i < first_put)
    assert all(e[1]["Z"] == pytest.approx(cfg.travel_z) for e in hist[i_spot:first_put]
               if e[0] == "move_abs" and "Z" in e[1])


def test_checklist_not_confirmed_moves_nothing(cfg, fast, quick_glue):
    g, w = _sim(cfg)
    n0 = len(g.motion.history)
    p = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3)
    with pytest.raises(assembly.AssemblyError, match="not started"):
        assembly.run(g, p, ask=lambda t, x: False)
    assert len(g.motion.history) == n0 and g.dispenser.t.commands == []


def test_stop_after_the_glue(cfg, fast, quick_glue):
    g, w = _sim(cfg)
    physics(g, w)
    p = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3)
    flag = {"n": 0}

    def stop():     # 1: before holding the part, 2: the glue, 3..28: before each line, 29: Remove syringe, 30: the PUT
        flag["n"] += 1
        return flag["n"] == 30

    with pytest.raises(assembly.AssemblyError, match="before picking up the PUT; the glue is on the base plate"):
        assembly.run(g, p, stop=stop)
    assert not g.io.valve_state["Tool Primary Valve"] and not g.dispenser.t.dispensing


HB2 = dict(HB, slot="pos 2", center=[245.937, 1004.221, 64.2, math.radians(0.2)])


def physics_many(g, w, plans):
    """Contact height from the nearest target (XY) of every plan: its PUT, part and place."""
    spots = []
    for p in plans:
        spots += [(p["put"], PUT_Z + 0.3), (p["part"], PART_Z + 0.2), (p["place"], p["place"][2] + 0.4)]

    def read(name, stored):
        q = g.motion.positions()
        t, z = min(spots, key=lambda s: math.hypot(s[0][0] - q["X"], s[0][1] - q["Y"]))
        w.contact_z = z
        return World.read(w, name, stored)
    g.io.sensor_fn = read


def test_two_positions_in_one_run(cfg, fast, quick_glue):
    """Operator 2026-11-24: glue on every position (one Secure / Remove syringe), then pick and
    place on every position in the same order, then home. The run's hooks (operator 2026-12-06):
    Pause waits before every step (and between glue positions); the GUI is told when the glue and
    each pick and place start (its tabs follow); the glue pictures come after Remove syringe and
    before the first PUT; a failing picture step never stops the run."""
    g, w = _sim(cfg)
    plans = [assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3),
             assembly.plan(TRAY3, HB2, "Module LD Full", 1, 2, 0.3)]
    physics_many(g, w, plans)
    events, said = [], []

    def pictures(pl):
        events.append(("pictures", len(pl), len(g.motion.history)))
        raise RuntimeError("no webcam")
    r = assembly.run_many(g, plans, ask=lambda t, x: events.append(("ask", t)) or True,
                          say=said.append, pause=lambda nxt: events.append(("pause", nxt)),
                          stage=lambda what, p=None: events.append(("stage", what)), after_glue=pictures)
    asked = [e[1] for e in events if e[0] == "ask"]
    assert asked == ["Assembly: before the glue", "Secure syringe", "Remove syringe", "Check o-ring", "Check o-ring",
                     "Assembly done"]
    assert [(x["slot"], x["pos"], x["skipped"]) for x in r["positions"]] == [(1, 1, False), (1, 2, False)]
    assert g.pp_positions == {(1, 1): "done", (1, 2): "done"}   # the Pick & place tab's row (2026-12-06)
    # the hooks: pause before each step, the stages, the glue pictures (failing) after Remove syringe
    names = [e[1] for e in events]
    assert names.index("the glue") < names.index("glue") < names.index("the glue on slot 1 pos 2 (tray 3)")
    i = names.index("Remove syringe")
    assert names[i + 1:i + 3] == ["the pictures of the glue", 2]                 # pause, then the pictures
    assert names[i + 3:i + 5] == ["pick and place", "picking up the PUT"]
    assert names.count("pick and place") == 2 and names.count("placing") == 2
    assert any("glue pictures not taken (no webcam); going on" in x for x in said)
    first_put = min(k for k, e in enumerate(g.motion.history) if e[0] == "move_abs" and set(e[1]) == {"X", "Y"}
                    and e[1]["X"] == pytest.approx(plans[0]["put"][0]))
    assert events[i + 2][2] <= first_put                                        # before the first PUT
    assert len([c for c in g.dispenser.t.commands if c.startswith("DI")]) == 2 * 2 * 26
    hist = g.motion.history
    glue_z = {round(p["glue"]["glue_z"], 6) for p in plans}
    last_glue = max(i for i, e in enumerate(hist) if e[0] == "move_abs" and e[1].get("Z") is not None
                    and round(e[1]["Z"], 6) in glue_z)
    puts = [min(i for i, e in enumerate(hist) if e[0] == "move_abs" and set(e[1]) == {"X", "Y"}
                and e[1]["X"] == pytest.approx(p["put"][0]) and e[1]["Y"] == pytest.approx(p["put"][1]))
            for p in plans]
    assert last_glue < puts[0] < puts[1]                         # all the glue first, then pick and place
    for p in plans:                                               # both o-rings hold their PUT
        ring, _ = pp.region_lines(cfg, 1, p["selection"]["ring_line"])
        assert g.io.valve_state[ring]
    assert all(st.homed for st in g.status().values())
    # one type per run, each position once
    with pytest.raises(assembly.AssemblyError, match="one assembly type"):
        assembly.check_many([plans[0], assembly.plan(TRAY3, dict(HB2, kind="LD Full sensor"),
                                                     "Protomodule LD Full", 1, 2, 0.3)])
    with pytest.raises(assembly.AssemblyError, match="twice"):
        assembly.check_many([plans[0], plans[0]])


def test_hexaboard_not_sealed_warned_before_the_glue(cfg, fast, quick_glue, monkeypatch):
    """Operator 2026-12-06: a hexaboard line that doesn't seal never stops the run by itself, but
    it is named (tray and position) and the operator confirms before the glue; two or more: the
    PUT pickup will probably fail. Cancel: stopped, nothing glued or moved, the vacuum left ON."""
    monkeypatch.setattr(pp, "HB_SETTLE_S", 0.2)
    g, w = _sim(cfg)
    plans = [assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3),
             assembly.plan(TRAY3, HB2, "Module LD Full", 1, 2, 0.3)]
    physics_many(g, w, plans)
    for n in (1, 2):
        w.stuck.add(pp.region_lines(cfg, 2, n)[1])            # both boards leak
    asked, n_moves = [], len(g.motion.history)
    with pytest.raises(assembly.AssemblyError, match="hexaboard vacuum not sealed"):
        assembly.run_many(g, plans, ask=lambda t, x: asked.append((t, x)) or not t.startswith("!!"),
                          checklist=False)
    t, x = asked[-1]
    assert t == "!! Hexaboard vacuum not sealed (2)" and "will probably fail" in x and "nothing glued" in x
    assert "component tray %s pos 1 (slot 1, line 1)" % HB.get("component_tray", "?") in x
    assert "pos 2 (slot 1, line 2)" in x
    assert not any(e[0] in ("move_abs", "move_rel") for e in g.motion.history[n_moves:])   # nothing moved
    assert g.pp_positions == {(1, 1): "todo", (1, 2): "todo"}
    assert all(g.io.valve_state[pp.region_lines(cfg, 2, n)[0]] for n in (1, 2))      # vacuum left ON
    # one leaking board, OK: the run goes on
    w.stuck.discard(pp.region_lines(cfg, 2, 1)[1])
    del asked[:]
    r = assembly.run_many(g, plans, ask=lambda t, x: asked.append((t, x)) or True, checklist=False)
    assert asked[0][0] == "!! Hexaboard vacuum not sealed (1)" and "may be slow" in asked[0][1]
    assert "line 2" in asked[0][1] and "line 1)" not in asked[0][1]
    assert not any(x["skipped"] for x in r["positions"])


def test_pick_and_place_all_without_glue(cfg, fast, quick_glue):
    """Operator 2026-12-04 (the Pick & place tab's "Pick & place all"): every position's PUT, part,
    place in one run, as an assembly without Secure syringe, the glue and Remove syringe."""
    g, w = _sim(cfg)
    plans = [assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3),
             assembly.plan(TRAY3, HB2, "Module LD Full", 1, 2, 0.3)]
    physics_many(g, w, plans)
    asked = []
    r = assembly.run_many(g, plans, ask=lambda t, x: asked.append(t) or True, glue=False)
    assert asked == ["Pick and place: before starting", "Check o-ring", "Check o-ring", "Assembly done"]
    assert [(x["slot"], x["pos"], x["skipped"], x["glue_to_place_s"]) for x in r["positions"]] == [
        (1, 1, False, None), (1, 2, False, None)]
    assert not [c for c in g.dispenser.t.commands if c.startswith("DI")]          # no glue
    sx, sy, _ = plans[0]["glue"]["syringe"]
    assert not any(e[0] == "move_abs" and set(e[1]) == {"X", "Y"} and e[1]["X"] == pytest.approx(sx)
                   and e[1]["Y"] == pytest.approx(sy) for e in g.motion.history)  # never to the syringe spot
    for p in plans:                                               # both o-rings hold their PUT
        ring, _ = pp.region_lines(cfg, 1, p["selection"]["ring_line"])
        assert g.io.valve_state[ring]
    assert all(st.homed for st in g.status().values())


def test_end_turns_component_trays_off_only_on_ok(cfg, fast, quick_glue):
    """Operator 2026-12-10: after the home, "Assembly done" asks to turn the component trays' hold-down
    OFF (OK) or leave it (Cancel); the assembly trays and the o-rings stay ON either way. The run returns
    the o-ring clock: its lines and minutes (module 20, protomodule 5)."""
    g, w = _sim(cfg)
    plans = [assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3),
             assembly.plan(TRAY3, HB2, "Module LD Full", 1, 2, 0.3)]
    physics_many(g, w, plans)
    comp, _ = pp.tray_lines("component", 1)
    asm, _ = pp.tray_lines("assembly", 1)
    rings = [pp.region_lines(cfg, 1, p["selection"]["ring_line"])[0] for p in plans]
    texts = {}
    r = assembly.run_many(g, plans, ask=lambda t, x: texts.setdefault(t, x) is not None and t != "Assembly done",
                          glue=False, checklist=False)
    done = texts["Assembly done"]
    assert "Turn OFF the component tray vacuum now?\n  %s\n" % comp in done and "20 min" in done
    assert "Their o-rings (line 1, 2) hold the PUTs" in done
    assert g.io.valve_state[comp] and g.io.valve_state[asm]                 # Cancel: left ON
    assert all(g.io.valve_state[v] for v in rings)
    assert r["oring"]["valves"] == rings and r["oring"]["minutes"] == 20
    assert r["oring"]["homed_at"] == pytest.approx(time.time(), abs=60)
    r = assembly.run_many(g, plans, ask=lambda t, x: True, glue=False, checklist=False)
    assert not g.io.valve_state[comp] and g.io.valve_state[asm]             # OK: the component tray only
    assert all(g.io.valve_state[v] for v in rings)                          # the o-rings hold the PUTs
    assert (assembly.oring_minutes("Protomodule LD Full"), assembly.oring_minutes("Module LD Full")) == (5, 20)


def test_failed_position_can_be_skipped(cfg, fast, quick_glue, monkeypatch):
    """A pick and place that fails after the glue, with nothing held by the head: Retry (no),
    Skip (yes) goes on with the next position."""
    g, w = _sim(cfg)
    plans = [assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3),
             assembly.plan(TRAY3, HB2, "Module LD Full", 1, 2, 0.3)]
    physics_many(g, w, plans)
    real = pp.pick_up_put
    calls = []

    def put(g, row, **kw):
        calls.append(row)
        if len(calls) == 1:
            raise pp.PickPlaceError("no contact (test)")
        return real(g, row, **kw)
    monkeypatch.setattr(pp, "pick_up_put", put)
    answers = {"Retry slot 1 pos 1 (tray 3)?": False}
    asked = []
    r = assembly.run_many(g, plans, ask=lambda t, x: asked.append(t) or answers.get(t, True), checklist=False)
    assert "Skip slot 1 pos 1 (tray 3)?" in asked
    assert [x["skipped"] for x in r["positions"]] == [True, False]
    assert g.pp_positions == {(1, 1): "skipped", (1, 2): "done"}
    # neither Retry nor Skip: stopped there, the next position still to do
    calls.clear()
    with pytest.raises(assembly.AssemblyError, match="stopped by the operator"):
        assembly.run_many(g, plans, ask=lambda t, x: not t.startswith(("Retry", "Skip")), checklist=False)
    assert g.pp_positions == {(1, 1): "stopped", (1, 2): "todo"}
    # Retry: the same position again
    calls.clear()
    del asked[:]
    r = assembly.run_many(g, plans[:1], ask=lambda t, x: asked.append(t) or True, checklist=False)
    assert "Retry slot 1 pos 1 (tray 3)?" in asked and len(calls) == 2 and not r["positions"][0]["skipped"]


def test_dry_run_plans_everything(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    p = assembly.plan(TRAY3, SENSOR, "Protomodule LD Full", 2, 1, 0.3, allow_unmeasured=True)
    assembly.run(g, p)
    kinds = [a[0] for a in g.plan]
    # 6 + the component vacuum ON (assembly, pick-up) + the two tray hold-downs at the assembly's
    # start, the PUT, the part and the place (a dry run plans each again; live, held = skipped)
    assert kinds.count("valve") == 8 + 2 * 4
    ring, _ = pp.region_lines(cfg, 1, 3)                          # table slot 2, pos 1 -> o-ring line 3
    assert ("valve", ring, True) in g.plan
    comp, _ = pp.region_lines(cfg, 2, 3)
    assert g.plan.index(("valve", comp, True)) < kinds.index("move")    # held before anything moves
    for tray in ("assembly", "component"):                              # slot 2: hold-downs [2] and [3]
        v, _ = pp.tray_lines(tray, 2)
        assert g.plan.index(("valve", v, True)) < kinds.index("move")
        assert ("valve", v, False) not in g.plan                        # never released


def test_gui_assembly_tab(cfg, fast, quick_glue, monkeypatch, tk_root):
    """The Assembly tab: refuses until the tray and a matching part are measured, then runs the
    glue and the pick and place with the one tray measurement (confirmations answered yes)."""
    import time as _t
    import tkinter as tk
    from pygantry import components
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
        def wait_idle(timeout=90):
            end = _t.time() + timeout
            while (app.busy or not app.jobs.empty()) and _t.time() < end:
                root.update()
                _t.sleep(0.02)

        def log():
            app._drain_messages()
            return app.msg.get("1.0", "end")

        assert [app.tabs.tab(i, "text") for i in range(7)] == [
            "Assembly", "DB record", "Dispense", "Pick & place", "Assembly tray", "Component", "Vacuum"]
        assert "Dispenser" not in [app.tabs.tab(i, "text") for i in range(len(app.tabs.tabs()))]
        tg = app.tg_asm
        assert [k for k, v in tg["use"].items() if v.get()] == [(1, 1)]       # slot 1 pos 1 ticked
        tg["tray"][1].set("3"); tg["thick"][(1, 1)].insert(0, "0.3")
        app.asm_measure.set(False)                         # this session's measurements
        app.asm_run(); wait_idle()
        assert "choose the assembly type" in log()             # no default type
        app.asm_type.set("Module LD Full"); app._targets_comp_trays("asm")
        tg["ctray"][1].set("1")
        app.asm_run(); wait_idle()
        assert "slot 1 pos 1: " in log() and "hexaboard not measured in this session" in log()
        cs = components.ComponentSession("1", "LD Full hexaboard", 0, cal=None)
        cs.result = dict(HB)
        app.comp_sessions[("LD Full hexaboard", "1", 0)] = cs
        app.asm_run(); wait_idle()
        assert "tray 3 is not measured yet" in log()
        app.tray.set("3")
        app._tray_session().result = dict(TRAY3)
        app.asm_type.set("Protomodule LD Full"); app._targets_comp_trays("asm")
        app.asm_show()
        assert "not measured in this session" in app.asm_info.cget("text")
        app.asm_type.set("Module LD Full"); app._targets_comp_trays("asm"); tg["ctray"][1].set("1")
        app.asm_show()
        assert "1 glue: 26 lines" in app.asm_info.cget("text")
        physics(g, w)
        app.asm_run(); wait_idle()
        text = log()
        assert "assembly slot 1 pos 1: done -> slot 1 pos 1 (tray 3): contacts PUT" in text, text
        assert {"Assembly: before the glue", "Dispense GLUE: Module LD Full, tray 3 pos 1", "Pick up PUT 1", "Pick up component",
                "Place on tray 3 pos 1", "Assembly done"} <= set(asked), asked
        ring, _ = pp.region_lines(cfg, 1, 1)
        assert g.io.valve_state[ring] and not g.io.valve_state["Tool Primary Valve"]
        # measure first (operator 2026-11-24): vacuum, the tray, the part, then the glue; the run is
        # stopped where the glue would start (the full glue and pick and place ran just above)
        events = []
        app._measure_tray_work = lambda s, save: events.append("tray %s" % s.tray) or setattr(s, "result", dict(TRAY3))
        app._measure_comp_work = lambda s, save, axis: events.append("part %s %d" % (s.tray, s.slot)) or \
            setattr(s, "result", dict(HB))

        def glue_starts(*a, **k):
            events.append("glue")
            raise assembly.AssemblyError("test: stopped where the glue starts")
        monkeypatch.setattr(dispense, "run_many", glue_starts)
        app.asm_measure.set(True)
        n_log = len(log()) - 1                             # (the text's own last newline)
        app.asm_run(); wait_idle()
        assert events == ["tray 3", "part 1 0", "glue"], (events, log())
        assert "assembly slot 1 pos 1 FAILED: AssemblyError: test: stopped where the glue starts" in log()[n_log:]
        # the glue row (operator 2026-12-03): slot 1 pos 1 dispensed green (the run above), not ticked grey
        app._show_glue_positions()
        assert app.disp_glue_lbls[(1, 1)].cget("bg") == app.GLUE_COLOURS["done"][0]
        assert app.disp_glue_lbls[(2, 2)].cget("bg") == app.GLUE_COLOURS["off"][0]
        g.glue_positions[(1, 1)] = "busy"
        assert {app._glue_states()[(1, 1)] for _ in range(1)} <= {"busy", "busy_off"}
        g.glue_positions[(1, 1)] = "done"
        # Pick & place all (operator 2026-12-04): measure the tray and the part, then PUT, part,
        # place on every ticked position; no glue, no syringe
        del events[:]
        del asked[:]
        app.pp_measure.set(True)
        app.pp_run_all(); wait_idle()
        assert events == ["tray 3", "part 1 0"], (events, log())
        assert "pick and place slot 1 pos 1: done -> slot 1 pos 1 (tray 3): contacts PUT" in log(), log()
        assert "Pick and place: before starting" in asked and not [a for a in asked if "yringe" in a or "GLUE" in a]
        # the Pick & place tab's row (operator 2026-12-06), as the glue's: placed green, not in the run grey
        app._show_glue_positions()
        assert app.pp_pos_lbls[(1, 1)].cget("bg") == app.GLUE_COLOURS["done"][0]
        assert chr(0x2713) in app.pp_pos_lbls[(1, 1)].cget("text")
        assert app.pp_pos_lbls[(2, 2)].cget("bg") == app.GLUE_COLOURS["off"][0]
        # the label check (operator 2026-12-12): read before anything else. Every mismatch (here a
        # silicon tray in a module run, and a Ti PUT while the DB record says CuW) is one question:
        # Cancel stops before the measurements, OK goes on and changes nothing; then a picture
        # without a label, a second one with it
        from pygantry import labels
        seen = {"component tray 1 (slot 1)": [["CT1-Si"]], "PUT row 1 (slot 1 pos 1)": [["P1-PT-Ti-Hex"]]}
        shots, answer = [], {}

        def take(heads):
            (place, head), = heads.items()
            shots.append((place, head))
            return {place: place}

        def ask(parent, title, text, *a, **k):
            asked.append(title)
            return answer.get(title, True)
        monkeypatch.setattr(jogcam, "ask_move", ask)
        monkeypatch.setattr(labels, "read", lambda img: (seen[img].pop(0) if len(seen[img]) > 1 else seen[img][0]))
        app._labels_take = take
        app.dbv["bp_material"].set("CuW")
        app.run_labels.set(True)
        del events[:], asked[:]
        answer["Tray and PUT labels: check"] = False                   # a silicon tray in a module run
        app.pp_run_all(); wait_idle()
        assert events == [] and asked == ["Tray and PUT labels: check"], (events, asked, log())
        assert "the label says CT1-Si, for silicons, but this run picks up hexaboards" in log()
        assert "the label says P1-PT-Ti-Hex, for a titanium baseplate, but the DB record of slot 1 pos 1 says CuW" in log()
        assert "label check: stopped by the operator" in log()
        assert [p for p, h in shots] == ["component tray 1 (slot 1)", "PUT row 1 (slot 1 pos 1)"]
        assert shots[1][1] == labels.PUT_HEAD[1]
        del asked[:]
        answer["Tray and PUT labels: check"] = True                    # OK: goes on, nothing changed
        app.pp_run_all(); wait_idle()
        assert asked[0] == "Tray and PUT labels: check" and events == ["tray 3", "part 1 0"], (events, asked, log())
        assert app.dbv["bp_material"].get() == "CuW"
        seen["component tray 1 (slot 1)"] = [["CT1-Hex"]]
        app.dbv["bp_material"].set("Titanium")
        seen["PUT row 1 (slot 1 pos 1)"] = [[], ["P1-PT-Ti-Hex"]]
        del shots[:], events[:], asked[:]
        app.pp_run_all(); wait_idle()
        assert "labels OK: CT1-Hex, P1-PT-Ti-Hex" in log(), log()
        assert not [t for t in asked if "label" in t.lower() or "Baseplate" in t]
        assert events == ["tray 3", "part 1 0"], (events, log())
        assert shots[2][1] == (labels.PUT_HEAD[1][0] - 20.0, labels.PUT_HEAD[1][1])      # the shifted retry
        app.run_labels.set(False)
        del app._labels_take
        # Measure all trays / positions (operator 2026-12-03): every ticked position's tray and part,
        # one that fails reported and the next one measured; no glue
        del events[:]
        tg["use"][(2, 1)].set(True); tg["tray"][2].set("4"); tg["ctray"][2].set("2")

        def tray_work(s, save):
            events.append("tray %s" % s.tray)
            if s.tray == "3":
                raise ValueError("TF not found")
        app._measure_tray_work = tray_work
        app.measure_all_trays(); wait_idle()
        assert events == ["tray 3", "tray 4"], (events, log())
        assert "measure all: tray 3 FAILED: TF not found" in log()
        assert "tray 3: FAILED (TF not found); tray 4: done" in log()
        del events[:]
        app.measure_all_parts(); wait_idle()
        assert events == ["part 1 0", "part 2 0"], (events, log())
        assert "glue" not in events
        # the page buttons (operator 2026-12-03): measured green, being measured flashing, to do blue,
        # not in the run grey; the glue row's colours (operator 2026-12-04: one look)
        app._pages_refresh()
        st = {k: b.page_state for k, b in app.comp_page_btns.items()}
        assert st == {(1, 1): "done", (1, 2): "off", (2, 1): "done", (2, 2): "off"}, st
        assert app.comp_page_btns[(1, 1)].cget("bg") == app.GLUE_COLOURS["done"][0]
        assert {sl: b.page_state for sl, b in app.tray_page_btns.items()} == {
            1: "done", 2: "todo"}                                          # tray 4: the stub left no result
        assert app.tray_page_btns[2].cget("bg") == app.GLUE_COLOURS["todo"][0]
        app.measuring = app._tray_session_id("4")
        app._blink_on = True; app._pages_style()
        assert app.tray_page_btns[2].page_state == "busy"
        app._blink_on = False; app._pages_style()
        assert app.tray_page_btns[2].page_state == "busy_off"
        app.measuring = None; app._pages_style()
        assert app.tray_page_btns[2].page_state == "todo"
        tg["ctray"][2].set("")
        app.measure_all_parts(); wait_idle()
        assert "slot 2 pos 1: no component tray chosen in the Run panel" in log()
    finally:
        app.release_ui()
        root.destroy()


def test_gui_defaults_follow_the_assembly(cfg, tk_root):
    """The Run panel's type and positions (one set of fields for Assembly, Dispense and Pick &
    place since 2026-11-25: test_runpanel), pushed from any of those tabs, become the defaults of
    Pick & place and of the measurement tabs; the Fiducials dropdown follows the measurement tab;
    a thickness typed for one ticked position fills the blank ones. Nothing is locked: a field
    changed by hand stays as set."""
    import tkinter as tk
    from pygantry.apps.jogcam import JogCamApp
    g = Gantry.simulated(cfg, dry_run=True)
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True)
    try:
        tabs = {app.tabs.tab(i, "text"): i for i in range(len(app.tabs.tabs()))}
        app.asm_type.set("Protomodule LD Full")
        app.tg_asm["use"][(1, 1)].set(False); app.tg_asm["use"][(2, 2)].set(True); app.tg_asm["tray"][2].set("4")
        app._targets_changed("asm")
        app.push_defaults("asm")
        assert (app.tray.get(), app.pp_tray.get()) == ("4", "4")
        assert (app.pp_position.get(), app.pp_slot.get()) == ("2", "2")
        # Component tab: silicon sensor, position 2, component tray of table slot 2 (even)
        assert (app.comp_kind.get(), app.comp_slot.get(), app.comp_tray.get()) == ("LD Full sensor", "2", "2")
        assert app._comp_choice() == ("LD Full sensor", "2", 1)
        app.tabs.select(tabs["Component"]); app._feature_for_tab()
        assert app.feature.get() == "LD Sensor Fiducial"
        app.tabs.select(tabs["Assembly tray"]); app._feature_for_tab()
        assert app.feature.get() == "Assembly Tray Circle"
        # a module pushed from the Dispense tab: hexaboard; Pick & place: slot 1 -> an odd component tray
        app.disp_type.set("Module LD Full")
        app.tg_disp["use"][(2, 2)].set(False); app.tg_disp["use"][(1, 1)].set(True); app.tg_disp["tray"][1].set("3")
        app._targets_changed("disp")
        app.push_defaults("disp")
        assert (app.tray.get(), app.comp_kind.get(), app.comp_slot.get()) == ("3", "LD Full hexaboard", "1")
        app.pp_slot.set("1")
        app.push_defaults("pp")
        assert app.comp_tray.get() == "1"
        app.tabs.select(tabs["Component"]); app._feature_for_tab()
        assert app.feature.get() == "Hexaboard FD"
        # ticking a position does not change the type (the shared fields: test_runpanel)
        app.asm_type.set("Protomodule LD Full"); app.tg_asm["use"][(2, 1)].set(True); app._targets_changed("asm")
        assert app.run_type.get() == "Protomodule LD Full"
        # a thickness typed for one ticked position fills the blank ones
        app.tg_asm["thick"][(1, 1)].insert(0, "1.6"); app._targets_changed("asm", (1, 1))
        assert app.tg_asm["thick"][(2, 1)].get() == "1.6"
        assert [(t["slot"], t["pos"]) for t in app._targets("asm")] == [(1, 1), (2, 1)]
        # not locked: changed by hand, it stays
        app.comp_tray.set("2"); app.feature.set("LD Sensor Fiducial")
        assert app._comp_choice()[1] == "2" and app.feature.get() == "LD Sensor Fiducial"
    finally:
        app.release_ui()
        root.destroy()


def test_gui_camera_follows_the_fiducial(cfg, tk_root):
    """Changing the Fiducials dropdown sets that fiducial's camera settings and shows them:
    hexaboard 50 ms gain 2, silicon and tray 15 ms gain 1 (operator 2026-11-14); settings set
    by hand were for the previous fiducial, so they are dropped."""
    import time as _t
    import tkinter as tk
    import numpy as np
    from pygantry.apps.jogcam import JogCamApp
    g = Gantry.simulated(cfg, dry_run=True, scene=np.zeros((1944, 2592), np.uint8), mm_per_px=0.00044 * np.eye(2))
    root = tk.Toplevel(tk_root)
    root.withdraw()
    app = JogCamApp(root, g, allow_live=True, start_threads=False)
    try:
        def settled(want):
            end = _t.time() + 5
            while g.camera_settings() != want and _t.time() < end:
                _t.sleep(0.01)
            return g.camera_settings()

        fields = lambda: (app.exp_entry.get(), app.gain_entry.get())
        assert fields() == ("15", "1")                               # Assembly Tray Circle at start
        g.camera_manual = True
        app.feature.set("Hexaboard FD"); app.camera_defaults()
        assert fields() == ("50", "2") and not g.camera_manual
        assert settled({"exposure_us": 50000.0, "gain": 2.0}) == {"exposure_us": 50000.0, "gain": 2.0}
        app.feature.set("LD Sensor Fiducial"); app.camera_defaults()
        assert fields() == ("5", "1")                                # silicon: 5 ms (operator 2026-12-03)
        assert settled({"exposure_us": 5000.0, "gain": 1.0}) == {"exposure_us": 5000.0, "gain": 1.0}
        # the Component tab with a hexaboard selected switches the dropdown and the camera
        app.comp_kind.set("LD Full hexaboard")
        app.tabs.select([i for i in range(len(app.tabs.tabs())) if app.tabs.tab(i, "text") == "Component"][0])
        app._feature_for_tab()
        assert app.feature.get() == "Hexaboard FD" and fields() == ("50", "2")
    finally:
        app.release_ui()
        root.destroy()


def test_dispense_clearance_for_a_test_run():
    """A clearance raises the glue tip (glue and waiting heights together, Z+ is down); the
    descent, the timing, the path and the pick and place targets stay the same."""
    p0 = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3)
    p = assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3, clearance_mm=20)
    g0, g = p0["glue"], p["glue"]
    assert g["glue_z"] == pytest.approx(g0["glue_z"] - 20) and g["wait_z"] == pytest.approx(g0["wait_z"] - 20)
    assert g["glue_z"] - g["wait_z"] == pytest.approx(g0["glue_z"] - g0["wait_z"])          # same descent
    assert [l["t_on_ms"] for l in g["lines"]] == [l["t_on_ms"] for l in g0["lines"]]
    assert [l["t_off_ms"] for l in g["lines"]] == [l["t_off_ms"] for l in g0["lines"]]
    assert [l["start"] for l in g["lines"]] == [l["start"] for l in g0["lines"]]
    assert (p["put"], p["part"], p["place"]) == (p0["put"], p0["part"], p0["place"])
    assert "TEST: tip raised 20 mm" in assembly.describe(p) and "TEST" not in assembly.describe(p0)
    with pytest.raises(assembly.AssemblyError, match="clearance must be >= 0"):
        assembly.plan(TRAY3, HB, "Module LD Full", 1, 1, 0.3, clearance_mm=-1)


def test_silicon_center_check_before_the_glue_and_syringe(cfg, monkeypatch):
    """A protomodule: the silicon center check comes first (before any glue), then Secure
    syringe opens the glue run; the pick-up does not check again. A failed check stops it all."""
    from pygantry import components
    g, w = _sim(cfg)
    events = []
    monkeypatch.setattr(components, "check_center", lambda g, r, ask=None, say=None: events.append("center"))

    def fake_dispense(g, plans, say=None, stop=None, ask=None, remove=None, pause=None):
        events.append("glue")                                     # run_many: Secure syringe, then the glue
        raise assembly.AssemblyError("stop the test here")
    monkeypatch.setattr(dispense, "run_many", fake_dispense)
    si = dict(HB, kind="LD Full sensor")
    p = assembly.plan(TRAY3, si, "Protomodule LD Full", 1, 1, 0.3)
    with pytest.raises(assembly.AssemblyError, match="stop the test"):
        assembly.run(g, p, ask=lambda t, x: True)
    assert events == ["center", "glue"]

    def bad_center(g, r, ask=None, say=None):
        raise components.ComponentError("silicon center check failed")
    monkeypatch.setattr(components, "check_center", bad_center)
    del events[:]
    with pytest.raises(components.ComponentError):
        assembly.run(g, p, ask=lambda t, x: True)
    assert events == []                                           # no glue


def test_pick_up_never_checks_the_silicon_center(cfg, monkeypatch):
    """2026-12-04: the Pick & place tab's Run 1-2-3 checked silicon 101276's center with PUT 2 on the
    head: the camera's height put the PUT ~10 mm into the part. The pick-up never checks, and the
    check refuses with a PUT on the head (nothing moves)."""
    from pygantry import components
    g, w = _sim(cfg)
    events = []
    real = components.check_center
    monkeypatch.setattr(components, "check_center", lambda g, r, ask=None, say=None: events.append(r["kind"]))
    si = dict(HB, kind="LD Full sensor")
    with pytest.raises(pp.PickPlaceError, match="PUT is not held"):
        pp.pick_up_component(g, si, 1, ask=lambda t, x: True)
    assert events == []
    monkeypatch.setattr(components, "check_center", real)
    si["center"] = [243.448, 1006.392, 75.799, 0.0]
    g.valve("Tool Primary Valve", True)                           # a PUT on the head
    at = g.positions()
    with pytest.raises(components.ComponentError, match="a PUT is on the head"):
        components.check_center(g, si, ask=lambda t, x: True)
    assert g.positions() == at
