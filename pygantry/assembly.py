"""One assembly in one go: glue on the base plate, then the component on top.

The Python stand-in for LabVIEW's Assembly Run.vi (Classes/Assembly/Run.vi, read from TTU's
block diagram 2026-11-14):

  1. secure the regions' vacuum; the operator confirms "BP vacuum is on", "BP paper is
     removed" (one assembly type only) and "Sensors inspected"
  2. find the fiducials of every fixture (assembly tray, component tray); "Start mixing
     epoxy." pops up while they are measured
  3. run the routines: the glue (Dispense glue sequence), then pick and place (PUT, part,
     put down)
  4. Z up (Clear); release the regions; "Transfer PUT vacuum to the external pump if needed.";
     XYZ Go to X 625, Y 300 (Z 0, U 0) at 300 mm/s

In pygantry the operator measures the assembly tray (Assembly tray tab) and the component
(Component tab) first, in the same session; this module then runs 3 and 4 with those
measurements. The tray is measured once: the dispensing and the placing use the same tray
result (operator 2026-11-14: the tray does not move in between, no need to measure again).

  module      = hexaboard (LD Full hexaboard) on a protomodule, path/pressure "Module LD Full"
  protomodule = silicon sensor (LD Full sensor) on a base plate, "Protomodule LD Full"

Both steps take the same thickness (LabVIEW's Thickness from the parts database: what sits on
the pedestal) and the same table slot and position (pickplace.selection: the PUT, the component
and the assembly tray position all match).

Differences from LabVIEW:
  - everything (glue path, PUT, part, place) is computed and checked before anything moves:
    a wrong input stops the run before the glue goes on;
  - no park at X 625 Y 300: Z up, then home (operator 2026-11-21);
  - at the end (operator 2026-12-10), after the home: "Assembly done" asks to turn the component
    trays' hold-down OFF (OK) or leave it (Cancel); the assembly trays stay ON. The o-ring vacuum
    keeps holding the PUTs; the GUI asks to release it ORING_HOLD_MIN after the home
    (protomodule 5 min, module 20 min), and releases it only on OK; ABORT or the next run stops
    the clock without touching the vacuum;
  - the operator can stop between steps; a stop after the glue says so.

There is no run without the dispenser (operator 2026-11-14): a dummy assembly is the same run
with an empty syringe, so it also tests the dispenser's on/off timing.
"""
import time

from . import components, dispense, pickplace

# assembly type (dispense pattern) -> the component placed on top
COMPONENT_KIND = {"Module LD Full": "LD Full hexaboard", "Protomodule LD Full": "LD Full sensor"}


class AssemblyError(RuntimeError):
    """The assembly stopped. Nothing more was moved after the reason given."""


def plan(tray_result, comp_result, assembly_type, slot, position, thickness_mm, z_up_sign=-1,
         allow_unmeasured=False, clearance_mm=0.0, silicon=None):
    """Everything one assembly needs, computed up front (nothing moves). Raises on any wrong
    input: unknown type, the wrong component for the type, positions that do not match, an
    unmeasured tray or component, no thickness.

    clearance_mm: raises the glue tip (glue and waiting heights together) for a test run; 0 =
    LabVIEW's height. The descent, the timing, the path and the pick and place are unchanged.
    silicon: a module's silicon thickness in um, added to the glue height only (blank/None: 300;
    dispense.silicon_um). The place lowers until contact, so it keeps the thickness alone."""
    if not assembly_type:
        raise AssemblyError("choose the assembly type first (%s): it sets the glue pattern, the pressure and "
                            "the component" % " or ".join(COMPONENT_KIND))
    if assembly_type not in COMPONENT_KIND:
        raise AssemblyError("unknown assembly type %r (known: %s)" % (assembly_type, ", ".join(COMPONENT_KIND)))
    if tray_result is None or "centers" not in tray_result:
        raise AssemblyError("measure the assembly tray first (Assembly tray tab: TF, BF, Finish & save)")
    if comp_result is None or "center" not in comp_result:
        raise AssemblyError("measure the component first (Component tab: 4 fiducials, Finish & save)")
    want = COMPONENT_KIND[assembly_type]
    if comp_result.get("kind") != want:
        raise AssemblyError("a %s needs a %s on top, the chosen component is a %s"
                            % (assembly_type, want, comp_result.get("kind", "?")))
    try:
        sel = pickplace.selection(slot, position, comp_result, assembly_tray=tray_result.get("tray"))
        thickness_mm = dispense._thickness(thickness_mm)
        glue = dispense.plan(tray_result, sel["pos"], thickness_mm, pattern=assembly_type, z_up_sign=z_up_sign,
                             allow_unmeasured=allow_unmeasured, clearance_mm=clearance_mm, silicon=silicon,
                             slot=sel["slot"])
        put = pickplace.put_target(sel["put_row"])
        part = pickplace.component_target(comp_result)
        place = pickplace.place_target(tray_result, sel["pos"], thickness_mm, pattern=assembly_type,
                                       z_up_sign=z_up_sign, allow_unmeasured=allow_unmeasured)
    except (pickplace.PickPlaceError, dispense.DispenseError) as e:
        raise AssemblyError(str(e))
    return {"type": assembly_type, "tray": str(tray_result["tray"]), "tray_result": tray_result,
            "comp_result": comp_result, "selection": sel, "thickness_mm": thickness_mm,
            "glue": glue, "put": put, "part": part, "place": place}


def describe(p, z_up_sign=-1, start_z=None):
    """Text of the whole sequence (for the plan display and the first confirmation)."""
    start_z = start_z or {}
    sel, c, g = p["selection"], p["comp_result"], p["glue"]

    def at(t, key):
        z = start_z.get(key)
        typed = z is not None
        z = z if typed else pickplace.default_start_z(t[2], z_up_sign)
        return "X %.3f Y %.3f, lowering from Z %.3f%s" % (t[0], t[1], z, " (typed)" if typed else "")

    rows = ["%s: tray %s position %d, table slot %d; thickness %.3f mm%s"
            % (p["type"], p["tray"], sel["pos"], sel["slot"], p["thickness_mm"],
               "; silicon %g um%s under the glue" % (g["silicon_um"], " + %g um tape" % g["tape_um"] if g.get("tape_um")
                                                      else "") if g.get("silicon_um") is not None else ""),
            "1 glue: %d lines, glue Z %.3f, pressure %g (tray measured %s)%s"
            % (len(g["lines"]), g["glue_z"], g["settings"]["line_pressure"], g["tray_time"][11:] or "?",
               ("  !! TEST: tip raised %g mm" % g["clearance_mm"]) if g["clearance_mm"] else ""),
            "2 PUT: fixture row %d, %s" % (sel["put_row"], at(p["put"], "put")),
            "3 part: %s, component tray %s %s, %s" % (c.get("kind"), c.get("component_tray", "?"),
                                                     c.get("slot", "?"), at(p["part"], "comp")),
            "4 place: %s; o-ring line %d stays on" % (at(p["place"], "place"), sel["ring_line"]),
            "  %s: in the glue and the place" % dispense.corrections_text(g),
            "5 home: Z up, then home (no park at X 625 Y 300)"]
    rows += ["!! " + w for w in sel["warnings"]]
    return "\n".join(rows)


def run(g, p, say=None, ask=None, stop=None, start_z=None, checklist=True):
    """Run one plan from plan(): run_many with one position. Returns {"contact": {...},
    "glue_to_place_s": ...}."""
    r = run_many(g, [p], say=say, ask=ask, stop=stop, start_z=start_z, checklist=checklist)
    one = r["positions"][0]
    return {"contact": one["contact"], "glue_to_place_s": one["glue_to_place_s"]}


def where(p):
    return "slot %d pos %d (tray %s)" % (p["selection"]["slot"], p["selection"]["pos"], p["tray"])


def check_many(plans):
    """Several plans for one run: one assembly type, each (slot, position) once."""
    if not plans:
        raise AssemblyError("choose at least one position (slot 1/2, position 1/2)")
    types = {p["type"] for p in plans}
    if len(types) > 1:
        raise AssemblyError("one assembly type per run (chosen: %s)" % ", ".join(sorted(types)))
    keys = [(p["selection"]["slot"], p["selection"]["pos"]) for p in plans]
    if len(set(keys)) != len(keys):
        raise AssemblyError("a position is chosen twice")
    return plans


def _head_holds(g):
    """The bellows head's tool vacuum (PUT or part) is ON: nothing may be retried or skipped."""
    if g.dry_run:
        return False
    v = g.valves()
    return any(v.get(pickplace.TOOL[k][0]) for k in ("primary", "secondary"))


def run_many(g, plans, say=None, ask=None, stop=None, start_z=None, checklist=True, glue=True,
             pause=None, stage=None, after_glue=None):
    """Assemble several positions in one run (operator 2026-11-24), with the trays and the
    components already measured: the checklist (safe mode), every tray and component held,
    the silicon center checks, Secure syringe once, the glue on every position, Remove syringe
    once, then pick and place on every position in the same order, then Z up and home.
    glue=False: the same without Secure syringe, the glue and Remove syringe (operator 2026-12-04:
    the Pick & place tab's "Pick & place all", e.g. after a Dispense tab run).

    checklist=False: no "Assembly: before the glue" question (operator 2026-11-17: only in safe
    mode; a regular run stops only for Secure syringe, Remove syringe (after the glue, at the
    syringe spot; operator 2026-11-21) and Check o-ring for every part).

    A pick and place that fails after the glue: with nothing held by the head, the operator
    chooses Retry (that position again), Skip (on to the next) or Stop; otherwise it stops.
    ask(title, text) -> bool: the operator's dialogs (None: no dialogs, e.g. a dry run).
    stop() -> True: stop before the next step (and between glue lines).
    start_z: {"put"/"comp"/"place": Z or None} where the slow lowering starts (None: default).
    pause(next_step): called before each step (and between glue positions), before stop(): the
    GUI's Pause waits there until Resume (operator 2026-12-06). stage(what, plan=None): "glue" or
    "pick and place" starts (the GUI shows its tab). after_glue(plans): after Remove syringe, before
    any pick and place (the GUI's webcam pictures of the glue, 2026-12-06); its errors never stop
    the run, except ABORT.
    Returns {"positions": [{"slot", "pos", "contact", "glue_to_place_s", "skipped"}],
    "oring": {"valves", "minutes", "homed_at", "where", "type"}} (the GUI's o-ring clock, 2026-12-10)."""
    say = say or (lambda t: None)
    stop = stop or (lambda: False)
    stage = stage or (lambda what, p=None: None)
    start_z = start_z or {}
    plans = check_many(list(plans))
    p0 = plans[0]
    up = getattr(g.cfg, "z_up_sign", 1)
    names = ", ".join(where(p) for p in plans)
    if ask is not None and not g.dry_run and checklist and not glue:
        parts = "\n".join("  %s: %s on component tray %s %s, PUT fixture row %d"
                          % (where(p), p["comp_result"].get("kind"), p["comp_result"].get("component_tray", "?"),
                             p["comp_result"].get("slot", "?"), p["selection"]["put_row"]) for p in plans)
        if not ask("Pick and place: before starting",
                   "%s, %s (no glue)\n\n"
                   "- base plate(s) in place, vacuum ON\n"
                   "- parts inspected (pygantry turns their vacuum on and checks the seal):\n%s\n"
                   "- PUTs in the fixture\n"
                   "- the syringe is off the head\n\n"
                   "OK: %spick and place." % (p0["type"], names, parts,
                                              "the silicon center check, " if components.is_sensor(p0["comp_result"])
                                              else "")):
            raise AssemblyError("not started (checklist not confirmed)")
    elif ask is not None and not g.dry_run and checklist:
        parts = "\n".join("  %s: %s on component tray %s %s, PUT fixture row %d"
                          % (where(p), p["comp_result"].get("kind"), p["comp_result"].get("component_tray", "?"),
                             p["comp_result"].get("slot", "?"), p["selection"]["put_row"]) for p in plans)
        ok = ask("Assembly: before the glue",
                 "%s, %s\n\n"
                 "- base plate(s) in place, vacuum ON\n"
                 "- protective paper removed from the base plate(s) (if any)\n"
                 "- parts inspected (pygantry turns their vacuum on and checks the seal):\n%s\n"
                 "- PUTs in the fixture\n"
                 "- epoxy mixed and loaded into the syringe (a dummy run: empty syringe)\n%s\n"
                 "OK: %sSecure syringe, the glue, Remove syringe, then pick and place."
                 % (p0["type"], names, parts,
                    ("!! TEST: the glue tip is raised %g mm above LabVIEW's height\n" % p0["glue"]["clearance_mm"])
                    if p0["glue"]["clearance_mm"] else "",
                    "the silicon center check, " if components.is_sensor(p0["comp_result"]) else ""))
        if not ok:
            raise AssemblyError("not started (checklist not confirmed)")
    for p in plans:
        g.log.info("ASSEMBLY start%s: %s", "" if glue else " (pick and place only, no glue)",
                   describe(p, up, start_z).replace("\n", " | "))
    say("assembly: %s, %s%s" % (p0["type"], names, "" if glue else " (pick and place only, no glue)"))
    # each position's pick and place: "todo", "busy", "done", "skipped" or "stopped" (the Pick & place
    # tab's row, as the glue's; operator 2026-12-06)
    g.pp_positions = {_slot_pos(p): "todo" for p in plans}

    glued = []

    def check(next_step):
        if pause is not None:
            pause(next_step)                       # Pause: waits here until Resume
        if stop():
            raise AssemblyError("stopped by the operator before %s%s" % (
                next_step, "; the glue is on %s" % (", ".join(glued) if len(plans) > 1 else "the base plate")
                if glued else ""))

    check("holding the trays and the component")
    for slot in sorted({p["selection"]["slot"] for p in plans}):
        pickplace.hold_trays(g, slot, say=say)                              # both trays, all the way through
    hb = {}
    for p in plans:                    # a silicon: sealed before anything moves; a hexaboard: ON and go
        kind = p["comp_result"].get("kind") or COMPONENT_KIND.get(p["type"])
        pickplace.hold_component(g, p["selection"]["comp_line"], say=say, kind=kind)
        if pickplace.is_hexaboard(kind):
            sel = p["selection"]
            hb[sel["comp_line"]] = "component tray %s pos %d (slot %d, line %d)" % (
                p["comp_result"].get("component_tray", "?"), sel["pos"], sel["slot"], sel["comp_line"])
    if hb:                             # not sealed: named, the operator confirms (2026-12-06)
        try:
            pickplace.hexaboard_seal_warning(g, hb, ask=ask, say=say, stop_note=(
                "nothing glued or moved yet" if glue else "no pick and place done yet"))
        except pickplace.PickPlaceError as e:
            raise AssemblyError(str(e))
    for p in plans:
        cc = p["comp_result"].get("center_check") or {}
        if components.is_sensor(p["comp_result"]) and not cc.get("ok"):
            check("the silicon center check")
            components.check_center(g, p["comp_result"], ask=ask, say=say)  # before any glue
        elif components.is_sensor(p["comp_result"]):                       # done right after measuring
            say("silicon center check: done after the fiducials (%s, %s)" % (cc.get("how", "?"), cc.get("time", "?")))
        c1 = p["comp_result"].get("ch1_check") or {}
        if components.is_sensor(p["comp_result"]) and not c1.get("ok") and components.ch1_status(p["comp_result"]):
            check("the CH1 check")                                        # (only with a reference picture)
            components.check_ch1(g, p["comp_result"], ask=ask, say=say)    # before any glue
    if glue:
        check("the glue")
        stage("glue")
        ends = dispense.run_many(g, [p["glue"] for p in plans], say=say, stop=stop, ask=ask,
                                 remove=False, pause=pause)                 # Secure syringe first
        glued = [where(p) for p in plans]
        check("removing the syringe")
        dispense.remove_syringe(g, p0["glue"], ask=ask, say=say)           # operator 2026-11-21
        if after_glue is not None:                 # the webcam's pictures of the glue (2026-12-06)
            check("the pictures of the glue")
            try:
                after_glue(plans)
            except Exception as e:                 # never stops the run, except ABORT
                if not g.armed and not g.dry_run:
                    raise
                g.log.error("assembly: glue pictures failed: %s", e)
                say("assembly: glue pictures not taken (%s); going on" % e)
    else:
        ends = [None] * len(plans)

    out = []
    try:
        _pick_and_place_all(g, plans, ends, out, glue, check, say, ask, start_z, stage)
    except BaseException:
        for k, v in g.pp_positions.items():
            if v == "busy":
                g.pp_positions[k] = "stopped"
        raise
    finish(g, say=say)
    homed_at = time.time()
    placed = [p for p, r in zip(plans, out) if not r["skipped"]]
    minutes = oring_minutes(p0["type"])
    if ask is not None and not g.dry_run:
        # operator 2026-12-10: after the home, the component trays' hold-down OFF, with the operator's
        # OK (only the component trays: the assembly trays stay ON under the curing parts)
        comp = [pickplace.tray_lines("component", s)[0] for s in sorted({p["selection"]["slot"] for p in plans})]
        trays = "component trays" if len(comp) > 1 else "component tray"
        ring_word = "o-rings" if len(placed) > 1 else "o-ring"
        if ask("Assembly done",
               "Placed: %s%s.\n"
               "Their %s (line %s) hold the PUTs while the glue cures; the o-ring clock\n"
               "window asks to release %s %d min from now.\n\n"
               "Turn OFF the %s vacuum now?\n  %s\nThe assembly trays stay ON.\n\n"
               "OK: turn it off.  Cancel: leave it on."
               % (", ".join(where(p) for p in placed) or "nothing",
                  "; SKIPPED: " + ", ".join(where(p) for p, r in zip(plans, out) if r["skipped"])
                  if len(placed) < len(plans) else "",
                  ring_word, ", ".join(str(p["selection"]["ring_line"]) for p in placed),
                  "them" if len(placed) > 1 else "it", minutes,
                  trays, "\n  ".join(comp))):
            for v in comp:
                g.valve(v, False)
            say("assembly: component tray vacuum OFF (%s), the operator's OK; the assembly trays stay ON"
                % ", ".join(comp))
        else:
            say("assembly: component tray vacuum left ON (the operator)")
    rings = [pickplace.region_lines(g.cfg, 1, p["selection"]["ring_line"])[0] for p in placed]
    return {"positions": out,
            "oring": {"valves": rings, "minutes": minutes, "homed_at": homed_at,
                      "where": ", ".join(where(p) for p in placed), "type": p0["type"]}}


# How long the o-ring vacuum holds the PUTs after the home before pygantry asks to release it
# (operator 2026-12-10: "for protomodule, 5 mins; for module, 20 mins"; the operator confirms).
ORING_HOLD_MIN = {"Protomodule LD Full": 5, "Module LD Full": 20}


def oring_minutes(typ):
    return ORING_HOLD_MIN.get(typ, 20 if "proto" not in str(typ).lower() else 5)


def _slot_pos(p):
    return int(p["selection"]["slot"]), int(p["selection"]["pos"])


def _pick_and_place_all(g, plans, ends, out, glue, check, say, ask, start_z, stage):
    """Pick and place on every position in order (retry / skip / stop on a failure); out gets one
    result per position; g.pp_positions follows."""
    for p, t_glue in zip(plans, ends):
        sel = p["selection"]
        stage("pick and place", p)
        g.pp_positions[_slot_pos(p)] = "busy"
        while True:
            try:
                contact = _pick_and_place(g, p, check, say, ask, start_z)
                dt = None if t_glue is None else time.monotonic() - t_glue
                after = "" if dt is None else " %.0f s after its glue" % dt
                g.log.info("ASSEMBLY %s placed%s; contacts PUT %.3f, part %.3f, place %.3f",
                           where(p), after, contact["put"], contact["part"], contact["place"])
                say("assembly: %s placed%s" % (where(p), after))
                out.append({"slot": sel["slot"], "pos": sel["pos"], "contact": contact, "glue_to_place_s": dt,
                            "skipped": False})
                g.pp_positions[_slot_pos(p)] = "done"
                break
            except pickplace.PickPlaceError as e:
                g.log.error("ASSEMBLY %s: %s", where(p), e)
                if ask is None or g.dry_run or _head_holds(g):
                    raise AssemblyError("%s: %s%s" % (where(p), e, "; the head still holds the PUT or the part: "
                                                                    "finish by hand (Pick & place tab)"
                                                      if _head_holds(g) else ""))
                if ask("Retry %s?" % where(p), "%s failed:\n%s\n\nThe head holds nothing.\n"
                       "OK: retry this position (PUT, part, place).\nCancel: skip it or stop (next question)."
                       % (where(p), e)):
                    continue
                if ask("Skip %s?" % where(p), "OK: skip %s%s and go on with the next position."
                       "\nCancel: stop the run here." % (where(p), " (its glue stays on)" if glue else "")):
                    say("assembly: %s SKIPPED: %s" % (where(p), e))
                    out.append({"slot": sel["slot"], "pos": sel["pos"], "contact": None, "glue_to_place_s": None,
                                "skipped": True, "error": str(e)})
                    g.pp_positions[_slot_pos(p)] = "skipped"
                    break
                raise AssemblyError("%s: %s (stopped by the operator)" % (where(p), e))


def _pick_and_place(g, p, check, say, ask, start_z):
    """PUT, part, place for one plan; the stop checks between the steps."""
    sel = p["selection"]
    contact = {}
    check("picking up the PUT")
    contact["put"] = pickplace.pick_up_put(g, sel["put_row"], say=say, start_z=start_z.get("put"))
    check("picking up the part")
    contact["part"] = pickplace.pick_up_component(g, p["comp_result"], sel["comp_line"], say=say, ask=ask,
                                                  start_z=start_z.get("comp"))
    check("placing")       # the part is held by the PUT: stopping here keeps holding it
    contact["place"] = pickplace.put_down(g, p["tray_result"], sel["pos"], sel["slot"], p["thickness_mm"],
                                          say=say, pattern=p["type"], start_z=start_z.get("place"),
                                          allow_unmeasured=g.dry_run or getattr(g, "is_simulated", False))
    return contact


def finish(g, say=None):
    """The last move: Z up to the travel height, then home (Z first, alone; then X, U, Y).
    LabVIEW's Run.vi parks at X 625 Y 300 instead; the operator homes after every assembly
    anyway (2026-11-17), so pygantry homes straight from the place (operator 2026-11-21)."""
    say = say or (lambda t: None)
    if g.cfg.travel_z is not None and g._head_below_travel(g.positions()):
        g._move_now({"z": float(g.cfg.travel_z)}, speed=g.z_travel_speed(g.cfg.travel_z))
    say("assembly: homing")
    t0 = time.monotonic()
    g.home()
    not_homed = [a.upper() for a, s in g.status().items() if not s.homed]
    say("assembly: homed in %.1f s%s" % (time.monotonic() - t0,
                                         "; NOT homed: " + ", ".join(not_homed) if not_homed else ""))
