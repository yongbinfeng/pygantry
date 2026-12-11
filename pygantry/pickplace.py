"""Pick and place for modules: the pick-up tool (PUT), a component, the assembly tray.

The Python stand-in for LabVIEW's Routine/Pick and Place/Execute.vi as run by
Assembly/Pick and place sequence.vi (sequence 1, a normal module), read from TTU's block
diagrams on 2026-11-12:

  1. Primary Pick Up  (PUT fixture, Region 3): the bellows head picks up a PUT
  2. Secondary Pick Up (component tray, Region 2): the PUT picks up the component
  3. Put Down All     (assembly tray, Region 1): component + PUT are set down; the PUT stays on
     the assembly, held by the tray position's o-ring vacuum

Every routine (Execute.vi):
  target   = the workspace XYZ theta + tool offset (Add Tool Offset.vi): bellows offset
             (Bellows Tool Offset.txt X Y Z) + PUT thickness (Pick Up Tool Offset.txt, Z) - 0.5,
             i.e. (+29.984, +117.424, -55.0) at TTU. The PUT offset applies to every routine.
  go there = ClearXYZTheta Go: Z up (Clear.vi), XY, theta (Straighten.vi: U = theta in degrees,
             absolute, 25 deg/s), Z down at 15 mm/s
  lower    = Lower Compress Stop.vi: Z down at 2 mm/s until the compression sensor is pressed,
             then stop
  vacuum   = the routine's valve changes, each followed by waiting for its sensor (ReadWait.vi)
  wait     = 500 ms
  retract  = Z to 0 at 15 mm/s; theta to 0 (not after the component pick)

What pygantry adds (LabVIEW has none of these):
  - lowering stops with an error after max_lower_mm without contact (LabVIEW lowers until the
    controller's limit); the approach move stops if the tool is pressed before it arrives;
  - Z offsets measured on the gantry (2026-11-14) replace LabVIEW's single -55 (bellows -12.5,
    PUT -42, -0.5), which put every start 12-46 mm above the real contact; the slow lowering
    starts approach_clearance_mm (10) above the expected contact;
  - every wait for a vacuum to come ON (the head's Tool Primary / Secondary, the o-ring, the tray
    hold-downs, a silicon's component line) keeps checking as LabVIEW does, telling the operator
    every vacuum_timeout_s, and carries on once sealed; ABORT stops it (operator 2026-12-04: two
    runs stopped at the 15 s limit with the seal coming a little later, "as soon as the sensor reads
    ON, carry on"). The waits for a vacuum to read off (releases) still time out after
    vacuum_timeout_s. On any error nothing is released: a held part stays held; a hexaboard's
    component tray line is turned ON and OFF without its sensor checked (operator 2026-12-04:
    hexaboards don't seal well; silicons do);
  - each routine's moves are shown and confirmed first; the contact height is logged next to
    the expected one, so the part heights can be checked.

Uncertain (see SETTINGS): LabVIEW's XY speed is 300 or 100 mm/s by routine (the case labels
were truncated); pygantry uses 300 without a part (PUT pick-up) and 100 with one.
"""
import math
import os
import time

from . import config, dispense
from .safety import SafetyError

TOOL_DIR = os.path.join(config.ASSEMBLY_DATA, "Coordinate Data", "Tool Offsets")
PUT_FIXTURE_FILE = os.path.join(config.ASSEMBLY_DATA, "Coordinate Data", "Pick Up Tool Fixture", "Region 3.txt")

SETTINGS = {
    "xy_speed_no_part": 300.0,      # mm/s, PUT pick-up (LabVIEW Execute speed case "Prima..." = 300)
    "xy_speed_with_part": 100.0,    # mm/s, component pick and place ("Secon..." = 100)
    "z_approach_speed": 15.0,       # ClearXYZTheta Go: MoveAbs Z at 15
    "z_retract_speed": 15.0,        # Execute: Z Go 0 at 15
    "u_speed": 25.0,                # Straighten.vi: MoveAbs U at 25 deg/s
    "lower_speed": 2.0,             # Lower.vi: freerun Z at 2 mm/s
    "extra_tool_z": -0.5,           # Add Tool Offset.vi: Z + PUT offset + (-0.5)
    "wait_after_vacuum_ms": 500.0,  # Execute: Wait 500 after the vacuum transfer
    "delay_after_placing_ms": 500.0,  # Put Down All: "Delay After Placing" 500
    # pygantry only
    # expected contact Z = reference Z + this, per step (measured live 2026-11-14, where the
    # compression sensor came on; replaces LabVIEW's -55 for all three):
    #   PUT: PUT fixture row Z (Region 3.txt, 95)       84.734 - 95.000 = -10.266  (PUT 3)
    #   part: the part's mean fiducial focus Z           55.044 - 63.748 =  -8.704  (hexaboard, comp tray 2 pos 1)
    #   place: tray surface (TF Z + syringe row - pedestal row - thickness, + corrections)
    #                                                    52.456 - 95.535 = -43.079  (tray 4 pos 1, thickness 0.3)
    "contact_z_offset_mm": {"PUT": -10.266, "part": -8.704, "place": -43.079},
    "approach_clearance_mm": 10.0,  # the slow lowering starts this far above the expected contact (operator)
    "max_lower_mm": 50.0,           # no contact after this much lowering -> stop with an error (operator 2026-11-14;
                                    #   capped at the Z limit)
    "lift_slow_mm": 3.0,            # after the component pick, the first mm of the lift slowly
    "lift_slow_speed": 2.0,         #   (LabVIEW lowers the Z ramp rate to 5 for this lift)
    "vacuum_timeout_s": 15.0,
    "poll_s": 0.01,                 # compression sensor polling while moving
}

# LabVIEW pin maps (NI-DAQ Read Pin Map.vi "Extra Valves/Sensors"): position 1..4 of a region
REGION_VALVES = {1: (7, 3, 17, 18), 2: (9, 4, 15, 16)}     # 1: assembly tray o-ring vac, 2: component vac
REGION_SENSORS = {1: (7, 3, 21, 22), 2: (11, 4, 17, 20)}
TOOL = {"primary": ("Tool Primary Valve", "Tool Primary Sensor"),        # bellows head <-> PUT
        "secondary": ("Tool Secondary Valve", "Tool Secondary Sensor")}  # PUT <-> component


class PickPlaceError(RuntimeError):
    """A pick-and-place step stopped. Nothing was released after the reason given."""


# ------------------------------------------------------------------------------- data
def tool_offset():
    """(dx, dy, dz) of LabVIEW's Add Tool Offset.vi (bellows + PUT + -0.5). Only dx, dy are used:
    Z comes from the measured contact_z_offset_mm of each step (LabVIEW's dz, -55, was far off)."""
    with open(os.path.join(TOOL_DIR, "Bellows Tool Offset.txt")) as f:
        bx, by, bz = (float(t) for t in f.read().split()[:3])
    with open(os.path.join(TOOL_DIR, "Pick Up Tool Offset.txt")) as f:
        put_z = float(f.read().split()[0])
    return bx, by, bz + put_z + SETTINGS["extra_tool_z"]


def put_positions():
    """{1: (x, y, z, theta), ...} of the PUT fixture (Pick Up Tool Fixture/Region 3.txt)."""
    with open(PUT_FIXTURE_FILE) as f:
        rows = [l.split() for l in f if l.strip()]
    return {i: tuple(float(t) for t in r[:4]) for i, r in enumerate(rows, start=1)}


def _line_name(pins, channel):
    for n, c in pins.pins:
        if c == channel:
            return n
    raise KeyError("no line on channel %d" % channel)


# The trays' hold-down vacuum, one line per tray (LabVIEW Workspace/Secure-Release Region.vi:
# index = Gantry Region - 1, + 2 for positions 3/4, i.e. the second table slot; the PUT
# fixture, Region 3, has none). Operator 2026-11-14: "region valves are the trays, slot 1 and 2";
# both trays of the slot in use stay ON throughout pick and place and the assembly.
# Checked on the gantry by the operator 2026-11-16: all four lines hold the tray they are labelled for.
TRAY_HOLD = {("assembly", 1): 0, ("component", 1): 1, ("assembly", 2): 2, ("component", 2): 3}


def tray_lines(tray, slot):
    """(valve, sensor) of a tray's hold-down: tray "assembly" or "component", table slot 1/2."""
    i = TRAY_HOLD[(tray, _check_slot(slot))]
    return "Region Valves [%d]" % i, "Region Sensors [%d]" % i


def _hold(g, valve, sensor, what, say):
    """valve ON and its sensor ON (sealed); nothing moves meanwhile. Checked until it seals, however
    long (_wait_on); ABORT stops it: PickPlaceError, the valve stays ON."""
    if not g.dry_run and g.valves().get(valve) and g.sensors().get(sensor):
        say("%s: ON and sealed" % what)
        return True
    say("%s (%s): ON, waiting for the seal" % (what, valve))
    _wait_on(g, valve, sensor, what, say, check="check that it lies flat and the line is connected",
             meanwhile="nothing moves meanwhile", on_abort="the valve stays ON", tag="")
    g.log.info("%s: sealed", what)
    say("%s: sealed" % what)
    return True


def _wait_on(g, valve, sensor, what, say, check, meanwhile, on_abort, tag="pick&place: "):
    """valve ON, then its sensor checked until it reads ON, however long, as LabVIEW's ReadWait
    (operator 2026-12-04: "change the sensor check time to inf"; "as soon as the sensor reads ON,
    carry on". The 15 s limit stopped two runs that day: the o-ring at the first place, the head's
    part vacuum on silicon 101276, and Tool Primary on a module's PUT 1 with the glue out on all
    four; each read ON a little later). Every vacuum_timeout_s without the seal the operator is
    told (check, meanwhile); once sealed it carries on. ABORT (it disarms) stops the wait:
    PickPlaceError, nothing released (on_abort says what stays).
    The message names the other lines that are ON but not sealed (leaking_lines), first: every
    line shares one vacuum supply, so a leak elsewhere can keep this one from sealing (2026-12-04
    and 12-06: the head never sealed on PUT 1 while two hexaboards leaked on their tray lines)."""
    g.valve(valve, True)
    t0 = time.monotonic()
    every = float(SETTINGS["vacuum_timeout_s"])
    told = 0
    while True:
        try:
            g.wait_sensor(sensor, True, timeout_s=min(1.0, every))
        except SafetyError:
            if not g.armed:
                g.log.error("%s%s: ABORT while waiting for its seal", tag, what)
                raise PickPlaceError("%s: ABORT while waiting for its seal; nothing released (%s)" % (what, on_abort))
            n = int((time.monotonic() - t0) // every)
            if n > told:
                told = n
                leaks = leaking_lines(g, exclude=(valve,))
                if leaks:                  # first, so the status line shows them (it is cut at 240)
                    msg = ("%s (%s) not sealed after %.0f s. ON but not sealed: %s: a leak weakens the vacuum "
                           "of every line, the likely cause. Else %s; still checking, %s (ABORT to stop)"
                           % (what, sensor, n * every, ", ".join(leaks), check, meanwhile))
                else:
                    msg = ("%s (%s) not sealed after %.0f s: %s; still checking, %s (ABORT to stop)"
                           % (what, sensor, n * every, check, meanwhile))
                g.log.warning("%s%s", tag, msg)
                say(tag + msg)
            continue
        if told:
            dt = time.monotonic() - t0
            g.log.info("%s%s sealed after %.0f s", tag, what, dt)
            say("%s%s sealed after %.0f s; carrying on" % (tag, what, dt))
        return True


def vacuum_lines(cfg):
    """[(valve, sensor, label)] of every vacuum line that has a sensor: the head (Tool Primary /
    Secondary), the tray hold-downs, the component lines and the o-ring lines."""
    out = [TOOL["primary"] + ("Tool Primary (the PUT on the head)",),
           TOOL["secondary"] + ("Tool Secondary (the part on the PUT)",)]
    for (tray, slot), i in sorted(TRAY_HOLD.items(), key=lambda kv: kv[1]):
        out.append(tray_lines(tray, slot) + ("%s tray hold-down slot %d" % (tray, slot),))
    for region, name in ((2, "component tray %d pos %d (line %d)"), (1, "o-ring slot %d pos %d (line %d)")):
        for n in (1, 2, 3, 4):
            try:
                out.append(region_lines(cfg, region, n) + (name % ((n + 1) // 2, 2 - n % 2, n),))
            except (KeyError, PickPlaceError):        # a line missing from Valves.txt / Sensors.txt
                pass
    return out


def leaking_lines(g, exclude=()):
    """Labels of the lines whose valve is ON but whose sensor reads off: a leak, e.g. a hexaboard
    that doesn't seal on its tray line. Every line shares one vacuum supply, so a leak weakens all
    of them (2026-12-06 test, the head down on PUT 1: no leaking line, sealed in ~1 s; one, slow or
    not within 20 s; two, never; once sealed, it stayed ON when they reopened). [] if unreadable."""
    try:
        valves, sensors = g.valves(), g.sensors()
    except Exception:
        return []
    return [label for v, s, label in vacuum_lines(g.cfg)
            if v not in exclude and valves.get(v) and not sensors.get(s)]


def hold_trays(g, slot, say=None):
    """Both trays of a table slot held down (assembly tray, component tray): ON and sealed before
    anything moves. Turned off only by All valves OFF, or the component tray at the end of an
    assembly with the operator's OK (assembly.run_many, 2026-12-10)."""
    say = say or (lambda t: None)
    for tray in ("assembly", "component"):
        v, s = tray_lines(tray, slot)
        _hold(g, v, s, "%s tray hold-down (table slot %d)" % (tray, int(slot)), say)
    return True


def region_lines(cfg, region, position):
    """(valve name, sensor name) of a region's position (1..4), from LabVIEW's pin map."""
    i = int(position) - 1
    if not 0 <= i < 4:
        raise PickPlaceError("vacuum position must be 1..4")
    return (_line_name(cfg.valves, REGION_VALVES[region][i]), _line_name(cfg.sensors, REGION_SENSORS[region][i]))


# ------------------------------------------------------------------------------- table slots
# Operator, 2026-11-13: the operator picks the table slot (1 or 2) and the position (1 or 2). The
# PUT holder, the component tray and the assembly tray used together are always in the same slot
# and at the same position: PUT position 1 -> component tray position 1 -> assembly tray
# position 1. Vacuum lines 1/2 (component Si/PCB and assembly o-ring) belong to slot 1, 3/4
# to slot 2; the PUT fixture's rows 1/2 (Region 3.txt) to slot 1, rows 3/4 to slot 2 (rows 1-2
# are at X ~220-270, rows 3-4 at X ~1120-1170). Trays 1, 3, 5... usually sit in slot 1, trays
# 2, 4, 6... in slot 2: a tray number that does not match the slot gets a warning, not a stop.
def _check_slot(slot):
    if int(slot) not in (1, 2):
        raise PickPlaceError("table slot must be 1 or 2")
    return int(slot)


def _check_pos(pos, what):
    if int(pos) not in (1, 2):
        raise PickPlaceError("%s position must be 1 or 2 (within the table slot)" % what)
    return int(pos)


def put_row(slot, put_pos):
    """Row of Pick Up Tool Fixture/Region 3.txt (1..4) for PUT position 1/2 in a table slot."""
    return 2 * (_check_slot(slot) - 1) + _check_pos(put_pos, "PUT")


def line(slot, pos):
    """Vacuum line 1..4 (component Si/PCB or assembly o-ring) of position 1/2 in a table slot."""
    return 2 * (_check_slot(slot) - 1) + _check_pos(pos, "tray")


def component_pos(comp_result):
    """Position (1/2) of a measured component on its component tray."""
    return 1 if str(comp_result.get("slot", "pos 1")).strip().endswith("1") else 2


def selection(slot, pos, comp_result=None, component_tray=None, assembly_tray=None):
    """What one pick and place uses, from the table slot and the position (both 1 or 2):
    {"slot", "pos", "put_row", "comp_line", "ring_line", "warnings"}. Raises if the measured
    component is not at that position (the positions must match); tray numbers that do not
    match the slot only give warnings."""
    slot, pos = _check_slot(slot), _check_pos(pos, "the")
    out = {"slot": slot, "pos": pos, "put_row": put_row(slot, pos), "comp_line": line(slot, pos),
           "ring_line": line(slot, pos), "warnings": []}
    if comp_result is not None:
        cpos = component_pos(comp_result)
        if cpos != pos:
            raise PickPlaceError("the chosen part is at position %d of its component tray, but position %d is "
                                 "selected: PUT, component and assembly positions must match" % (cpos, pos))
        component_tray = comp_result.get("component_tray", component_tray)
    for tray, what in ((component_tray, "component tray"), (assembly_tray, "assembly tray")):
        w = tray_slot_warning(tray, slot, what) if tray not in (None, "") else None
        if w:
            out["warnings"].append(w)
    return out


def tray_slot_warning(tray, slot, what="tray"):
    """A warning when a tray's number does not match the table slot (odd -> 1, even -> 2), else None."""
    try:
        usual = 1 if int(tray) % 2 == 1 else 2
    except (TypeError, ValueError):
        return None
    if usual == int(slot):
        return None
    return "%s %s is usually in table slot %d, not %d: is the right tray in the slot?" % (what, tray, usual,
                                                                                          int(slot))


# ------------------------------------------------------------------------------- targets
def put_target(position):
    """Gantry (x, y, z, theta) to pick up the PUT at fixture position 1..4."""
    p = put_positions()
    if int(position) not in p:
        raise PickPlaceError("PUT fixture position %s not in %s" % (position, sorted(p)))
    x, y, z, th = p[int(position)]
    ox, oy, _ = tool_offset()
    return [x + ox, y + oy, z + SETTINGS["contact_z_offset_mm"]["PUT"], math.radians(th)]


def component_target(comp_result):
    """Gantry (x, y, z, theta) to pick up a measured component: its center (mean of the 4
    fiducials, Z = their mean focus height) + tool offset; theta = its angle (rad)."""
    if comp_result is None or "center" not in comp_result:
        raise PickPlaceError("measure the component first (Component tab, 4 fiducials, Finish & save)")
    if comp_result.get("dry_run"):
        raise PickPlaceError("the component result is from a dry-run (not measured)")
    x, y, z, u = (float(v) for v in comp_result["center"])
    ox, oy, _ = tool_offset()
    return [x + ox, y + oy, z + SETTINGS["contact_z_offset_mm"]["part"], u]


def place_target(tray_result, position, thickness_mm, pattern="Module LD Full", z_up_sign=-1,
                 allow_unmeasured=False):
    """Gantry (x, y, z, theta) to set the part down on assembly tray position 1/2: Carrier Tray
    Find Workspace (center Z - pedestal row - thickness) + corrections (Add Correction.vi) + tool
    offset. thickness_mm: what already sits on the pedestal (LabVIEW's "Thickness" input)."""
    x, y, z, u = dispense.glue_center(tray_result, position, thickness_mm, pattern, z_up_sign,
                                      allow_unmeasured=allow_unmeasured)   # Syringe = False: - pedestal
    ox, oy, _ = tool_offset()
    return [x + ox, y + oy, z + SETTINGS["contact_z_offset_mm"]["place"], u]


# ------------------------------------------------------------------------------- motion pieces
def _up(g):
    return getattr(g.cfg, "z_up_sign", 1)


def approach_steps(g, target, clearance_mm):
    """The moves of ClearXYZTheta Go to `target`, stopping clearance_mm higher in Z."""
    x, y, z, th = target
    z_app = z + _up(g) * clearance_mm
    steps = []
    if g.cfg.travel_z is not None and g._head_below_travel(g.positions()):
        steps.append({"z": float(g.cfg.travel_z)})        # Clear.vi: Z up first
    steps.append({"x": x, "y": y})
    steps.append({"u": math.degrees(th)})
    steps.append({"z": z_app})
    return steps


def _run_approach(g, steps, xy_speed, say):
    s = SETTINGS
    for st in steps:
        if set(st) == {"z"} and st is not steps[-1]:
            g._move_now(st, speed=g.z_travel_speed(st["z"]))
        elif set(st) == {"x", "y"}:
            g._move_now(st, speed=xy_speed, long_ok=True)
        elif set(st) == {"u"}:
            g._move_now(st, speed=min(s["u_speed"], g.cfg.axes["u"].max_speed))
        else:
            guarded_z(g, st["z"], s["z_approach_speed"], say)


def _pressed(g):
    return g.compression_pressed()


def _sensor(g, name):
    return bool(g.sensors().get(name))


def guarded_z(g, z, speed, say=None):
    """Z down to `z`, stopping at once (with an error) if the tool is pressed on the way."""
    if g.dry_run:
        return g._move_now({"z": z}, speed=speed)
    if _pressed(g):
        raise PickPlaceError("the compression sensor is already pressed before moving down")
    g._move_now({"z": z}, speed=speed, wait=False)
    _watch(g, z, speed, stop_on_press=True, what="approach")
    g.wait_done(("z",))


def _z_done(g):
    """The controller's MoveDone for Z (live feedback settles a few um off the target, so the
    position alone cannot say the move is over)."""
    st = g.status().get("z")
    return st is None or not st.moving


def _watch(g, z_end, speed, stop_on_press, what):
    """Poll while Z moves to z_end. Returns the Z where the tool was pressed, or None when the
    move ended without a press. On a press during an approach: stop and raise."""
    dist = abs(z_end - g.positions()["z"])
    end = time.monotonic() + dist / speed + 5.0
    while True:
        if _pressed(g):
            g.stop_axes(("z",))
            zc = g.positions()["z"]
            if stop_on_press:
                raise PickPlaceError("the tool touched something during the %s at Z %.3f (expected no contact "
                                     "before Z %.3f): stopped there" % (what, zc, z_end))
            return zc
        zn = g.positions()["z"]
        if abs(zn - z_end) < 0.05 and _z_done(g):     # the controller says the move is done
            return None
        if time.monotonic() > end:
            g.stop_axes(("z",))
            raise PickPlaceError("Z did not reach %.3f during the %s (at %.3f)" % (z_end, what, zn))
        time.sleep(SETTINGS["poll_s"])


def lower_until_contact(g, max_mm=None, say=None):
    """Lower Compress Stop: Z down at 2 mm/s until the compression sensor is pressed; stop.
    Returns the contact Z. Raises if there is no contact within max_mm (pygantry's limit)."""
    s = SETTINGS
    max_mm = s["max_lower_mm"] if max_mm is None else max_mm
    z0 = g.positions()["z"]
    z_end = z0 - _up(g) * max_mm
    # never past the Z range: stop at the limit (the deepest the head may go)
    lo, hi = g.cfg.axes["z"].low, g.cfg.axes["z"].high
    if hi is not None and z_end > hi:
        z_end = float(hi)
    if lo is not None and z_end < lo:
        z_end = float(lo)
    if g.dry_run:
        g._move_now({"z": z_end}, speed=s["lower_speed"])
        return z_end
    if _pressed(g):
        raise PickPlaceError("the compression sensor is already pressed before lowering")
    g._move_now({"z": z_end}, speed=s["lower_speed"], wait=False)
    zc = _watch(g, z_end, s["lower_speed"], stop_on_press=False, what="lowering")
    if zc is None:
        raise PickPlaceError("no contact after lowering %.1f mm (Z %.3f -> %.3f): part or tool missing, or "
                             "the expected height is wrong" % (abs(z_end - z0), z0, z_end))
    g.wait_done(("z",))
    zc = g.positions()["z"]
    g.log.info("contact at Z %.3f (lowered %.3f mm from %.3f)", zc, abs(zc - z0), z0)
    if say:
        say("pick&place: contact at Z %.3f" % zc)
    return zc


def is_hexaboard(kind):
    """A hexaboard (a module's part): its kind, e.g. "LD Full hexaboard"."""
    return "hexaboard" in str(kind or "").lower()


def hold_component(g, vacuum_position, say=None, kind=None):
    """The component tray vacuum ON at this line and sealed (its sensor ON), so the part cannot
    move (operator, 2026-11-14): at the start of the part pick-up and of the assembly, and from
    the tabs' "Component vacuum ON" button right after the part is placed. Nothing moves; a line
    that does not seal is checked until it does (the operator told every vacuum_timeout_s; ABORT
    stops it with PickPlaceError, the valve ON). The base plate's
    vacuum stays manual (it never has to be released during the process).
    kind: the part on the line. A hexaboard: the valve ON and go, its sensor not checked (operator
    2026-12-04: "for HB, there is no need to check"; hexaboards don't seal well). None or a silicon:
    checked as above ("silicon can seal properly")."""
    say = say or (lambda t: None)
    valve, sensor = region_lines(g.cfg, 2, vacuum_position)
    what = "component vacuum line %d" % int(vacuum_position)
    if is_hexaboard(kind):
        g.valve(valve, True)
        g.log.info("%s (%s): ON, hexaboard: seal not checked", what, valve)
        say("%s (%s): ON (hexaboard: the seal is not checked)" % (what, valve))
        return True
    return _hold(g, valve, sensor, what, say)


HB_SETTLE_S = 3.0        # a hexaboard line that seals does so within ~1 s (2026-12-06 test)
HB_LEAKS_PUT_FAILS = 2   # leaking lines from which the head's seal on a PUT failed (2026-12-06 test)


def hexaboard_seal_warning(g, lines, ask=None, say=None, settle_s=None,
                           stop_note="nothing glued or moved yet"):
    """The hexaboard component lines are ON without waiting for their seal (hold_component), so a
    run never stops on them. But every line shares one vacuum supply: with one leaking, the head's
    seal on a PUT was slow; with two, it never came (2026-12-06 test). Operator 2026-12-06: warn,
    naming the trays and positions not sealed, and with a confirmation go ahead.
    lines: {line number 1..4: label}. Waits up to settle_s for them to seal (nothing moves), then
    names those still off; with ask, the operator confirms (Cancel: PickPlaceError, nothing done
    yet). Returns the labels not sealed ([] in a dry run or when the sensors can't be read)."""
    say = say or (lambda t: None)
    if g.dry_run or not lines:
        return []
    sensors = {n: region_lines(g.cfg, 2, n)[1] for n in lines}
    end = time.monotonic() + float(HB_SETTLE_S if settle_s is None else settle_s)
    while True:
        try:
            state = g.sensors()
        except Exception as e:                       # a warning only: never stops the run
            g.log.warning("hexaboard vacuum: sensors not read: %s", e)
            return []
        off = [n for n in sorted(lines) if not state.get(sensors[n])]
        if not off or time.monotonic() >= end:
            break
        time.sleep(0.1)
    if not off:
        say("hexaboard vacuum: %s sealed" % ", ".join(lines[n] for n in sorted(lines)))
        return []
    names = [lines[n] for n in off]
    g.log.warning("hexaboard vacuum NOT sealed: %s", ", ".join(names))
    many = len(off) >= HB_LEAKS_PUT_FAILS
    say("!! hexaboard vacuum NOT sealed: %s%s" % (", ".join(names), (
        ": %d lines leak, the PUT pickup will probably not seal" % len(off)) if many else ""))
    if ask is None:
        return names
    text = ("NOT sealed:\n%s\n\n"
            "The run does not wait for a hexaboard's seal, but every vacuum line shares one supply: "
            "a leaking line weakens the others, the head's seal on the PUT too.\n"
            "%s\n"
            "Reseat the board(s) (press flat) or check the line now if you want; the vacuum stays ON.\n\n"
            "OK: go ahead.   Cancel: stop here (%s)."
            % ("\n".join("  - " + n for n in names),
               ("!! %d lines not sealed: the PUT pickup will probably fail (12-06 test: with two leaking "
                "lines the head never sealed on the PUT).\n" % len(off)) if many else
               "One line: the PUT pickup may be slow to seal.\n", stop_note))
    if not ask("!! Hexaboard vacuum not sealed (%d)" % len(off), text):
        raise PickPlaceError("stopped: hexaboard vacuum not sealed on %s" % ", ".join(names))
    try:
        state = g.sensors()
        still = [lines[n] for n in off if not state.get(sensors[n])]
    except Exception:
        still = names
    g.log.warning("hexaboard vacuum: the operator goes ahead; not sealed now: %s", ", ".join(still) or "none")
    say("hexaboard vacuum: going ahead (operator); not sealed now: %s" % (", ".join(still) or "none"))
    return still


def _vacuum(g, valve, sensor, on):
    g.valve(valve, on)
    g.wait_sensor(sensor, on, timeout_s=SETTINGS["vacuum_timeout_s"])


def _seal_ring(g, valve, sensor, what, say):
    """The o-ring vacuum after a place: ON, and its sensor checked until it seals, then carry on
    (operator 2026-12-04: tray 3 pos 1 sealed only after the 15 s timeout had stopped the run with
    the head down on the glue; "it should keep checking if it is sealed", "if sealed, should
    continue"). Every vacuum_timeout_s without the seal the operator is told (its hose, the PUT
    flat); the head keeps holding the PUT and the part meanwhile. ABORT stops the wait:
    PickPlaceError, nothing released."""
    return _wait_on(g, valve, sensor, what, say, check="check its hose and that the PUT sits flat",
                    meanwhile="the head holds the PUT and the part",
                    on_abort="the head still holds the PUT and the part")


def _sleep_ms(g, ms):
    if not g.dry_run:
        time.sleep(ms / 1000.0)


def _retract(g, straighten=True):
    s = SETTINGS
    g._move_now({"z": float(g.cfg.travel_z if g.cfg.travel_z is not None else 0.0)}, speed=s["z_retract_speed"])
    if straighten:
        g._move_now({"u": 0.0}, speed=min(s["u_speed"], g.cfg.axes["u"].max_speed))


def default_start_z(z_contact, z_up_sign=-1):
    """Default start of the slow lowering: approach_clearance_mm above the expected contact."""
    return float(z_contact) + z_up_sign * SETTINGS["approach_clearance_mm"]


def _start_at(g, t, start_z, what):
    """(target with Z = where the slow lowering starts, the expected contact Z). start_z typed by
    the operator, else approach_clearance_mm (10) above the expected contact."""
    z_lv = float(t[2])                                      # the expected contact
    typed = not (start_z is None or str(start_z).strip() == "")
    z = float(start_z) if typed else default_start_z(z_lv, _up(g))
    lo, hi = g.cfg.axes["z"].low, g.cfg.axes["z"].high
    if (lo is not None and z < lo) or (hi is not None and z > hi):
        raise PickPlaceError("%s: start Z %.3f is outside the Z range %s..%s" % (what, z, lo, hi))
    g.log.info("pick&place %s: start lowering at Z %.3f (%s; expected contact %.3f)", what, z,
               "typed" if typed else "default", z_lv)
    return [t[0], t[1], z, t[3]], z_lv


def _confirm(g, title, what, target, steps, extra=""):
    g.confirm(title, "%s%starget X %.4f  Y %.4f  Z %.4f  U %.3f deg (lowering starts here)%s"
                     "then lower at %g mm/s until the compression sensor trips (at most %g mm)%s%s"
              % (what, chr(10), target[0], target[1], target[2], math.degrees(target[3]), chr(10),
                 SETTINGS["lower_speed"], SETTINGS["max_lower_mm"], chr(10) + extra if extra else "",
                 chr(10) + g.describe(steps)))


# ------------------------------------------------------------------------------- the routines
def pick_up_put(g, position, say=None, start_z=None):
    """1. Primary Pick Up: the bellows head picks up the PUT at fixture position 1..4."""
    hold_trays(g, 1 if int(position) <= 2 else 2, say=say)      # PUT rows 1/2: slot 1, 3/4: slot 2
    say = say or (lambda t: None)
    s = SETTINGS
    t = put_target(position)
    t, z_lv = _start_at(g, t, start_z, 'PUT')
    steps = approach_steps(g, t, 0.0)                 # t[2] is already the start Z
    _confirm(g, "Pick up PUT %s" % position, "Pick up the PUT at fixture position %s" % position, t, steps)
    say("pick&place: PUT %s" % position)
    _run_approach(g, steps, min(s["xy_speed_no_part"], g.cfg.axes["x"].max_speed), say)
    zc = lower_until_contact(g, say=say)
    _report_contact(g, "PUT %s" % position, zc, z_lv)
    valve, sensor = TOOL["primary"]
    _wait_on(g, valve, sensor, "PUT %s on the head" % position, say,  # the bellows head holds the PUT
             check="check that the head sits flat on the PUT and its hose",
             meanwhile="the head stays down on the PUT", on_abort="the head stays down on the PUT, its valve ON")
    _sleep_ms(g, s["wait_after_vacuum_ms"])
    _retract(g)
    say("pick&place: PUT %s picked up" % position)
    return zc


def put_on_head(g):
    """A PUT on the head: its Tool Primary valve or sensor ON."""
    v, s = TOOL["primary"]
    return bool(g.valves().get(v)) or bool(g.sensors().get(s))


def pick_up_component(g, comp_result, vacuum_position, say=None, ask=None, start_z=None):
    """2. Secondary Pick Up: the PUT picks up the measured component; its tray vacuum
    (component tray position 1..4) is released. Never the silicon center check: the PUT is on the
    head by now, and the check takes the camera down to the fiducials' height (2026-12-04: the
    Pick & place tab's Run 1-2-3 drove PUT 2 into silicon 101276 that way, ~10 mm below its
    contact, until the Z axis faulted). It is done after measuring, by the assembly before the
    glue, and by the Pick & place tab before the PUT pick-up."""
    say = say or (lambda t: None)
    hb = is_hexaboard(comp_result.get("kind"))
    hold_trays(g, 1 if int(vacuum_position) <= 2 else 2, say=say)
    hold_component(g, vacuum_position, say=say, kind=comp_result.get("kind"))  # a silicon: sealed first
    s = SETTINGS
    t = component_target(comp_result)
    t, z_lv = _start_at(g, t, start_z, 'part')
    comp_valve, comp_sensor = region_lines(g.cfg, 2, vacuum_position)
    steps = approach_steps(g, t, 0.0)                 # t[2] is already the start Z
    _confirm(g, "Pick up component", "Pick up %s (component tray %s %s); then release %s"
             % (comp_result.get("kind", "component"), comp_result.get("component_tray", "?"),
                comp_result.get("slot", "?"), comp_valve), t, steps)
    if not g.dry_run and not _sensor(g, TOOL["primary"][1]):
        raise PickPlaceError("the PUT is not held (Tool Primary Sensor off): pick up the PUT first")
    say("pick&place: component")
    _run_approach(g, steps, min(s["xy_speed_with_part"], g.cfg.axes["x"].max_speed), say)
    zc = lower_until_contact(g, say=say)
    _report_contact(g, "component", zc, z_lv)
    valve, sensor = TOOL["secondary"]
    _wait_on(g, valve, sensor, "the part on the PUT", say,      # the PUT holds the component
             check="check the part under the PUT (flat, not cracked) and the PUT's hose",
             meanwhile="the head stays down on the part, its tray line still ON",
             on_abort="the head stays down on the part, the PUT held, its tray line still ON")
    if hb:                                            # the component tray lets go: a hexaboard's line
        g.valve(comp_valve, False)                    # OFF and go (operator 2026-12-04: "just release")
    else:
        _vacuum(g, comp_valve, comp_sensor, False)
    _sleep_ms(g, s["wait_after_vacuum_ms"])
    # LabVIEW lifts with a slow Z ramp (ramp rate 5): the first mm slowly, then up
    g._move_now({"z": zc + _up(g) * s["lift_slow_mm"]}, speed=s["lift_slow_speed"])
    _retract(g, straighten=False)
    # the stop with the part hanging on the head: Check o-ring, for a silicon and a hexaboard alike
    # (operator 2026-12-04: "for silicon, ask to confirm o-ring placed correctly"; a badly placed
    # o-ring keeps the place from sealing). LabVIEW's Remove Paper for hexaboards is gone (operator
    # 2026-12-05: one stop, as for the silicon; no separate paper step)
    if ask is not None and not g.dry_run:
        part = "silicon" if "sensor" in str(comp_result.get("kind", "")) else "hexaboard"
        ask("Check o-ring", "Pick and place: the %s is held on the PUT, at the travel height." % part
            + chr(10) + "Check that the o-ring is placed correctly where it goes down next."
            + chr(10) + "Press OK when done.")
    say("pick&place: component picked up")
    return zc


def put_down(g, tray_result, position, table_slot, thickness_mm, say=None, allow_unmeasured=False,
             start_z=None, pattern="Module LD Full"):
    """3. Put Down All: component + PUT set down on assembly tray position 1/2 (in table slot
    1/2); the tray position's o-ring vacuum holds the PUT; the head lets go of PUT and part.
    pattern: the assembly type, whose tray corrections apply (Corrections_<type>.txt)."""
    hold_trays(g, table_slot, say=say)
    say = say or (lambda t: None)
    s = SETTINGS
    thickness_mm = dispense._thickness(thickness_mm)
    t = place_target(tray_result, position, thickness_mm, pattern, z_up_sign=_up(g),
                     allow_unmeasured=allow_unmeasured)
    t, z_lv = _start_at(g, t, start_z, 'place')
    region_pos = 2 * (int(table_slot) - 1) + int(position)
    ring_valve, ring_sensor = region_lines(g.cfg, 1, region_pos)
    steps = approach_steps(g, t, 0.0)                 # t[2] is already the start Z
    warn = tray_slot_warning(tray_result.get("tray"), table_slot, "assembly tray")
    if warn:
        g.log.warning("pick&place: %s", warn)
        say("pick&place: WARNING " + warn)
    _confirm(g, "Place on tray %s pos %s" % (tray_result.get("tray"), position),
             "Set the component + PUT down on assembly tray %s position %s (table slot %s, %s), thickness %.3f mm"
             % (tray_result.get("tray"), position, table_slot, ring_valve, thickness_mm), t, steps,
             extra=("!! WARNING: " + warn) if warn else "")
    if not g.dry_run and not _sensor(g, TOOL["secondary"][1]):
        raise PickPlaceError("no component held (Tool Secondary Sensor off): pick up the component first")
    say("pick&place: place on tray %s pos %s" % (tray_result.get("tray"), position))
    _run_approach(g, steps, min(s["xy_speed_with_part"], g.cfg.axes["x"].max_speed), say)
    zc = lower_until_contact(g, say=say)
    _report_contact(g, "placing", zc, z_lv)
    _sleep_ms(g, s["delay_after_placing_ms"])
    _seal_ring(g, ring_valve, ring_sensor, "tray %s pos %s o-ring" % (tray_result.get("tray"), position),
               say)                                   # the tray holds the PUT (and the part under it)
    for k in ("primary", "secondary"):                # the head lets go of the PUT and the part
        valve, sensor = TOOL[k]
        _vacuum(g, valve, sensor, False)
    _sleep_ms(g, s["wait_after_vacuum_ms"])
    _retract(g)
    say("pick&place: placed; %s stays ON (holds the PUT while the glue cures)" % ring_valve)
    return zc


def _report_contact(g, what, zc, z_expected):
    d = abs(zc - z_expected)
    g.log.info("%s: contact at Z %.3f, expected %.3f (%.3f mm %s)", what, zc, z_expected, d,
               "lower" if _up(g) * (zc - z_expected) < 0 else "higher")
