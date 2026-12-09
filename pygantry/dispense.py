"""Glue dispensing, exactly as TTU's LabVIEW Sensor Dispense (proven settings; operator
2026-11-13: keep it identical to LabVIEW). Two assembly types: Module LD Full and Protomodule
LD Full, each with its own path, timing file, pressure and glue speed.

This module reads TTU's files from assembly_data/ (pygantry's copy) and does what LabVIEW's
Sensor Dispense Build.vi + Add Tip Offset.vi + Go.vi do:

  Glue Pattern Data/Sensor Dispense/<pattern>/Coordinates.txt
      rows "type cw/ccw centerX centerY x1 y1 x2 y2"; type 3 = a straight glue line from
      (x1, y1) to (x2, y2), in mm relative to the part center; type 0 rows separate lines.
      (Legend: CAD Template.xls: "Cell Count | 0 cw, 1 ccw | Center X | Center Y | ... |
      Point 1 | Point 2".) TTU's two LD Full patterns are straight lines only.
  Glue Pattern Data/Sensor Dispense/<pattern>/Timing/<glue speed>.<move speed>.<Z height>.txt
      (e.g. 20.300.30), with two numbers per line (ms): the line's time to go down and its time
      to dispense, measured at those settings. The name's three numbers are most likely the glue
      speed (mm/s), the speed between lines (mm/s) and the waiting height above the glue (mm):
      300 and 30 match LabVIEW's Move Speed and Z height for both types. No file says so
      (2026-12-09); pygantry uses only the glue speed from the name.
  Coordinate Data/Tool Offsets/Dispense Tip Offset.txt
      the syringe tip relative to the camera's focal point: X Y Z (mm).

Settings (LabVIEW, read from the block diagrams 2026-11-12), see SETTINGS below. The line
pressures are the operator's, not Default Settings.vi's (operator 2026-12-04: module 19.5 psi,
protomodule 12.5 psi; 23 and 14.5 from 2026-11-24, 19.5 and 12 from 2026-11-16; LabVIEW's
constants are 18.5 and 11.5):
  Default Settings.vi, "Module LD Full" case: Line Pressure 18.5, tip adjustment -0.35,
      pattern Sensor Dispense\\LD_Full_Module; glue speed 15 (the module case of the
      protomodule/module switch; timing file 15.300.30.txt); move speed 300. pygantry glues the
      module at 20 mm/s (operator 2026-12-09), with the file's times rescaled (rescale_timing).
  Default Settings.vi, "Protomodule LD Full" case: Line Pressure 11.5, tip adjustment -0.35,
      pattern Sensor Dispense\\LD_Full_ProtoModule; glue speed 20 (timing file 20.300.30.txt);
      move speed 300.
  Z Settings.vi: Z height 30 ("Originally 16 - 01/23/2023"), Z speed 14.
  Go.vi (Projects/Go.vi, the Sensor Dispense override), per line, with the timing file's
      measured {time to go down, time to dispense}:
        Z Go to the glue height (Increment and Return Immediately both True: it does not wait
            for Z to arrive), then Wait (time to go down - on_lead_ms), then glue ON, then the
            XY line starts at once, while Z may still be finishing its descent. pygantry differs
            here: the line starts when Z has arrived (operator 2026-11-14, after trying Go.vi's
            way: the bead start looked wrong; to be refined with the experts);
        in parallel with the line: Wait (time to dispense - off_lead_ms), then glue OFF.
      A negative wait is 0. The diagram's constants are "End Dispense Delay" 450 and "Start
      Dispense Delay" 740; which feeds which wait is not certain (two wires overlap in the
      exported diagram). Module: off_lead_ms 0, no early stop (operator 2026-11-17). Protomodule:
      on_lead_ms 450 / off_lead_ms 100 (operator 2026-11-24; 450 from 2026-11-14, when the
      glue stopped too early at the line ends with 740).

Placement (Build.vi, read from its block diagram 2026-11-12):
  1. for an even position number (2, 4) the pattern is turned 180 deg (x, y -> -x, -y).
     Positions 1 and 2 are on the first assembly tray, 3 and 4 are positions 1 and 2 of the
     second tray (operator, 2026-11-12), so position 2 of either tray is turned;
  2. each point is turned by the part's angle U (LabVIEW feeds -U to "2D Cartesian
     Coordinate Rotation", i.e. the point turns by +U);
  3. the part center's X, Y is added;
  4. the tip offset is added (Add Tip Offset.vi): the gantry position that puts the syringe
     tip over the point = camera position + offset.
Z: see part 2 below.
"""
import math
import os
import re

from . import config

PATTERN_DIR = os.path.join(config.ASSEMBLY_DATA, "Glue Pattern Data", "Sensor Dispense")
TIP_OFFSET_FILE = os.path.join(config.ASSEMBLY_DATA, "Coordinate Data", "Tool Offsets", "Dispense Tip Offset.txt")

PATTERNS = {"Module LD Full": "LD_Full_Module", "Protomodule LD Full": "LD_Full_ProtoModule"}

# LabVIEW's values for each assembly type (Default Settings.vi, Z Settings.vi, Go.vi)
SETTINGS = {
    "Module LD Full": {
        "line_pressure": 19.5,      # Ultimus pressure, psi: operator 2026-12-04 ("for module, it should
                                    #   be 19.5"; 23 from 2026-11-24, 19.5 from 2026-11-16;
                                    #   Default Settings.vi: 18.5)
        "tip_adjust_mm": -0.35,     # added to Z height: the tip stops 0.35 mm short of the surface
        "glue_speed": 20.0,         # mm/s along a glue line: operator 2026-12-09 ("change glue speed to
                                    #   20mm/s for both module and protomodule"); LabVIEW's is 15
                                    #   (Timing/15.300.30.txt), whose times are rescaled (rescale_timing)
        "move_speed": 300.0,        # mm/s between lines
        "z_height_mm": 30.0,        # the tip waits this far above the glue height (Z Settings.vi)
        "z_speed": 14.0,            # mm/s down and up (Z Settings.vi)
        "on_lead_ms": 450.0,        # glue ON (time to go down - this) after the Z-down starts
        "off_lead_ms": 0.0,         # glue OFF (time to dispense - this) after the line starts: 0 =
                                    #   at the line's measured end, no early stop (operator 2026-11-17:
                                    #   "turn off early stopping for hexaboard, I really don't like it";
                                    #   740 in LabVIEW's diagram, 450 until 2026-11-17)
    },
    "Protomodule LD Full": {
        "line_pressure": 12.5,      # operator 2026-12-04 (14.5 from 2026-11-24, 12 from 2026-11-16;
                                    #   Default Settings.vi, "Protomodule LD Full": 11.5)
        "tip_adjust_mm": -0.15,     # the tip stops 0.15 mm short of the surface: operator 2026-12-09
                                    #   ("for protomodule, lower the dispensing by 200 micron more,
                                    #   increase the z"); LabVIEW's -0.35 (Default Settings.vi)
        "glue_speed": 20.0,         # matches Timing/20.300.30.txt
        "move_speed": 300.0,
        "z_height_mm": 30.0,
        "z_speed": 14.0,
        "on_lead_ms": 450.0,
        "off_lead_ms": 100.0,       # glue OFF 100 ms before the line's measured end (operator
                                    #   2026-11-24; 450 from 2026-11-14 stopped ~470-500 ms early)
    },
}


class DispenseError(RuntimeError):
    pass


def read_lines(pattern):
    """[(x1, y1, x2, y2), ...] relative to the part center, in file order."""
    path = os.path.join(PATTERN_DIR, PATTERNS.get(pattern, pattern), "Coordinates.txt")
    out = []
    with open(path) as f:
        for n, raw in enumerate(f, start=1):
            v = raw.rstrip("\r\n").split("\t")
            if not v or not v[0].strip():
                continue
            kind = int(float(v[0]))
            if kind == 0:
                continue                                  # separator between lines
            if kind != 3:
                raise DispenseError("%s line %d: segment type %d (arc/circle) is not supported yet"
                                    % (path, n, kind))
            x1, y1, x2, y2 = (float(t) for t in v[4:8])
            out.append((x1, y1, x2, y2))
    if not out:
        raise DispenseError("%s: no glue lines" % path)
    return out


def read_timing(pattern):
    """{"speed": mm/s, "move_speed", "z_height_mm", "file", "pairs": [(down ms, dispense ms), ...]}
    from the pattern's Timing/<glue speed>.<move speed>.<Z height>.txt (two numbers per glue line).
    Only "speed" and "pairs" are used; the other two name numbers are shown in summary()."""
    tdir = os.path.join(PATTERN_DIR, PATTERNS.get(pattern, pattern), "Timing")
    files = sorted(f for f in os.listdir(tdir) if re.match(r"^\d+(\.\d+)?\.\d+\.\d+\.txt$", f))
    if len(files) != 1:
        raise DispenseError("%s: expected one <glue speed>.<move speed>.<Z height>.txt, found %s" % (tdir, files))
    name = files[0]
    speed, move, height = name[:-4].rsplit(".", 2)
    with open(os.path.join(tdir, name)) as f:
        nums = [float(t) for t in f.read().split()]
    if len(nums) % 2:
        raise DispenseError("%s: odd number of timing values" % name)
    return {"speed": float(speed), "move_speed": float(move), "z_height_mm": float(height), "file": name,
            "pairs": [(nums[i], nums[i + 1]) for i in range(0, len(nums), 2)]}


def rescale_timing(lines, pairs, file_speed, glue_speed):
    """The timing pairs for glue_speed, from a timing file made for file_speed.

    A timing file's time to dispense is the line's length at the file's speed plus a small extra
    (the out/dispense_timing records to 2026-12-09: +37 ms at 15 mm/s, the module's file, +42 ms
    at 20 mm/s, the protomodule's; the real XY move took length/speed + 77-80 ms from the line
    command at both speeds). For another speed each line keeps its own extra and its length is
    redrawn at the new speed: t = t_file - L / file_speed + L / glue_speed. That puts the glue
    OFF where it is now relative to the line's end (operator 2026-12-09: module at 20 mm/s like
    the protomodule, its file is for 15). The time to go down is unchanged (Z is the same)."""
    if abs(float(file_speed) - float(glue_speed)) <= 1e-9:
        return list(pairs)
    if float(glue_speed) <= 0:
        raise DispenseError("glue speed must be > 0 mm/s")
    out = []
    for (x1, y1, x2, y2), (t_down, t_disp) in zip(lines, pairs):
        length = math.hypot(x2 - x1, y2 - y1)
        out.append((t_down, round(t_disp - 1000.0 * length / float(file_speed)
                                   + 1000.0 * length / float(glue_speed), 1)))
    return out


def tip_offset():
    """(dx, dy, dz) of the syringe tip relative to the camera's focal point, in mm."""
    with open(TIP_OFFSET_FILE) as f:
        v = [float(t) for t in f.read().split()[:3]]
    if len(v) != 3:
        raise DispenseError("%s: expected X Y Z" % TIP_OFFSET_FILE)
    return tuple(v)


def place(lines, center, position, offset=None):
    """Glue lines in gantry XY for the syringe tip: [(x1, y1, x2, y2), ...].

    center: the part center [x, y, z, u] (u in radians), e.g. tray.calculate_centers pos1/pos2.
    position: the position number (1..4); even positions get the pattern turned 180 deg."""
    cx, cy, u = float(center[0]), float(center[1]), float(center[3])
    ox, oy, _ = offset if offset is not None else tip_offset()
    flip = -1.0 if int(position) % 2 == 0 else 1.0
    c, s = math.cos(u), math.sin(u)
    out = []
    for x1, y1, x2, y2 in lines:
        pts = []
        for x, y in ((x1, y1), (x2, y2)):
            x, y = flip * x, flip * y
            pts += [cx + c * x - s * y + ox, cy + s * x + c * y + oy]
        out.append(tuple(pts))
    return out


def summary(pattern="Module LD Full"):
    """Short description of a pattern (for the GUI and logs)."""
    lines = read_lines(pattern)
    t = read_timing(pattern)
    length = sum(math.hypot(x2 - x1, y2 - y1) for x1, y1, x2, y2 in lines)
    s = SETTINGS.get(pattern)
    extra = ("; pressure %g, glue %g mm/s, Z height %g mm at %g mm/s, tip %+g mm"
             % (s["line_pressure"], s["glue_speed"], s["z_height_mm"], s["z_speed"], s["tip_adjust_mm"])) if s else ""
    rescaled = ("; times to dispense rescaled to %g mm/s" % s["glue_speed"]
                if s and abs(t["speed"] - s["glue_speed"]) > 1e-9 else "")
    return ("%s: %d glue lines, %.1f mm of glue; timing %s (glue %g mm/s, moves %g mm/s, Z height %g mm), "
            "%d pairs%s%s"
            % (pattern, len(lines), length, t["file"], t["speed"], t["move_speed"], t["z_height_mm"],
               len(t["pairs"]), rescaled, extra))


# ---------------------------------------------------------------------------------------------
# Part 2: where the glue goes in Z, the per-line plan, and running it.
#
# Z (TTU, Z+ down). The syringe is set on a pedestal at the tray's "syringe" spot (Secure
# Syringe: the tip goes to that spot, the operator presses the syringe onto the pedestal and
# tightens it), so the tip always sits the same distance below the camera's focal point: the
# Z of Dispense Tip Offset.txt (-10.103 mm). The glue height is then:
#
#   pos Z      = TF Z + syringe row Z           (TTU Calculate_Centers)
#   surface Z  = pos Z - thickness               (Carrier Tray Find Workspace.vi:
#                - pedestal height row            Z + (-Thickness) + (Syringe ? 0 : -pedestal))
#   tip Z      = surface Z + tip offset Z
#   glue Z     = tip Z - 0.35                    (Default Settings: Tip Height = Z height - 0.35;
#                                                 protomodule: tip Z - 0.15, operator 2026-12-09)
#   wait Z     = glue Z - 30                     (Z Settings: Z height 30; down at 14 mm/s. LabVIEW
#                                                 live 2026-11-16: wait 53.609, glue 83.609)
#
# Thickness = LabVIEW's "Proposed thickness for assembly dispense" (the stack's Baselayer
# Thickness, from the parts database; "Thickness column options to use for assembly"); it
# depends on the parts, so the operator enters it: the base plate (about 1.6 mm).
# Module: the silicon is on the base plate by then and the glue goes on the silicon, so its
# thickness is added too (operator 2026-11-24): a separate "silicon um" entry, 120 / 200 / 300,
# default 300 (SILICON_DEFAULT_UM), plus the 80 um tape under it (TAPE_UM, operator 2026-12-06).
# The protomodule glue goes on the bare base plate: no silicon, no tape.
#
# Secure syringe: the tip is set on the tray's syringe pedestal at Z = TF Z + syringe row + tip
# offset Z, WITHOUT the thickness (operator 2026-11-16: LabVIEW lowers to about 65.5 on tray 3,
# whatever the parts; pygantry 65.617). The tip is set against the fixed pedestal, so a thicker
# part raises the glue height by its thickness, as it must. (Until 2026-11-16 pygantry also
# subtracted the thickness here; it then cancelled out of the glue height, which put the tip
# about 1.25 mm too low over a 1.6 mm base plate. The runs so far used a 10-20 mm clearance.)
# ---------------------------------------------------------------------------------------------
import threading
import time

from . import tray as _tray

CORRECTIONS = {"Module LD Full": "Corrections_Module_LD_Full.txt",
               "Protomodule LD Full": "Corrections_Protomodule_LD_Full.txt"}


def read_corrections(tray_id, pattern="Module LD Full"):
    """{1: (dx, dy, dz, du_deg), 2: ...} from the tray's Corrections_<type>.txt (Corrections
    Legend.xls: X, Y, Z (always 0), Theta in degrees; one row per position). LabVIEW's Add
    Correction.vi applies them to pick-and-place and, per its own note, to dispensing too."""
    path = os.path.join(_tray.TRAY_DIR, str(tray_id), CORRECTIONS[pattern])
    out = {}
    if not os.path.exists(path):
        return out
    with open(path) as f:
        rows = [l.split() for l in f if l.strip()]
    for i, r in enumerate(rows, start=1):
        out[i] = tuple(float(t) for t in r[:4])
    return out


def glue_center(tray_result, position, thickness_mm, pattern="Module LD Full", z_up_sign=-1,
                corrections=True, allow_unmeasured=False):
    """[x, y, surface_z, u] of the glue surface's center for position 1 or 2 of a measured tray.

    tray_result: TraySession.result of the tray's TF/BF measurement in this session (needs
    "tray", "centers", "pedestal_heights"); the tray fiducials are measured before every
    dispense. surface_z is in camera-focus terms (where the camera would focus on the top of
    the part). thickness_mm: LabVIEW's Thickness (see above). allow_unmeasured: accept a
    dry-run/simulated result (simulator, previews)."""
    position = int(position)
    if position not in (1, 2):
        raise DispenseError("position must be 1 or 2 of the tray (3/4 = 1/2 of the second tray)")
    if not allow_unmeasured and (tray_result.get("dry_run") or tray_result.get("simulated")):
        raise DispenseError("tray %s was not measured on the gantry (dry-run/simulated result)"
                            % tray_result.get("tray"))
    c = [float(v) for v in tray_result["centers"]["pos%d" % position]]
    thickness_mm = _thickness(thickness_mm)
    ped = (tray_result.get("pedestal_heights") or [None, None])[position - 1]
    if ped is None:
        raise DispenseError("tray %s has no 'pedestal height%d' row" % (tray_result.get("tray"), position))
    x, y, z, u = c
    z = z - float(ped) + z_up_sign * thickness_mm            # Find Workspace.vi
    if corrections:
        dx, dy, dz, du = read_corrections(tray_result["tray"], pattern).get(position, (0.0, 0.0, 0.0, 0.0))
        x, y, z, u = x + dx, y + dy, z + dz, u + math.radians(du)
    return [x, y, z, u]


def _thickness(thickness_mm):
    if thickness_mm is None or str(thickness_mm).strip() == "":
        raise DispenseError("enter the thickness (LabVIEW's 'Proposed thickness for assembly dispense')")
    t = float(thickness_mm)
    if not -5.0 <= t <= 10.0:
        raise DispenseError("thickness %.3f mm looks wrong" % t)
    return t


SILICON_UM = (120, 200, 300)        # the silicon sensors' thicknesses (operator 2026-11-24;
                                    #   as the DB and the sensor IDs: 3 = 120 HD)
SILICON_DEFAULT_UM = 300
SILICON_ON_BASE = ("Module LD Full",)  # the glue goes on the silicon (not on the bare base plate)
TAPE_UM = 80.0                      # the tape under a module's silicon, added to it (operator 2026-12-06:
                                    #   silicon 120 / 200 / 300 + 80 um tape; a protomodule: neither)


def silicon_um(pattern, value=None):
    """The silicon thickness (um) under the glue: for a module, value (blank/None: 300); for a
    protomodule None (the glue is on the bare base plate). 0 is allowed (no silicon, a test)."""
    if pattern not in SILICON_ON_BASE:
        return None
    if value is None or str(value).strip() == "":
        return float(SILICON_DEFAULT_UM)
    try:
        v = float(value)
    except ValueError:
        raise DispenseError("silicon thickness %r: a number in um (%s)" % (value, " / ".join(map(str, SILICON_UM))))
    if not 0.0 <= v <= 1000.0:
        raise DispenseError("silicon thickness %g um looks wrong (%s)" % (v, " / ".join(map(str, SILICON_UM))))
    return v


def tape_um(pattern, silicon=None):
    """The tape under the silicon (um) in the glue height: TAPE_UM for a module with silicon, else 0."""
    si = silicon_um(pattern, silicon)
    return TAPE_UM if si else 0.0


def stack_mm(thickness_mm, pattern, silicon=None):
    """What lies on the pedestal under the glue: the thickness, plus the silicon and its tape for a
    module."""
    si = silicon_um(pattern, silicon)
    return _thickness(thickness_mm) + ((si or 0.0) + tape_um(pattern, silicon)) / 1000.0


def plan(tray_result, position, thickness_mm, pattern="Module LD Full", clearance_mm=0.0,
         z_up_sign=-1, offset=None, corrections=True, allow_unmeasured=False, silicon=None, slot=None):
    """Everything the run needs, computed up front (nothing moves):
    {"center", "glue_z", "wait_z", "lines": [{start, end, t_on_ms, t_off_ms}], "settings", ...}.

    clearance_mm: extra height of the tip above LabVIEW's glue height (0 = as LabVIEW).
    silicon: the silicon thickness in um under a module's glue (blank/None: 300; see
    silicon_um); ignored for a protomodule. slot: the table slot (1/2), for the messages only."""
    if not pattern:
        raise DispenseError("choose the assembly type first (%s): it sets the glue pattern and the pressure"
                            % " or ".join(SETTINGS))
    if pattern not in SETTINGS:
        raise DispenseError("unknown assembly type %r (known: %s)" % (pattern, ", ".join(SETTINGS)))
    s = dict(SETTINGS[pattern])
    off = offset if offset is not None else tip_offset()
    si = silicon_um(pattern, silicon)
    stack = stack_mm(thickness_mm, pattern, silicon)
    center = glue_center(tray_result, position, stack, pattern, z_up_sign, corrections,
                         allow_unmeasured)
    # the tray corrections in that center (shown: operator 2026-12-05 asked whether they are used)
    corr = read_corrections(tray_result["tray"], pattern).get(int(position)) if corrections else None
    lines = read_lines(pattern)
    timing = read_timing(pattern)
    if len(timing["pairs"]) != len(lines):
        raise DispenseError("%s: %d glue lines but %d timing pairs" % (pattern, len(lines), len(timing["pairs"])))
    pairs = rescale_timing(lines, timing["pairs"], timing["speed"], s["glue_speed"])
    if float(clearance_mm) < 0:
        raise DispenseError("clearance must be >= 0 (it only raises the tip)")
    placed = place(lines, center, position, off)
    tip_z = center[2] + off[2]
    glue_z = tip_z + z_up_sign * (-s["tip_adjust_mm"] + float(clearance_mm))
    wait_z = glue_z + z_up_sign * s["z_height_mm"]          # LabVIEW: 30 above the glue height
    out = []
    for (x1, y1, x2, y2), (t_down, t_disp) in zip(placed, pairs):
        out.append({"start": (x1, y1), "end": (x2, y2),
                    # Go.vi: ON wait = TtGD - on_lead_ms, OFF wait = TtD - off_lead_ms; a
                    # negative wait is 0
                    "t_on_ms": max(0.0, t_down - s["on_lead_ms"]),        # after the Z-down move starts
                    "t_off_ms": max(0.0, t_disp - s["off_lead_ms"])})     # after the line move starts
    # sanity: the whole pattern lies on the part
    cx, cy = center[0] + off[0], center[1] + off[1]
    far = max(math.hypot(q[0] - cx, q[1] - cy) for l in out for q in (l["start"], l["end"]))
    if far > 110.0:
        raise DispenseError("a glue point is %.1f mm from the part center (limit 110)" % far)
    try:
        syringe = list(syringe_spot(tray_result, off))
    except (KeyError, TypeError, IndexError):
        syringe = None                                 # no syringe spot measured: refused at Secure syringe
    return {"pattern": pattern, "tray": str(tray_result["tray"]), "position": int(position),
            "slot": int(slot) if slot else None, "syringe": syringe,
            "thickness_mm": float(thickness_mm), "silicon_um": si, "tape_um": tape_um(pattern, silicon),
            "stack_mm": stack,
            "clearance_mm": float(clearance_mm),
            "corrections": list(corr) if corr else None,
            "corrections_file": CORRECTIONS[pattern] if corrections else None,
            "center": center, "tip_offset": tuple(off), "tip_z": tip_z, "glue_z": glue_z, "wait_z": wait_z,
            "lines": out, "settings": s, "timing_file": timing["file"], "timing_pairs": pairs,
            "timing_speed": timing["speed"],
            "tray_time": tray_result.get("time", "")}


def corrections_text(p):
    """The tray corrections in a plan's center (LabVIEW's Corrections_<type>.txt: X, Y, Z, Theta deg)."""
    c = p.get("corrections")
    if not p.get("corrections_file"):
        return "tray corrections: not applied"
    if not c:
        return "tray corrections: none for position %d (%s)" % (p["position"], p["corrections_file"])
    return "tray corrections X %+.3f  Y %+.3f  U %+.4f deg (tray %s %s, row %d)" % (
        c[0], c[1], c[3], p["tray"], p["corrections_file"], p["position"])


def describe(p):
    """Text for the confirmation and the log."""
    s = p["settings"]
    c = p["center"]
    L = p["lines"]
    up = -s["tip_adjust_mm"] + p["clearance_mm"]
    rows = ["%s, tray %s position %d (tray measured %s)" % (p["pattern"], p["tray"], p["position"], p["tray_time"]),
            "part center X %.4f  Y %.4f  U %.4f deg; thickness %.3f mm%s" % (
                c[0], c[1], math.degrees(c[3]), p["thickness_mm"],
                " + silicon %g um%s = %.3f mm" % (
                    p["silicon_um"], " + tape %g um" % p["tape_um"] if p.get("tape_um") else "", p["stack_mm"])
                if p.get("silicon_um") is not None else ""),
            corrections_text(p),
            "tip Z at the part %.3f; glue Z %.3f (tip %.2f mm up%s); wait Z %.3f"
            % (p["tip_z"], p["glue_z"], up,
               ", incl. %.2f mm clearance" % p["clearance_mm"] if p["clearance_mm"] else "", p["wait_z"]),
            "%d lines at %g mm/s, Z down/up at %g mm/s, moves between lines at %g mm/s; pressure %g"
            % (len(L), s["glue_speed"], s["z_speed"], s["move_speed"], s["line_pressure"]),
            "first line (%.4f, %.4f) -> (%.4f, %.4f)" % (L[0]["start"] + L[0]["end"])]
    return chr(10).join(rows)


def secure_syringe(g, p, ask=None, say=None):
    """LabVIEW Secure Syringe, the first step of every glue run (operator, 2026-11-14): the tip
    goes to the tray's syringe spot at the pedestal height (ClearXYZTheta Go: Z up, XY, U to 0,
    Z down); the operator puts the real syringe in its holder, presses it onto the pedestal and
    tightens it, and says it is secured (OK); then Z goes back up. Cancel stops the run there,
    with nothing dispensed. ask(title, text) -> bool: the operator (None: no dialog)."""
    say = say or (lambda t: None)
    if not p.get("syringe"):
        raise DispenseError("tray %s: no syringe spot in its measurement (Secure syringe needs it)" % p["tray"])
    x, y, z = p["syringe"]
    steps = first_move_steps(g, (x, y), {"center": [0, 0, 0, 0.0], "wait_z": z})
    g.confirm("Secure syringe: tray %s syringe spot" % p["tray"],
              "The tip goes to the syringe spot at the pedestal height." + chr(10)
              + "Loosen the syringe first (it must be able to slide up)." + chr(10) + g.describe(steps))
    say("dispense: Secure syringe at the tray %s syringe spot" % p["tray"])
    run_first_move(g, steps, g.cfg.travel_xy_speed or g.cfg.axes["x"].default_speed)
    if ask is not None and not g.dry_run:
        if not ask("Secure syringe",
                   "Put the syringe in its holder and the pedestal under the tip, press the syringe" + chr(10)
                   + "down onto it and tighten it." + chr(10) + chr(10)
                   + "OK: the syringe is secured; the head goes back up and the glue run starts." + chr(10)
                   + "Cancel: stop here (the head stays at the syringe spot, nothing dispensed)."):
            raise DispenseError("syringe not secured: stopped at the syringe spot, nothing dispensed")
    g.log.info("syringe secured at the tray %s syringe spot X %.4f Y %.4f Z %.4f", p["tray"], x, y, z)
    say("dispense: syringe secured")
    glue_clock_start(g)
    if g.cfg.travel_z is not None:
        g._move_now({"z": float(g.cfg.travel_z)}, speed=g.z_travel_speed(g.cfg.travel_z))


def remove_syringe(g, p, ask=None, say=None, then="pick and place starts"):
    """After the glue (operator 2026-11-21: before pick and place; 2026-11-24: at the end of a
    Dispense tab GLUE run too): the head goes over the tray's syringe spot, where Secure syringe
    was, at the travel height (operator 2026-12-04: the same XY is enough, no lowering: the operator
    only takes the syringe away; the height matters for Secure syringe only). Cancel stops there
    (the glue is on the base plate). ask(title, text) -> bool: the operator (None: no dialog).
    then: what follows OK, for the dialog."""
    say = say or (lambda t: None)
    if not p.get("syringe"):
        raise DispenseError("tray %s: no syringe spot in its measurement (Remove syringe needs it)" % p["tray"])
    x, y, _ = p["syringe"]
    steps = first_move_steps(g, (x, y), {"center": [0, 0, 0, 0.0], "wait_z": 0.0})[:-1]     # no Z down
    g.confirm("Remove syringe: tray %s syringe spot" % p["tray"],
              "The head goes over the syringe spot at the travel height (no lowering)." + chr(10)
              + g.describe(steps))
    say("dispense: to the tray %s syringe spot to remove the syringe" % p["tray"])
    run_first_move(g, steps, g.cfg.travel_xy_speed or g.cfg.axes["x"].default_speed)
    if ask is not None and not g.dry_run:
        if not ask("Remove syringe",
                   "The glue is on. Take the syringe off its holder now (pick and place needs it out of the "
                   "way)." + chr(10) + chr(10)
                   + "OK: the syringe is removed; the head goes back up and %s." % then + chr(10)
                   + "Cancel: stop here (the head stays at the syringe spot; the glue is on the base plate)."):
            raise DispenseError("syringe not removed: stopped at the syringe spot after the glue")
    g.log.info("syringe removed at the tray %s syringe spot X %.4f Y %.4f Z %.4f", p["tray"], x, y,
               g.positions()["z"])
    say("dispense: syringe removed")
    if g.cfg.travel_z is not None:
        g._move_now({"z": float(g.cfg.travel_z)}, speed=g.z_travel_speed(g.cfg.travel_z))


def run(g, p, set_pressure=True, say=None, stop=None, ask=None, secure=True, measure=True, remove=None):
    """Run a plan from plan(), as LabVIEW's Sensor Dispense Go.vi does, line by line:

        go to the line start at wait Z (the first line: ClearXYZTheta Go at 300: Z up, XY,
            U to the part's angle (Straighten.vi, 25 deg/s), Z down at 15)
        Z down to glue Z at Z speed; glue ON (time to go down - 450 ms) after it starts
        the line at glue speed; glue OFF (time to dispense - off_lead_ms) after it starts
        Z back up to wait Z
    and at the end Z up to the travel height.

    Every run is a glue run: no dry-run mode (operator 2026-12-03: a test without glue is the same
    run with an empty syringe). The line pressure of the assembly type (module 19.5, protomodule
    12.5) is sent first, as LabVIEW's Go.vi does (set_pressure=False keeps what the unit has).
    stop(): returns True to stop between lines. ABORT stops motion and the glue.
    secure: Secure syringe first (secure_syringe; ask is the operator); run_many and the assembly
    pass False and secure it once themselves.
    remove (default: as secure): Remove syringe at the end (remove_syringe; operator 2026-11-24:
    the Dispense tab's run stopped in the middle of the table). The assembly passes False and
    calls remove_syringe itself, after its own stop check.
    measure: sample the gantry position during each descent and line (_Sampler) and report when
    the motion really starts and ends against glue ON / OFF: out/dispense_timing/ (operator
    2026-11-16: does the glue start and stop early?)."""
    say = say or (lambda s: None)
    stop = stop or (lambda: False)
    if remove is None:
        remove = secure
    if not g.dry_run:
        g._require_dispenser()                          # before anything moves
    if secure:
        secure_syringe(g, p, ask=ask, say=say)          # starts the glue timer
    s = p["settings"]
    L = p["lines"]
    xy_max = min(g.cfg.axes["x"].max_speed, g.cfg.axes["y"].max_speed)
    move_speed = min(s["move_speed"], xy_max)
    z_speed = min(s["z_speed"], g.cfg.axes["z"].max_speed)
    glue_speed = min(s["glue_speed"], xy_max)
    first = L[0]["start"]
    steps = first_move_steps(g, first, p)
    g.confirm("Dispense GLUE: %s, tray %s pos %d" % (p["pattern"], p["tray"], p["position"]),
              describe(p) + chr(10) + "speeds used: glue %g, between lines %g, Z %g mm/s (pygantry limits)"
              % (glue_speed, move_speed, z_speed)
              + chr(10) + "first, to the start of line 1:" + chr(10) + g.describe(steps))
    if not g.dry_run:
        g._require_dispenser()
    if set_pressure:
        g.set_pressure(s["line_pressure"])
        say("dispense: pressure set to %g" % s["line_pressure"])
    if not g.dry_run:
        g.log.info("dispenser parameters: %s", g.dispenser_parameters())
    g.log.info("DISPENSE start: %s", describe(p).replace(chr(10), " | "))
    say("dispense: %d lines" % len(L))

    timers = []
    rows = []                                    # measured timing, one row per line (measure=True)
    measure = measure and not g.dry_run          # dry-run: nothing moves, nothing to measure

    def at(t0, ms, fn):
        """fn() at t0 + ms, in parallel with the move (as LabVIEW's Wait next to its Go): the
        A3200 returns from a coordinated XY move only when the move is done, so the glue-off
        must not wait for that call."""
        t = _Timer(t0, 0.0 if g.dry_run else ms, fn)
        timers.append(t)
        return t

    def finish(t):
        t.join()
        timers.remove(t)

    try:
        run_first_move(g, steps, move_speed)                  # ClearXYZTheta Go at 300
        for i, line in enumerate(L, start=1):
            if stop():
                raise DispenseError("stopped by the operator before line %d" % i)
            if i > 1:
                g._move_now({"x": line["start"][0], "y": line["start"][1]}, speed=move_speed, long_ok=True)
            # Z down; glue on while it is still going down (TtGD - on_lead after the Z-down
            # starts, as Go.vi). Unlike Go.vi, the line starts only when Z has arrived (Go.vi
            # starts it at glue-on, while Z still finishes ~5 mm of its descent; tried
            # 2026-11-14, the bead start looked wrong: back to this until the experts check)
            t0 = time.monotonic()
            zs = _Sampler(g, t0) if measure else None          # where the gantry really is
            on = at(t0, line["t_on_ms"], g.toggle_dispense)
            g._move_now({"z": p["glue_z"]}, speed=z_speed, wait=False)
            g.wait_done(("z",))
            t_zn = time.monotonic()
            if on:
                finish(on)
            # the line; glue off before its end (TtD - off_lead), timed from the line's start, in
            # parallel with the move (the A3200's XY move returns only when it is done)
            t1 = time.monotonic()
            off = at(t1, line["t_off_ms"], g.dispense_off)
            g._move_now({"x": line["end"][0], "y": line["end"][1]}, speed=glue_speed, wait=False, long_ok=True)
            g.wait_done(("x", "y"))
            t_xyn = time.monotonic()
            if off:
                finish(off)
            if zs is not None:
                zs.stop()
                rows.append(_timing_row(i, line, p, zs.samples, t0, t_zn, t1, t_xyn,
                                        on.t_fired if on else t0 + line["t_on_ms"] / 1000.0,
                                        off.t_fired if off else t1 + line["t_off_ms"] / 1000.0,
                                        p["timing_pairs"][i - 1] if p.get("timing_pairs") else (None, None)))
                g.log.info("dispense timing line %d: %s", i, _timing_text(rows[-1]))
            g._move_now({"z": p["wait_z"]}, speed=z_speed)
            say("dispense: line %d/%d done" % (i, len(L)))
        if g.cfg.travel_z is not None:
            g._move_now({"z": float(g.cfg.travel_z)}, speed=g.z_travel_speed(g.cfg.travel_z))
        if rows:
            path = _save_timing(g, p, rows)
            for line in timing_summary(rows):
                say("dispense timing: " + line)
                g.log.info("dispense timing: %s", line)
            say("dispense timing: table %s" % path)
    except BaseException:
        try:
            for t in timers:                  # no glue-on may fire after this
                t.cancel()
            for t in timers:
                t.join(raise_error=False)
            g.dispense_off()
        finally:
            g.log.error("DISPENSE stopped")
            glue_clock_stop(g, say)
        raise
    g.log.info("DISPENSE done: %d lines", len(L))
    say("dispense: done (%d lines)" % len(L))
    if secure:
        glue_clock_done(g, say)
    if remove:
        remove_syringe(g, p, ask=ask, say=say, then="the dispense run ends")
    return True


def where(p):
    """'slot 1 pos 2 (tray 1)' (or 'tray 1 pos 2' when the plan has no slot)."""
    if p.get("slot"):
        return "slot %s pos %d (tray %s)" % (p["slot"], p["position"], p["tray"])
    return "tray %s pos %d" % (p["tray"], p["position"])


def check_targets(targets, need_comp_tray=False):
    """The chosen (slot, position)s of a multi-position run, checked before anything moves
    (operator 2026-11-24: dispense / assemble on several positions in one run). targets: dicts
    {slot, pos, tray, thickness, silicon[, comp_tray]}. Returns them sorted slot, pos."""
    if not targets:
        raise DispenseError("choose at least one position (slot 1/2, position 1/2)")
    seen = set()
    for t in targets:
        key = (int(t["slot"]), int(t["pos"]))
        if key[0] not in (1, 2) or key[1] not in (1, 2):
            raise DispenseError("slot %s pos %s: slot and position are 1 or 2" % key)
        if key in seen:
            raise DispenseError("slot %d pos %d chosen twice" % key)
        seen.add(key)
        if not str(t.get("tray") or "").strip():
            raise DispenseError("slot %d: choose its assembly tray" % key[0])
        if need_comp_tray and not str(t.get("comp_tray") or "").strip():
            raise DispenseError("slot %d: choose its component tray" % key[0])
        try:
            _thickness(t.get("thickness"))
        except (DispenseError, ValueError) as e:
            raise DispenseError("slot %d pos %d: %s" % (key[0], key[1], e))
        silicon_um("Module LD Full", t.get("silicon"))      # a wrong value raises (used for modules only)
    trays = {}
    for t in targets:
        if trays.setdefault(int(t["slot"]), str(t["tray"])) != str(t["tray"]):
            raise DispenseError("slot %s: both positions are on one assembly tray" % t["slot"])
    return sorted(targets, key=lambda t: (int(t["slot"]), int(t["pos"])))


def run_many(g, plans, say=None, stop=None, ask=None, remove=True, measure=True, pause=None):
    """Several positions in one run (operator 2026-11-24): Secure syringe once (at the first
    plan's tray), the glue on each plan in turn, then Remove syringe once (remove=False: the
    caller does it, as the assembly). pause(next_step): between positions, before stop() (the
    GUI's Pause, 2026-12-06; never inside a position's glue). Returns the time
    (time.monotonic) each position's glue ended."""
    say = say or (lambda s: None)
    stop = stop or (lambda: False)
    if not plans:
        raise DispenseError("no position to dispense on")
    if not g.dry_run:
        g._require_dispenser()                          # before anything moves
    # each position's glue: "todo", "busy", "done" or "stopped" (the GUI's colours; 2026-12-03)
    g.glue_positions = {_slot_pos(p): "todo" for p in plans if p.get("slot")}
    secure_syringe(g, plans[0], ask=ask, say=say)       # starts the glue timer
    ends = []
    try:
        for i, p in enumerate(plans):
            if i and pause is not None:
                pause("the glue on %s" % where(p))
            if i and stop():
                raise DispenseError("stopped by the operator before %s%s" % (
                    where(p), "; the glue is on %s" % ", ".join(where(q) for q in plans[:i])))
            if len(plans) > 1:
                say("dispense: %s (%d of %d)" % (where(p), i + 1, len(plans)))
            _glue_mark(g, p, "busy")
            run(g, p, say=say, stop=stop, ask=ask, secure=False, remove=False, measure=measure)
            _glue_mark(g, p, "done")
            ends.append(time.monotonic())
            if i + 1 < len(plans):
                glue_clock_lap(g, say, where(p))
    except BaseException:
        gp = getattr(g, "glue_positions", None) or {}
        for k, v in gp.items():
            if v == "busy":
                gp[k] = "stopped"
        glue_clock_stop(g, say)
        raise
    glue_clock_done(g, say)
    if remove:
        remove_syringe(g, plans[0], ask=ask, say=say, then="the dispense run ends")
    return ends


def _slot_pos(p):
    return int(p["slot"]), int(p["position"])


def _glue_mark(g, p, state):
    gp = getattr(g, "glue_positions", None)
    if gp is not None and p.get("slot"):
        gp[_slot_pos(p)] = state


# ---------------------------------------------------------------- the glue timer (operator 2026-12-03)
# From the syringe secured to the last dispense line done (the glue on the last baseplate/silicon):
# g.glue_clock {"secured", "done", "stopped"} (time.time()), shown on the Dispense and Assembly tabs
# while it runs, said and logged at each position's end and at the last.

def glue_clock_start(g):
    g.glue_clock = {"secured": time.time(), "done": None, "stopped": None}


def _mmss(dt):
    m, sec = divmod(int(round(max(0.0, float(dt)))), 60)
    return "%d:%02d" % (m, sec)


def glue_clock_text(g, now=None):
    """'glue timer 3:25 (running)' / '... (dispense done)' / '... (stopped)', or '' with none."""
    c = getattr(g, "glue_clock", None)
    if not c:
        return ""
    end = c.get("done") or c.get("stopped")
    dt = (end or (now or time.time())) - c["secured"]
    how = "dispense done" if c.get("done") else "stopped" if c.get("stopped") else "running"
    return "glue timer %s min:s since the syringe was secured (%s)" % (_mmss(dt), how)


def glue_clock_lap(g, say, what):
    c = getattr(g, "glue_clock", None)
    if c and not c.get("done") and not c.get("stopped"):
        msg = "glue timer: %s done %s min:s after the syringe was secured" % (what, _mmss(time.time() - c["secured"]))
        g.log.info(msg)
        say("dispense: " + msg)


def glue_clock_done(g, say):
    """The last dispense line done: the time since the syringe was secured (s), said and logged."""
    c = getattr(g, "glue_clock", None)
    if not c or c.get("done") or c.get("stopped"):
        return None
    c["done"] = time.time()
    dt = c["done"] - c["secured"]
    msg = "glue timer: %s min:s (%.0f s) from the syringe secured to the last dispense line done" % (_mmss(dt), dt)
    g.log.info(msg)
    say("dispense: " + msg)
    return dt


def glue_clock_stop(g, say=None):
    c = getattr(g, "glue_clock", None)
    if c and not c.get("done") and not c.get("stopped"):
        c["stopped"] = time.time()
        g.log.warning("glue timer stopped at %s min:s (the dispense did not finish)", _mmss(c["stopped"] - c["secured"]))


class _Timer:
    """Calls fn() at t0 + ms (time.monotonic) in its own thread, unless cancelled first."""

    def __init__(self, t0, ms, fn):
        self.t_due = t0 + ms / 1000.0
        self.fn = fn
        self.error = None
        self.fired = False
        self.t_fired = None
        self._cancel = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def _run(self):
        while not self._cancel.is_set():
            left = self.t_due - time.monotonic()
            if left <= 0:
                break
            time.sleep(min(left, 0.005))
        if self._cancel.is_set():
            return
        try:
            self.fired = True
            self.t_fired = time.monotonic()
            self.fn()
        except BaseException as e:
            self.error = e

    def cancel(self):
        self._cancel.set()

    def join(self, raise_error=True):
        self._th.join(10.0)
        if raise_error and self.error is not None:
            raise self.error


# ---------------------------------------------------------------------------------------------
# Timing measurement (operator 2026-11-16): the log only shows when pygantry NOTICED a move was
# done (the A3200 call returns at the end, then the in-position wait, on a busy PC), which said
# nothing about when the tip really moved. _Sampler reads the position every SAMPLE_S during each
# descent and line; the motion's real start and end are where the position leaves the start /
# reaches the target (TIMING_TOL_MM). Compared with when glue ON / OFF fired.
SAMPLE_S = 0.010
TIMING_TOL_MM = 0.01
TIMING_DIR = os.path.join(config.PYGANTRY_DIR, "out", "dispense_timing")


class _Sampler:
    """Reads g.positions() in its own thread: samples [(time.monotonic(), {axis: pos})], each
    stamped at the middle of its read."""

    def __init__(self, g, t0):
        self.g, self.t0, self.samples = g, t0, []
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._run, daemon=True, name="dispense-sampler")
        self._th.start()

    def _run(self):
        while not self._stop.is_set():
            a = time.monotonic()
            try:
                pos = self.g.positions()
            except Exception:
                pos = None
            b = time.monotonic()
            if pos is not None:
                self.samples.append((0.5 * (a + b), dict(pos)))
            self._stop.wait(SAMPLE_S)

    def stop(self):
        """Stop, with one last reading: the move is done, so the arrival is always seen (the last
        sample of the thread could fall just before it)."""
        self._stop.set()
        self._th.join(2.0)
        a = time.monotonic()
        try:
            pos = self.g.positions()
            self.samples.append((0.5 * (a + time.monotonic()), dict(pos)))
        except Exception:
            pass


def _first(samples, cond, after=None):
    for t, pos in samples:
        if (after is None or t >= after) and cond(pos):
            return t
    return None


def _timing_row(i, line, p, samples, t0, t_zn, t1, t_xyn, t_on, t_off, file_pair):
    """One line's times in ms. Z: from the Z-down command; XY: from the line command."""
    tol = TIMING_TOL_MM
    z0 = samples[0][1]["z"] if samples else None
    gz = p["glue_z"]
    (sx, sy), (ex, ey) = line["start"], line["end"]
    z_start = _first(samples, lambda q: abs(q["z"] - z0) > tol) if z0 is not None else None
    z_end = _first(samples, lambda q: abs(q["z"] - gz) <= tol)
    xy_start = _first(samples, lambda q: math.hypot(q["x"] - sx, q["y"] - sy) > tol, after=t1)
    xy_end = _first(samples, lambda q: math.hypot(q["x"] - ex, q["y"] - ey) <= tol, after=t1)
    ms = lambda a, b: None if a is None or b is None else round(1000.0 * (a - b), 1)
    gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
    return {"line": i, "length_mm": round(math.hypot(ex - sx, ey - sy), 3),
            "file_down_ms": file_pair[0], "file_line_ms": file_pair[1],
            "z_moves_ms": ms(z_start, t0), "z_arrives_ms": ms(z_end, t0), "z_noticed_ms": ms(t_zn, t0),
            "on_ms": ms(t_on, t0), "on_before_z_arrives_ms": ms(z_end, t_on),
            "xy_moves_ms": ms(xy_start, t1), "xy_arrives_ms": ms(xy_end, t1), "xy_noticed_ms": ms(t_xyn, t1),
            "on_before_xy_moves_ms": ms(xy_start, t_on),
            "off_ms": ms(t_off, t1), "off_before_xy_arrives_ms": ms(xy_end, t_off),
            "sample_ms": round(1000.0 * (sum(gaps) / len(gaps)), 1) if gaps else None}


def _timing_text(r):
    f = lambda v: "?" if v is None else "%.0f" % v
    return ("Z down: moves %s, arrives %s (file %s), noticed %s ms; ON %s ms before Z arrives, %s before XY moves; "
            "line: moves %s, arrives %s (file %s), noticed %s ms; OFF %s ms before XY arrives (samples every %s ms)"
            % (f(r["z_moves_ms"]), f(r["z_arrives_ms"]), f(r["file_down_ms"]), f(r["z_noticed_ms"]),
               f(r["on_before_z_arrives_ms"]), f(r["on_before_xy_moves_ms"]), f(r["xy_moves_ms"]),
               f(r["xy_arrives_ms"]), f(r["file_line_ms"]), f(r["xy_noticed_ms"]), f(r["off_before_xy_arrives_ms"]),
               f(r["sample_ms"])))


def timing_summary(rows):
    """Lines of text: the medians over the lines (and the range)."""
    def med(key):
        v = sorted(r[key] for r in rows if r.get(key) is not None)
        if not v:
            return "?"
        m = v[len(v) // 2] if len(v) % 2 else 0.5 * (v[len(v) // 2 - 1] + v[len(v) // 2])
        return "%.0f ms (%.0f to %.0f)" % (m, v[0], v[-1])
    return ["%d lines; medians, with the range (\"before\": a negative time = after):" % len(rows),
            "glue ON before the tip moves along the line: %s; before Z arrives: %s"
            % (med("on_before_xy_moves_ms"), med("on_before_z_arrives_ms")),
            "glue OFF before the line's real end: %s (LabVIEW's design: off_lead 450)" % med("off_before_xy_arrives_ms"),
            "line: the tip moves %s after the command, arrives %s after it; LabVIEW's file: %s"
            % (med("xy_moves_ms"), med("xy_arrives_ms"), med("file_line_ms")),
            "pygantry noticed the line's end %s after the command" % med("xy_noticed_ms")]


def _save_timing(g, p, rows):
    import csv
    import datetime as _dt
    import tempfile
    d = os.path.join(tempfile.gettempdir(), "pygantry_dispense_timing") if getattr(g, "is_simulated", False) \
        else TIMING_DIR
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, "%s_%s_tray%s_pos%d_%s.csv" % (_dt.datetime.now().strftime("%Y%m%d_%H%M%S"),
                                                          p["pattern"].replace(" ", "_"), p["tray"], p["position"],
                                                          "glue"))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return path


U_SPEED = 25.0                       # Straighten.vi: MoveAbs U at 25 deg/s


def first_move_steps(g, xy, p):
    """ClearXYZTheta Go to the first line's start: Z up (Clear.vi), XY, U to the part's angle
    (Straighten.vi: degrees, absolute), Z down to the wait height."""
    steps = []
    if g.cfg.travel_z is not None and g._head_below_travel(g.positions()):
        steps.append({"z": float(g.cfg.travel_z)})
    steps.append({"x": float(xy[0]), "y": float(xy[1])})
    steps.append({"u": math.degrees(p["center"][3])})
    steps.append({"z": float(p["wait_z"])})
    return steps


def run_first_move(g, steps, xy_speed):
    """Send first_move_steps: Z at the travel Z speeds (Clear: up 30; ClearXYZTheta Go: down 15),
    XY at xy_speed, U at 25 deg/s."""
    for st in steps:
        if set(st) == {"z"}:
            g._move_now(st, speed=g.z_travel_speed(st["z"]))
        elif set(st) == {"u"}:
            g._move_now(st, speed=min(U_SPEED, g.cfg.axes["u"].max_speed))
        else:
            g._move_now(st, speed=xy_speed, long_ok=True)


def syringe_spot(tray_result, offset=None):
    """Gantry (x, y, z) that puts the syringe tip on the tray's syringe pedestal (LabVIEW Secure
    Syringe): the syringe center + tip offset. Not the parts' thickness (see the Z notes above)."""
    off = offset if offset is not None else tip_offset()
    sx, sy, sz = (float(v) for v in tray_result["centers"]["syringe"][:3])
    return sx + off[0], sy + off[1], sz + off[2]
