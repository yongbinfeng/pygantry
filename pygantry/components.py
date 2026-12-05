"""Component tray: measure the 4 fiducials of an LD Full sensor or hexaboard, and compute its
center, rotation, CH1 and ID positions with TTU's own calculate_center().

The Python stand-in for LabVIEW's Component Tray Find Average Center.vi (4-fiducial mode):

1. The last positions: like LabVIEW, the last measurement is the starting point of the next
   one. pygantry keeps it in out/components/comp<tray>_pos<N>_<part>.json (overwritten by each
   measurement); until the first one, the LabVIEW-format file assembly_data/Coordinate
   Data/Component Tray/<folder>/FiducialsLDFullSensor.txt or FiducialsLDFullHB.txt (one line
   per slot, pos 1 and pos 2, 4 fiducials x (X, Y, Z)).
2. For each fiducial, in the file's order: go_to, align (Focus, Detect, Center), record
   (fidsession.FiducialSession; every motion is shown and confirmed).
3. The measured spacing is checked against the nominal fiducial rectangle (TTU
   fiducial_prediction.py: sensor 165.98 x 75.999 mm, hexaboard 160 x 70 mm): the 4 sides
   and the 2 diagonals. The diagonals catch the silicon's look-alike fiducials (about 3 mm
   from CH1 and CH191) measured on both, which leaves the sides almost unchanged.
4. calculate_center() from "Calculate Component Center.py" (the function LabVIEW calls),
   unchanged: center = mean of the 4, rotation = mean of the two side angles (folded to
   +/-15 deg), plus the CH1 and ID positions.
5. The result is saved to out/components/comp<tray>_pos<N>_<part>.json (real gantry only),
   replacing the last one.

File order and LabVIEW's buttons: the 4 points are CH1, CH191, CH8, CH197 for a sensor
(Record CH1/FD1, CH191/FD5, CH8/FD2, CH197/FD4), i.e. FD1, FD5, FD2, FD4 for a hexaboard.
"""
import contextlib
import datetime
import importlib.util
import io
import json
import math
import os

from . import config
from .fidsession import FiducialSession, StepError

COMP_DIR = os.path.join(config.ASSEMBLY_DATA, "Coordinate Data", "Component Tray")
OUT_DIR = os.path.join(config.PYGANTRY_DIR, "out", "components")

TYPES = {
    "LD Full sensor": {"file": "FiducialsLDFullSensor.txt", "names": ("CH1", "CH191", "CH8", "CH197"),
                       "feature": "LD Sensor Fiducial", "size_mm": (165.98, 75.999), "z_range": (74.5, 77.0)},
    "LD Full hexaboard": {"file": "FiducialsLDFullHB.txt", "names": ("FD1", "FD5", "FD2", "FD4"),
                          "feature": "Hexaboard FD", "size_mm": (160.0, 70.0), "z_range": (62.5, 66.0)},
    # z_range: fiducial Z (camera focus) a part of this kind can have on the component trays
    # (measured 2026-11-14..17: sensors 75.7-75.8, hexaboards 63.7-64.2). LabVIEW's start file
    # of component tray 1 has sensor-like Zs (~74.7) for the hexaboard: the camera started
    # 10.5 mm low over a populated board (Gary_the_gantry's module run 2026-11-17).
}
SLOTS = ("pos 1", "pos 2")


class ComponentError(StepError):
    """The component routine stopped. Nothing more was moved after the reason given."""


def folder(tray_id):
    """Component tray number -> its folder under Component Tray: tray 1 is folder "0", tray 2
    is folder "1" (the operator numbers the trays 1 and 2; the sensor measured live on tray 1
    on 2026-11-12 matched folder 0's last record)."""
    return str(int(tray_id) - 1)


def tray_ids(kind="LD Full sensor"):
    """Component tray numbers (1, 2, ...) whose folder has the fiducial file for `kind`."""
    f = TYPES[kind]["file"]
    out = []
    for d in os.listdir(COMP_DIR):
        if d.isdigit() and os.path.isfile(os.path.join(COMP_DIR, d, f)):
            out.append(str(int(d) + 1))
    return sorted(out, key=int)


def last_file(tray_id, kind, slot):
    """out/components/comp<tray>_pos<N>_<part>.json: the last measurement of this part on this
    tray position (one file each, overwritten)."""
    return os.path.join(OUT_DIR, "comp%s_%s_%s.json" % (tray_id, SLOTS[int(slot)].replace(" ", ""),
                                                        kind.split()[-1]))


def last_measurement(tray_id, kind, slot):
    """The last real measurement of this part (all 4 fiducials), or None."""
    r = _read_json(last_file(tray_id, kind, slot))
    m = (r or {}).get("measured") or {}
    if r is None or r.get("dry_run") or r.get("simulated") or r.get("kind") != kind \
            or not all(n in m for n in TYPES[kind]["names"]):
        return None
    return r


def _write_json(path, result):
    """Write `result` to `path` safely: a temporary file, then a swap, so a crash never leaves a
    half-written file."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(result, f, indent=2)
    os.replace(tmp, path)
    return path


def _read_json(path):
    try:
        with open(path) as f:
            r = json.load(f)
    except (OSError, ValueError):
        return None
    r["file"] = path
    return r


def last_record(tray_id, kind, slot):
    """({name: [x, y, z]}, source): where to start looking. Like LabVIEW, the last measurement is
    the starting point of the next one: pygantry's newest saved measurement of this tray, slot
    and part; the LabVIEW-format file only when there is none yet. A Z outside the kind's
    z_range is replaced by the newest pygantry measurement of that kind (any tray), or the
    middle of the range (see check_start_z)."""
    r = last_measurement(tray_id, kind, slot)
    if r is not None:
        rec, src = ({n: list(r["measured"][n]) for n in TYPES[kind]["names"]},
                    "last measured %s" % r.get("time", "?"))
    else:
        rec, src = read_labview_last(tray_id, kind, slot), "%s (LabVIEW record; not measured with pygantry yet)" % \
            TYPES[kind]["file"]
    rec, note = check_start_z(rec, kind)
    return rec, src + ("; " + note if note else "")


def check_start_z(rec, kind):
    """(record, note): the record's Zs if they are plausible for the kind, else the Z of the
    newest pygantry measurement of that kind (any tray and position), or the middle of z_range."""
    lo, hi = TYPES[kind].get("z_range", (-1e9, 1e9))
    zs = [p[2] for p in rec.values()]
    if all(lo <= z <= hi for z in zs):
        return rec, ""
    best, when = None, ""
    try:
        for f in os.listdir(OUT_DIR):
            if f.endswith("_%s.json" % kind.split()[-1]):
                r = _read_json(os.path.join(OUT_DIR, f)) or {}
                m = r.get("measured") or {}
                mz = [v[2] for v in m.values() if len(v) > 2]
                if mz and all(lo <= z <= hi for z in mz) and str(r.get("time", "")) > when:
                    best, when = sum(mz) / len(mz), str(r.get("time", ""))
    except OSError:
        pass
    z = best if best is not None else 0.5 * (lo + hi)
    fixed = {n: [p[0], p[1], z] for n, p in rec.items()}
    return fixed, ("!! start Z %s is not a %s's (%.1f-%.1f): Z %.3f used (%s)"
                   % ("/".join("%.2f" % v for v in zs), kind.split()[-1], lo, hi, z,
                      "the newest %s measured, %s" % (kind.split()[-1], when) if best is not None
                      else "the middle of the range"))


def read_last(tray_id, kind, slot):
    """{name: [x, y, z]} to start from (see last_record)."""
    return last_record(tray_id, kind, slot)[0]


def read_labview_last(tray_id, kind, slot):
    """{name: [x, y, z]} for slot 0 (pos 1) or 1 (pos 2) from component tray `tray_id`'s
    LabVIEW-format file."""
    t = TYPES[kind]
    rows = []
    with open(os.path.join(COMP_DIR, folder(tray_id), t["file"])) as fh:
        for line in fh:
            v = line.split()
            if len(v) >= 12:
                rows.append([float(s) for s in v[:12]])
    if slot >= len(rows):
        raise ComponentError("component tray %s: %s has no line for %s" % (tray_id, t["file"], SLOTS[slot]))
    r = rows[slot]
    return {n: r[3 * i:3 * i + 3] for i, n in enumerate(t["names"])}


def _ttu_calculate_center():
    path = os.path.join(COMP_DIR, "Calculate Component Center.py")
    spec = importlib.util.spec_from_file_location("ttu_calculate_component_center", path)
    mod = importlib.util.module_from_spec(spec)
    with contextlib.redirect_stdout(io.StringIO()):
        spec.loader.exec_module(mod)
    return mod.calculate_center


def calculate_center(points, slot=0):
    """TTU calculate_center on 4 points [[x, y, z] x 4] in file order.
    Returns {"center": [x, y, z, u], "CH1": [x, y, z, 0], "ID": [x, y, z, 0]} (u in radians)."""
    flat = [float(v) for p in points for v in p[:3]]
    with contextlib.redirect_stdout(io.StringIO()):
        center, ch1, ident = _ttu_calculate_center()(flat, slot, 0, 0)
    return {"center": list(center), "CH1": list(ch1), "ID": list(ident)}


def spacing(points):
    """Side lengths of the fiducial rectangle: (p0-p1, p2-p3) and (p0-p2, p1-p3), in mm."""
    d = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1])  # noqa: E731
    return (d(points[0], points[1]), d(points[2], points[3])), (d(points[0], points[2]), d(points[1], points[3]))


def diagonals(points):
    """The two diagonals of the fiducial rectangle: p0-p3 and p1-p2, in mm."""
    d = lambda a, b: math.hypot(a[0] - b[0], a[1] - b[1])  # noqa: E731
    return d(points[0], points[3]), d(points[1], points[2])


def preview(tray_id, kind, slot, here=None):
    last, source = last_record(tray_id, kind, slot)
    lines = ["component tray %s %s, %s (%s):" % (tray_id, SLOTS[slot], kind, source)]
    for n, p in last.items():
        s = "  %-5s X %.3f  Y %.3f  Z %.3f" % (n, p[0], p[1], p[2])
        if here:
            s += "   (%.1f mm away)" % math.hypot(p[0] - here["x"], p[1] - here["y"])
        lines.append(s)
    return lines


class ComponentSession(FiducialSession):
    """One LD Full sensor or hexaboard on a component tray slot: 4 fiducials, then compute()."""

    Error = ComponentError
    LOCAL_MM = 10.0         # no Z travel for moves up to 10 mm on a part (operator 2026-11-16)

    def __init__(self, tray_id, kind, slot, feature=None, cal=None, spacing_tol_mm=0.2, record_tol_um=10.0,
                 say=None):
        if kind not in TYPES:
            raise ComponentError("unknown part type %r (known: %s)" % (kind, ", ".join(TYPES)))
        self.tray, self.kind, self.slot = str(tray_id), kind, int(slot)
        self.NAMES = TYPES[kind]["names"]
        self.spacing_tol_mm = spacing_tol_mm
        FiducialSession.__init__(self, "component tray %s %s %s" % (tray_id, SLOTS[self.slot], kind.split()[-1]),
                                 read_last(tray_id, kind, self.slot), feature or TYPES[kind]["feature"],
                                 cal=cal, record_tol_um=record_tol_um, say=say)

    def compute(self, g, save=True):
        missing = self.missing()
        if missing:
            raise ComponentError("%s: record %s first" % (self.label, ", ".join(missing)))
        pts = [self.measured[n] for n in self.NAMES]
        (a1, a2), (b1, b2) = spacing(pts)
        d1, d2 = diagonals(pts)
        na, nb = TYPES[self.kind]["size_mm"]
        nd = math.hypot(na, nb)
        result = {
            "component_tray": self.tray, "folder": folder(self.tray), "slot": SLOTS[self.slot], "kind": self.kind,
            "time": datetime.datetime.now().isoformat(timespec="seconds"),
            "dry_run": bool(g.dry_run), "simulated": bool(getattr(g, "is_simulated", False)),
            "feature": self.feature, "names": list(self.NAMES), "last_recorded": self.last,
            "measured": dict(self.measured), "recorded_by_eye": sorted(self.manual),
            "spacing_mm": {"long": [a1, a2], "short": [b1, b2], "nominal": [na, nb],
                           "diagonal": [d1, d2], "nominal_diagonal": nd},
        }
        worst = max(abs(a1 - na), abs(a2 - na), abs(b1 - nb), abs(b2 - nb), abs(d1 - nd), abs(d2 - nd))
        result["spacing_mm"]["worst_diff_um"] = 1000 * worst
        if not g.dry_run and worst > self.spacing_tol_mm:
            g.log.warning("%s: fiducial spacing %.4f/%.4f x %.4f/%.4f mm, diagonals %.4f/%.4f, nominal "
                          "%.3f x %.3f (diagonal %.3f)", self.label, a1, a2, b1, b2, d1, d2, na, nb, nd)
            raise ComponentError("%s: fiducial spacing %.3f/%.3f x %.3f/%.3f mm, diagonals %.3f/%.3f, differs "
                                 "from the nominal %.3f x %.3f (diagonal %.3f) by up to %.3f mm (limit %.3f): a "
                                 "look-alike fiducial (silicon: about 3 mm from CH1/CH191), wrong part, or a "
                                 "fiducial recorded out of order?" % (self.label, a1, a2, b1, b2, d1, d2, na, nb, nd,
                                                                      worst, self.spacing_tol_mm))
        result.update(calculate_center(pts, self.slot))
        result["fiducials_txt_line"] = "\t".join("%.6f" % v for p in pts for v in p)
        c = result["center"]
        g.log.info("%s: spacing within %.1f um; center X %.4f Y %.4f Z %.4f U %.4f deg", self.label,
                   1000 * worst, c[0], c[1], c[2], math.degrees(c[3]))
        if save and not g.dry_run:
            result["saved_to"] = _save(result)
        self.result = result
        return result


POINTS = ("center", "CH1", "ID")


def _go_to_point(self, g, which):
    """Validation: move the camera over the computed center, CH1 or ID (after compute()), at
    the part's fiducial height, to check by eye that the result makes sense: the sensor's
    triangle crossing at the center, CH1 where the etching on the tray says it should be.
    A part loaded rotated, or fiducials recorded out of order, shows up here."""
    if self.result is None:
        raise ComponentError("%s: press Finish & save first" % self.label)
    if which not in POINTS:
        raise ComponentError("unknown point %r (known: %s)" % (which, ", ".join(POINTS)))
    p = self.result[which]
    z = self.result["center"][2]                     # mean fiducial Z: the part surface in focus
    steps = g.travel_steps(p[0], p[1], z, local_mm=self.LOCAL_MM)
    g.confirm("%s: go to %s (check)" % (self._title(), which),
              "computed %s, at the fiducials' height%s%s" % (which, chr(10), g.describe(steps)))
    self.say("%s: going to the computed %s" % (self.label, which))
    g.travel_to(p[0], p[1], z, steps=steps)
    g.log.info("%s: at the computed %s X=%.4f Y=%.4f Z=%.4f (check by eye)", self.label, which, p[0], p[1], z)


ComponentSession.go_to_point = _go_to_point


def is_sensor(result):
    """A silicon sensor (the center check and the ID are for sensors only: a hexaboard's center
    is a big hole, hard to judge with the microscope camera)."""
    return "sensor" in str((result or {}).get("kind", "")).lower()


def check_center(g, result, ask=None, say=None):
    """Silicon center check (operator, 2026-11-14): the camera goes to the computed center at
    the fiducials' height; the sensor's triangle must close exactly at the crosshair. Measuring
    a look-alike fiducial (about 3 mm from CH1 or CH191) moves the center visibly.

    Automatic first: the junction where the three lines meet is found in the image
    (find_center_mark); within CENTER_FIND["max_um"] of the crosshair it passes without a
    question. Otherwise (no clean junction, or too far) the operator decides, looking at the
    live view. Cancel raises ComponentError.

    ask(title, text) -> bool: the operator (None: no question; returns None when not matched).
    Dry-run and hexaboards: nothing to check (None). Each check is kept in
    result["center_checks"]; the result's file is updated when it was saved."""
    if not is_sensor(result):
        return None
    from .pickplace import put_on_head
    if put_on_head(g):
        # the camera at the fiducials' height with a PUT under the head: the PUT goes into the part
        # (2026-12-04, silicon 101276, the Pick & place tab)
        raise ComponentError("silicon center check refused: a PUT is on the head (Tool Primary ON); the camera "
                             "would go down to the fiducials' height with it. Do the check before the PUT pick-up.")
    say = say or (lambda t: None)
    c = result["center"]
    x, y, z = float(c[0]), float(c[1]), float(c[2])
    steps = g.travel_steps(x, y, z, local_mm=ComponentSession.LOCAL_MM)
    where = "component tray %s %s" % (result.get("component_tray", "?"), result.get("slot", "?"))
    g.confirm("Silicon center check: %s" % where,
              "the camera goes to the computed center of the silicon, at the fiducials' height" + chr(10)
              + g.describe(steps))
    say("silicon center check: going to the computed center (%s)" % where)
    g.travel_to(x, y, z, steps=steps)
    if g.dry_run:
        return None
    frame, image = _center_image(g, result)
    auto = None
    if frame is not None:
        try:
            auto = center_offset(frame, _cal_or_none())
        except Exception as e:                  # never stops the check: the operator decides
            g.log.warning("center check: automatic check failed: %s", e)
    if auto is not None:
        g.log.info("center check (%s): %s", where, auto["text"])
    if auto is not None and auto["ok"]:
        how, ok = "auto", True
        say("silicon center check: OK (automatic: %s)" % auto["text"])
    else:
        if ask is None:
            return None
        why = "automatic: " + (auto["text"] if auto is not None else "no image")
        say("silicon center check: %s; please check by eye" % why)
        ok = bool(ask("Silicon center check",
                      "The crosshair is on the computed center of the silicon (%s); see the live view." % where
                      + chr(10) + "The triangle must close exactly at the crosshair." + chr(10) + chr(10)
                      + "(%s)" % why + chr(10) + chr(10)
                      + "Off by about 1.5 mm or more: a look-alike fiducial (about 3 mm from CH1 or" + chr(10)
                      + "CH191) was measured." + chr(10) + chr(10)
                      + "OK: the triangle closes at the crosshair." + chr(10)
                      + "Cancel: stop; measure the silicon again."))
        how = "operator"
    if image:                                   # the answer in the file name
        try:
            new = image[:-4] + ("_ok.png" if ok else "_fail.png")
            os.replace(image, new)
            image = new
        except OSError:
            pass
    entry = {"ok": ok, "how": how, "time": datetime.datetime.now().isoformat(timespec="seconds"),
             "at": [x, y, z], "image": image}
    if auto is not None and auto.get("found"):
        entry["mark"] = {k: round(auto[k], 1) for k in ("dx_um", "dy_um", "off_um", "resid_px")}
    result.setdefault("center_checks", []).append(entry)
    result["center_check"] = entry               # the latest: what "complete" means
    g.log.info("silicon center check (%s): %s (%s)", where, "OK" if ok else "FAILED", how)
    if result.get("saved_to") and not getattr(g, "is_simulated", False):
        _save(result)
    if not ok:
        raise ComponentError("silicon center check failed (%s): the triangle does not close at the computed "
                             "center; measure the silicon again (a look-alike fiducial?)" % where)
    if how == "operator":
        say("silicon center check: OK")
    return True


def center_status(result):
    """One line for the GUI: whether the silicon center check is complete."""
    if not is_sensor(result):
        return ""
    e = (result or {}).get("center_check")
    if not e:
        return "center check: not done yet"
    if not e["ok"]:
        return "center check: FAILED at %s: measure again" % e["time"][11:16]
    m = e.get("mark")
    return "center check: COMPLETE (%s%s, %s)" % (
        "automatic" if e["how"] == "auto" else "by eye",
        ", %.0f um off" % m["off_um"] if m and e["how"] == "auto" else "", e["time"][11:16])


# CH1 check (operator 2026-11-25, as LabVIEW's "sensor CH1 check"): at the computed CH1 point
# (TTU's get_CH_1) the microscope sees the CH1 cell's pad, with a step cut into one corner and the
# slanted pads next to it. A sensor placed turned shows something else there. The picture is
# compared with a reference picture of a correct CH1 (out/ch1_check/), turned 180 deg for a
# part at the other position: the dark (pad) / bright (metal) pattern, matched within the frame.
# Live 2026-11-25 at 5 ms: the 4 silicons' CH1 0.95-0.98 against one of them, the point turned
# 180 deg 0.04; at 15 ms the metal clips to white and nothing matches (so the day's exposure).
CH1_CHECK = {"scale": 0.25, "blur_px": 6.0, "margin": 0.22, "min_score": 0.75, "max_shift_mm": 0.15}
# max_shift_mm: the four CH1 pictures matched within 0.02 mm; without a limit a pos-2 picture
# not turned (a 180 deg wrong part) matched 0.59 by sliding 0.24 mm
CH1_REF_DIR = os.path.join(config.PYGANTRY_DIR, "out", "ch1_check")
CH1_DIR = os.path.join(config.PYGANTRY_DIR, "out", "images", "ch1")


def _ch1_mask(gray, turned=False):
    """The pad (dark) / metal (bright) mask of a microscope picture, at CH1_CHECK["scale"]."""
    import cv2
    import numpy as np
    g = gray if gray.ndim == 2 else cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    s = CH1_CHECK["scale"]
    g = cv2.resize(g, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    if turned:
        g = cv2.rotate(g, cv2.ROTATE_180)
    b = cv2.GaussianBlur(g, (0, 0), CH1_CHECK["blur_px"])
    _, m = cv2.threshold(b, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    return (m == 0).astype(np.float32)


def ch1_match(frame, reference, turned=False, mm_per_px=0.00044246):
    """How well the picture at the CH1 point matches the reference CH1 picture: {score (-1..1),
    shift_mm (x, y): where the reference's middle was found}. turned: the part sits turned 180
    deg from the reference's (the other position)."""
    import cv2
    ref = _ch1_mask(reference)
    m = _ch1_mask(frame, turned)
    h, w = ref.shape
    mg = CH1_CHECK["margin"]
    y0, x0 = int(h * mg), int(w * mg)
    tpl = ref[y0:h - y0, x0:w - x0]
    if tpl.std() < 1e-6 or m.std() < 1e-6:          # all pad or all metal: nothing to compare
        return {"score": 0.0, "shift_mm": (0.0, 0.0)}
    k = mm_per_px / CH1_CHECK["scale"]
    d = min(int(CH1_CHECK["max_shift_mm"] / k), x0, y0)  # CH1 is predicted to ~0.02 mm: only near it
    win = m[y0 - d:h - y0 + d, x0 - d:w - x0 + d]
    r = cv2.matchTemplate(win, tpl, cv2.TM_CCOEFF_NORMED)
    _, mx, _, loc = cv2.minMaxLoc(r)
    return {"score": float(mx), "shift_mm": ((loc[0] - d) * k, (loc[1] - d) * k)}


def _ch1_ref_path(kind):
    return os.path.join(CH1_REF_DIR, "reference_%s" % str(kind).replace(" ", "_"))


def ch1_reference(kind):
    """(reference picture (gray), its info) for this part type, or (None, None)."""
    import cv2
    p = _ch1_ref_path(kind)
    img = cv2.imread(p + ".png", cv2.IMREAD_GRAYSCALE) if os.path.exists(p + ".png") else None
    if img is None:
        return None, None
    try:
        info = _read_json(p + ".json") or {}
    except Exception:
        info = {}
    return img, info


def set_ch1_reference(kind, frame, slot, source=""):
    """Keep `frame` (the microscope at a checked CH1 point) as the CH1 reference of `kind`;
    slot: the part's position (0/1) when taken. Returns the picture's path."""
    import cv2
    p = _ch1_ref_path(kind)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    g = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    cv2.imwrite(p + ".png", g)
    _write_json(p + ".json", {"kind": kind, "slot": int(slot), "source": source,
                              "time": datetime.datetime.now().isoformat(timespec="seconds")})
    return p + ".png"


def _slot_index(result):
    """The part's position: 0 / 1 (its result's "slot": "pos 1" / "pos 2")."""
    s = result.get("slot")
    return SLOTS.index(s) if s in SLOTS else 0


def check_ch1(g, result, ask=None, say=None, feature="LD Sensor Fiducial"):
    """The CH1 check (as LabVIEW's): the camera goes to the computed CH1 point at the fiducials'
    height; the picture there must match the reference CH1 picture. Passes without a question
    when it does (with the camera's setting now, else the day's and the feature's others);
    otherwise the operator decides (ask(title, text) -> bool; None: undecided, returns None).
    No reference yet, a hexaboard, or dry-run: nothing to check (None). Kept in
    result["ch1_check"]; a failed check raises ComponentError."""
    if not is_sensor(result):
        return None
    say = say or (lambda t: None)
    ref, info = ch1_reference(result.get("kind", ""))
    if ref is None:
        say("CH1 check: no reference picture of CH1 yet (Component tab: CH1 reference); skipped")
        return None
    p, c = result["CH1"], result["center"]
    x, y, z = float(p[0]), float(p[1]), float(c[2])
    # the height of the nearest measured fiducial (the CH1 fiducial, ~8 mm away; operator
    # 2026-11-25), else the fiducials' mean
    near = [v for v in (result.get("measured") or {}).values() if v and len(v) > 2 and v[2] is not None]
    if near:
        z = float(min(near, key=lambda v: math.hypot(float(v[0]) - x, float(v[1]) - y))[2])
    where = "component tray %s %s" % (result.get("component_tray", "?"), result.get("slot", "?"))
    steps = g.travel_steps(x, y, z, local_mm=ComponentSession.LOCAL_MM)
    g.confirm("CH1 check: %s" % where, "the camera goes to the computed CH1, at its fiducial's height" + chr(10)
              + g.describe(steps))
    say("CH1 check: going to the computed CH1 (%s)" % where)
    g.travel_to(x, y, z, steps=steps)
    if g.dry_run:
        return None
    from . import fiducials
    turned = _slot_index(result) != int((info or {}).get("slot", 0))
    tried, best, frame = [], None, None
    cur = dict(g.camera_settings() or {}) if g.camera is not None else {}
    good = (fiducials._good_cameras(g) or {}).get(feature)
    cands = [cur]
    if g.camera is not None and not getattr(g, "camera_manual", False):   # set by hand: only that
        cands += ([dict(good)] if good else []) + [g.camera_for(feature)] + g.camera_fallbacks(feature)
    for st in cands:
        same = lambda a, b: (abs(float(a.get("exposure_us") or 0) - float(b.get("exposure_us") or 0)) < 1
                             and abs(float(a.get("gain") or 0) - float(b.get("gain") or 0)) < 1e-6)
        if any(same(st, t) for t in tried):
            continue
        tried.append(st)
        if st is not cur:
            g.set_camera(exposure_us=st.get("exposure_us"), gain=st.get("gain"))
        f = fiducials._fresh_frame(g, st.get("exposure_us") or 15000, settle_s=0.2)
        m = ch1_match(f, ref, turned)
        g.log.info("CH1 check (%s) at %.0f ms: score %.3f", where, float(st.get("exposure_us") or 0) / 1000.0, m["score"])
        if best is None or m["score"] > best[0]["score"]:
            best, frame = (m, st), f
        if m["score"] >= CH1_CHECK["min_score"]:
            break
    if best[1] is not cur and cur:
        g.set_camera(exposure_us=cur.get("exposure_us"), gain=cur.get("gain"))
    m = best[0]
    text = "matches the reference CH1 picture %.2f (needs %.2f)" % (m["score"], CH1_CHECK["min_score"])
    if m["score"] >= CH1_CHECK["min_score"]:
        how, ok = "auto", True
        say("CH1 check: OK (automatic: %s)" % text)
    else:
        if ask is None:
            return None
        say("CH1 check: %s; please check by eye" % text)
        ok = bool(ask("CH1 check",
                      "The crosshair is on the computed CH1 of the silicon (%s); see the live view." % where
                      + chr(10) + "CH1's pad has a step cut into one corner, with slanted pads next to it." + chr(10)
                      + chr(10) + "(automatic: %s)" % text + chr(10) + chr(10)
                      + "OK: this is CH1." + chr(10)
                      + "Cancel: stop; the silicon is not placed with CH1 in its corner."))
        how = "operator"
    image = None
    try:
        import cv2
        d = os.path.join(tempfile_dir(), "pygantry_ch1") if getattr(g, "is_simulated", False) else CH1_DIR
        os.makedirs(d, exist_ok=True)
        image = os.path.join(d, "%s_comp%s_%s_%s.png" % (datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),
                                                         result.get("component_tray", "x"),
                                                         str(result.get("slot", "pos x")).replace(" ", ""),
                                                         "ok" if ok else "fail"))
        cv2.imwrite(image, frame)
    except Exception as e:                             # never stops the check
        g.log.warning("CH1 check: image not saved: %s", e)
    entry = {"ok": ok, "how": how, "score": round(m["score"], 3), "time": datetime.datetime.now().isoformat(
        timespec="seconds"), "at": [x, y, z], "image": image, "exposure_us": best[1].get("exposure_us")}
    result["ch1_check"] = entry
    g.log.info("CH1 check (%s): %s (%s, score %.3f)", where, "OK" if ok else "FAILED", how, m["score"])
    if result.get("saved_to") and not getattr(g, "is_simulated", False):
        _save(result)
    if not ok:
        raise ComponentError("CH1 check failed (%s): CH1 is not where the fiducials put it; is the silicon "
                             "placed turned? Place it with CH1 in its corner and measure again" % where)
    if how == "operator":
        say("CH1 check: OK")
    return True


def ch1_status(result):
    """One line for the GUI: the CH1 check ("" for hexaboards, or with no reference picture)."""
    if not is_sensor(result):
        return ""
    e = (result or {}).get("ch1_check")
    if not e:
        return "CH1 check: not done yet" if os.path.exists(_ch1_ref_path(result.get("kind", "")) + ".png") else ""
    if not e["ok"]:
        return "CH1 check: FAILED at %s: CH1 not in its corner" % e["time"][11:16]
    return "CH1 check: OK (%s, %s)" % ("automatic, %.2f" % e["score"] if e["how"] == "auto" else "by eye",
                                       e["time"][11:16])


def tempfile_dir():
    import tempfile
    return tempfile.gettempdir()


CENTER_DIR = os.path.join(config.PYGANTRY_DIR, "out", "images", "center")
SIM_CENTER_DIR = None                            # the simulator: a temporary folder (tests set it)
# automatic center check: the three lines must meet within max_um of the crosshair; each fitted
# line within max_resid_px of its dark pixels; the arms 120 +/- arm_tol_deg apart (live image
# 2026-11-14: 1.9 um off, lines within 4 px; speckle, or a junction out of view: 17-63 px)
CENTER_FIND = {"max_um": 100.0, "max_resid_px": 30.0, "arm_tol_deg": 15.0}
# max_resid_px: how far apart the three fitted lines may meet (10 until 2026-11-17: Gloria's run
# had a clean junction at the crosshair whose lines met 25 px apart; the marks are ~100 px wide)


def _center_dir(g):
    if getattr(g, "is_simulated", False):
        import tempfile
        return SIM_CENTER_DIR or os.path.join(tempfile.gettempdir(), "pygantry_center")
    return CENTER_DIR


def _cal_or_none():
    try:
        from . import fiducials
        return fiducials.load_calibration()
    except Exception:
        return None


def find_center_mark(gray, guess=None, r_in=120, r_out=900, sector_deg=18, iters=3):
    """Where the sensor's three center lines meet (a 'Y': three dark lines 120 deg apart).

    Dark-line pixels (darker than their surroundings) around the guess are histogrammed by
    angle; the three directions 120 deg apart with the most dark weight are the arms; each arm
    gets a straight line (weighted fit); the point closest to the three lines is the junction;
    repeated from there. Returns {"x", "y", "arms_deg", "gaps_deg", "resid_px", "shape_ok"} or
    None (not enough line pixels). resid_px: how far each line is from its pixels."""
    import math
    import cv2
    import numpy as np
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(gray, (0, 0), 5).astype(np.float32)
    dark = np.clip(cv2.GaussianBlur(g, (0, 0), 60) - g, 0, None)
    ys, xs = np.nonzero(dark > np.percentile(dark, 92))
    w = dark[ys, xs]
    h, wd = gray.shape
    cx, cy = guess if guess is not None else (wd / 2.0, h / 2.0)    # the junction is near the crosshair
    out, arms = None, []
    for _ in range(iters):
        dx, dy = xs - cx, ys - cy
        r = np.hypot(dx, dy)
        sel = (r > r_in) & (r < r_out)
        if sel.sum() < 600:
            return None
        ang = (np.degrees(np.arctan2(dy[sel], dx[sel])) + 360) % 360
        hist, _ = np.histogram(ang, bins=360, range=(0, 360), weights=w[sel])
        hist = np.convolve(np.r_[hist[-5:], hist, hist[:5]], np.ones(11) / 11, "same")[5:-5]
        t0 = int(np.argmax([hist[t] + hist[(t + 120) % 360] + hist[(t + 240) % 360] for t in range(120)]))
        arms = []
        for k in range(3):
            a = (t0 + 120 * k) % 360
            win = [(a + d) % 360 for d in range(-15, 16)]
            a = win[int(np.argmax([hist[i_] for i_ in win]))]
            d = (ang - a + 180) % 360 - 180
            m = np.abs(d) < sector_deg
            px, py, pw = xs[sel][m], ys[sel][m], w[sel][m]
            if len(px) < 200:
                return None
            mx, my = np.average(px, weights=pw), np.average(py, weights=pw)
            evals, evecs = np.linalg.eigh(np.cov(np.vstack([px - mx, py - my]), aweights=pw))
            vx, vy = evecs[:, 1]
            arms.append((mx, my, vx, vy, a, math.sqrt(max(evals[0], 0.0))))
        A, b = np.zeros((2, 2)), np.zeros(2)
        for mx, my, vx, vy, _, _ in arms:
            n = np.outer([-vy, vx], [-vy, vx])
            A += n
            b += n.dot([mx, my])
        cx, cy = np.linalg.solve(A, b)
        out = {"x": float(cx), "y": float(cy), "arms_deg": [int(a_[4]) for a_ in arms]}
    # how far each line is from its pixels: the junction's distance to each line (the three
    # lines of a clean 'Y' meet in one point: a few px)
    out["resid_px"] = [float(abs(np.dot([-vy, vx], [cx - mx, cy - my]))) for mx, my, vx, vy, _, _ in arms]
    sp = sorted(out["arms_deg"])
    out["gaps_deg"] = [sp[1] - sp[0], sp[2] - sp[1], 360 - sp[2] + sp[0]]
    out["shape_ok"] = all(abs(gp - 120) <= CENTER_FIND["arm_tol_deg"] for gp in out["gaps_deg"])
    return out


def center_offset(image, cal=None):
    """The automatic center check on one image: {"found", "ok", "dx_um", "dy_um", "off_um",
    "resid_px", "text"}. ok: a clean junction of three lines within CENTER_FIND["max_um"] of
    the crosshair."""
    import numpy as np
    p = CENTER_FIND
    m = find_center_mark(image)
    if m is None:
        return {"found": False, "ok": False, "text": "no center lines found"}
    resid = max(m["resid_px"])
    if not m["shape_ok"] or resid > p["max_resid_px"]:
        return {"found": False, "ok": False, "text": "no clean junction of three lines (lines %.0f px apart, "
                "arms %s deg apart)" % (resid, "/".join(str(x) for x in m["gaps_deg"]))}
    h, w = image.shape[:2]
    c = cal.crosshair_px if cal is not None else (w / 2.0, h / 2.0)
    dpx = [m["x"] - c[0], m["y"] - c[1]]
    if cal is not None:
        dx, dy = (1000.0 * v for v in np.asarray(cal.A, float).dot(dpx))
    else:
        dx, dy = 0.44 * dpx[0], 0.44 * dpx[1]
    off = float(np.hypot(dx, dy))
    ok = off <= p["max_um"]
    return {"found": True, "ok": ok, "dx_um": float(dx), "dy_um": float(dy), "off_um": off, "resid_px": resid,
            "text": "the lines meet %.0f um from the crosshair%s" % (off, "" if ok else " (limit %.0f)" % p["max_um"])}


def _center_image(g, result):
    """(frame, saved path) of what the camera sees at the center check; kept as a record and
    for the automatic check (the answer is added to the file name). (None, None) on failure."""
    try:
        import cv2
        from . import fiducials
        exp = (getattr(g, "cam_settings", None) or {}).get("exposure_us")
        frame = fiducials._fresh_frame(g, exp or 15000, settle_s=0.2)
        d = _center_dir(g)
        os.makedirs(d, exist_ok=True)
        p = os.path.join(d, "%s_comp%s_%s.png" % (datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),
                                                   result.get("component_tray", "x"),
                                                   str(result.get("slot", "pos x")).replace(" ", "")))
        cv2.imwrite(p, frame)
        return frame, p
    except Exception as e:                      # never stops the check
        g.log.warning("center check: image not saved: %s", e)
        return None, None


# The sensor ID is next to the ID point: 6 digits, written in 24 small boxes (operator 2026-11-16).
# The camera sees only a few boxes at a time, so it scans along them and the images are joined
# into one strip; decode_id() reads the boxes.
# digits run along stage Y (operator, 2026-11-14); the camera sees about 0.86 mm along Y, so
# 0.6 mm steps overlap
ID_SCAN = {"half_span_mm": 3.0, "step_mm": 0.6, "axis": "y", "scale": 0.5}
ID_DIR = os.path.join(config.PYGANTRY_DIR, "out", "images", "ids")
IDS_CSV = os.path.join(OUT_DIR, "sensor_ids.csv")


def id_scan_points(result, axis=None, half_span_mm=None, step_mm=None):
    """Stage (x, y) of each image: the ID point +/- half_span along the stage axis."""
    axis = axis or ID_SCAN["axis"]
    half = ID_SCAN["half_span_mm"] if half_span_mm is None else float(half_span_mm)
    step = ID_SCAN["step_mm"] if step_mm is None else float(step_mm)
    if axis not in ("x", "y"):
        raise ComponentError("ID scan axis must be x or y")
    n = int(round(half / step))
    x0, y0 = float(result["ID"][0]), float(result["ID"][1])
    return [(x0 + (k * step if axis == "x" else 0.0), y0 + (k * step if axis == "y" else 0.0))
            for k in range(-n, n + 1)]


def mosaic(images, stage_xy, cal, scale=None):
    """Join images taken at stage_xy into one picture (BGR), using the camera calibration: an
    image taken dx, dy mm away is shifted by A^-1 (dx, dy) pixels."""
    import cv2
    import numpy as np
    scale = ID_SCAN["scale"] if scale is None else float(scale)
    Ainv = np.linalg.inv(np.asarray(cal.A, float))
    x0, y0 = stage_xy[0]
    shifts = [Ainv.dot([x - x0, y - y0]) * scale for x, y in stage_xy]
    small = []
    for im in images:
        im = cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        if im.ndim == 2:
            im = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
        small.append(im)
    h, w = small[0].shape[:2]
    xs, ys = [s_[0] for s_ in shifts], [s_[1] for s_ in shifts]
    ox, oy = -min(xs), -min(ys)
    W, H = int(round(max(xs) + ox)) + w, int(round(max(ys) + oy)) + h
    out = np.zeros((H, W, 3), np.uint8)
    for im, (sx, sy) in zip(small, shifts):
        c, r = int(round(sx + ox)), int(round(sy + oy))
        out[r:r + h, c:c + w] = im
    return out


def scan_id(g, result, cal, axis=None, out_dir=None, say=None, focus=True):
    """Go to the ID, focus (a short sweep), take images along the ID and join them.
    Returns (strip image BGR or None in dry-run, folder of the images). Each image is saved."""
    import cv2
    from . import fiducials
    from .gantry import format_waypoints
    say = say or (lambda t: None)
    axis = axis or ID_SCAN["axis"]
    pts = id_scan_points(result, axis)
    z = float(result["ID"][2]) if len(result["ID"]) > 2 and result["ID"][2] else float(result["center"][2])
    steps = g.travel_steps(pts[0][0], pts[0][1], z, local_mm=ComponentSession.LOCAL_MM)
    g.confirm("Read the sensor ID: scan", "to the ID, then %d images %.1f mm apart along %s (%.1f mm in all)"
              % (len(pts), ID_SCAN["step_mm"], axis.upper(), 2 * ID_SCAN["half_span_mm"]) + chr(10)
              + g.describe(steps) + chr(10)
              + format_waypoints([("->", dict(g.positions(), x=x, y=y, z=z), "image %d" % (i + 1))
                                  for i, (x, y) in enumerate(pts)]))
    say("sensor ID: going to the ID, %d images along %s" % (len(pts), axis.upper()))
    g.travel_to(pts[0][0], pts[0][1], z, steps=steps)
    if focus:
        mid = pts[len(pts) // 2]
        g.move(x=mid[0], y=mid[1])
        zb, _, _ = fiducials.focus_auto(g, first=False, say=say, what="sensor ID focus")
        z = zb
        say("sensor ID: focus Z %.4f" % zb)
        g.move(x=pts[0][0], y=pts[0][1])
    if out_dir is None:
        import tempfile
        out_dir = os.path.join(tempfile.gettempdir(), "pygantry_ids") if getattr(g, "is_simulated", False) else ID_DIR
    folder = os.path.join(out_dir, "%s_comp%s_%s" % (
        datetime.datetime.now().strftime("%Y%m%d_%H%M%S"), result.get("component_tray", "x"),
        str(result.get("slot", "pos x")).replace(" ", "")))
    images, where = [], []
    for i, (x, y) in enumerate(pts):
        g.move(x=x, y=y)
        if g.dry_run:
            continue
        exp = (g.cam_settings or {}).get("exposure_us") if hasattr(g, "cam_settings") else None
        frame = fiducials._fresh_frame(g, exp or 15000, settle_s=0.2)
        os.makedirs(folder, exist_ok=True)
        cv2.imwrite(os.path.join(folder, "id_%02d_X%.3f_Y%.3f.jpg" % (i + 1, x, y)), frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        images.append(frame)
        where.append((x, y))
    if not images:
        return None, None
    strip = mosaic(images, where, cal)
    cv2.imwrite(os.path.join(folder, "id_strip.png"), strip)
    g.log.info("sensor ID: %d images along %s, strip saved in %s", len(images), axis.upper(), folder)
    return strip, folder


def valid_id(text):
    """'' if text is a sensor ID (6 digits), else why not."""
    t = (text or "").strip()
    if not t.isdigit():
        return "digits only"
    if len(t) != 6:
        return "6 digits expected (got %d)" % len(t)
    return ""


# The ID boxes (operator 2026-11-16, checked on sensor 100296): 24 boxes in a row, numbered 0..23 on
# the sensor (labels 0, 4, 8, 12, 16, 20), in 6 groups of 4 with a wider gap between groups. A box
# with a burn mark is a 1. Each group is one decimal digit, its first box the lowest bit (1, 2, 4,
# 8); the digits are read from the last group (boxes 20-23) to the first (boxes 0-3).
# Sizes measured on the live scan of 2026-11-14 (0.44 um/px camera).
ID_BOXES = {
    "box_mm": 0.092,        # outer side of a box
    "ring_mm": 0.0053,      # its dark frame
    "band_mm": 0.014,       # matched inside the frame (the middle, where the mark is, is left out)
    "pitch_mm": 0.101,      # box to box within a group (between groups: about 0.14)
    "min_score": 0.36,      # template match of a box frame (live 2026-11-16: real boxes 0.42-0.57 on a
                            #   bright, speckled scan; stray matches between boxes about 0.31)
    "mark_dark": 0.55,      # mark pixels: darker than this x the box's median brightness ...
    "mark_area": 0.09,      # ... a blob of at least this fraction of the box's middle (2026-11-25:
                            #   burn marks 0.15-0.35, empty boxes < 0.02, a scratch across one 0.042;
                            #   was 0.04, which read the scratched box as a 1)
    "line_tol": 0.3,        # the next box this far sideways at most (x pitch): the strip's joins shift the
                            #   boxes sideways (2026-11-25: 0.15 cut two rows at a join, 15 and 19 boxes)
    "groups": 6, "per_group": 4,
}
SENSOR_FIRST_DIGITS = {"LD Full sensor": "12"}   # 1: 300 um LD, 2: 200 um LD (kind_of_part CSV)


def _box_template(px):
    import numpy as np
    side = int(round(ID_BOXES["box_mm"] / px))
    ring = max(2, int(round(ID_BOXES["ring_mm"] / px)))
    band = max(3, int(round(ID_BOXES["band_mm"] / px)))
    T = np.full((side, side), 235, np.float32)
    T[:ring, :] = T[-ring:, :] = T[:, :ring] = T[:, -ring:] = 70
    M = np.zeros((side, side), np.float32)
    M[:ring + band, :] = M[-ring - band:, :] = M[:, :ring + band] = M[:, -ring - band:] = 1
    return T, M, side


def _box_chains(peaks, pitch, along):
    """Runs of boxes one after the other, one from each starting box: each next one 0.8 to 1.8
    pitches on, nearly in line; of those, the best match (not a weaker stray one between boxes).
    peaks: [(x, y, score)]."""
    a = 1 if along == "y" else 0
    pts = sorted(peaks, key=lambda p: p[a])
    chains = []
    for i in range(len(pts)):
        chain = [pts[i]]
        while True:
            last = chain[-1]
            nxt = [q for q in pts if 0.8 * pitch <= q[a] - last[a] <= 1.8 * pitch
                   and abs(q[1 - a] - last[1 - a]) <= ID_BOXES["line_tol"] * pitch]
            if not nxt:
                break
            # the best match, less how far its gap is from a box's (1 pitch) or a group's (1.39):
            # 2026-11-25 a scratch matched 0.49 at 1.53 pitches, the real box 0.44 at 1.00, and
            # the chain jumped onto the scratch and broke (20 boxes, not 24)
            gap = lambda q: min(abs((q[a] - last[a]) / pitch - 1.0), abs((q[a] - last[a]) / pitch - 1.39))
            chain.append(max(nxt, key=lambda q: q[2] - gap(q)))
        chains.append(chain)
    return chains


def _id_row(chains, along):
    """The 24 boxes: a run of 24 in a chain with the ID's pattern (4 boxes 1 pitch apart, then a
    wider gap, 6 times), the best matching one. (row or None, the longest run seen)."""
    import numpy as np
    a = 1 if along == "y" else 0
    n, per = ID_BOXES["groups"] * ID_BOXES["per_group"], ID_BOXES["per_group"]
    best, longest = None, 0
    for chain in chains:
        longest = max(longest, len(chain))
        for k in range(len(chain) - n + 1):
            row = chain[k:k + n]
            gaps = np.diff([p[a] for p in row])
            inner = np.array([g for i, g in enumerate(gaps) if (i + 1) % per])
            outer = np.array([g for i, g in enumerate(gaps) if not (i + 1) % per])
            p = float(np.median(inner))
            if np.max(np.abs(inner - p)) > 0.2 * p or np.min(outer) < 1.2 * p:
                continue
            score = sum(q[2] for q in row)
            if best is None or score > best[0]:
                best = (score, row)
    return (best[1] if best else None), longest


def decode_id(strip, mm_per_px, kind="LD Full sensor"):
    """Read the sensor ID from the joined scan (BGR or gray), mm_per_px: the strip's scale.

    Returns a dict: ok, id ('' if not read), message, bits (24, box 0 first), boxes [(x, y, side,
    marked)], other (the reading of the strip turned 180 deg, if that also gives valid digits)
    and image (the strip with the boxes drawn: green = 1, and the digits)."""
    import cv2
    import numpy as np
    img = strip if strip.ndim == 3 else cv2.cvtColor(strip, cv2.COLOR_GRAY2BGR)
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    along = "y" if g.shape[0] >= g.shape[1] else "x"
    T, M, side = _box_template(mm_per_px)
    pitch = ID_BOXES["pitch_mm"] / mm_per_px
    out = {"ok": False, "id": "", "bits": [], "boxes": [], "other": "", "image": img.copy()}
    res = np.nan_to_num(cv2.matchTemplate(g, T, cv2.TM_CCOEFF_NORMED, mask=M), nan=-1.0, posinf=-1.0, neginf=-1.0)
    peaks, r, half = [], res.copy(), side // 2
    while True:
        _, mx, _, (x, y) = cv2.minMaxLoc(r)
        if mx < ID_BOXES["min_score"]:
            break
        peaks.append((x, y, mx))
        r[max(0, y - half):y + half, max(0, x - half):x + half] = -1
    n = ID_BOXES["groups"] * ID_BOXES["per_group"]
    chain, longest = _id_row(_box_chains(peaks, pitch, along), along)
    if chain is None:
        out["message"] = ("found %d ID boxes in a row, not 24 in groups of %d (6 groups)"
                          % (longest, ID_BOXES["per_group"]))
        return out
    m = int(round(0.18 * side))
    boxes = []
    for x, y, sc in chain:
        inner = g[y + m:y + side - m, x + m:x + side - m]
        dark = (inner < ID_BOXES["mark_dark"] * float(np.median(inner))).astype(np.uint8)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        k, _, st, _ = cv2.connectedComponentsWithStats(dark)
        blob = st[1:, cv2.CC_STAT_AREA].max() / float(inner.size) if k > 1 else 0.0
        boxes.append((int(x), int(y), side, blob >= ID_BOXES["mark_area"], float(blob)))

    def read(bits):
        digits = [sum(bits[4 * k + j] << j for j in range(4)) for k in range(ID_BOXES["groups"])]
        if any(d > 9 for d in digits):
            return ""
        return "".join(str(d) for d in reversed(digits))
    bits = [int(b[3]) for b in boxes]
    first = SENSOR_FIRST_DIGITS.get(kind, "")
    readings = [(read(bits), bits, "box 0 first along the scan"),
                (read(bits[::-1]), bits[::-1], "box 0 last along the scan")]
    good = [rd for rd in readings if rd[0] and (not first or rd[0][0] in first)]
    if not good:
        out["message"] = "the boxes read %s / %s: not a %s ID" % (readings[0][0] or "(not digits)",
                                                                 readings[1][0] or "(not digits)", kind)
        out["boxes"] = boxes
    else:
        out.update(ok=True, id=good[0][0], bits=good[0][1], boxes=boxes,
                   message="read from the boxes (%s)" % good[0][2])
        if len(good) > 1 and good[1][0] != good[0][0]:
            out["other"] = good[1][0]
            out["ok"] = False
            out["message"] = ("the boxes read %s one way and %s the other: check which end is box 0"
                              % (good[0][0], good[1][0]))
    vis = out["image"]
    for i, (x, y, sd, marked, _) in enumerate(boxes):
        cv2.rectangle(vis, (x, y), (x + sd, y + sd), (0, 200, 0) if marked else (0, 120, 255), 4 if marked else 2)
    if out["id"] and along == "y":
        order = boxes if out["bits"] == bits else boxes[::-1]
        for k in range(ID_BOXES["groups"]):
            x, y = order[4 * k][0], order[4 * k][1]
            digit = sum(out["bits"][4 * k + j] << j for j in range(4))
            cv2.putText(vis, str(digit), (max(0, x - int(1.2 * side)), y + side), cv2.FONT_HERSHEY_SIMPLEX,
                        side / 30.0, (0, 0, 255), 4)
    return out



def set_sensor_id(g, result, sensor_id, image_folder=None, csv_path=None, read_by="operator"):
    """Keep the operator's reading in the measurement (and its file) and in sensor_ids.csv (for
    the database later). Real gantry only for the files."""
    sid = str(sensor_id).strip()
    result["sensor_id"] = {"id": sid, "time": datetime.datetime.now().isoformat(timespec="seconds"),
                           "images": image_folder, "read_by": read_by}
    g.log.info("sensor ID %s: component tray %s %s (%s)", sid, result.get("component_tray"), result.get("slot"),
               image_folder)
    if g.dry_run or getattr(g, "is_simulated", False):
        return result["sensor_id"]
    if result.get("saved_to"):
        _save(result)
    path = csv_path or IDS_CSV
    new = not os.path.exists(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "a", encoding="utf-8") as f:
        if new:
            f.write("time,sensor_id,component_tray,slot,kind,measured,images\n")
        f.write(",".join([result["sensor_id"]["time"], sid, str(result.get("component_tray", "")),
                          str(result.get("slot", "")), str(result.get("kind", "")), str(result.get("time", "")),
                          '"%s"' % (image_folder or "")]) + "\n")
    return result["sensor_id"]


HB_IDS_CSV = "hexaboard_ids.csv"           # in OUT_DIR


def set_hexaboard_id(g, result, hb_id, image=None, csv_path=None, read_by="label (webcam)"):
    """Keep a hexaboard's ID (its label's Data Matrix, hbcode.read) in the measurement (and its
    file) and in hexaboard_ids.csv. Real gantry only for the files."""
    hid = str(hb_id).strip().upper().replace("-", "")
    result["hexaboard_id"] = {"id": hid, "time": datetime.datetime.now().isoformat(timespec="seconds"),
                              "image": image, "read_by": read_by}
    g.log.info("hexaboard ID %s: component tray %s %s (%s)", hid, result.get("component_tray"), result.get("slot"),
               read_by)
    if g.dry_run or getattr(g, "is_simulated", False):
        return result["hexaboard_id"]
    if result.get("saved_to"):
        _save(result)
    path = csv_path or os.path.join(OUT_DIR, HB_IDS_CSV)
    new = not os.path.exists(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "a", encoding="utf-8") as f:
        if new:
            f.write("time,hexaboard_id,component_tray,slot,kind,measured,read_by,image\n")
        f.write(",".join([result["hexaboard_id"]["time"], hid, str(result.get("component_tray", "")),
                          str(result.get("slot", "")), str(result.get("kind", "")), str(result.get("time", "")),
                          read_by, '"%s"' % (image or "")]) + "\n")
    return result["hexaboard_id"]


def summary(r):
    c, ch1, ident = r["center"], r["CH1"], r["ID"]
    sp = r["spacing_mm"]
    lines = ["component tray %s %s, %s%s" % (r["component_tray"], r["slot"], r["kind"],
                                             "  (recorded by eye: %s)" % ", ".join(r["recorded_by_eye"])
                                             if r["recorded_by_eye"] else "")]
    for n in r["names"]:
        m, l = r["measured"][n], r["last_recorded"][n]
        lines.append("  %-5s X %.4f Y %.4f Z %.4f   (last record %+.1f, %+.1f um)"
                     % (n, m[0], m[1], m[2], 1000 * (m[0] - l[0]), 1000 * (m[1] - l[1])))
    lines.append("  spacing %.4f/%.4f x %.4f/%.4f mm (nominal %.3f x %.3f; worst %.1f um)"
                 % (sp["long"][0], sp["long"][1], sp["short"][0], sp["short"][1], sp["nominal"][0],
                    sp["nominal"][1], sp["worst_diff_um"]))
    lines.append("  center  X %.4f Y %.4f Z %.4f U %.4f deg" % (c[0], c[1], c[2], math.degrees(c[3])))
    lines.append("  CH1     X %.4f Y %.4f Z %.4f" % tuple(ch1[:3]))
    lines.append("  ID      X %.4f Y %.4f Z %.4f" % tuple(ident[:3]))
    if "diagonal" in sp:
        lines.insert(len(lines) - 3, "  diagonals %.4f/%.4f mm (nominal %.3f)"
                     % (sp["diagonal"][0], sp["diagonal"][1], sp["nominal_diagonal"]))
    return chr(10).join(lines)


def save(result):
    """Save a measurement as this part's last one (see _save)."""
    return _save(result)


def _save(result):
    """Overwrite this part's last measurement (the start positions of the next one)."""
    return _write_json(last_file(result["component_tray"], result["kind"],
                                 SLOTS.index(result["slot"])), result)
