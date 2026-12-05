"""Assembly tray: measure the two tray fiducials and compute the baseplate centers.

The Python stand-in for LabVIEW's Assembly Tray Find Center.vi:

1. Read the tray's OGP data, assembly_data/Coordinate Data/Assembly Tray/<id>/Relative
   Coordinates.txt (TF, BF, CP1, OF1, CP2, OF2, syringe, pedestal heights), and where TF and BF
   were last found: like LabVIEW, the last measurement is the starting point of the next one.
   pygantry keeps it in out/trays/tray<id>.json (overwritten by each measurement); the
   LabVIEW-format Fiducials.txt ("TFx TFy TFz BFx BFy BFz") only until the first one.
2. For TF, then BF: travel to the last position (Gantry.travel_to: Z up to travel_z_mm, XY in
   checked steps, Z down to the recorded focus height), then Center on the fiducial.
3. Check the measured TF-BF distance against the OGP distance.
4. Compute pos1, pos2 and syringe XYZU with TTU's own Calculate_Centers() from
   "Calculate Baseplate Center.py" (the function LabVIEW calls), unchanged.
5. Save the result to out/trays/tray<id>.json (real gantry only), replacing the last one.
"""
import contextlib
import datetime
import importlib.util
import io
import json
import math
import os

from . import config, fiducials  # noqa: F401
from .fidsession import FiducialSession, StepError

TRAY_DIR = os.path.join(config.ASSEMBLY_DATA, "Coordinate Data", "Assembly Tray")
OUT_DIR = os.path.join(config.PYGANTRY_DIR, "out", "trays")
OGP_ROWS = ("TF", "BF", "CP1", "OF1", "CP2", "OF2", "syringe")


class TrayError(StepError):
    """The tray routine stopped. Nothing more was moved after the reason given."""


def tray_ids():
    """Tray folders that have both input files."""
    out = []
    for name in sorted(os.listdir(TRAY_DIR), key=lambda s: (len(s), s)):
        d = os.path.join(TRAY_DIR, name)
        if os.path.isfile(os.path.join(d, "Relative Coordinates.txt")) and \
                os.path.isfile(os.path.join(d, "Fiducials.txt")):
            out.append(name)
    return out


def read_relative(tray_id):
    """{"TF": [x, y, z], ..., "pedestal height1": [0, 0, h], ...} from Relative Coordinates.txt."""
    rows = {}
    with open(os.path.join(TRAY_DIR, str(tray_id), "Relative Coordinates.txt")) as f:
        for line in f:
            parts = line.rstrip("\n").split("\t")
            if len(parts) >= 4 and parts[0].strip():
                try:
                    rows[parts[0].strip()] = [float(v) for v in parts[1:4]]
                except ValueError:
                    pass                                   # the "X Y Z" header
    missing = [k for k in OGP_ROWS if k not in rows]
    if missing:
        raise TrayError("tray %s: Relative Coordinates.txt lacks %s" % (tray_id, ", ".join(missing)))
    return rows


def last_file(tray_id):
    """out/trays/tray<id>.json: the tray's last measurement (one file per tray, overwritten)."""
    return os.path.join(OUT_DIR, "tray%s.json" % tray_id)


def last_measurement(tray_id):
    """The tray's last real measurement (TF and BF), or None."""
    r = _read_json(last_file(tray_id))
    m = (r or {}).get("measured") or {}
    if r is None or r.get("dry_run") or r.get("simulated") or not all(k in m for k in ("TF", "BF")):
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


def last_record(tray_id):
    """(TF xyz, BF xyz, source): where to start looking for the tray's fiducials. Like LabVIEW,
    the last measurement is the starting point of the next one: pygantry's newest saved
    measurement of this tray; the LabVIEW-format Fiducials.txt only when there is none yet."""
    r = last_measurement(tray_id)
    if r is not None:
        return list(r["measured"]["TF"]), list(r["measured"]["BF"]), "last measured %s" % r.get("time", "?")
    tf, bf = read_labview_fiducials(tray_id)
    return tf, bf, "Fiducials.txt (LabVIEW record; not measured with pygantry yet)"


def read_last_fiducials(tray_id):
    """(TF xyz, BF xyz) to start from (see last_record)."""
    tf, bf, _ = last_record(tray_id)
    return tf, bf


def read_labview_fiducials(tray_id):
    """(TF xyz, BF xyz) from the first line of the LabVIEW-format Fiducials.txt."""
    with open(os.path.join(TRAY_DIR, str(tray_id), "Fiducials.txt")) as f:
        for line in f:
            v = line.split()
            if len(v) >= 6:
                v = [float(t) for t in v[:6]]
                return v[:3], v[3:6]
    raise TrayError("tray %s: Fiducials.txt has no 'TFx TFy TFz BFx BFy BFz' line" % tray_id)


def _ttu_calculate_centers():
    """TTU's Calculate_Centers from 'Calculate Baseplate Center.py' (its test prints suppressed)."""
    path = os.path.join(TRAY_DIR, "Calculate Baseplate Center.py")
    spec = importlib.util.spec_from_file_location("ttu_calculate_baseplate_center", path)
    mod = importlib.util.module_from_spec(spec)
    with contextlib.redirect_stdout(io.StringIO()):
        spec.loader.exec_module(mod)
    return mod.Calculate_Centers


def calculate_centers(tf, bf, rel):
    """pos1, pos2, syringe as [x, y, z, u] (u in radians, as LabVIEW gets it)."""
    calc = _ttu_calculate_centers()
    ogp = [list(rel[k]) for k in OGP_ROWS]
    with contextlib.redirect_stdout(io.StringIO()):
        centers = calc([list(tf), list(bf)], ogp)
    # LabVIEW's list is [pos1, pos2, pos1, pos2, syringe]
    return {"pos1": centers[0], "pos2": centers[1], "syringe": centers[-1]}


def preview(tray_id, here=None):
    """Lines describing where tray `tray_id` will send the gantry (no motion): TF and BF as last
    recorded, and how far each is from `here` (the current positions dict), if given."""
    tf, bf, source = last_record(tray_id)
    lines = ["tray %s targets (%s):" % (tray_id, source)]
    for name, p in (("TF", tf), ("BF", bf)):
        s = "  %s  X %.3f  Y %.3f  Z %.3f" % (name, p[0], p[1], p[2])
        if here:
            s += "   (%.1f mm away in XY)" % math.hypot(p[0] - here["x"], p[1] - here["y"])
        lines.append(s)
    rel = read_relative(tray_id)
    lines.append("  TF-BF %.3f mm (OGP %.3f mm)" % (math.hypot(bf[0] - tf[0], bf[1] - tf[1]),
                                                 math.hypot(rel["BF"][0] - rel["TF"][0], rel["BF"][1] - rel["TF"][1])))
    return lines


def plan(tray_id):
    """What measure() will do, without moving: for the confirmation dialog."""
    tf, bf = read_last_fiducials(tray_id)
    return ["TF: go to X %.3f  Y %.3f  Z %.3f (last record), Focus, Detect, Center, Record" % tuple(tf),
            "BF: go to X %.3f  Y %.3f  Z %.3f (last record), Focus, Detect, Center, Record" % tuple(bf),
            "check the TF-BF distance, compute pos1/pos2/syringe (TTU Calculate_Centers), save"]


class TraySession(FiducialSession):
    """Measuring one assembly tray, as the operator does it in LabVIEW:

        for TF, then BF:  go_to -> align (Focus, Detect, Center) -> record
        then compute()

    The steps are in fidsession.FiducialSession; every motion is shown and confirmed."""

    LOCAL_MM = 5.0          # no Z travel up to 5 mm: BF has obstacles near it (operator 2026-11-16)

    NAMES = ("TF", "BF")
    Error = None                                   # set below (TrayError)

    def _search_rings(self):
        """Both marks where the webcam put them get 2 look-around rings (operator 2026-11-24: webcam
        first for the trays; the C922 lands TF within ~0.5 mm, BF ~1-1.6 mm off), else 1."""
        return self.SEARCH_RINGS_WEBCAM if self.base()[1] == "webcam" else self.SEARCH_RINGS

    def __init__(self, tray_id, feature="Assembly Tray Circle", cal=None, distance_tol_mm=0.2,
                 record_tol_um=10.0, say=None):
        self.tray = str(tray_id)
        self.rel = read_relative(tray_id)
        FiducialSession.__init__(self, "tray %s" % tray_id, dict(zip(self.NAMES, read_last_fiducials(tray_id))),
                                 feature, cal=cal, record_tol_um=record_tol_um, say=say)
        self.distance_tol_mm = distance_tol_mm

    # -- 4. compute the baseplate centers (TTU Calculate_Centers) once TF and BF are recorded
    def compute(self, g, save=True):
        missing = self.missing()
        if missing:
            raise TrayError("tray %s: record %s first" % (self.tray, " and ".join(missing)))
        m, rel = self.measured, self.rel
        d_meas = math.hypot(m["BF"][0] - m["TF"][0], m["BF"][1] - m["TF"][1])
        d_ogp = math.hypot(rel["BF"][0] - rel["TF"][0], rel["BF"][1] - rel["TF"][1])
        result = {
            "tray": self.tray, "time": datetime.datetime.now().isoformat(timespec="seconds"),
            "dry_run": bool(g.dry_run), "simulated": bool(getattr(g, "is_simulated", False)),
            "feature": self.feature, "last_recorded": self.last, "measured": dict(m),
            "tf_bf_distance_mm": {"measured": d_meas, "ogp": d_ogp, "diff_um": 1000 * (d_meas - d_ogp)},
        }
        if not g.dry_run and abs(d_meas - d_ogp) > self.distance_tol_mm:
            g.log.warning("tray %s: TF-BF distance %.4f mm, OGP %.4f mm: off by %.1f um", self.tray, d_meas, d_ogp,
                          1000 * (d_meas - d_ogp))
            raise TrayError("tray %s: measured TF-BF distance %.4f mm differs from the OGP %.4f mm by %.3f mm "
                            "(limit %.3f): wrong fiducial or wrong tray?"
                            % (self.tray, d_meas, d_ogp, d_meas - d_ogp, self.distance_tol_mm))
        result["centers"] = calculate_centers(m["TF"], m["BF"], rel)
        result["pedestal_heights"] = [rel.get("pedestal height1", [0, 0, None])[2],
                                      rel.get("pedestal height2", [0, 0, None])[2]]
        result["fiducials_txt_line"] = "\t".join("%.6f" % v for v in list(m["TF"]) + list(m["BF"]))
        g.log.info("tray %s: TF-BF %.4f mm (OGP %.4f, %+.1f um); pos1 %s; pos2 %s", self.tray, d_meas, d_ogp,
                   1000 * (d_meas - d_ogp), _fmt(result["centers"]["pos1"]), _fmt(result["centers"]["pos2"]))
        if save and not g.dry_run:
            result["saved_to"] = _save(result)
        self.result = result
        return result


TraySession.Error = TrayError


def measure(g, tray_id, feature="Assembly Tray Circle", cal=None, distance_tol_mm=0.2, save=True,
            say=None, focus=True):
    """The whole tray, automatically: for TF, then BF: go to, Focus, Detect, Center, Record;
    then compute the centers. Returns the result dict (saved as JSON when save=True).

    Every motion is confirmed (Gantry.confirm). Stops with TrayError, before any further
    motion, if a fiducial is not found or not centered, or if the measured TF-BF distance is
    off by more than distance_tol_mm. In dry-run only the travel is planned."""
    s = TraySession(tray_id, feature=feature, cal=cal, distance_tol_mm=distance_tol_mm, say=say)
    g.log.info("tray %s: measure (last TF %s, BF %s)", tray_id, s.last["TF"], s.last["BF"])
    for name in s.NAMES:
        s.go_to(g, name)
        s.align(g, name, focus=focus)
        s.record(g, name)
    return s.compute(g, save=save)


def _fmt(xyzu):
    return "X %.4f Y %.4f Z %.4f U %.4f deg" % (xyzu[0], xyzu[1], xyzu[2], math.degrees(xyzu[3]))


def summary(result):
    lines = ["tray %s%s" % (result["tray"], " (DRY-RUN: travel planned only)" if result["dry_run"] else "")]
    for k in ("TF", "BF"):
        m, l = result["measured"][k], result["last_recorded"][k]
        lines.append("  %s  X %.4f Y %.4f Z %.4f   (last record %+.1f, %+.1f um)"
                     % (k, m[0], m[1], m[2], 1000 * (m[0] - l[0]), 1000 * (m[1] - l[1])))
    dd = result["tf_bf_distance_mm"]
    lines.append("  TF-BF %.4f mm, OGP %.4f mm (%+.1f um)" % (dd["measured"], dd["ogp"], dd["diff_um"]))
    for k in ("pos1", "pos2", "syringe"):
        if "centers" in result:
            lines.append("  %-7s %s" % (k, _fmt(result["centers"][k])))
    return "\n".join(lines)


def _save(result):
    """Overwrite the tray's last measurement (the start positions of the next one)."""
    return _write_json(last_file(result["tray"]), result)
