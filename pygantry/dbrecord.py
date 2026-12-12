"""The assembly record for the parts database (TTU's hgcdb, PostgreSQL): what LabVIEW writes
after each assembly. Optional and on its own for now (the DB record tab); later part of the
assembly.

LabVIEW: Classes/Components/Stack/Data entry form.vi (the operator's form), Get stack name.vi
(the name), Check valid stack ID.vi (the checks), Get stack data.vi (the values, region always
1), then Main VIs/python_db/postgres_tools.py assembly_data_as_list():

  protomodule: INSERT proto_assembly ... RETURNING proto_no; the baseplate row and the sensor
               row get that proto_no (inserted if the part is not in the database yet); the
               sensor row also gets the grade and date/time "inspected" (the assembly's)
  module:      INSERT module_info ... RETURNING module_no; INSERT module_assembly with it; the
               protomodule's proto_assembly row gets the module_no; module_info gets bp_name and
               sen_name from proto_assembly; the hexaboard row gets the module_no

What TTU's database holds (read 2026-11-15): names without hyphens, 15 characters:

  320 P L F 3 W D TT 0154    protomodule 320PLF3WDTT0154
  320 M L F 3 W D TT 0154    its module  320MLF3WDTT0154 (the same serial)
   |  | | | | | | |  serial (4 digits)
   |  | | | | | | institution (TT)
   |  | | | | | ROC version (D = HGCROCV3d)
   |  | | | | baseplate material (W = CuW)
   |  | | | sensor thickness (3 = 300 um)
   |  | | geometry (F = Full)
   |  | resolution (L = LD)
   |  P protomodule, M module

Positions are LabVIEW's 1..4 (table slot 1: 1/2, slot 2: 3/4).

Checks: LabVIEW's, word for word (labview_checks, lookup); each one is a question, not a stop,
as LabVIEW's "Rectify parts" (the default) / "Continue with current parts":
  - the name's characters 5-8 = resolution, geometry, thickness, baseplate material of the type
  - protomodule: baseplate ID starts 320BA + geometry + resolution + material (320BAFLW);
    sensor ID's first digits (kind_of_part/sensor_thickness_resolution_type.csv: 1 = 300 um
    LD, 2 = 200 LD, 25 = 200 HD, 3 = 120 HD) give the type's thickness and resolution
  - module: hexaboard ID starts 320X + resolution + geometry (320XLF); the protomodule's ROC
    letter (9th character) = the hexaboard's (8th; kind_of_part/roc_version.csv)
  - not checked: LabVIEW's tray and PUT ID first digits (UCSB's numbering; TTU's IDs are 1, 2,
    3, so it asked on every run; the operator chose to drop it, 2026-11-15)
  - database (read-only): parts absent, already used up (or obsolete: a sensor whose grade,
    lower case, is found in "fbrokenobsolete", as postgres_tools.py), the name already assembled.

Differences from LabVIEW:
  - one transaction: either all rows are written or none;
  - a name that is already in the database is refused (LabVIEW skips the exact same
    name+parts silently and would write a second row for the same name with other parts);
  - the sensor's grade and comment are only written when given (LabVIEW writes the empty ones);
  - module_info's bp_name/sen_name are filled for this module only (LabVIEW: for all rows,
    with the same result);
  - the record is always saved locally first (out/db_records/), sent or not.
A dummy run (no base or top layer ID) is saved locally and never sent, as in LabVIEW.
"""
import datetime
import json
import os
import re

from . import config, db

OUT_DIR = os.path.join(config.PYGANTRY_DIR, "out", "db_records")
LAST_FORM = os.path.join(OUT_DIR, "last_form.json")
INSTITUTION_FILE = os.path.join(config.CONTROLLERS_DIR, "Institution.txt")
OPERATORS_FILE = os.path.join(config.CONTROLLERS_DIR, "Operators.txt")

# the codes in the name (postgres_tools.py's dictionaries; Get stack name.vi)
RESOLUTION = {"LD": "L", "HD": "H"}
GEOMETRY = {"Full": "F", "Top": "T", "Bottom": "B", "Left": "L", "Right": "R", "Five": "5"}
THICKNESS = {120: "1", 200: "2", 300: "3"}
BP_MATERIAL = {"CuW": "W", "PCB": "P", "Titanium": "T", "Carbon fiber": "C"}
ROC = {"HGCROCV3d": "D", "HGCROCV3e": "E", "HGCROCV3f": "F", "HGCROCV3c": "C", "HGCROCV3b-4": "4",
       "HGCROCV3b-2": "2", "Preseries": "X"}
INSTITUTION = {"TTU": "TT", "CMU": "CM", "UCSB": "SB", "IHEP": "IH", "NTU": "NT", "TIFR": "TI"}

# assembly type of pygantry's Assembly tab -> the record's type
ASSEMBLY_TYPE = {"Protomodule LD Full": "proto", "Module LD Full": "module"}
TAB_TYPE = {v: k for k, v in ASSEMBLY_TYPE.items()}
# the base plates TTU has now (operator 2026-11-16); BP_MATERIAL keeps all of LabVIEW's codes
BP_IN_USE = ("CuW", "Titanium")

# what the form asks for, in order: key, label (proto, module)
FIELDS = [
    ("base_layer_id", "baseplate ID", "protomodule ID"),
    ("top_layer_id", "sensor ID", "hexaboard ID"),
    ("stack_name", "protomodule name", "module name"),
]

NAME_RE = re.compile(r"^320([PM])([A-Z0-9])([A-Z0-9])([0-9])([A-Z0-9])([A-Z0-9])([A-Z]{2})([0-9]{4})$")


class RecordError(RuntimeError):
    pass


def _clean(s):
    """A part name as the database keeps it: no spaces, no hyphens, upper case (sensor names
    such as 101253_0 keep their underscore)."""
    return str(s or "").strip().replace("-", "").replace(" ", "").upper()


def institution():
    try:
        with open(INSTITUTION_FILE) as f:
            return f.read().strip() or "TTU"
    except OSError:
        return "TTU"


def operators():
    try:
        with open(OPERATORS_FILE) as f:
            return [l.strip() for l in f if l.strip()]
    except OSError:
        return []


def new(ass_type="proto"):
    """An empty record with TTU's usual choices (LD Full, 300 um, CuW, HGCROCV3d, Hybrid)."""
    if ass_type not in ("proto", "module"):
        raise RecordError("type must be proto or module, not %r" % ass_type)
    return {"ass_type": ass_type, "geometry": "Full", "resolution": "LD", "sen_thickness": 300,
            "bp_material": "CuW", "roc_version": "HGCROCV3d", "institution": institution(),
            "base_layer_id": "", "top_layer_id": "", "stack_name": "",
            "position": 1, "put_position": 1, "region": 1,
            "ass_tray_id": "", "comp_tray_id": "", "put_id": "",
            "operator": "", "glue_batch": "", "tape_batch": "", "adhesive": "Hybrid", "sen_grade": "",
            "comment": "", "date": "", "time_begin": "", "time_end": "", "temp_c": None, "rel_hum": None}


def lv_position(slot, pos):
    """LabVIEW's position 1..4 from pygantry's table slot (1/2) and position (1/2)."""
    slot, pos = int(slot), int(pos)
    if slot not in (1, 2) or pos not in (1, 2):
        raise RecordError("table slot and position are 1 or 2")
    return 2 * (slot - 1) + pos


def slot_pos(position):
    """(table slot, position) 1/2 of LabVIEW's position 1..4 (the inverse of lv_position)."""
    i = int(position)
    if i not in (1, 2, 3, 4):
        raise RecordError("position %r is not 1..4" % position)
    return 1 + (i - 1) // 2, 1 + (i - 1) % 2


def col_row(position):
    """(pos_col, pos_row) of LabVIEW's position 1..4 (postgres_tools.get_col_row)."""
    i = int(position)
    return 1 + (i - 1) // 2, 1 + (i - 1) % 2


def from_assembly(rec, assembly_type=None, slot=None, pos=None, ass_tray=None, comp_result=None,
                  begin=None, end=None):
    """Fill what pygantry knows from an assembly (the Assembly tab or the last run): type,
    position, PUT row, assembly and component tray, times. Returns the same record."""
    if assembly_type in ASSEMBLY_TYPE:
        rec["ass_type"] = ASSEMBLY_TYPE[assembly_type]
        geo = assembly_type.split()
        rec["resolution"], rec["geometry"] = geo[1], geo[2]
    if slot is not None and pos is not None:
        rec["position"] = rec["put_position"] = lv_position(slot, pos)
    if ass_tray not in (None, ""):
        rec["ass_tray_id"] = str(ass_tray)
    if comp_result:
        if comp_result.get("component_tray") not in (None, ""):
            rec["comp_tray_id"] = str(comp_result["component_tray"])
        # the part's ID read on the gantry (components.set_sensor_id / set_hexaboard_id keep {"id": ...})
        sid, hid = comp_result.get("sensor_id"), comp_result.get("hexaboard_id")
        sid = sid.get("id") if isinstance(sid, dict) else sid
        hid = hid.get("id") if isinstance(hid, dict) else hid
        if sid and rec["ass_type"] == "proto" and not rec["top_layer_id"]:
            rec["top_layer_id"] = str(sid) if "_" in str(sid) else "%s_0" % sid      # TTU's names: <ID>_0
        if hid and rec["ass_type"] == "module" and not rec["top_layer_id"]:
            rec["top_layer_id"] = _clean(hid)
    for key, t in (("time_begin", begin), ("time_end", end)):
        if isinstance(t, datetime.datetime):
            rec[key] = t.strftime("%H:%M:%S")
            rec["date"] = t.strftime("%Y-%m-%d")
    return rec


def prefix(rec):
    """The name without its serial: 320PLF3WDTT (protomodule) or 320MLF3WDTT (module)."""
    try:
        return "320%s%s%s%s%s%s%s" % (
            "P" if rec["ass_type"] == "proto" else "M", RESOLUTION[rec["resolution"]], GEOMETRY[rec["geometry"]],
            THICKNESS[int(rec["sen_thickness"])], BP_MATERIAL[rec["bp_material"]], ROC[rec["roc_version"]],
            INSTITUTION[rec["institution"]])
    except (KeyError, ValueError, TypeError) as e:
        raise RecordError("cannot build the name: unknown %s" % e)


def parse_name(name):
    """The fields of a protomodule/module name, or None if it is not one."""
    m = NAME_RE.match(_clean(name))
    if not m:
        return None
    kind, res, geo, th, bp, roc, inst, serial = m.groups()
    inv = lambda d, v: next((k for k, c in d.items() if c == v), None)
    return {"ass_type": "proto" if kind == "P" else "module", "resolution": inv(RESOLUTION, res),
            "geometry": inv(GEOMETRY, geo), "sen_thickness": inv(THICKNESS, th),
            "bp_material": inv(BP_MATERIAL, bp), "roc_version": inv(ROC, roc),
            "institution": inv(INSTITUTION, inst), "serial": serial}


def module_name_for(proto_name):
    """A module keeps its protomodule's name with P -> M (TTU's database)."""
    p = _clean(proto_name)
    return p[:3] + "M" + p[4:] if parse_name(p) and p[3] == "P" else ""


def proto_name_for(module_name):
    """The protomodule's name from its module's (M -> P), or "" if it is not a module name.
    Operator 2026-12-12: protomodules have no QR label of their own; the module label is scanned
    on the protomodule's record and its M turned into P."""
    m = _clean(module_name)
    return m[:3] + "P" + m[4:] if parse_name(m) and m[3] == "M" else ""


def name_kind_errors(rec):
    """A protomodule record needs a P name; a module record an M name on a protomodule (P) ID,
    the protomodule's own name with P -> M. Operator 2026-12-11: the module form kept the
    protomodule run's names (P name, baseplate ID), which LabVIEW's checks only warn about."""
    name, base = _clean(rec.get("stack_name")), _clean(rec.get("base_layer_id"))
    p = parse_name(name)
    if p is None:
        return []
    if rec.get("ass_type") == "proto":
        return [] if p["ass_type"] == "proto" else ["protomodule name %s is a module name (320M...): a protomodule "
                                                    "name is 320P..." % name]
    errors = []
    if p["ass_type"] != "module":
        errors.append("module name %s is a protomodule name (320P...): a module name is 320M..., e.g. %s"
                      % (name, module_name_for(name)))
    if not module_name_for(base):
        errors.append("protomodule ID %s is not a protomodule name (320P..., e.g. %s): a baseplate ID?"
                      % (base, name[:3] + "P" + name[4:] if p["ass_type"] == "module" else name))
    elif p["ass_type"] == "module" and module_name_for(base) != name:
        errors.append("module name %s does not match its protomodule %s: the module is %s"
                      % (name, base, module_name_for(base)))
    return errors


def is_dummy(rec):
    """LabVIEW: no base or top layer ID is a dummy run, never sent."""
    return not _clean(rec.get("base_layer_id")) or not _clean(rec.get("top_layer_id"))


def check(rec):
    """(errors, warnings) of a record before it is sent. Errors stop the push; warnings are
    LabVIEW's "Rectify parts / Continue with current parts" questions."""
    errors, warnings = [], []
    t = rec.get("ass_type")
    if t not in ("proto", "module"):
        return ["type must be proto or module"], []
    if is_dummy(rec):
        return [], ["dummy run (no %s or %s): saved locally, not sent to the database"
                    % (label(rec, "base_layer_id"), label(rec, "top_layer_id"))]
    try:
        prefix(rec)
    except RecordError as e:
        errors.append(str(e))
    name = _clean(rec.get("stack_name"))
    if not name:
        errors.append("no %s (scan the QR code)" % label(rec, "stack_name"))
    elif parse_name(name) is None:
        errors.append("%s %r is not a name like 320PLF3WDTT0001 (15 characters, no hyphens)"
                      % (label(rec, "stack_name"), name))
    if not errors:
        warnings += labview_checks(rec)
        errors += name_kind_errors(rec)
    for key in ("position", "put_position"):
        if str(rec.get(key)) not in ("1", "2", "3", "4"):
            errors.append("%s must be 1..4" % key.replace("_", " "))
    for key, what in (("ass_tray_id", "assembly tray ID"), ("comp_tray_id", "component tray ID"),
                      ("put_id", "PUT ID"), ("operator", "operator")):
        if not str(rec.get(key) or "").strip():
            errors.append("no %s" % what)
    if not str(rec.get("glue_batch") or "").strip():
        warnings.append("no glue batch")
    if rec.get("temp_c") in (None, "") or rec.get("rel_hum") in (None, ""):
        warnings.append("no temperature/humidity (Read T/RH)")
    if not rec.get("time_begin"):
        warnings.append("no assembly start time (now is used)")
    return errors, warnings


# LabVIEW's Check valid stack ID.vi, word for word where it has a message. Each mismatch is a
# question with "Rectify parts" (the default) or "Continue with current parts"; nothing is a hard
# stop. Codes for the baseplate/hexaboard checks are the VI's case structures.
LV_RES = {"LD": "L", "HD": "H"}
LV_GEO = {"Full": "F", "Top": "T", "Bottom": "B", "Left": "L", "Right": "R", "Five": "5"}
LV_THICK = {120: "1", 200: "2", 300: "3"}
LV_MAT = {"CuW": "W", "PCB": "P", "Titanium": "T", "Ti": "T", "Carbon fiber": "C", "CF": "C"}
KIND_DIR = os.path.join(config.ASSEMBLY_DATA, "Database Config", "kind_of_part")


def _csv(name):
    """Rows of LabVIEW's Database Config/kind_of_part/<name> (comma separated)."""
    try:
        with open(os.path.join(KIND_DIR, name)) as f:
            return [[c.strip() for c in l.split(",")] for l in f.read().splitlines() if l.strip()]
    except OSError:
        return []


def sensor_kind(sensor_id):
    """(thickness, resolution, type) from a sensor ID's first digits, as LabVIEW's Check valid
    sensor.vi: sensor_thickness_resolution_type.csv in file order (25 before 2), or None."""
    sid = _clean(sensor_id)
    for row in _csv("sensor_thickness_resolution_type.csv"):
        if len(row) >= 3 and row[0] and sid.startswith(row[0]):
            try:
                return int(row[1]), row[2], (row[3] if len(row) > 3 else "")
            except ValueError:
                continue
    return None


def sensor_first_digits(thickness, resolution):
    """The ID prefix LabVIEW expects for a sensor of this thickness and resolution ('1' for
    300 um LD), the first such row of the csv."""
    for row in _csv("sensor_thickness_resolution_type.csv"):
        if len(row) >= 3 and row[1] == str(int(thickness)) and row[2] == resolution:
            return row[0]
    return "?"


def roc_name(code):
    for row in _csv("roc_version.csv"):
        if len(row) >= 2 and row[0] == code:
            return row[1]
    return "unknown ROC (%s)" % code


def labview_checks(rec):
    """LabVIEW's checks of the name and the parts against the chosen type (no database)."""
    out = []
    t = rec["ass_type"]
    res, geo = LV_RES.get(rec["resolution"], "?"), LV_GEO.get(rec["geometry"], "?")
    th, mat = LV_THICK.get(int(rec["sen_thickness"]), "?"), LV_MAT.get(rec["bp_material"], "C")   # CF: default
    name, base, top = _clean(rec["stack_name"]), _clean(rec["base_layer_id"]), _clean(rec["top_layer_id"])
    kind = "320P" if t == "proto" else "320M"
    if name[:4] != kind or name[4:8] != res + geo + th + mat:
        out.append("For the given geometry/sensor_thickness/material/density, we expect %s%s type serial number. "
                   "You have provided %s." % (kind, res + geo + th + mat, name))
    if t == "proto":
        want = "320BA" + geo + res + mat
        if base[:8] != want:
            out.append("For the given baseplate geometry/density/material, we expect %s type serial number. You have "
                       "provided %s. Please abort and replace the baseplate on the gantry or specify the proper "
                       "assembly type." % (want, base))
        k = sensor_kind(top)
        if k is None or (k[0], k[1]) != (int(rec["sen_thickness"]), rec["resolution"]):
            out.append("For the given sensor geometry/density/thickness, we expect %sXXXXX type serial number "
                       "(%d um %s). You have provided %s%s. Please abort and replace the sensor on the gantry or "
                       "specify the proper assembly type."
                       % (sensor_first_digits(rec["sen_thickness"], rec["resolution"]), int(rec["sen_thickness"]),
                          rec["resolution"], top, (" (%d um %s)" % (k[0], k[1])) if k else ""))
    else:
        want = "320X" + res + geo
        if top[:6] != want:
            out.append("For the given hexaboard geometry/density, we expect %s type serial number. You have provided "
                       "%s. Please abort and replace the hexaboard on the gantry or specify the proper assembly type."
                       % (want, top))
        if base[8:9] != top[7:8]:
            out.append("%s is defined as a %s protomodule. %s is defined as a %s hexaboard. If this is unintended, "
                       "please replace the hexaboard or rename the protomodule before continuing assembly."
                       % (base, roc_name(base[8:9]), top, roc_name(top[7:8])))
    # Not checked: LabVIEW's tray and PUT ID first digits (assembly tray 1, component tray 2/3,
    # PUT 4/5; UCSB's numbering). TTU's IDs are plain numbers (1, 2, 3), so it asked on every
    # run; the operator (2026-11-15): what matters is that sensor, hexaboard, module type and
    # specs match.
    if base and base == top:
        out.append("Some parts are repeated. Please check and replace them.")
    return out


def label(rec, key):
    for k, proto, module in FIELDS:
        if k == key:
            return proto if rec.get("ass_type") == "proto" else module
    return key


def _when(rec, now=None):
    now = now or datetime.datetime.now()
    try:
        d = datetime.datetime.strptime(rec.get("date") or "", "%Y-%m-%d").date()
    except ValueError:
        d = now.date()
    out = []
    for key in ("time_begin", "time_end"):
        try:
            out.append(datetime.datetime.strptime(rec.get(key) or "", "%H:%M:%S").time())
        except ValueError:
            out.append(now.time().replace(microsecond=0))
    return d, out[0], out[1]


def _num_text(v):
    """temp_c / rel_hum are text columns; LabVIEW wrote '17.300000'."""
    if v in (None, ""):
        return None
    return "%.6f" % float(v)


def rows(rec, now=None):
    """The rows the push writes: {"table": {column: value}} (LabVIEW's db_upload / db_upload_info)."""
    d, t0, t1 = _when(rec, now)
    pos = int(rec["position"])
    col, row = col_row(pos)
    common = {"geometry": rec["geometry"], "resolution": rec["resolution"], "ass_run_date": d,
              "ass_time_begin": t0, "ass_time_end": t1, "pos_col": col, "pos_row": row,
              "adhesive": rec.get("adhesive") or None, "operator": rec["operator"],
              "comment": ("%s; " % rec["comment"].strip()) if (rec.get("comment") or "").strip() else None,
              "temp_c": _num_text(rec.get("temp_c")), "rel_hum": _num_text(rec.get("rel_hum")),
              "put_position": str(rec["put_position"]), "region": str(rec.get("region", 1)),
              "ass_tray_id": str(rec["ass_tray_id"]).strip(), "tape_batch": (rec.get("tape_batch") or "").strip(),
              "glue_batch": (rec.get("glue_batch") or "").strip()}
    name, base, top = _clean(rec["stack_name"]), _clean(rec["base_layer_id"]), _clean(rec["top_layer_id"])
    if rec["ass_type"] == "proto":
        r = dict(common, proto_name=name, bp_name=base, sen_name=top, bp_position=str(pos), sen_position=str(pos),
                 sen_tray_id=str(rec["comp_tray_id"]).strip(), sen_put_id=str(rec["put_id"]).strip())
        return {"proto_assembly": r}
    r = dict(common, module_name=name, proto_name=base, hxb_name=top, pml_position=str(pos), hxb_position=str(pos),
             hxb_tray_id=str(rec["comp_tray_id"]).strip(), hxb_put_id=str(rec["put_id"]).strip())
    info = {"module_name": name, "proto_name": base, "hxb_name": top, "geometry": rec["geometry"],
            "resolution": rec["resolution"], "roc_version": rec["roc_version"], "assembled": d,
            "sen_thickness": float(rec["sen_thickness"]), "bp_material": rec["bp_material"],
            "institution": rec["institution"]}
    return {"module_info": info, "module_assembly": r}


def describe(rec, now=None):
    """The rows as text (for the confirmation)."""
    out = []
    for table, r in rows(rec, now).items():
        out.append("%s:" % table)
        out += ["  %-15s %s" % (k, "" if v is None else v) for k, v in r.items()]
    if rec["ass_type"] == "proto":
        out.append("then: baseplate %s and sensor %s get the new proto_no%s"
                   % (_clean(rec["base_layer_id"]), _clean(rec["top_layer_id"]),
                      "; sensor grade %s" % rec["sen_grade"] if rec.get("sen_grade") else ""))
    else:
        out.append("then: protomodule %s and hexaboard %s get the new module_no"
                   % (_clean(rec["base_layer_id"]), _clean(rec["top_layer_id"])))
    return "\n".join(out)


def _json_default(o):
    if isinstance(o, (datetime.date, datetime.time, datetime.datetime)):
        return o.isoformat()
    return str(o)


def save(rec, result=None, out_dir=None, now=None):
    """The record (and what the push did) as out/db_records/<name>_<date>_<time>.json."""
    out_dir = out_dir or OUT_DIR
    os.makedirs(out_dir, exist_ok=True)
    now = now or datetime.datetime.now()
    name = _clean(rec.get("stack_name")) or "dummy"
    path = os.path.join(out_dir, "%s_%s.json" % (name, now.strftime("%Y%m%d_%H%M%S")))
    data = {"saved": now.isoformat(timespec="seconds"), "record": rec, "dummy": is_dummy(rec), "result": result}
    if not is_dummy(rec):
        try:
            data["rows"] = rows(rec, now)
        except Exception as e:
            data["rows"] = "not built: %s" % e
    with open(path, "w") as f:
        json.dump(data, f, indent=1, default=_json_default)
    return path


# what the operator types that stays for the next assembly
REMEMBER = ("ass_type", "geometry", "resolution", "sen_thickness", "bp_material", "roc_version", "operator",
            "glue_batch", "tape_batch", "adhesive", "put_id", "ass_tray_id", "comp_tray_id")


def load_last(path=None):
    try:
        with open(path or LAST_FORM) as f:
            d = json.load(f)
        return {k: d[k] for k in REMEMBER if k in d}
    except (OSError, ValueError):
        return {}


def save_last(rec, path=None):
    path = path or LAST_FORM
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        json.dump({k: rec.get(k) for k in REMEMBER}, f, indent=1)


# ------------------------------------------------------------------ database (pg8000)
def _own(conn, timeout_s):
    return (conn, False) if conn is not None else (db.connect(timeout_s), True)


def _close(conn, own):
    if own:
        try:
            conn.close()
        except Exception:
            pass


def lookup(rec, conn=None, timeout_s=5.0):
    """What the database says about the record's parts (read-only), as lines: the name already
    used? each part known, unused, used (by which assembly), obsolete?"""
    name, base, top = _clean(rec["stack_name"]), _clean(rec["base_layer_id"]), _clean(rec["top_layer_id"])
    t = rec["ass_type"]
    conn, own = _own(conn, timeout_s)
    out = []
    try:
        if t == "proto":
            q_name = "SELECT 1 FROM proto_assembly WHERE REPLACE(proto_name, '-', '') = :n"
            parts = (("baseplate", base, "SELECT b.obsolete, a.proto_name FROM baseplate b LEFT JOIN proto_assembly a "
                                         "ON b.proto_no = a.proto_no WHERE REPLACE(b.bp_name, '-', '') = :n "
                                         "ORDER BY b.bp_no DESC LIMIT 1"),
                     ("sensor", top, "SELECT s.grade, a.proto_name FROM sensor s LEFT JOIN proto_assembly a "
                                     "ON s.proto_no = a.proto_no WHERE REPLACE(s.sen_name, '-', '') = :n "
                                     "ORDER BY s.sen_no DESC LIMIT 1"))
        else:
            q_name = "SELECT 1 FROM module_info WHERE REPLACE(module_name, '-', '') = :n"
            parts = (("protomodule", base, "SELECT NULL, m.module_name FROM proto_assembly p LEFT JOIN module_info m "
                                           "ON p.module_no = m.module_no WHERE REPLACE(p.proto_name, '-', '') = :n "
                                           "ORDER BY p.proto_no DESC LIMIT 1"),
                     ("hexaboard", top, "SELECT h.obsolete, m.module_name FROM hexaboard h LEFT JOIN module_info m "
                                        "ON h.module_no = m.module_no WHERE REPLACE(h.hxb_name, '-', '') = :n "
                                        "ORDER BY h.hxb_no DESC LIMIT 1"))
        absent = used = assembled = False
        if name:
            assembled = bool(conn.run(q_name, n=name))
            out.append("%s %s: %s" % (label(rec, "stack_name"), name, "already assembled" if assembled else "new"))
        for what, part, q in parts:
            if not part:
                continue
            r = conn.run(q, n=part)
            if not r:
                absent = True
                out.append("%s %s: not in the database" % (what, part))
                continue
            flag, by = r[0]
            state = ("used by %s" % by) if by else "unused"
            # LabVIEW (postgres_tools.check_toplayer_in_db): a sensor is obsolete when its grade,
            # lower case, is found in 'fbrokenobsolete'; a baseplate/hexaboard by its obsolete flag
            bad = (what == "sensor" and flag and str(flag).lower() in "fbrokenobsolete") or                   (what != "sensor" and flag is True)
            if what == "sensor" and flag:
                state += ", grade %s" % flag
            if bad:
                state += ", obsolete"
            used = used or bool(by) or bad
            out.append("%s %s: %s" % (what, part, state))
        # LabVIEW's Check parts acceptable - baselayer/toplayer.vi messages
        if absent:
            out.append("Some parts are absent in the database. Please recheck the part ID. If the part exists on "
                       "hand, create the part in `postgres_control_panel` and continue assembly.")
        if used:
            out.append("Some parts are already used up in other modules. Please recheck the part ID before "
                       "continuing.")
        if assembled:
            out.append("Some stacks are already assembled. Please recheck the stack ID before continuing.")
    except Exception as e:
        raise db.DBError("lookup: %s: %s" % (type(e).__name__, e))
    finally:
        _close(conn, own)
    return out


def _insert(conn, table, row, returning=None):
    cols = list(row)
    sql = "INSERT INTO %s (%s) VALUES (%s)" % (table, ", ".join(cols), ", ".join(":%s" % c for c in cols))
    if returning:
        sql += " RETURNING %s" % returning
    r = conn.run(sql, **row)
    return r[0][0] if returning else None


def _update(conn, table, row, name_col, name):
    sets = ", ".join("%s = :%s" % (c, c) for c in row)
    conn.run("UPDATE %s SET %s WHERE REPLACE(%s, '-', '') = :_name" % (table, sets, name_col), _name=name, **row)


def _exists(conn, table, name_col, name):
    return bool(conn.run("SELECT 1 FROM %s WHERE REPLACE(%s, '-', '') = :n LIMIT 1" % (table, name_col), n=name))


def push(rec, conn=None, timeout_s=10.0, now=None):
    """Write the record (LabVIEW's proto_assembly_seq / module_assembly_seq) in one
    transaction. Raises RecordError (nothing written) for a dummy run, a record with errors or
    a name already in the database; db.DBError if the database fails (rolled back).
    Returns {"table": ..., "name": ..., "no": proto_no/module_no, "done": [lines]}."""
    if is_dummy(rec):
        raise RecordError("dummy run: not sent to the database")
    errors, _ = check(rec)
    if errors:
        raise RecordError("; ".join(errors))
    now = now or datetime.datetime.now()
    rws = rows(rec, now)
    today = now.date()
    name, base, top = _clean(rec["stack_name"]), _clean(rec["base_layer_id"]), _clean(rec["top_layer_id"])
    conn, own = _own(conn, timeout_s)
    done = []
    try:
        conn.run("START TRANSACTION")
        try:
            if rec["ass_type"] == "proto":
                if _exists(conn, "proto_assembly", "proto_name", name):
                    raise RecordError("%s is already in the database: nothing written" % name)
                no = _insert(conn, "proto_assembly", rws["proto_assembly"], returning="proto_no")
                done.append("proto_assembly: %s, proto_no %s" % (name, no))
                if _exists(conn, "baseplate", "bp_name", base):
                    _update(conn, "baseplate", {"proto_no": no}, "bp_name", base)
                    done.append("baseplate %s: proto_no %s" % (base, no))
                else:
                    _insert(conn, "baseplate", {"bp_name": base, "proto_no": no, "date_verify_received": today})
                    done.append("baseplate %s: added, proto_no %s" % (base, no))
                sen = {"proto_no": no, "date_inspect": rws["proto_assembly"]["ass_run_date"],
                       "time_inspect": rws["proto_assembly"]["ass_time_begin"]}
                if (rec.get("sen_grade") or "").strip():
                    sen["grade"] = rec["sen_grade"].strip()
                if rws["proto_assembly"]["comment"]:
                    sen["comment"] = rws["proto_assembly"]["comment"]
                if _exists(conn, "sensor", "sen_name", top):
                    _update(conn, "sensor", sen, "sen_name", top)
                    done.append("sensor %s: proto_no %s" % (top, no))
                else:
                    _insert(conn, "sensor", dict(sen, sen_name=top, date_verify_received=today))
                    done.append("sensor %s: added, proto_no %s" % (top, no))
                table = "proto_assembly"
            else:
                if _exists(conn, "module_info", "module_name", name) or _exists(conn, "module_assembly", "module_name",
                                                                                name):
                    raise RecordError("%s is already in the database: nothing written" % name)
                no = _insert(conn, "module_info", rws["module_info"], returning="module_no")
                _insert(conn, "module_assembly", dict(rws["module_assembly"], module_no=no))
                done.append("module_info + module_assembly: %s, module_no %s" % (name, no))
                _update(conn, "proto_assembly", {"module_no": no}, "proto_name", base)
                conn.run("UPDATE module_info SET bp_name = p.bp_name, sen_name = p.sen_name FROM proto_assembly p "
                         "WHERE p.proto_name = module_info.proto_name AND module_info.module_no = :no", no=no)
                done.append("protomodule %s: module_no %s" % (base, no))
                if _exists(conn, "hexaboard", "hxb_name", top):
                    _update(conn, "hexaboard", {"module_no": no}, "hxb_name", top)
                    done.append("hexaboard %s: module_no %s" % (top, no))
                else:
                    _insert(conn, "hexaboard", {"hxb_name": top, "module_no": no, "date_verify_received": today})
                    done.append("hexaboard %s: added, module_no %s" % (top, no))
                table = "module_info"
            conn.run("COMMIT")
        except Exception as e:
            try:
                conn.run("ROLLBACK")
            except Exception:
                pass
            if isinstance(e, RecordError):
                raise
            raise db.DBError("push failed, nothing written (%s: %s)" % (type(e).__name__, e))
    finally:
        _close(conn, own)
    return {"table": table, "name": name, "no": no, "done": done}
