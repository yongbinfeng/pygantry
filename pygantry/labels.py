"""QR labels on the component trays and the pick-up tools (PUTs), read with the webcam.

Operator 2026-12-12: the component trays and the PUTs carry QR labels, and an optional check at
the start of an assembly / pick and place run reads them and compares them with the Run panel.

  component tray   CT<tray>-<part>               e.g. CT1-Hex      (changes with the part only)
  PUT              P<row>-PT-<baseplate>-<part>  e.g. P3-PT-W-Hex  (changes with the part and the
                                                                    baseplate, whose thickness differs)
  part: Hex (hexaboard, module run) or Si (silicon, protomodule run)
  baseplate: Ti (titanium) or W (CuW)

Every label read from the travel height (Z 0) on 2026-12-12: the webcam sees ~187 x 108 mm, so a
label anywhere in the picture is enough and nothing is lowered. One label (P1-PT-W-Hex) read only
from a picture shifted 20 mm: a place gets up to len(RETRY_MM) pictures before "not read".
"""
from __future__ import annotations

import re

# Head X/Y (mm, at Z 0) that put each label in the webcam picture, measured 2026-12-12.
# tray labels: per table slot (component tray 1 in slot 1, tray 2 in slot 2), beside the tray on
# its -X side; PUT labels: per PUT fixture row (Region 3.txt), on the PUT's -X / -X-Y nose.
TRAY_HEAD = {1: (241.3, 858.5), 2: (1144.0, 858.0)}
PUT_HEAD = {1: (282.0, 32.4), 2: (281.0, 143.5), 3: (1182.0, 183.0), 4: (1181.0, 293.0)}
# the first picture at the place, then shifted ones (a reflection on the label, 2026-12-12)
RETRY_MM = ((0.0, 0.0), (-20.0, 0.0), (0.0, 20.0))

PART = {"hex": "Hex", "hb": "Hex", "hexaboard": "Hex", "si": "Si", "silicon": "Si", "sensor": "Si"}
BASE = {"ti": "Ti", "titanium": "Ti", "w": "W", "cuw": "W"}
# the parts database's baseplate material -> the label's
BP_MATERIAL = {"Titanium": "Ti", "CuW": "W"}
# the assembly type's part -> the label's
KIND_PART = {"LD Full hexaboard": "Hex", "LD Full sensor": "Si"}


def read(img):
    """The QR texts in a picture (both OpenCV readers: on 2026-12-12 each missed some pictures
    the other read). [] when there is none."""
    import cv2
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    out = []
    for det in (cv2.QRCodeDetector(), cv2.QRCodeDetectorAruco()):
        try:
            ok, texts, _, _ = det.detectAndDecodeMulti(gray)
        except cv2.error:
            continue
        for t in (texts if ok else ()):
            t = str(t).strip()
            if t and t not in out:
                out.append(t)
    return out


def parse(text):
    """{"what": "tray"|"put", "number": int, "part": "Hex"|"Si"|None, "base": "Ti"|"W"|None,
    "text"} of a label, or None when it is not one of ours."""
    t = str(text).strip()
    tokens = [x for x in re.split(r"[-_\s]+", t) if x]
    if not tokens:
        return None
    m = re.fullmatch(r"(CT|P)(\d+)", tokens[0], re.I)
    if not m:
        return None
    what = "tray" if m.group(1).upper() == "CT" else "put"
    part = base = None
    for x in tokens[1:]:
        k = x.lower()
        if k in PART:
            part = PART[k]
        elif k in BASE:
            base = BASE[k]
    return {"what": what, "number": int(m.group(2)), "part": part, "base": base, "text": t}


def expected(targets, kind, materials, put_row):
    """What each place's label must say, from the Run panel: [{"place", "what", "number",
    "part", "base", "head", "where"}]. targets: the ticked positions ({slot, pos, comp_tray});
    kind: the part picked up ("LD Full hexaboard" / "LD Full sensor"); materials: {(slot, pos):
    the DB record's baseplate material}; put_row(slot, pos) -> PUT fixture row."""
    part = KIND_PART.get(kind)
    out, seen = [], set()
    for t in targets:
        slot, pos = int(t["slot"]), int(t["pos"])
        key = ("tray", slot)
        if t.get("comp_tray") not in (None, "") and key not in seen and slot in TRAY_HEAD:
            seen.add(key)
            out.append({"place": "component tray %s (slot %d)" % (t["comp_tray"], slot), "what": "tray",
                        "number": int(t["comp_tray"]), "part": part, "base": None, "head": TRAY_HEAD[slot],
                        "where": "slot %d" % slot})
        row = put_row(slot, pos)
        mat = BP_MATERIAL.get(str(materials.get((slot, pos), "")).strip())
        out.append({"place": "PUT row %d (slot %d pos %d)" % (row, slot, pos), "what": "put", "number": row,
                    "part": part, "base": mat, "head": PUT_HEAD[row], "where": "slot %d pos %d" % (slot, pos)})
    return out


def compare(want, texts):
    """(label text or None, [problems]) for one place: the first of our labels read there, and
    what does not match (the run, or the DB record's baseplate). No label read -> (None,
    ["... not read"])."""
    got = [p for p in (parse(t) for t in texts) if p and p["what"] == want["what"]]
    if not got:
        others = ", ".join(texts) if texts else "no QR code"
        return None, ["%s: its label was not read (%s)" % (want["place"], others)]
    lab = got[0]
    problems = []
    name = "component tray" if want["what"] == "tray" else "PUT"
    if lab["number"] != want["number"]:
        problems.append("%s: the label says %s, a %s for %s %d, not %d" % (
            want["place"], lab["text"], name, "tray" if want["what"] == "tray" else "row", lab["number"], want["number"]))
    if want["part"] and lab["part"] != want["part"]:
        problems.append("%s: the label says %s, for %s, but this run picks up %s" % (
            want["place"], lab["text"], _part_name(lab["part"]), _part_name(want["part"])))
    if want["what"] == "put" and want["base"] and lab["base"] != want["base"]:
        if lab["base"] is None:
            problems.append("%s: the label %s names no baseplate (Ti or W)" % (want["place"], lab["text"]))
        else:
            problems.append("%s: the label says %s, for a %s baseplate, but the DB record of %s says %s" % (
                want["place"], lab["text"], _base_name(lab["base"]), want["where"], _base_name(want["base"])))
    return lab["text"], problems


def _part_name(p):
    return {"Hex": "hexaboards", "Si": "silicons"}.get(p, "no part named")


def _base_name(b):
    return {"Ti": "titanium", "W": "CuW"}.get(b, "no baseplate named")


def scan(g, cam, want, say=None, take=None):
    """Reads each place's label at the travel height (webcam.take_pictures: Z 0, no lowering),
    with up to len(RETRY_MM) pictures per place. [{"place", "text", "problems"}]."""
    from . import webcam
    say = say or (lambda t: None)
    take = take or (lambda heads: webcam.take_pictures(g, cam, heads, say=say))
    out = []
    for w in want:
        text, problems = None, []
        for dx, dy in RETRY_MM:
            head = (w["head"][0] + dx, w["head"][1] + dy)
            img = take({w["place"]: head})[w["place"]]
            text, problems = compare(w, read(img))
            if text is not None:
                break
        say("labels: %s: %s" % (w["place"], text or "not read"))
        out.append({"place": w["place"], "text": text, "problems": problems})
    return out
