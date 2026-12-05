"""The hexaboard's ID from its label, read with the webcam (operator 2026-11-24: "reading the qr
code on hexaboard (which is the HB number) and put them into DB").

The label is a small white sticker (~6.5 mm) with a Data Matrix code (the solid L border) and the
serial's last digits printed under it, e.g. 320XLF4CQH00281 ("00281"). Its place on the board is
fixed, so it is found from the 4 measured FDs (LABEL: board frame, FD1->FD5 and FD2->FD1).

    label_xy(fids)                     where the label is (gantry X, Y)
    find_labels(img, near)             white label-sized patches, nearest first
    decode_label(img, near)            [(id, (x, y))] read from those patches (pylibdmtx)
    read(g, cam, cal, fids, ...)       head over the label, lowered, focused: the ID (or None)

At Z 0 the webcam gives ~3.5 px per code cell: 3 of 8 pictures read, one of them wrong in 3
characters. So the head goes down (LOWER_Z), the focus is swept, several frames are read, and an ID
counts only in the hexaboard format and when READS_AGREE reads agree.
"""
import math
import re
import time

import numpy as np

from . import webcam

# the label's centre in the board frame (mm): origin the FDs' mean, u along FD1->FD5, v along
# FD2->FD1. From comp tray 2 pos 1 on 2026-11-24 (webcam picture 21:36 "left", board measured then).
LABEL = {"LD Full hexaboard": (58.15, -30.50)}

SETTINGS = {
    "lower_z": 40.0,          # head Z for the picture (Z+ down; operator: down to 55 is safe over the trays)
    "focus": (45, 70, 5),     # focus sweep at that height: Gary 2026-11-24 at Z 40 over a hexaboard: best 55
                              # (45: 216, 50: 311, 55: 366, 60: 215); at 35 the label does not read
    "frames": 4,              # pictures read
    "reads_agree": 2,         # an ID counts when this many reads agree
    "x_margin_mm": 2.0,       # keep the head this far inside the X limits (comp tray 2: X max)
    "search_px": 300,         # look for the label within this of where it should be
    "side_px": (35, 260),     # a label patch's side, px (Z 0: ~60; lowered: ~90-130)
    "decode_ms": 800,         # pylibdmtx time per patch and scale
}

ID_RE = re.compile(r"^320X[A-Z][A-Z0-9][0-9][A-Z0-9]{3}[0-9]{5}$")   # e.g. 320XLF4CQH00281


class HBCodeError(RuntimeError):
    pass


def valid(text):
    return bool(ID_RE.match(str(text or "")))


def board_frame(fids):
    """(origin, u, v) of the board from its 4 FDs (gantry X, Y)."""
    f = {k: np.asarray(fids[k][:2], float) for k in ("FD1", "FD2", "FD4", "FD5")}
    o = sum(f.values()) / 4.0
    u = f["FD5"] - f["FD1"]
    u = u / np.linalg.norm(u)
    v = f["FD1"] - f["FD2"]
    v = v - u * u.dot(v)
    v = v / np.linalg.norm(v)
    return o, u, v


def label_xy(fids, kind="LD Full hexaboard"):
    if kind not in LABEL:
        raise HBCodeError("no label position known for %s" % kind)
    o, u, v = board_frame(fids)
    a, b = LABEL[kind]
    return o + a * u + b * v


# ------------------------------------------------------------------ camera geometry (C922, tilted)
def _height_mm(cal, part_z, z_up_sign=-1):
    plane = (cal.mark or {}).get("z") if isinstance(cal.mark, dict) else None
    plane = webcam.TRACK["cal_plane_z"] if plane is None else float(plane)
    return (part_z - plane) * z_up_sign if part_z is not None else 0.0


def _factor(h, z, z_up_sign=-1):
    """How much bigger a point h mm above the calibration plane looks with the head at Z z (Z 0:
    the calibration height) than on the plane at Z 0. The picture grows from TRACK["foe_px"]."""
    d = webcam.TRACK["camera_height_mm"]
    lowered = -z_up_sign * z                              # TTU (z_up_sign -1): Z+ is down
    return d / max(10.0, d - h - lowered)


def pixel_of(cal, head, xy, part_z=None, head_z=0.0, z_up_sign=-1):
    """Where gantry point xy (at the part's height) shows in the picture, head at head (x, y), head_z."""
    return cal.project(head, [np.asarray(xy, float)[:2]], part_z, head_z, z_up_sign)[0]


def head_for(cal, xy, part_z=None, head_z=0.0, z_up_sign=-1, xlim=None):
    """Head (x, y) that shows xy at the picture's centre (X clipped to xlim, with a margin)."""
    if getattr(cal, "camera", None) is not None:
        rel = cal.camera.backproject((0.0, 0.0, head_z), [cal.center], cal.plane_z() if part_z is None else part_z)[0]
        h = np.asarray(xy, float)[:2] - rel
    else:
        foe = np.asarray(webcam.TRACK["foe_px"], float)
        k = _factor(_height_mm(cal, part_z, z_up_sign), head_z, z_up_sign)
        p_plane = foe + (cal.center - foe) / k
        h = np.asarray(xy, float)[:2] - cal.offset - cal.A.dot(p_plane - cal.center)
    if xlim is not None:
        m = SETTINGS["x_margin_mm"]
        h[0] = min(max(h[0], xlim[0] + m), xlim[1] - m)
    return h


# ------------------------------------------------------------------ finding and decoding
def find_labels(img, near=None, search_px=None, side_px=None):
    """White, near-square, label-sized patches: [(x, y, w, h)], nearest to `near` first."""
    import cv2
    lo, hi = side_px or SETTINGS["side_px"]
    r = SETTINGS["search_px"] if search_px is None else search_px
    x0 = y0 = 0
    im = img
    if near is not None:
        x0, y0 = max(0, int(near[0] - r)), max(0, int(near[1] - r))
        im = img[y0:int(near[1] + r), x0:int(near[0] + r)]
    if im.size == 0:
        return []
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    m = ((hsv[..., 2] > 170) & (hsv[..., 1] < 60)).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, _, st, _ = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if lo <= w <= hi and lo <= h <= hi and 0.7 < w / float(h) < 1.4 and a > 0.6 * w * h:
            out.append((int(x + x0), int(y + y0), int(w), int(h)))
    if near is not None:
        out.sort(key=lambda b: math.hypot(b[0] + b[2] / 2.0 - near[0], b[1] + b[3] / 2.0 - near[1]))
    return out


def _variants(c):
    """The crop as it is and a few treatments libdmtx reads better on some boards (Gary's 4 boards
    2026-11-24: a grey label on a black board, a bright label on a pale board at the picture's edge)."""
    import cv2
    yield c
    yield cv2.resize(c, None, fx=0.7, fy=0.7, interpolation=cv2.INTER_AREA)
    yield cv2.threshold(c, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
    yield cv2.createCLAHE(2.0, (8, 8)).apply(c)
    yield (255 * (c / 255.0) ** 2.0).astype(np.uint8)


def _windows(shape, near, halves=(130, 180)):
    """Square crops around `near`, shifted back inside the picture at its edges."""
    h, w = shape[:2]
    for r in halves:
        x0 = int(min(max(near[0] - r, 0), max(0, w - 2 * r)))
        y0 = int(min(max(near[1] - r, 0), max(0, h - 2 * r)))
        yield x0, y0, x0 + 2 * r, y0 + 2 * r


def decode_label(img, near=None, search_px=None, max_patches=4):
    """IDs read near `near`: [(id, (x, y) centre px)] (only valid hexaboard IDs). The white label
    patches first; when none reads (the label not white enough, or run into a bright board), square
    windows around where it should be, each in a few treatments (_variants)."""
    import cv2
    from pylibdmtx.pylibdmtx import decode
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    ms = SETTINGS["decode_ms"]

    def read(z):
        r = decode(z, timeout=ms, max_count=1)
        text = r[0].data.decode("ascii", "replace").strip().upper() if r else ""
        return text if valid(text) else ""

    for x, y, w, h in find_labels(img, near, search_px)[:max_patches]:
        m = max(w, h) // 3
        c = g[max(0, y - m):y + h + m, max(0, x - m):x + w + m]
        for sc in (1, 2):
            text = read(c if sc == 1 else cv2.resize(c, None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC))
            if text:
                return [(text, (x + w / 2.0, y + h / 2.0))]
    if near is None:
        return []
    for x0, y0, x1, y1 in _windows(g.shape, near):
        c = np.ascontiguousarray(g[y0:y1, x0:x1])
        for z in _variants(c):
            text = read(np.ascontiguousarray(z))
            if text:
                return [(text, ((x0 + x1) / 2.0, (y0 + y1) / 2.0))]
    return []


def agreed(reads, need=None):
    """The ID read at least `need` times, else None (two different IDs each that often: None)."""
    need = SETTINGS["reads_agree"] if need is None else int(need)
    counts = {}
    for r in reads:
        counts[r] = counts.get(r, 0) + 1
    ok = [k for k, n in counts.items() if n >= need]
    return ok[0] if len(ok) == 1 else None


# ------------------------------------------------------------------ on the gantry
def read(g, cam, cal, fids, kind="LD Full hexaboard", say=None, xlim=None, save_dir=None):
    """Head over the label, Z down to SETTINGS["lower_z"] (a travel: Z up, XY, Z down), focus swept,
    a few pictures read; then Z back up and the focus back. Returns {"id" (or None), "reads",
    "head", "z", "focus", "image"}."""
    say = say or (lambda t: None)
    zs = [p[2] for p in fids.values() if len(p) > 2]
    part_z = sum(zs) / len(zs) if zs else None
    zsign = getattr(g.cfg, "z_up_sign", -1)
    xy = label_xy(fids, kind)
    z = float(SETTINGS["lower_z"])
    head = head_for(cal, xy, part_z, z, zsign, xlim)
    near = pixel_of(cal, head, xy, part_z, z, zsign)
    say("hexaboard ID: the label at X %.1f Y %.1f; head X %.3f Y %.3f, Z %.1f" % (xy[0], xy[1], head[0], head[1], z))
    focus0 = getattr(cam, "focus", None)
    res = {"id": None, "reads": [], "head": [float(head[0]), float(head[1])], "z": z, "label_xy": [float(v) for v in xy],
           "expected_px": [float(near[0]), float(near[1])], "image": None, "focus": None}
    w, h = cal.size
    if not (40 <= near[0] <= w - 40 and 40 <= near[1] <= h - 40):
        raise HBCodeError("the label (X %.1f Y %.1f) would be outside the webcam's picture (px %.0f, %.0f) from the "
                          "nearest head position X %.1f: out of reach" % (xy[0], xy[1], near[0], near[1], head[0]))
    zt = getattr(g.cfg, "travel_z", 0.0)
    steps = g.travel_steps(float(head[0]), float(head[1]), z)
    g.confirm("Hexaboard ID: label close-up", "webcam over the label, Z %.0f, then back to Z %.0f%s%s"
              % (z, zt or 0.0, chr(10), g.describe(steps)))
    try:
        g.travel_to(float(head[0]), float(head[1]), z, steps=steps)
        if not getattr(g, "is_simulated", False):
            time.sleep(webcam.TRACK["settle_s"])
        if hasattr(cam, "focus_sweep"):              # the real webcam (the simulator's has no focus)
            lo, hi, st = SETTINGS["focus"]
            _, best = cam.focus_sweep(lo, hi, st)
            res["focus"] = best
        last = None
        for _ in range(int(SETTINGS["frames"])):
            img = cam.grab()
            last = img
            got = decode_label(img, near)
            res["reads"] += [t for t, _ in got[:1]]
            if agreed(res["reads"]):
                break
        res["id"] = agreed(res["reads"])
        if save_dir and last is not None:
            import cv2
            import datetime
            import os
            os.makedirs(save_dir, exist_ok=True)
            res["image"] = os.path.join(save_dir, "%s_hexaboard_label.png" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
            cv2.imwrite(res["image"], last)
    finally:
        try:
            if focus0 is not None and hasattr(cam, "set_focus"):
                cam.set_focus(focus0)
        finally:
            g.move(z=float(zt if zt is not None else 0.0))
    say("hexaboard ID: %s (reads %s)" % (res["id"] or "not read", ", ".join(res["reads"]) or "none"))
    return res
