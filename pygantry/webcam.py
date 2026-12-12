"""The webcam on the gantry head: a wide view for finding parts and fiducials roughly, so the
microscope camera (1.15 x 0.86 mm view) can start right on them (operator 2026-11-20: "we need to
get webcam in"; the edge search was not reliable on real parts).

The webcam (a Logitech Brio 100, DirectShow index 0) is mounted on the head, so it moves with the
microscope camera. Pictures are taken with the head at the travel height (Z = travel_z_mm), where
XY moves need no Z travel and the view is widest.

Calibration (WebcamCalibration, config/webcam_calibration.json): with the head at (hx, hy) and
travel Z, a point seen at webcam pixel p is at gantry position

    (x, y) = (hx, hy) + offset + A @ (p - center)

A (mm per pixel, any rotation or mirroring) and offset (mm) are fitted by calibrate(): a mark
measured precisely by the microscope (an assembly tray fiducial: the small dark square at a corner
of the tray's clear plate, operator 2026-11-21; NOT the round gold dot) is seen by the webcam
from a few head positions; A @ (p_i - center) + offset = mark - head_i, least squares.
The scale holds for the height it was calibrated at (the tray surface); a part's top is a few mm
higher, which changes the scale by well under 1% (a fraction of a mm at the view's edge).
"""
import datetime
import json
import math
import os
import threading
import time

import numpy as np

from . import config

CAL_FILE = os.path.join(config.PYGANTRY_DIR, "config", "webcam_calibration.json")
IMG_DIR = os.path.join(config.PYGANTRY_DIR, "out", "images", "webcam")
# Operator 2026-12-12: the pictures kept only to investigate the fiducial detection (the list in
# docs/reference.md, "Debugging aids to remove once stable"): the outline pictures, every centring
# picture and the tray marks' lowered pictures. False stops them all once the detection is
# stable; the pictures of a miss (missed_*) are kept either way. Nothing detected depends on it.
KEEP_DEBUG_PICTURES = True
DEFAULT = {"index": 0, "width": 1920, "height": 1080,
           "rotate_180": True,   # operator 2026-11-21: as mounted, the picture's X and Y were both reversed
           # fixed exposure (DirectShow units, log2 seconds: -6 = 1/64 s), or None for auto. Comparing
           # pictures needs it fixed: on auto, a bright reflection on silicon darkens the whole frame
           # (2026-11-21). Not set yet: to be chosen on the gantry.
           "exposure": None,
           # Logitech C922 on the head since 2026-11-24 (out/c922_test/REPORT.md). Its controls reset
           # when it is unplugged, so every open sets them: MJPG (YUY2 at 1920x1080 is slow), autofocus
           # off at a fixed focus (0 = far .. 250 = near, steps of 5; 2026-11-24 as mounted: 25 sharpest
           # on the bare granite at home; on the trays at Z 0: 45 sharp by eye, 35 sharpest in Gary's
           # webcam_focus sweep, used for the calibration), white balance fixed. None: left as the
           # camera has it.
           "fourcc": "MJPG",
           "focus": 35,
           "wb_kelvin": 4000}

MARK = {
    # the tray fiducial as the C922 sees it at the travel height: a 130 x 130 px gray crop around
    # the dark square, oriented (orient) like every picture. Since the remount of 2026-12-03: tray 1
    # TF (picture 20261203_111813_088, head at X 543.6 Y 666.4 Z 0, chip centred by Gary_the_gantry).
    # The remounted webcam sees the chip at another angle: the 11-24 template (tray 2 TF, picture
    # 20261124_184305_321, ref (62, 36)) matched it at 0.60-0.75 only; kept as
    # webcam_tray_fiducial_c922_1124.png. The Brio's (2026-11-21, tray 1 BF, ref (63, 107)) as
    # webcam_tray_fiducial_brio.png.
    "template": os.path.join(config.PYGANTRY_DIR, "config", "webcam_tray_fiducial.png"),
    # THE POINT the microscope measures, on TF and BF alike: the small crossing of the THIN L lines
    # just outside the chip's thick black L (operator 2026-11-21, 11-25 and again 12-03) - NOT the
    # thick L's corner. In template pixels: picture (965, 489). (12-03 it was first put on the thick
    # corner, (965, 496.5): 7.5 px = 0.82 mm, which went into the calibration's offset.)
    "ref_px": (62.0, 29.0),
    # the chip's outline in the template (its 4 corners, by eye; the mask of detect_chip)
    "poly": [(63, 26), (100, 73), (41, 123), (5, 78)],
    # the same chip at BF (its L turned otherwise, a cable and the cup ring beside it): its own
    # template, tried too. Since the remount of 2026-12-03: tray 1 BF (picture 20261203_113611_110,
    # head X 528.236 Y 1053.742 Z 0). Its point, the thin lines' crossing: picture (960, 532.5) by eye,
    # and where the corrected calibration puts the microscope's BF (960.0, 532.6). The 11-24 one
    # (tray 2 BF, ref (64.8, 124.2), 0.60 on the new picture) is kept as
    # webcam_tray_fiducial_bf_c922_1124.png.
    "more": [(os.path.join(config.PYGANTRY_DIR, "config", "webcam_tray_fiducial_bf.png"), (40.0, 92.5),
              [(22, 31), (92, 17), (107, 72), (37, 97)])],
    "near_tight_px": 40,     # with the camera model: look this close to where it should be ...
    "near_min_score": 0.68,  # ... and take a match from this score
    "min_score": 0.80,       # normalized correlation: 1.0 on its own picture, 0.99 blurred or 5% scaled;
                             # the best elsewhere (other picture, other rotation) 0.67
    "near_px": 500,          # with `near`: only matches this close to it (a 20 mm diagonal step is ~350 px)
}
_TEMPLATE = {}


class WebcamError(RuntimeError):
    pass


def orient(img, rotate_180=None):
    """A raw webcam frame turned the way the gantry sees it (DEFAULT["rotate_180"])."""
    import cv2
    if DEFAULT["rotate_180"] if rotate_180 is None else rotate_180:
        return cv2.flip(img, -1)
    return img


# ------------------------------------------------------------------------------------- camera
class Webcam:
    """The real webcam through OpenCV (DirectShow). Opened at the first grab; one grab at a time.
    Another program holding it (e.g. the Windows Camera app) makes the grab fail."""

    def __init__(self, index=None, width=None, height=None, exposure=None, focus=None):
        self.index = DEFAULT["index"] if index is None else int(index)
        self.size = (int(width or DEFAULT["width"]), int(height or DEFAULT["height"]))
        self.exposure = DEFAULT["exposure"] if exposure is None else float(exposure)
        self.focus = DEFAULT["focus"] if focus is None else int(focus)
        self._cap = None
        self._lock = threading.Lock()

    def _open(self):
        import cv2
        cap = cv2.VideoCapture(self.index, cv2.CAP_DSHOW)
        if not cap.isOpened():
            raise WebcamError("webcam %d not available (another program using it, e.g. the Camera app?)" % self.index)
        if DEFAULT.get("fourcc"):
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*DEFAULT["fourcc"]))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        if self.exposure is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)            # DirectShow: 0.25 = manual
            cap.set(cv2.CAP_PROP_EXPOSURE, self.exposure)
        if DEFAULT.get("wb_kelvin"):
            cap.set(cv2.CAP_PROP_AUTO_WB, 0)
            cap.set(cv2.CAP_PROP_WB_TEMPERATURE, float(DEFAULT["wb_kelvin"]))
        if self.focus is not None:
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
            cap.set(cv2.CAP_PROP_FOCUS, float(self.focus))
        for _ in range(10):                       # auto exposure settles over the first frames
            cap.read()
        self._cap = cap

    def set_focus(self, value):
        """Autofocus off and the focus at value (C922: 0 = far .. 250 = near, steps of 5)."""
        import cv2
        with self._lock:
            self.focus = int(value)
            if self._cap is not None:
                self._cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
                self._cap.set(cv2.CAP_PROP_FOCUS, float(self.focus))

    def focus_sweep(self, lo=0, hi=120, step=5, settle_s=0.3):
        """No motion: the focus values lo..hi, each scored by sharpness() of a fresh picture; ends at
        the sharpest. Returns [(focus, score)], best."""
        import time
        res = []
        for v in range(int(lo), int(hi) + 1, int(step)):
            self.set_focus(v)
            time.sleep(settle_s)
            self.grab()                           # the first after a change may be from before it
            res.append((v, sharpness(self.grab())))
        best = max(res, key=lambda r: r[1])[0]
        self.set_focus(best)
        return res, best

    def grab(self, frames=3):
        """A fresh BGR frame, turned by orient() (a few frames are read: the driver keeps old ones;
        the live view, reading all the time, takes frames=1)."""
        with self._lock:
            if self._cap is None:
                self._open()
            img = None
            for _ in range(max(1, int(frames))):
                ok, f = self._cap.read()
                if ok:
                    img = f
            if img is None:
                self.close_locked()
                raise WebcamError("webcam %d: no image" % self.index)
            return orient(img)

    def close_locked(self):
        if self._cap is not None:
            self._cap.release()
            self._cap = None

    def close(self):
        with self._lock:
            self.close_locked()


def sharpness(img, frac=0.5):
    """Focus score: variance of the Laplacian over the middle `frac` of the picture."""
    import cv2
    h, w = img.shape[:2]
    roi = img[int(h * (1 - frac) / 2):int(h * (1 + frac) / 2), int(w * (1 - frac) / 2):int(w * (1 + frac) / 2)]
    g = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY) if roi.ndim == 3 else roi
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


class SimWebcam:
    """The simulator's webcam: a gray table with the tray fiducial (MARK's template) at given gantry
    positions, seen through a known A and offset from the head position (for the tests and the
    --sim GUI). The default offset is about the real one (2026-11-21: the webcam sees ~120 mm to
    the -X side and ~30 mm to +Y of the microscope)."""

    def __init__(self, position_fn, marks, A=None, offset=(-120.0, 30.0), size=(1920, 1080),
                 noise=3.0, seed=0):
        self.position_fn = position_fn
        self.marks = [np.asarray(d, float)[:2] for d in marks]
        th = math.radians(2.0)
        s = 0.06                                   # mm per pixel
        self.A = np.asarray(A if A is not None else s * np.array([[math.cos(th), -math.sin(th)],
                                                                  [math.sin(th), math.cos(th)]]), float)
        self.offset = np.asarray(offset, float)
        self.size = (int(size[0]), int(size[1]))
        self.rng = np.random.RandomState(seed)
        self.noise = noise

    def grab(self, frames=1):
        import cv2
        w, h = self.size
        tpl = template().astype(np.float32)
        th, tw = tpl.shape
        img = np.full((h, w, 3), float(np.median(tpl)), np.float32)
        here = np.asarray(self.position_fn(), float)[:2]
        c = np.array([w / 2.0, h / 2.0])
        Ainv = np.linalg.inv(self.A)
        for d in self.marks:
            p = c + Ainv.dot(d - here - self.offset)
            x0, y0 = int(round(p[0] - MARK["ref_px"][0])), int(round(p[1] - MARK["ref_px"][1]))
            a0, b0 = max(x0, 0), max(y0, 0)
            a1, b1 = min(x0 + tw, w), min(y0 + th, h)
            if a1 > a0 and b1 > b0:
                img[b0:b1, a0:a1, :] = tpl[b0 - y0:b1 - y0, a0 - x0:a1 - x0, None]
        if self.noise:
            img += self.rng.normal(0, self.noise, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)

    def close(self):
        pass


# ------------------------------------------------------------------------------------- the fiducial
def template(path=None):
    """The tray fiducial's webcam template (gray, uint8), MARK["template"] by default."""
    import cv2
    path = path or MARK["template"]
    if path not in _TEMPLATE:
        t = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if t is None:
            raise WebcamError("webcam: no fiducial template at %s" % path)
        _TEMPLATE[path] = t
    return _TEMPLATE[path]


def _ref_turned(ref, shape, k):
    """Where template pixel `ref` (x, y) lands after np.rot90(template, k)."""
    m = np.zeros(shape, np.uint8)
    m[int(round(ref[1])), int(round(ref[0]))] = 1
    y, x = np.unravel_index(np.argmax(np.rot90(m, k)), np.rot90(m, k).shape)
    return float(x) + (ref[0] - round(ref[0])), float(y) + (ref[1] - round(ref[1]))


def _zoomed(t, ref, zoom):
    """A template (and its ref pixel) made zoom times larger: for a picture with the head lowered."""
    import cv2
    if abs(zoom - 1.0) < 1e-6:
        return t, ref
    return (cv2.resize(t, None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC),
            ((ref[0] + 0.5) * zoom - 0.5, (ref[1] + 0.5) * zoom - 0.5))


def detect_mark(img, near=None, tpl=None, min_score=None, ref=None, near_px=None, zoom=1.0):
    """The assembly tray fiducial in a webcam image: (x, y, score), the pixel of the point the
    microscope measures (MARK["ref_px"]: the crossing of the square's two thin lines), or None. Normalized template matching (the template and its 90/180/270 degree
    turns, for a fiducial at another corner); with `near` (x, y), the best match within
    MARK["near_px"] (or near_px) of it, else the best match in the picture. zoom: the picture is
    this much larger than at Z 0 (the head lowered, webcam.zoom): the templates are scaled to it."""
    import cv2
    near_px = (MARK["near_px"] if near_px is None else float(near_px)) * zoom
    t0 = template() if tpl is None else tpl
    ref = MARK["ref_px"] if ref is None else ref
    t0, ref = _zoomed(t0, ref, zoom)
    th = MARK["min_score"] if min_score is None else float(min_score)
    im = np.asarray(img)
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY) if im.ndim == 3 else im
    ox = oy = 0
    if near is not None:                       # search only around `near` (faster with many turns)
        m = int(near_px + max(t0.shape))
        x0, y0 = max(0, int(near[0]) - m), max(0, int(near[1]) - m)
        g, ox, oy = g[y0:int(near[1]) + m, x0:int(near[0]) + m], x0, y0
    tpls = [(t0, ref)]
    if tpl is None:                            # the other chips' looks too (MARK["more"]: tray BF)
        tpls += [_zoomed(template(e[0]), e[1], zoom) for e in MARK.get("more", ())]
    best = None
    for t1, r1 in tpls:
        for k in range(4):
            t = np.ascontiguousarray(np.rot90(t1, k))
            if g.shape[0] < t.shape[0] or g.shape[1] < t.shape[1]:
                continue
            res = cv2.matchTemplate(g, t, cv2.TM_CCOEFF_NORMED)
            rx, ry = _ref_turned(r1, t1.shape, k)
            if near is not None:
                ys, xs = np.mgrid[0:res.shape[0], 0:res.shape[1]]
                far = np.hypot(xs + ox + rx - near[0], ys + oy + ry - near[1]) > near_px
                res = np.where(far, -1.0, res)
            _, mx, _, loc = cv2.minMaxLoc(res)
            if best is None or mx > best[2]:
                best = (loc[0] + ox + rx, loc[1] + oy + ry, float(mx))
    if best is None or best[2] < th:
        return None
    return best


# ------------------------------------------------------------------------- the chip at any angle
# Every tray's TF and BF chip is the same small dark square with a thick black L; only its turn in
# the webcam differs from tray to tray (operator 2026-12-03; tray 2's are ~45 deg from tray 1's), and
# its surroundings differ (a hole, a cable, the cup ring). So the search below matches the chip ALONE
# (a mask over the chip's outline) turned by any angle. The point it returns is the template's
# ref_px turned with it: the thin lines' crossing, the microscope's point.
ANGLE = {
    "step_deg": 6.0,          # coarse turns (at `scale`), then 1 deg steps around the best
    "scale": 0.5,
    "blur_px": 1.5,           # the chip's fine texture (a grid) differs with the light: blurred away
    "grow_px": 3.0,           # the mask: the chip's outline plus this
    "near_px": 300,           # with `near`: look this far from it
    "hint_min_score": 0.68,   # a turn kept for the next search only from a clear match (2026-12-03:
                              # tray 2's right ones 0.72-0.76, tray 3's wrong one at Z 60 0.63)
    "min_score": 0.62,        # Z 0, 2026-12-03 (blurred, masked): the chips 0.67-1.0 (tray 2's
                              # 0.67-0.74), elsewhere <= 0.63 (a gold dot), on silicon 0.50
}
_CHIPS = {}


def chip_list(marks=None):
    """[(path, ref_px, outline)] of the chip templates for the any-angle search (MARK's by default:
    the TF template and MARK["more"], those with an outline)."""
    m = MARK if marks is None else marks
    out = []
    if m.get("poly"):
        out.append((m["template"], tuple(m["ref_px"]), m["poly"]))
    for e in m.get("more", ()):
        if len(e) > 2 and e[2]:
            out.append((e[0], tuple(e[1]), e[2]))
    return out


def _chip(path, ref, poly, s):
    """A chip template at scale s, blurred, with its mask, centre and radius (cached)."""
    import cv2
    key = (path, tuple(ref), tuple(map(tuple, poly)), s)
    if key not in _CHIPS:
        t = template(path)
        b = float(ANGLE["blur_px"])
        t = cv2.GaussianBlur(t, (0, 0), b) if b > 0 else t
        P = np.asarray(poly, np.float32)
        c = P.mean(axis=0)
        d = np.linalg.norm(P - c, axis=1)
        P = c + (P - c) * (1.0 + float(ANGLE["grow_px"]) / d.mean())
        mask = np.zeros(t.shape, np.uint8)
        cv2.fillPoly(mask, [np.round(P).astype(np.int32)], 255)
        if s != 1.0:
            t = cv2.resize(t, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
            mask = cv2.resize(mask, None, fx=s, fy=s, interpolation=cv2.INTER_NEAREST)
        _CHIPS[key] = {"t": t, "mask": mask, "c": c * s, "r": int(np.ceil(d.max() * s + ANGLE["grow_px"] * s)) + 2,
                       "ref": (ref[0] * s, ref[1] * s)}
    return _CHIPS[key]


def _turned(ch, ang):
    """The chip template, mask and ref point turned by ang degrees about the chip's centre."""
    import cv2
    r = ch["r"]
    M = cv2.getRotationMatrix2D((float(ch["c"][0]), float(ch["c"][1])), float(ang), 1.0)
    M[:, 2] += [r - ch["c"][0], r - ch["c"][1]]
    n = 2 * r + 1
    tt = cv2.warpAffine(ch["t"], M, (n, n), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    mm = cv2.warpAffine(ch["mask"], M, (n, n), flags=cv2.INTER_NEAREST)
    return tt, mm, M.dot([ch["ref"][0], ch["ref"][1], 1.0])


def detect_chip(img, near=None, near_px=None, chips=None, min_score=None, zoom=1.0, hint=None):
    """The tray chip at any angle (masked, blurred template matching; ANGLE): (x, y, score, angle,
    chip) of its thin lines' crossing (chip: its template's file name), or None. With `near`, only
    within near_px of it. zoom: as detect_mark (the chips scaled to the picture). hint {"chip",
    "angle"} (where this mark was found before: a tray's chips are always turned the same way):
    that chip within +/- 2 coarse steps of that angle first (~25x faster), every chip and angle
    only when it is not found there."""
    import cv2
    chips = chip_list() if chips is None else chips
    if not chips:
        return None
    th = ANGLE["min_score"] if min_score is None else float(min_score)
    near_px0 = near_px
    near_px = (ANGLE["near_px"] if near_px is None else float(near_px)) * zoom
    s = float(ANGLE["scale"])
    z = float(zoom)
    im = np.asarray(img)
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY) if im.ndim == 3 else im
    b = float(ANGLE["blur_px"])
    g = cv2.GaussianBlur(g, (0, 0), b) if b > 0 else g
    x0 = y0 = 0
    if near is not None:
        m = int(near_px + max(_chip(p, r, q, z)["r"] for p, r, q in chips) + 2)
        x0, y0 = max(0, int(near[0]) - m), max(0, int(near[1]) - m)
        g = g[y0:int(near[1]) + m, x0:int(near[0]) + m]
    small = cv2.resize(g, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    step = float(ANGLE["step_deg"])
    plan = [(i, np.arange(0.0, 360.0, step)) for i in range(len(chips))]
    hinted = False
    if hint:
        idx = [i for i, c in enumerate(chips) if os.path.basename(c[0]) == hint.get("chip")]
        if idx and hint.get("angle") is not None:
            a = float(hint["angle"])
            plan, hinted = [(idx[0], np.arange(a - 2 * step, a + 2 * step + 1e-6, step))], True
    coarse = None
    for i, angles in plan:
        p, r, q = chips[i]
        ch = _chip(p, r, q, s * z)
        for a in angles:
            tt, mm, _ = _turned(ch, a)
            if small.shape[0] < tt.shape[0] or small.shape[1] < tt.shape[1]:
                continue
            res = cv2.matchTemplate(small, tt, cv2.TM_CCOEFF_NORMED, mask=mm)
            res[~np.isfinite(res)] = -1.0
            _, mx, _, loc = cv2.minMaxLoc(res)
            if coarse is None or mx > coarse[0]:
                coarse = (mx, i, a, loc)
    if coarse is None:
        return None
    _, i, a0, loc = coarse
    ch = _chip(*chips[i], z)
    X, Y = loc[0] / s, loc[1] / s
    best = None
    for a in np.arange(a0 - step, a0 + step + 1e-6, 1.0):
        tt, mm, rr = _turned(ch, a)
        wx, wy = int(max(0, X - 12)), int(max(0, Y - 12))
        win = g[wy:wy + tt.shape[0] + 24, wx:wx + tt.shape[1] + 24]
        if win.shape[0] < tt.shape[0] or win.shape[1] < tt.shape[1]:
            continue
        res = cv2.matchTemplate(win, tt, cv2.TM_CCOEFF_NORMED, mask=mm)
        res[~np.isfinite(res)] = -1.0
        _, mx, _, l2 = cv2.minMaxLoc(res)
        if best is None or mx > best[2]:
            best = (l2[0] + wx + x0 + rr[0], l2[1] + wy + y0 + rr[1], float(mx), float(a % 360.0),
                    os.path.basename(chips[i][0]))
    far = best is not None and near is not None and math.hypot(best[0] - near[0], best[1] - near[1]) > near_px
    if best is None or best[2] < th or far:
        if hinted:                                     # not where it was turned before: every chip and angle
            return detect_chip(img, near=near, near_px=near_px0, chips=chips, min_score=min_score, zoom=zoom)
        return None
    return best


# how each tray mark was found last (operator 2026-12-03: a tray measurement waited ~20-50 s on the
# any-angle search, 2 chips x 60 turns per mark): {"tray 3 TF": {"how", "chip", "angle", "time"}}
CHIP_HINTS_FILE = os.path.join(config.PYGANTRY_DIR, "out", "webcam_chip_hints.json")


def load_chip_hints(path=None):
    try:
        with open(path or CHIP_HINTS_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_chip_hint(key, how, m, path=None):
    """Keep how (template / any angle), and for any angle which chip at what angle, the mark was found."""
    path = path or CHIP_HINTS_FILE
    d = load_chip_hints(path)
    d[key] = {"how": how, "time": datetime.datetime.now().isoformat(timespec="seconds")}
    if how == "any angle" and len(m) > 4:
        d[key].update(chip=m[4], angle=round(float(m[3]), 1))
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as f:
            json.dump(d, f, indent=1, sort_keys=True)
    except OSError:
        pass


# ------------------------------------------------------------------------------------- camera model
CAMERA_KEYS = ("tx", "ty", "tz", "rx", "ry", "rz", "f", "k1", "k2", "p1", "p2")


def _rot(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]).dot(np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]))
            .dot(np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])))


class Camera:
    """The webcam as a pinhole camera fixed to the head, with lens distortion (2026-11-24: the
    affine calibration was off by up to ~2 mm toward the picture's edges at a part's height; the
    C922 is tilted ~3 deg and its lens bends). World points are (gantry X, Y, machine Z of the point
    (Z+ down, as the microscope's focus: tray ~80.5, hexaboard ~63.6)); the camera's centre is the
    head (X, Y, Z) + (tx, ty, tz); rx, ry, rz its turn; f in px; k1, k2 radial and p1, p2 tangential
    distortion about the picture's centre (cx, cy)."""

    def __init__(self, params, center=(960.0, 540.0), rms_px=None, n=0, time=None):
        self.p = {k: float(params[k]) for k in CAMERA_KEYS}
        self.c = np.asarray(center, float)
        self.R = _rot(self.p["rx"], self.p["ry"], self.p["rz"])
        self.rms_px, self.n, self.time = rms_px, n, time

    def to_dict(self):
        return {"params": dict(self.p), "center_px": self.c.tolist(), "rms_px": self.rms_px, "n_points": self.n,
                "time": self.time}

    @classmethod
    def from_dict(cls, d):
        return cls(d["params"], d.get("center_px", (960.0, 540.0)), d.get("rms_px"), d.get("n_points", 0), d.get("time"))

    def _distort(self, xn, yn):
        p = self.p
        r2 = xn * xn + yn * yn
        d = 1 + p["k1"] * r2 + p["k2"] * r2 * r2
        return (xn * d + 2 * p["p1"] * xn * yn + p["p2"] * (r2 + 2 * xn * xn),
                yn * d + p["p1"] * (r2 + 2 * yn * yn) + 2 * p["p2"] * xn * yn)

    def project(self, head, world):
        """Pixels (N, 2) of world points (N, 3) with the head at head (x, y, z)."""
        W = np.atleast_2d(np.asarray(world, float))
        C = np.asarray(head, float)[:3] + np.array([self.p["tx"], self.p["ty"], self.p["tz"]])
        Pc = (W - C).dot(self.R.T)
        xd, yd = self._distort(Pc[:, 0] / Pc[:, 2], Pc[:, 1] / Pc[:, 2])
        return np.stack([self.p["f"] * xd + self.c[0], self.p["f"] * yd + self.c[1]], axis=1)

    def backproject(self, head, px, world_z):
        """World X, Y (N, 2) at machine Z world_z of pixels (N, 2) with the head at head (x, y, z)."""
        q = np.atleast_2d(np.asarray(px, float))
        xd, yd = (q[:, 0] - self.c[0]) / self.p["f"], (q[:, 1] - self.c[1]) / self.p["f"]
        xn, yn = xd.copy(), yd.copy()
        for _ in range(30):                       # undistort (fixed point)
            ex, ey = self._distort(xn, yn)
            xn, yn = xn - (ex - xd), yn - (ey - yd)
        rays = np.stack([xn, yn, np.ones_like(xn)], axis=1).dot(self.R)      # camera -> world directions
        C = np.asarray(head, float)[:3] + np.array([self.p["tx"], self.p["ty"], self.p["tz"]])
        t = (float(world_z) - C[2]) / rays[:, 2]
        return C[:2] + rays[:, :2] * t[:, None]


# The webcam's error on each tray mark, learned from the microscope (operator 2026-12-04: "the tray2 BF
# fiducial always fail ... the same wrong position"): record - webcam guess (X, Y mm) of every mark found
# in its own picture. 2026-12-04 00:52-16:04, 5 runs: tray 2 BF dY -0.41..-0.49 every time (the microscope
# sees +/-0.35 mm in Y, so never in its first picture), tray 2 TF -0.19..-0.30, tray 3 BF -0.19..-0.32,
# tray 3 TF -0.30..-0.54 (once 0.00). The median of the newest TRAY_BIAS_KEEP is added to the next guess.
TRAY_BIAS_FILE = os.path.join(config.PYGANTRY_DIR, "out", "webcam_tray_bias.json")
TRAY_BIAS_KEEP = 8
TRAY_BIAS_MIN = 3           # fewer samples: no correction
TRAY_BIAS_MAX_MM = 1.5      # a sample further off is a wrong match (the blurred Z 60 run: 1.9 mm), not kept


def load_tray_bias(path=None):
    try:
        with open(path or TRAY_BIAS_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def _median(v):
    v = sorted(v)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def tray_bias(key, path=None):
    """(dx, dy, n): what to add to the webcam's guess of a tray mark ("tray 2 BF"), the median of its
    newest TRAY_BIAS_KEEP samples; (0, 0, n) with fewer than TRAY_BIAS_MIN."""
    s = load_tray_bias(path).get(key, [])[-TRAY_BIAS_KEEP:]
    if len(s) < TRAY_BIAS_MIN:
        return 0.0, 0.0, len(s)
    return _median([a[0] for a in s]), _median([a[1] for a in s]), len(s)


def tray_bias_from_others(key, path=None):
    """(dx, dy, trays) for a tray mark with too few samples of its own: the median of the other trays'
    corrections of the same mark (TF or BF). Operator 2026-12-10: tray 1, new to the webcam, started
    uncorrected and the microscope missed TF and BF in 3 runs (webcam off by (-0.2, +0.77) mm); the
    other trays' marks had the same Y error (the webcam's drift since its 12-03 calibration), so a
    new tray starts from theirs. (0, 0, 0) when no other tray has enough."""
    mark = key.split()[-1]
    d = load_tray_bias(path)
    got = [tray_bias(k, path) for k in d if k != key and k.split()[-1] == mark]
    got = [(a, b) for a, b, n in got if n >= TRAY_BIAS_MIN]
    if not got:
        return 0.0, 0.0, 0
    return _median([a for a, b in got]), _median([b for a, b in got]), len(got)


def add_tray_bias(key, dx, dy, path=None):
    """Keep one sample (record - raw webcam guess) for a tray mark; False when it is too far off to be
    the webcam's error."""
    if abs(dx) > TRAY_BIAS_MAX_MM or abs(dy) > TRAY_BIAS_MAX_MM:
        return False
    path = path or TRAY_BIAS_FILE
    d = load_tray_bias(path)
    d[key] = (d.get(key, []) + [[round(float(dx), 4), round(float(dy), 4),
                                 datetime.datetime.now().isoformat(timespec="seconds")]])[-2 * TRAY_BIAS_KEEP:]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=1, sort_keys=True)
    os.replace(tmp, path)
    return True


OBS_FILE = os.path.join(config.PYGANTRY_DIR, "out", "webcam_obs.json")
OBS_KEEP = 600


def add_observations(new, path=None):
    """Keep webcam observations for refitting the camera: [{"head", "world", "px", "group", "file"}]
    (a tray's TF, a hexaboard's FD dots, each with the microscope's position). The newest OBS_KEEP."""
    path = path or OBS_FILE
    try:
        with open(path) as f:
            old = json.load(f)
    except (OSError, ValueError):
        old = []
    allobs = (old + list(new))[-OBS_KEEP:]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(allobs, f, indent=1)
    os.replace(tmp, path)
    return len(allobs)


def set_aside_observations(path=None):
    """A new calibration (the webcam moved or was remounted): the kept observations belong to the
    old mount; renamed with the time, not deleted. Returns the new name or None."""
    path = path or OBS_FILE
    if not os.path.exists(path):
        return None
    new = path.replace(".json", "_until_%s.json" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.replace(path, new)
    return new


def refit_camera(cal, path=None, min_points=15, max_rms_px=3.0):
    """No motion: the camera model refitted from the kept observations (outliers > max(3 sigma, 4 px)
    left out, at most 3 rounds). Returns (Camera, residuals, dropped) or raises WebcamError when there
    are too few points or the fit is poor; the caller saves it."""
    try:
        with open(path or OBS_FILE) as f:
            obs = json.load(f)
    except (OSError, ValueError):
        obs = []
    if len(obs) < min_points:
        raise WebcamError("only %d webcam observations (need %d)" % (len(obs), min_points))
    start = cal.camera.p if cal.camera is not None else None
    dropped = []
    for _ in range(3):
        cam, e = fit_camera(obs, start=start)
        lim = max(3 * cam.rms_px, 4.0)
        bad = [i for i, x in enumerate(e) if x > lim]
        if not bad:
            break
        dropped += [obs[i] for i in bad]
        obs = [o for i, o in enumerate(obs) if i not in bad]
        start = cam.p
    if cam.rms_px > max_rms_px:
        raise WebcamError("camera refit rms %.2f px > %.1f: not taken" % (cam.rms_px, max_rms_px))
    return cam, e, dropped


def fit_camera(obs, start=None, center=(960.0, 540.0), iters=200):
    """The Camera from observations [{"head": [x, y, z], "world": [x, y, z], "px": [u, v]}] (least
    squares in px, Levenberg-Marquardt). Returns (Camera, residuals px per observation)."""
    keys = CAMERA_KEYS
    p = np.array([(start or {}).get(k, v) for k, v in zip(keys, (-106.0, 87.0, -78.5, 0, 0, 0, 1451.0, 0, 0, 0, 0))],
                 float)
    H = np.array([o["head"] for o in obs], float)
    Wd = np.array([o["world"] for o in obs], float)
    Q = np.array([o["px"] for o in obs], float)

    def res(v):
        cam = Camera(dict(zip(keys, v)), center)
        out = np.empty((len(obs), 2))
        for i in range(len(obs)):
            out[i] = cam.project(H[i], Wd[i:i + 1])[0]
        return (out - Q).ravel()
    r, lam = res(p), 1e-3
    for _ in range(iters):
        J = np.empty((len(r), len(p)))
        for i in range(len(p)):
            h = 1e-6 * max(1.0, abs(p[i]))
            q = p.copy()
            q[i] += h
            J[:, i] = (res(q) - r) / h
        A, g = J.T.dot(J), J.T.dot(r)
        while True:
            dp = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
            r2 = res(p + dp)
            if r2.dot(r2) < r.dot(r):
                p, r, lam = p + dp, r2, lam / 3
                break
            lam *= 4
            if lam > 1e8:
                break
        if lam > 1e8 or np.abs(dp).max() < 1e-9:
            break
    e = np.hypot(r[0::2], r[1::2])
    cam = Camera(dict(zip(keys, p)), center, rms_px=float(np.sqrt(np.mean(e ** 2))), n=len(obs),
                 time=datetime.datetime.now().isoformat(timespec="seconds"))
    return cam, e


# ------------------------------------------------------------------------------------- calibration
class WebcamCalibration:
    def __init__(self, A, offset, center, size, z=None, rms_mm=None, n=0, time=None, mark=None):
        self.A = np.asarray(A, float)
        self.offset = np.asarray(offset, float)
        self.center = np.asarray(center, float)
        self.size = tuple(int(v) for v in size)
        self.z, self.rms_mm, self.n = z, rms_mm, n
        self.time = time or datetime.datetime.now().isoformat(timespec="seconds")
        self.mark = mark

    @property
    def mm_per_px(self):
        return math.sqrt(abs(np.linalg.det(self.A)))

    camera = None                      # a Camera (pinhole + distortion) when fitted; else the affine A, offset

    def plane_z(self):
        """The machine Z of the calibration plane (the tray fiducial's)."""
        z = (self.mark or {}).get("z") if isinstance(self.mark, dict) else None
        return TRACK["cal_plane_z"] if z is None else float(z)

    def to_gantry(self, head_xy, px, z=None, head_z=0.0):
        """Gantry (x, y) of the point seen at pixel px with the head at head_xy and Z head_z
        (default 0, the travel height), on the calibration plane or at machine Z z."""
        if self.camera is not None:
            return self.camera.backproject((head_xy[0], head_xy[1], float(head_z)), [px],
                                           self.plane_z() if z is None else z)[0]
        px = np.asarray(px, float)
        zz = self.plane_z() if z is None else float(z)
        if abs(zz - self.plane_z()) > 1e-9 or head_z:       # the inverse of project()'s height model
            foe = np.asarray(TRACK["foe_px"], float)
            d = TRACK["camera_height_mm"]
            k = d / max(10.0, d - (zz - self.plane_z()) * -1 + -1 * float(head_z))
            px = foe + (px - foe) / k
        return (np.asarray(head_xy, float)[:2] + self.offset
                + self.A.dot(px - self.center))

    def head_for(self, target_xy, px=None, z=None, head_z=0.0):
        """Head (x, y) at Z 0 (or head_z) that shows target_xy at pixel px (default: the image center)."""
        px = self.center if px is None else np.asarray(px, float)
        if head_z:
            return np.asarray(target_xy, float)[:2] - np.asarray(self.to_gantry((0.0, 0.0), px, z, head_z), float)
        if self.camera is not None:
            rel = self.camera.backproject((0.0, 0.0, 0.0), [px], self.plane_z() if z is None else z)[0]
            return np.asarray(target_xy, float)[:2] - rel
        return np.asarray(target_xy, float)[:2] - self.offset - self.A.dot(px - self.center)

    def project(self, head, xy, z=None, head_z=0.0, z_up_sign=-1):
        """Pixels (N, 2) of gantry points xy (N, 2) at machine Z z (default: the calibration plane)
        with the head at head (x, y) and Z head_z. The camera model when fitted; else the affine
        calibration with the tilt and height of TRACK (foe_px, camera_height_mm)."""
        xy = np.atleast_2d(np.asarray(xy, float))[:, :2]
        z = self.plane_z() if z is None else float(z)
        if self.camera is not None:
            W = np.concatenate([xy, np.full((len(xy), 1), z)], axis=1)
            return self.camera.project((head[0], head[1], head_z), W)
        foe = np.asarray(TRACK["foe_px"], float)
        p_plane = self.center + (xy - np.asarray(head, float)[:2] - self.offset).dot(np.linalg.inv(self.A).T)
        d = TRACK["camera_height_mm"]
        k = d / max(10.0, d - (z - self.plane_z()) * z_up_sign + z_up_sign * head_z)
        return foe + (p_plane - foe) * k

    def to_dict(self):
        d = {"A_mm_per_px": self.A.tolist(), "offset_mm": self.offset.tolist(), "center_px": self.center.tolist(),
             "image_size": list(self.size), "head_z": self.z, "rms_mm": self.rms_mm, "n_points": self.n,
             "time": self.time, "mark": self.mark}
        if self.camera is not None:
            d["camera"] = self.camera.to_dict()
        return d

    @classmethod
    def from_dict(cls, d):
        cal = cls(d["A_mm_per_px"], d["offset_mm"], d["center_px"], d["image_size"], d.get("head_z"),
                  d.get("rms_mm"), d.get("n_points", 0), d.get("time"), d.get("mark"))
        if d.get("camera"):
            cal.camera = Camera.from_dict(d["camera"])
        return cal

    def describe(self):
        a = self.A
        rot = math.degrees(math.atan2(a[1][0], a[0][0]))
        return ("%.4f mm/px (view %.0f x %.0f mm), turned %.1f deg%s, offset from the microscope (%.2f, %.2f) mm, "
                "fit rms %s, %d points, %s" % (
                    self.mm_per_px, self.size[0] * self.mm_per_px, self.size[1] * self.mm_per_px, rot,
                    ", mirrored" if np.linalg.det(a) < 0 else "", self.offset[0], self.offset[1],
                    "%.3f mm" % self.rms_mm if self.rms_mm is not None else "?", self.n, self.time))


def load_calibration(path=None):
    try:
        with open(path or CAL_FILE) as f:
            return WebcamCalibration.from_dict(json.load(f))
    except (OSError, ValueError, KeyError):
        return None


def save_calibration(cal, path=None):
    path = path or CAL_FILE
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cal.to_dict(), f, indent=1)
    os.replace(tmp, path)
    return path


def fit(heads, pixels, mark_xy, center, size, z=None):
    """A, offset from: A @ (p_i - center) + offset = mark - head_i (least squares, >= 3 points)."""
    rows, rhs = [], []
    for (hx, hy), (px, py) in zip(heads, pixels):
        u, v = px - center[0], py - center[1]
        rows.append([u, v, 0, 0, 1, 0])
        rhs.append(mark_xy[0] - hx)
        rows.append([0, 0, u, v, 0, 1])
        rhs.append(mark_xy[1] - hy)
    M, y = np.asarray(rows, float), np.asarray(rhs, float)
    sol, *_ = np.linalg.lstsq(M, y, rcond=None)
    A = np.array([[sol[0], sol[1]], [sol[2], sol[3]]])
    res = M.dot(sol) - y
    rms = float(np.sqrt(np.mean(res[0::2] ** 2 + res[1::2] ** 2)))
    return WebcamCalibration(A, sol[4:6], center, size, z=z, rms_mm=rms, n=len(heads))


GRID_MM = 20.0           # calibration: the head at the center, +/- this in X and Y and the 4 diagonals
                         # (9 pictures; 12 mm and 5 pictures until 2026-11-21, when glare on one picture
                         # left the Y scale resting on a single point). At Z 0 the head moves freely.
CAL_MIN_POINTS = 5       # fewer found: refused (3 points fit the 6 unknowns exactly, with no check)


# ------------------------------------------------------------------------------------- parts
# Finding a hand-placed part (silicon, hexaboard) by comparing webcam pictures taken from the SAME
# head positions (operator 2026-11-21): the webcam's tilt (it changes with the head position, from
# the cable) is the same in both pictures and cancels. The reference is the last part measured at
# that tray position: its pictures and its measured fiducials. A new part's shift and turn from
# the pictures give the microscope its start positions.
#
# The pictures are compared in patches. The tray and the reflections in the silicon (the head
# above it, lamps) do not move; the silicon's own pattern and outline do. Static patches are
# dropped, and one shift + turn of the whole part is fitted to the patches that agree (RANSAC).
# Tested on silicon (2026-11-21, moved 1.5-3.6 mm, turned 0.67 deg): fiducials predicted within
# 0.06-0.26 mm of the microscope's measurement.
TRACK = {
    "blur_px": 3.0,          # texture band: blur away the camera's own fine pattern (a ~6 px period
    "background_px": 15.0,   # that matches between any two pictures) ... and the lighting
    "patch_px": 160,         # patch size (13 mm) and spacing
    "step_px": 80,
    "search_px": 150,        # +/- this far (12 mm) for each patch
    "min_texture": 2.0,      # patches flatter than this are skipped
    "min_score": 0.50,       # a patch's match (normalized correlation) must reach this
    "static_score": 0.85,    # a patch whose best match is static at this score: tray or reflection
    "static_px": 2,
    "tol_mm": 0.25,          # a patch agrees with a shift + turn within this
    "min_patches": 4,        # at least this many patches must agree
    "min_sep_mm": 15.0,      # the two patches a trial fit is made from: at least this far apart
    "iters": 4000,
    # the webcam itself can move between the reference and now (2026-11-21: 5-6 px, a 1.3 mm miss):
    # its shift is measured on the tray around the part (patches this far outside the part's
    # fiducials) and taken off the part's patches; patches within part_margin_mm of the part count
    "tray_margin_mm": 8.0,
    "part_margin_mm": 2.0,
    "camera_agree_px": 1.5,  # tray patches within this of their median: the camera's shift
    "camera_min_px": 1.0,    # a smaller camera shift is noise (taken as 0)
    "camera_moved_px": 2.0,  # a camera shift above this is reported (the reference is getting stale)
    "before_measure": True,  # Measure all of a component: locate it with the webcam first (when its
                             # tray position has a reference and the webcam is calibrated)
    # the scale at the part's height: the calibration's mm/px holds on the plane it was made on (a tray
    # fiducial, Z ~80.6); a part higher up (smaller Z: silicon ~75.8, hexaboard ~64) is closer to the
    # camera, so its mm/px is smaller by (plane_z - part_z) / camera_height_mm. Fitted on 2026-11-21's
    # three silicon tests: shifts came out 4% too large (k = 0.96 for 4.8 mm higher) -> ~121 mm (Brio).
    # C922 (2026-11-24): pictures of tray 2 TF and BF at head Z 0 and Z 40 scale by 1.335 (SIFT fit,
    # both alike) -> 40 * 1.335 / 0.335 = 159 mm. The same fit puts the point the picture grows from
    # at pixel (975, 405), 135 px above the center: the camera looks ~5 deg off vertical, alike at Y 613
    # and Y 1002 (so not the cause of BF's ~1 mm). locate() compares pictures of the part at its own
    # height from the same head positions, so the tilt cancels there.
    # Remount of 2026-12-03: refitted the same way (SIFT, the same head XY at Z 0, 40 and 60 over 3 tray
    # marks; scale 1.345 at Z 40, 1.62 at Z 60, no turn): 156 mm, the point (983, 568) on all six.
    # The 11-24 point left the hexaboard's first webcam guess 2.0 mm off in Y (17 mm above the plane:
    # 163 px x 0.11 x 0.11 mm/px) and the silicon's 0.6 mm (the corner offset learned that day).
    "camera_height_mm": 156.4,
    "foe_px": (983.0, 568.0),   # the pixel the picture grows from when the head goes down (C922 tilt)
    # wait after each move before a reference/locate picture. Gary's nudge test 2026-11-24: the first
    # picture after a ~900 mm move (tray 2 -> tray 1) showed the camera 12 px off, the next ones
    # (short moves) 0-1 px: the bracket still swinging
    "settle_s": 0.7,
    "tray_before_measure": True,   # Measure all of an assembly tray: TF and BF located with the webcam first
    "cal_plane_z": 80.6,     # the calibration plane's Z when the calibration does not say
    # the closer pictures, with the head lowered (operator 2026-12-03: a quick estimate at Z 0, then a
    # closer, clearer picture from that estimate, then the microscope from that one). Z 40 is safe over
    # every tray and part; Z 60 over the trays and the silicon (the hexaboard stands ~12 mm higher: Z 40
    # for now). The height model above maps them (12-03 noon, the 4 tray marks: within 0.25 mm at Z 40
    # and Z 60, as at Z 0); the picture is 1.345x (Z 40) / 1.62x (Z 60) larger and sharper. 0: Z 0.
    # Operator 2026-12-04: all at Z 0 for now. The 12-03/04 experiment (4 silicons, trays 2 and 3, Z 0 /
    # 60 / 70 with the focus set, x2, against the microscope): silicon repeatable to 0.02-0.03 mm at every
    # height (a constant offset the learned per-height correction takes off), Z 0 within 0.05-0.12 mm at
    # CH1 with its correction, every corner found; tray 2 slightly better lowered (TF 0.21 vs 0.30 mm),
    # tray 3's TF wrong (Z 60) or not found (Z 70) every time. Hexaboards at Z 40: never run, no focus
    # value (Z 0's would blur them): Z 0 until checked. Was {"tray": 60, "LD Full sensor": 60,
    # "LD Full hexaboard": 40}; the webcam_locate job's head_z / focus try other heights.
    # Hexaboards, operator 2026-12-04: Z 40 (Gary's check, 4 boards x Z 0 / Z 40 x 2 against the
    # microscope: both repeat to 0.03 mm; raw offsets (-0.07, +0.29) at Z 0, (-0.04, +0.24) at Z 40;
    # Z 0 missed c1p2's FD4 dot both times, Z 40 found it; Z 40 has its own learned correction, 8
    # samples from that check).
    # Silicon back to Z 60, operator 2026-12-06: at Z 0 since 12-04, 4 of 18 centred corner pairs had
    # one corner read 0.45-0.90 mm outward, all on component tray 1 (17:55, comp 1 pos 1: the head's
    # reflection over corner 2's edge washed out its thin dark line, and the shiny band ~0.45 mm outside
    # it was taken); the 12-03 night's Z 60 / Z 70 pairs, 14 of 14 within 0.12 mm. Focus 65 suits the
    # silicon at Z 60 as the hexaboard at Z 40. Its centred offset at Z 60 learns from every part.
    "refine_head_z": {"tray": 0.0, "LD Full sensor": 60.0, "LD Full hexaboard": 40.0},
    # the webcam's focus for those lowered pictures (2026-12-03 run: the fixed focus is Z 0's, the
    # Z 60 pictures came out blurred): None = keep it; a number (C922 0 far .. 250 near); "sweep" =
    # the sharpest of refine_focus_sweep (lo, hi, step) at the first lowered picture, then kept. The
    # focus goes back to what it was after the lowered pictures. One value for every lowered picture:
    # only the hexaboards are lowered now. 65: the 2026-12-04 sweeps over the 4 hexaboards at Z 40 gave
    # 60 / 60 / 70 / 65; 65 had the highest summed score (within ~7% of each board's best but c2p1's,
    # whose sweep was flat and low).
    "refine_focus": 65,
    "refine_focus_sweep": (20, 200, 5),
    # centring pictures (take_pictures(stay_low=True)): the next one this close to the last taken at
    # the lowered height, no Z up and down (operator 2026-12-04: the centring moves are 0.5-1 mm,
    # each one went Z 60 -> 0 -> 60; 5 mm: the assembly tray's no-Z-travel limit, BF's obstacles,
    # 2026-11-16). The head goes up once the corner or dot is centred (back_up).
    "lowered_step_mm": 5.0,
    "left_shift_mm": 60.0,   # pictures of a fiducial on the part's -X side: the head this much +X,
                             # so the reflection of the head (fixed in the picture, right of the
                             # middle) is off the part near that fiducial
}
REF_DIR = os.path.join(config.PYGANTRY_DIR, "out", "webcam_refs")


def _texture(img):
    import cv2
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = g.astype(np.float32)
    return cv2.GaussianBlur(g, (0, 0), TRACK["blur_px"]) - cv2.GaussianBlur(g, (0, 0), TRACK["background_px"])


def height_scale(cal, part_z, z_up_sign=-1):
    """mm/px at the part's height over mm/px on the calibration plane (TRACK["camera_height_mm"]).
    z_up_sign: the gantry's (machine.json; TTU -1: Z+ is down, a higher part has a smaller Z)."""
    if part_z is None:
        return 1.0
    plane = (cal.mark or {}).get("z") if isinstance(cal.mark, dict) else None
    plane = TRACK["cal_plane_z"] if plane is None else float(plane)
    higher = (part_z - plane) * z_up_sign
    return max(0.5, 1.0 - higher / TRACK["camera_height_mm"])


def _patch_matches(head, ref, new, cal, scale=1.0):
    """Every textured patch of the reference, matched in the new picture: [(patch id, gantry xy,
    [(dx px, dy px, score), ... up to 3])], and the number of patches."""
    import cv2
    R, N = _texture(ref), _texture(new)
    H, W = R.shape
    S, P, D = TRACK["search_px"], TRACK["patch_px"], TRACK["step_px"]
    A = scale * np.asarray(cal.A, float)
    out, n = [], 0
    for y in range(S, H - S - P + 1, D):
        for x in range(S, W - S - P + 1, D):
            t = R[y:y + P, x:x + P]
            if t.std() < TRACK["min_texture"]:
                continue
            n += 1
            res = cv2.matchTemplate(N[y - S:y + P + S, x - S:x + P + S], t, cv2.TM_CCOEFF_NORMED)
            peaks = []
            for _ in range(3):
                _, mx, _, loc = cv2.minMaxLoc(res)
                if mx < TRACK["min_score"]:
                    break
                peaks.append((loc[0] - S, loc[1] - S, float(mx)))
                cv2.circle(res, loc, 5, -1.0, -1)
            if peaks:
                g = np.asarray(head, float)[:2] + cal.offset + A.dot(np.array([x + P / 2.0, y + P / 2.0]) - cal.center)
                out.append((n, g, peaks))
    return out, n


def _camera_shift(tray_patches):
    """The webcam's own shift (px) between the two pictures, from patches on the tray: the median
    of their best matches, when enough agree; (0, 0) and False otherwise."""
    best = np.array([p[0][:2] for p in tray_patches if p[0][2] >= 0.6], float).reshape(-1, 2)
    if len(best) < 3:
        return np.zeros(2), False
    med = np.median(best, axis=0)
    agree = np.hypot(*(best - med).T) <= TRACK["camera_agree_px"]
    if agree.sum() < max(3, 0.5 * len(best)):
        return np.zeros(2), False
    cam = best[agree].mean(axis=0)
    if math.hypot(*cam) < TRACK["camera_min_px"]:
        cam = np.zeros(2)                # within the noise (an unmoved camera measures up to ~0.8 px)
    return cam, True


def patch_shifts(head, ref, new, cal, scale=1.0, part_poly=None, camera_shift=None):
    """Compare two pictures from the same head position, patch by patch. Returns (candidates,
    n_static, n_patches, camera shift px); a candidate is (patch id, gantry xy of the patch, shift in
    mm, score) for each good match that moved with the part (up to 3 per patch). scale:
    height_scale() for the part. part_poly: the part's fiducials (gantry xy); with it, the webcam's
    own shift is measured on the tray around the part and taken off, and only patches on or near
    the part are used. Static matches (tray, reflections that travel with the camera) are dropped."""
    import cv2
    A = scale * np.asarray(cal.A, float)
    matches, n = _patch_matches(head, ref, new, cal, scale)
    cam = np.zeros(2)
    if part_poly is not None and len(part_poly) >= 3:
        hull = cv2.convexHull(np.asarray(part_poly, np.float32).reshape(-1, 1, 2))
        dist = {pid: cv2.pointPolygonTest(hull, (float(g[0]), float(g[1])), True) for pid, g, _ in matches}
        if camera_shift is not None:
            cam = np.asarray(camera_shift, float)
        else:
            tray = [pk for pid, g, pk in matches if dist[pid] <= -TRACK["tray_margin_mm"]]
            cam, _ = _camera_shift(tray)
        matches = [m for m in matches if dist[m[0]] >= -TRACK["part_margin_mm"]]
    out, n_static = [], 0
    for pid, g, peaks in matches:
        sx, sy, sc = peaks[0]
        if abs(sx) <= TRACK["static_px"] and abs(sy) <= TRACK["static_px"] and sc >= TRACK["static_score"]:
            n_static += 1                # tray or reflection: its other peaks are aliases
            continue
        for sx, sy, sc in peaks:
            d = np.array([sx, sy], float) - cam
            if abs(sx) <= TRACK["static_px"] and abs(sy) <= TRACK["static_px"]:
                continue                 # fixed in the picture: a reflection
            if abs(d[0]) <= TRACK["static_px"] and abs(d[1]) <= TRACK["static_px"]:
                continue                 # moved with the camera: the tray, or a part that stayed put
            out.append((pid, g, A.dot(d), sc))
    return out, n_static, n, cam


def fit_motion(cands, center, seed=0):
    """One shift t (mm) and small turn theta (rad) about `center` that the most patches agree with:
    shift(p) = t + theta * J (p - center). Returns a dict, or None when too few agree."""
    n = len(cands)
    if n < 2:
        return None
    rng = np.random.RandomState(seed)
    C = np.array([c[0] for c in cands])
    G = np.array([c[1] for c in cands], float)
    Dm = np.array([c[2] for c in cands], float).reshape(-1)
    S = np.array([c[3] for c in cands], float)
    rel = G - np.asarray(center, float)[:2]
    M = np.zeros((2 * n, 3))
    M[0::2, 0] = 1
    M[1::2, 1] = 1
    M[0::2, 2] = -rel[:, 1]
    M[1::2, 2] = rel[:, 0]

    def support(p):
        e = np.hypot(*(M.dot(p) - Dm).reshape(-1, 2).T)
        best = {}
        for k in np.where(e < TRACK["tol_mm"])[0]:
            if C[k] not in best or S[k] > S[best[C[k]]]:
                best[C[k]] = k
        return sum(S[k] for k in best.values()), sorted(best.values())

    top = None
    for _ in range(TRACK["iters"]):
        i, j = rng.choice(n, 2, replace=False)
        if C[i] == C[j] or np.hypot(*(G[i] - G[j])) < TRACK["min_sep_mm"]:
            continue
        rows = [2 * i, 2 * i + 1, 2 * j, 2 * j + 1]
        p = np.linalg.lstsq(M[rows], Dm[rows], rcond=None)[0]
        score, idx = support(p)
        if top is None or score > top[0]:
            top = (score, idx)
    if top is None or len(top[1]) < TRACK["min_patches"]:
        return None
    idx = top[1]
    rows = sorted([2 * k for k in idx] + [2 * k + 1 for k in idx])
    p = np.linalg.lstsq(M[rows], Dm[rows], rcond=None)[0]
    r = (M[rows].dot(p) - Dm[rows]).reshape(-1, 2)
    return {"shift_mm": [float(p[0]), float(p[1])], "turn_rad": float(p[2]), "patches": len(idx),
            "rms_mm": float(np.sqrt((r ** 2).sum(1).mean())), "score": float(top[0])}


def locate(pairs, cal, center, part_z=None, z_up_sign=-1, part_points=None):
    """The part's motion from picture pairs [(head xy, reference picture, new picture), ...] (each
    pair from one head position). part_z: the part's Z (for the scale at its height). part_points:
    the reference's fiducials (gantry xy): the webcam's own shift is then measured on the tray
    around the part and taken off (patch_shifts). Returns {"moved": bool, "shift_mm", "turn_rad",
    "patches", "rms_mm", "static", "compared", "scale", "camera_shift_px", "camera_moved"}: moved
    False (no shift, no turn) when no motion is supported (the part where the reference was, or
    nothing recognisable)."""
    cands, n_static, n_all, cams = [], 0, 0, []
    scale = height_scale(cal, part_z, z_up_sign)
    poly = None if part_points is None else [list(p)[:2] for p in part_points]
    # the camera's shift in each picture, from the tray around the part; a picture with too little
    # bare tray takes the others' (a bumped camera shifts every picture about the same)
    shifts = [None] * len(pairs)
    if poly is not None:
        import cv2
        hull = cv2.convexHull(np.asarray(poly, np.float32).reshape(-1, 1, 2))
        found = []
        for k, (head, ref, new) in enumerate(pairs):
            matches, _ = _patch_matches(head, ref, new, cal, scale)
            tray = [pk for pid, g, pk in matches
                    if cv2.pointPolygonTest(hull, (float(g[0]), float(g[1])), True) <= -TRACK["tray_margin_mm"]]
            cam, ok = _camera_shift(tray)
            if ok:
                shifts[k] = cam
                found.append(cam)
        common = np.median(np.array(found), axis=0) if found else np.zeros(2)
        shifts = [common if s is None else s for s in shifts]
    for k, (head, ref, new) in enumerate(pairs):
        c, st, n, cam = patch_shifts(head, ref, new, cal, scale=scale, part_poly=poly, camera_shift=shifts[k])
        cands += [(pid + 100000 * k, g, d, s) for pid, g, d, s in c]
        n_static += st
        n_all += n
        cams.append([round(float(cam[0]), 1), round(float(cam[1]), 1)])
    m = fit_motion(cands, center)
    out = {"static": n_static, "compared": n_all, "scale": scale, "camera_shift_px": cams,
           "camera_moved": any(math.hypot(*c) > TRACK["camera_moved_px"] for c in cams)}
    if m is None:
        out.update(moved=False, shift_mm=[0.0, 0.0], turn_rad=0.0, patches=0, rms_mm=None)
    else:
        out.update(m, moved=True)
    return out


def move_points(points, motion, center):
    """{name: [x, y, ...]} moved by locate()'s shift and turn about `center` (Z unchanged)."""
    t, th = motion["shift_mm"], motion["turn_rad"]
    c, s = math.cos(th), math.sin(th)
    cx, cy = center[0], center[1]
    out = {}
    for name, p in points.items():
        dx, dy = p[0] - cx, p[1] - cy
        out[name] = [cx + c * dx - s * dy + t[0], cy + s * dx + c * dy + t[1]] + list(p[2:])
    return out


def reference_heads(fiducials, cal, xlim=None):
    """{name: head (x, y)} for the reference pictures of a part: the webcam looking at each
    fiducial; for one on the part's -X side, the head TRACK["left_shift_mm"] further +X (the head's
    reflection off the part there). Fiducials whose head would be outside xlim (low, high) are left
    out (the webcam looks ~117 mm to -X of the microscope)."""
    cx = sum(p[0] for p in fiducials.values()) / len(fiducials)
    out, dropped = {}, []
    for name, p in fiducials.items():
        h = cal.head_for(p[:2])
        if p[0] < cx:
            h = h + np.array([TRACK["left_shift_mm"], 0.0])
        if xlim is not None and not (xlim[0] <= h[0] <= xlim[1]):
            dropped.append(name)
            continue
        out[name] = [round(float(h[0]), 3), round(float(h[1]), 3)]
    # the +X side out of reach (component tray 2: X max 1250, the webcam ~106 mm to -X of the
    # microscope): the -X side only, from 3 heads (operator 2026-11-24: "left, top left and bottom
    # left"): its two fiducials' pictures (top/bottom left) and one between them ("left")
    left = [n for n, p in fiducials.items() if p[0] < cx and n in out]
    if dropped and len(left) >= 2:
        out["left"] = [round(float(np.mean([out[n][0] for n in left])), 3),
                       round(float(np.mean([out[n][1] for n in left])), 3)]
    return out


def ref_folder(kind, tray_id, slot, base=None):
    return os.path.join(base or REF_DIR, "%s_tray%s_pos%s" % (kind.replace(" ", "_"), tray_id, slot))


def load_reference(kind, tray_id, slot, base=None):
    try:
        with open(os.path.join(ref_folder(kind, tray_id, slot, base), "reference.json")) as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


def locate_marks(g, cam, cal, marks, xlim=None, max_shift_mm=10.0, say=None, head_z=0.0, key=None):
    """Webcam first for an assembly tray's fiducials (operator 2026-11-24): for each mark {name:
    (x, y) where it was last}, a picture with the webcam looking at it (head at the travel height),
    the chip found near where it should be (detect_mark; else at any angle, detect_chip: another
    tray's chip is turned otherwise), and its gantry position. Only a start for the microscope.
    Returns {name: {"xy", "score", "shift_mm", "head", "px", "how"}}; a mark not found, out of
    reach, or more than max_shift_mm from where it was (another chip) is left out. head_z: the
    picture with the head lowered (refine_head_z("tray"); the templates scaled to it). key (e.g.
    "tray 3"): how each mark was found is kept, and tried first the next time (CHIP_HINTS_FILE)."""
    say = say or (lambda t: None)
    zof = lambda xy: float(xy[2]) if len(xy) > 2 else None
    hints = load_chip_hints() if key else {}
    heads = {}
    for n, xy in marks.items():
        h = cal.head_for(xy[:2], z=zof(xy), head_z=head_z) if head_z else cal.head_for(xy[:2])
        if xlim is not None and not (xlim[0] <= h[0] <= xlim[1]):
            say("webcam: %s out of reach (head X %.1f)" % (n, h[0]))
            continue
        heads[n] = [round(float(h[0]), 3), round(float(h[1]), 3)]
    if not heads:
        return {}
    imgs = take_pictures(g, cam, heads, say=say, head_z=head_z)
    out = {}
    for n, img in imgs.items():
        z = zof(marks[n]) if head_z else None
        zm = zoom(cal, z, head_z) if head_z else 1.0
        pred = cal.project(heads[n], [marks[n][:2]], z, head_z=head_z)[0]
        how = "template"
        if head_z and KEEP_DEBUG_PICTURES and not getattr(g, "is_simulated", False):
            _keep_tray_picture(img, n, heads[n], head_z)
        hint = hints.get("%s %s" % (key, n)) if key else None
        turned = bool(hint and hint.get("how") == "any angle")
        m = None
        if turned:
            # turned last time: straight to the chip at that turn (the template never matches it); its
            # full search when not there
            m, how = detect_chip(img, near=pred, zoom=zm, hint=hint), "any angle"
        if m is None:
            how = "template"
            if getattr(cal, "camera", None) is not None:
                # the camera model puts it within a few px: a tight window, a lower score (2026-11-25: tray 1's
                # TF chip matches the template at 0.71-0.73, within 1.6-4 px of where it should be)
                m = detect_mark(img, near=pred, min_score=MARK["near_min_score"], near_px=MARK["near_tight_px"],
                                zoom=zm)
            else:
                m = detect_mark(img, near=pred, zoom=zm)
        if m is None and not turned:
            m, how = detect_chip(img, near=pred, zoom=zm), "any angle"
        if m is None:
            say("webcam: %s not found in its picture" % n)
            continue
        xy = cal.to_gantry(heads[n], m[:2], z, head_z=head_z) if head_z else cal.to_gantry(heads[n], m[:2])
        shift = float(np.hypot(*(xy - np.asarray(marks[n][:2], float))))
        if shift > max_shift_mm:
            say("webcam: %s found %.1f mm from where it was: not taken (another chip?)" % (n, shift))
            continue
        if key and (how == "template" or float(m[2]) >= ANGLE["hint_min_score"]):
            save_chip_hint("%s %s" % (key, n), how, m)
        out[n] = {"xy": [float(xy[0]), float(xy[1])], "score": float(m[2]), "shift_mm": shift, "head": heads[n],
                  "head_z": float(head_z),
                  "px": [float(m[0]), float(m[1])], "how": how}
        say("webcam: %s at X %.3f Y %.3f (%.2f mm from where it was; score %.2f%s)" % (
            n, xy[0], xy[1], shift, m[2], ", turned %.0f deg" % m[3] if how == "any angle" else ""))
    return out


def _keep_tray_picture(img, name, head, head_z):
    """A tray mark's lowered picture, kept to look at (2026-12-03: the first runs at Z 60)."""
    try:
        import cv2
        os.makedirs(IMG_DIR, exist_ok=True)
        cv2.imwrite(os.path.join(IMG_DIR, "%s_%s_X%.3f_Y%.3f_Z%.1f.jpg" % (
            datetime.datetime.now().strftime("%Y%m%d_%H%M%S"), name, head[0], head[1], head_z)), img)
    except Exception:                                 # noqa: BLE001 - only for looking at later
        pass


def take_pictures(g, cam, heads, say=None, head_z=0.0, stay_low=False):
    """Webcam pictures at each head position, at the travel height, or (head_z, e.g. REFINE_HEAD_Z)
    lowered: Z up, XY, Z down to head_z (Z only), the picture, and Z back up at the end. {name: image}.
    stay_low (centring): the head left down after the pictures for the next call, which goes
    straight there (no Z up and down) when at most TRACK["lowered_step_mm"] away; back_up() lifts it."""
    say = say or (lambda t: None)
    zt = getattr(g.cfg, "travel_z", None)
    if LOWERED and not head_z:
        back_up(g, cam)
    if not head_z:
        how = "the head at the travel height"
    elif LOWERED:
        how = "the head kept at Z %.1f (no Z up and down for %g mm or less)" % (head_z, TRACK["lowered_step_mm"])
    else:
        how = "the head lowered to Z %.1f (Z only, back up after)" % head_z
    g.confirm("Webcam pictures (%d)" % len(heads), "%s over: " % how
              + ", ".join("%s X %.3f Y %.3f" % (n, h[0], h[1]) for n, h in heads.items()))
    out = {}
    z0 = LOWERED.get("z", g.positions()["z"])           # where to go back up to (no travel_z)
    f0 = LOWERED.get("focus", getattr(cam, "focus", None))   # the Z 0 focus (its calibration's)
    settle = 0.0 if getattr(g, "is_simulated", False) else TRACK["settle_s"]
    want = TRACK.get("refine_focus") if head_z and hasattr(cam, "set_focus") else None
    local = float(TRACK["lowered_step_mm"]) if head_z else 0.0
    ok = False
    try:
        for name, (x, y) in heads.items():
            z = float(head_z) if head_z else (g.positions()["z"] if zt is None else float(zt))
            g.travel_to(x, y, z, local_mm=local)
            if settle:
                time.sleep(settle)          # the camera on its bracket stops swinging
            if want is not None and getattr(cam, "focus", None) != want:
                _refocus(cam, want, head_z, f0, say)
            want = None
            out[name] = cam.grab()
            say("webcam: picture for %s at X %.3f Y %.3f%s" % (name, x, y, " Z %.1f" % head_z if head_z else ""))
        ok = True
    finally:
        if head_z:
            LOWERED.setdefault("z", float(z0))
            LOWERED.setdefault("focus", f0)
            if not (stay_low and ok):
                back_up(g, cam)
    return out


LOWERED = {}     # the head left down by take_pictures(stay_low=True): {"z": back up to, "focus": Z 0's}


def back_up(g, cam):
    """After take_pictures(stay_low=True): Z 0's focus back and Z up to the travel height (or where it
    was). Nothing when the head was not left down."""
    if not LOWERED:
        return
    st = dict(LOWERED)
    LOWERED.clear()
    try:
        f0 = st.get("focus")
        if f0 is not None and getattr(cam, "focus", f0) != f0:
            cam.set_focus(f0)
    finally:
        zt = getattr(g.cfg, "travel_z", None)
        zb = float(zt) if zt is not None else float(st["z"])
        g._move_now({"z": zb}, speed=g.z_travel_speed(zb))


def _refocus(cam, want, head_z, f0, say):
    """The focus for a lowered picture (TRACK["refine_focus"]): a number, or "sweep" (once: the
    sharpest is then kept in TRACK for the next lowered pictures)."""
    if want == "sweep":
        lo, hi, step = TRACK["refine_focus_sweep"]
        res, best = cam.focus_sweep(lo, hi, step)
        TRACK["refine_focus"] = int(best)
        LAST_SWEEP.update({"head_z": float(head_z), "focus": int(best), "scores": res})
        say("webcam: focus swept at Z %.1f: %d is the sharpest (Z 0's: %s)" % (head_z, best, f0))
    else:
        cam.set_focus(int(want))
        time.sleep(0.3)
        cam.grab()                                    # a frame from before the change


LAST_SWEEP = {}


def refine_head_z(what):
    """The head's Z for the closer pictures of `what` ("tray" or a part kind): TRACK["refine_head_z"]."""
    v = TRACK.get("refine_head_z") or {}
    return float(v.get(what, 0.0) if isinstance(v, dict) else v)


def zoom(cal, z=None, head_z=0.0):
    """How much larger a part at machine Z z looks with the head at head_z than at Z 0 (px per mm ratio)."""
    a = cal.project((0.0, 0.0), [(0.0, 0.0), (1.0, 0.0)], z, head_z=head_z)
    b = cal.project((0.0, 0.0), [(0.0, 0.0), (1.0, 0.0)], z)
    return float(np.hypot(*(a[1] - a[0])) / np.hypot(*(b[1] - b[0])))


def save_reference(kind, tray_id, slot, fiducials, heads, images, note="", base=None):
    """The reference for this tray position: pictures (one per head) and the measured fiducials."""
    import cv2
    d = ref_folder(kind, tray_id, slot, base)
    os.makedirs(d, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    files = {}
    for name, img in images.items():
        files[name] = os.path.join(d, "%s_%s.png" % (stamp, name))
        cv2.imwrite(files[name], img)
    ref = {"kind": kind, "tray": str(tray_id), "slot": slot, "time": stamp, "note": note,
           "fiducials": {k: [float(v) for v in p] for k, p in fiducials.items()},
           "heads": heads, "images": files}
    tmp = os.path.join(d, "reference.json.tmp")
    with open(tmp, "w") as f:
        json.dump(ref, f, indent=1)
    os.replace(tmp, os.path.join(d, "reference.json"))
    return ref


def locate_part(g, cam, cal, ref, say=None):
    """Pictures from the reference's head positions, compared with the reference: the fiducials
    predicted for the part now there. Returns (predicted {name: [x, y, z]}, motion dict)."""
    import cv2
    say = say or (lambda t: None)
    imgs = take_pictures(g, cam, ref["heads"], say=say)
    pairs = []
    for name, img in imgs.items():
        r = cv2.imread(ref["images"][name])
        if r is None:
            raise WebcamError("webcam reference picture missing: %s" % ref["images"][name])
        pairs.append((ref["heads"][name], r, img))
    fid = ref["fiducials"]
    center = [sum(p[0] for p in fid.values()) / len(fid), sum(p[1] for p in fid.values()) / len(fid)]
    zs = [p[2] for p in fid.values() if len(p) > 2]
    m = locate(pairs, cal, center, part_z=sum(zs) / len(zs) if zs else None,
               z_up_sign=getattr(g.cfg, "z_up_sign", -1), part_points=list(fid.values()))
    if m["camera_moved"]:
        say("webcam: the webcam itself moved since the reference (%s px; taken into account). If it was "
            "bumped or replaced, the references should be retaken." % ", ".join(
                "(%+.0f, %+.0f)" % tuple(c) for c in m["camera_shift_px"]))
    pred = move_points(fid, m, center)
    if m["moved"]:
        say("webcam: the part moved (%+.2f, %+.2f) mm and turned %+.3f deg from the reference (%d patches agree, "
            "rms %.2f mm)" % (m["shift_mm"][0], m["shift_mm"][1], math.degrees(m["turn_rad"]), m["patches"], m["rms_mm"]))
    else:
        say("webcam: no movement found against the reference (%d of %d patches static)" % (m["static"], m["compared"]))
    return pred, m


def calibrate(g, cam, mark_xy, mark_name="mark", say=None, grid_mm=None, save=True, image_dir=None, mark_z=None):
    """Calibrate the webcam on a mark the microscope measured (gantry X, Y in mark_xy): the head
    starts where the webcam sees the mark (the operator or an earlier calibration put it there),
    goes up to the travel height, and takes a picture there, at +/- grid_mm in X and Y and at the
    4 diagonals. The mark is found in each (detect_mark, else at any angle: detect_chip; near where
    the first picture saw it), A and the offset are fitted. Its point must be the microscope's: the
    thin lines' crossing (MARK["ref_px"]). Returns the calibration. A new calibration means a new
    mount: the camera model's observations and the part models' centre corrections are set aside."""
    import cv2
    say = say or (lambda t: None)
    d = GRID_MM if grid_mm is None else float(grid_mm)
    p0 = g.positions()
    zt = getattr(g.cfg, "travel_z", None)
    z = p0["z"] if zt is None else float(zt)
    spots = [(0.0, 0.0), (d, 0.0), (-d, 0.0), (0.0, d), (0.0, -d), (d, d), (-d, d), (d, -d), (-d, -d)]
    heads = [(p0["x"] + a, p0["y"] + b) for a, b in spots]
    from .gantry import format_waypoints
    g.confirm("Webcam calibration on %s" % mark_name,
              "pictures with the head at the travel height, here, +/- %.0f mm in X and Y and the diagonals "
              "(%d positions)" % (d, len(heads)) + chr(10)
              + format_waypoints([("now", p0, "")] + [("->", dict(p0, x=x, y=y, z=z), "") for x, y in heads]))
    folder = image_dir
    if folder is None and not getattr(g, "is_simulated", False):
        folder = os.path.join(IMG_DIR, datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + "_calibration")
    if folder:
        os.makedirs(folder, exist_ok=True)
    got_h, got_p, size = [], [], None
    prev = first = None
    for k, (x, y) in enumerate(heads, start=1):
        g.travel_to(x, y, z)
        img = cam.grab()
        size = (img.shape[1], img.shape[0])
        if folder:
            cv2.imwrite(os.path.join(folder, "cal_%d_X%.3f_Y%.3f.jpg" % (k, x, y)), img,
                        [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        near = first if first is not None else prev
        m = detect_mark(img, near=near)
        if m is None:
            m = detect_chip(img, near=near, near_px=MARK["near_px"] if near is not None else None)
        if m is None:
            say("webcam calibration: %s not found in picture %d" % (mark_name, k))
            continue
        say("webcam calibration: picture %d, %s at pixel (%.0f, %.0f), match %.2f" % (k, mark_name, m[0], m[1], m[2]))
        got_h.append((x, y))
        got_p.append(m[:2])
        prev = m[:2]
        if k == 1:
            first = m[:2]
    g.travel_to(p0["x"], p0["y"], z)
    if len(got_h) < CAL_MIN_POINTS:
        raise WebcamError("webcam calibration: %s seen in only %d of %d pictures (need %d). Put the head so "
                          "the webcam sees it near the middle of its view, at the travel height, and try again."
                          % (mark_name, len(got_h), len(heads), CAL_MIN_POINTS))
    center = (size[0] / 2.0, size[1] / 2.0)
    cal = fit(got_h, got_p, mark_xy, center, size, z=z)
    cal.mark = {"name": mark_name, "xy": [float(mark_xy[0]), float(mark_xy[1])], "images": folder,
                "z": None if mark_z is None else float(mark_z)}
    g.log.info("webcam calibration on %s: %s", mark_name, cal.describe())
    say("webcam calibration: %s" % cal.describe())
    if save and not getattr(g, "is_simulated", False):
        save_calibration(cal)
        old = set_aside_observations()
        if old:
            say("webcam: the observations of the earlier mount set aside (%s); the camera model is refitted "
                "from new ones (job webcam_refit)" % os.path.basename(old))
        old = set_aside_observations(TRAY_BIAS_FILE)    # the tray marks' learned errors belong to the old one
        if old:
            say("webcam: the tray marks' learned errors set aside (%s); learned again from the next runs"
                % os.path.basename(old))
        from . import partmodel
        kinds = partmodel.set_aside_mount_corrections(note="webcam calibration on %s" % mark_name)
        if kinds:
            say("webcam: what the part types learned on the earlier mount set aside (%s); learned again "
                "from the next measured parts" % "; ".join("%s: %s" % (k, ", ".join(v)) for k, v in kinds.items()))
    return cal
