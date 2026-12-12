"""Finding a component from its outline in webcam pictures, with one model per part type (operator
2026-11-24: "the components are hexagons, we can find the corners or the edges to decide the
position and the rotation, then zoom in with the microscope ... one way to update, not four").

A part type's model is its outline (a regular hexagon, its flats along the part's short axis)
placed in the part's own frame, which the 4 fiducials define:

    origin  the mean of the 4 fiducials
    u       along the long side (FD1 -> FD5; CH1 -> CH191)
    v       along the short side (FD2 -> FD1; CH8 -> CH1)

so the same model serves every tray position (position 2's part is turned 180 deg: its frame is
too). It is taught once (teach) from a measured part and its webcam pictures.

locate(): pictures from the usual head positions (webcam.reference_heads: on component tray 2 the
-X side only); the part's shift and turn that put the outline on the pictures' strongest edges
(a coarse-to-fine search around where it was last). Outline points outside every picture are
left out, so a part seen in part still works. The fiducials follow the part frame.

Geometry: the C922 looks ~5 deg off vertical (webcam.TRACK["foe_px"]) and the part sits above the
tray (calibration) plane: points are projected with hbcode.pixel_of's model.
"""
import datetime
import json
import math
import os

import numpy as np

from . import config, webcam

MODEL_FILE = os.path.join(config.PYGANTRY_DIR, "config", "part_models.json")

FRAME = {   # (u from, u to), (v from, v to)
    "LD Full hexaboard": (("FD1", "FD5"), ("FD2", "FD1")),
    "LD Full sensor": (("CH1", "CH191"), ("CH8", "CH1")),
}

SEARCH = {
    "shift_mm": 12.0,          # around where it was last: +/- this in X and Y
    "turn_deg": 4.0,           # and +/- this
    "corner_mm": 8.0,          # outline points this close to a corner are left out (the corner cuts)
    "step_mm": 1.5,            # outline sampling
    "blur_px": 1.5,
    "levels_px": {"coarse": 10.0, "mid": 3.5, "fine": 1.0},   # the edge strength smoothed per search stage:
                               # an edge is a fraction of a mm wide; the coarse steps (1-1.5 mm) need it wider
    "signed": True,            # only edges darker inside, brighter outside (the board on the bright tray;
                               # the tray's own pocket outline, a few mm out, has the other sign)
    "min_points": 40,          # visible outline points needed
    "min_contrast": 1.6,       # best score / median score of the coarse search: below = not found
    # the fiducials themselves where the webcam sees them (operator 2026-11-24): a hexaboard's FDs
    # are backlit holes, small bright dots. After the outline, each one's dot is looked for within
    # dot_px of where the outline puts it, and the part's fiducial layout is fitted to the dots found.
    "dot_kinds": ("LD Full hexaboard",),
    "dot_px": 14,
    "dot_min_peak": 20.0,
    "dot_agree_mm": 0.5,       # a dot that does not fit the layout of the others by this much is left out
}


# Widths known from measured parts, not taught from edge strength: the silicon's pocket has orange
# tape and a white strip ~1.5 mm out whose edge scores stronger than the silicon's own, and a taught
# W of 169.0 locked onto it (2026-11-25). That showed as a bias of 1.2-2 mm changing with the tray
# position; with W 166.0 the four silicons' bias agreed to +/-0.15 mm.
KNOWN_W = {"LD Full sensor": 166.0}


class PartModelError(RuntimeError):
    pass


# ------------------------------------------------------------------ frames and the outline
def frame(fids, kind):
    """(origin, angle of u) of the part from its 4 fiducials (gantry X, Y)."""
    if kind not in FRAME:
        raise PartModelError("no part frame for %s" % kind)
    (a0, a1), (b0, b1) = FRAME[kind]
    pts = {k: np.asarray(v[:2], float) for k, v in fids.items()}
    o = sum(pts.values()) / float(len(pts))
    u = pts[a1] - pts[a0]
    return o, math.atan2(u[1], u[0])


def to_frame(fids, kind):
    """Each fiducial in the part frame: {name: (a, b)}."""
    o, th = frame(fids, kind)
    c, s = math.cos(th), math.sin(th)
    out = {}
    for k, v in fids.items():
        d = np.asarray(v[:2], float) - o
        out[k] = (c * d[0] + s * d[1], -s * d[0] + c * d[1])
    return out


def from_frame(points, o, th):
    """Part-frame points (N, 2) to gantry X, Y."""
    c, s = math.cos(th), math.sin(th)
    p = np.asarray(points, float)
    return np.stack([o[0] + c * p[:, 0] - s * p[:, 1], o[1] + s * p[:, 0] + c * p[:, 1]], axis=1)


def outline(model, step_mm=None, corner_mm=None):
    """Sample points of the model's hexagon (part frame) and their outward normals: (P, N).
    Hexagon: flat-to-flat W across u (flats along v), centre (cu, cv)."""
    step = SEARCH["step_mm"] if step_mm is None else step_mm
    corner = SEARCH["corner_mm"] if corner_mm is None else corner_mm
    W, cu, cv = float(model["W"]), float(model.get("cu", 0.0)), float(model.get("cv", 0.0))
    a, r = W / 2.0, W / math.sqrt(3.0)                      # apothem, circumradius
    ang = [math.radians(30 + 60 * k) for k in range(6)]     # vertices at +/-30, 90, ... (flats at u = +/-a)
    V = [(cu + r * math.cos(t), cv + r * math.sin(t)) for t in ang]
    P, N = [], []
    for k in range(6):
        p0, p1 = np.array(V[k]), np.array(V[(k + 1) % 6])
        L = float(np.linalg.norm(p1 - p0))
        d = (p1 - p0) / L
        n = np.array([d[1], -d[0]])                         # outward (vertices counter-clockwise)
        for t in np.arange(corner, L - corner + 1e-9, step):
            P.append(p0 + d * t)
            N.append(n)
    return np.array(P), np.array(N)


# ------------------------------------------------------------------ pictures
def _project(cal, head, xy, part_z, z_up_sign=-1):
    """Gantry X, Y (N, 2) at the part's machine Z -> pixels (N, 2), head at head, Z 0 (the camera
    model when fitted: webcam.WebcamCalibration.project)."""
    return cal.project(head, xy, part_z, 0.0, z_up_sign)


class Views:
    """The pictures' edge strength, ready for many outline poses."""

    def __init__(self, cal, pairs, part_z=None, z_up_sign=-1):
        import cv2
        self.cal, self.part_z, self.zsign = cal, part_z, z_up_sign
        self.items, self.grays = [], []
        Ainv = np.linalg.inv(cal.A)
        for head, img in pairs:
            g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            g = cv2.GaussianBlur(g.astype(np.float32), (0, 0), SEARCH["blur_px"])
            gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
            gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
            lv = {k: (cv2.GaussianBlur(gx, (0, 0), sg), cv2.GaussianBlur(gy, (0, 0), sg))
                  for k, sg in SEARCH["levels_px"].items()}
            self.items.append((np.asarray(head, float)[:2], lv, Ainv))
            self.grays.append(img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))

    def score(self, P, N, o, th, level="fine"):
        """Mean edge strength across the outline (part-frame points P, normals N) at pose (o, th),
        and how many outline points were seen."""
        xy = from_frame(P, o, th)
        c, s = math.cos(th), math.sin(th)
        nrm = np.stack([c * N[:, 0] - s * N[:, 1], s * N[:, 0] + c * N[:, 1]], axis=1)
        tot, cnt = 0.0, 0
        seen = np.zeros(len(P), bool)
        for head, lv, Ainv in self.items:
            gx, gy = lv[level]
            px = _project(self.cal, head, xy, self.part_z, self.zsign)
            h, w = gx.shape
            ok = (px[:, 0] >= 3) & (px[:, 0] < w - 3) & (px[:, 1] >= 3) & (px[:, 1] < h - 3)
            if not ok.any():
                continue
            ix, iy = px[ok, 0].astype(int), px[ok, 1].astype(int)
            ni = nrm[ok].dot(Ainv.T)                         # the normal's direction in the picture
            ni /= np.linalg.norm(ni, axis=1, keepdims=True) + 1e-9
            v = gx[iy, ix] * ni[:, 0] + gy[iy, ix] * ni[:, 1]       # brighter outward: + (board -> tray)
            v = np.clip(v, 0, None) if SEARCH["signed"] else np.abs(v)
            tot += float(v.sum())
            cnt += int(ok.sum())
            seen |= ok
        return (tot / cnt if cnt else 0.0), int(seen.sum())


def find_dot(gray, p, r=None, min_peak=None):
    """The brightest small round spot (a backlit hole, ~6-10 px) within r px of p: (x, y, peak) or None."""
    import cv2
    r = int(SEARCH["dot_px"] if r is None else r)
    x0, y0 = int(round(p[0])) - r, int(round(p[1])) - r
    if x0 < 0 or y0 < 0 or x0 + 2 * r > gray.shape[1] or y0 + 2 * r > gray.shape[0]:
        return None
    c = gray[y0:y0 + 2 * r, x0:x0 + 2 * r].astype(np.float32)
    dog = cv2.GaussianBlur(c, (0, 0), 2.0) - cv2.GaussianBlur(c, (0, 0), 6.0)
    _, mx, _, loc = cv2.minMaxLoc(dog)
    if mx < (SEARCH["dot_min_peak"] if min_peak is None else min_peak):
        return None
    yy, xx = np.mgrid[0:c.shape[0], 0:c.shape[1]]
    w = dog * ((dog > 0.5 * mx) & (np.hypot(xx - loc[0], yy - loc[1]) < 6))
    return float((w * xx).sum() / w.sum() + x0), float((w * yy).sum() / w.sum() + y0), float(mx)


def _rigid(src, dst):
    """Rotation + shift that takes src points (N, 2) onto dst (N >= 2): (R, t)."""
    a, b = np.asarray(src, float), np.asarray(dst, float)
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    H = (a - ca).T.dot(b - cb)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    return R, cb - R.dot(ca)


def refine_with_dots(views, fids, local, part_z=None):
    """The fiducials from their dots in the pictures (see SEARCH["dot_kinds"]): fids {name: [x, y,
    z]} from the outline; local {name: (a, b)} the layout. Returns (fids, {name: n pictures}) or
    (fids unchanged, {}) when fewer than 2 dots agree."""
    found = {}
    for (head, _, _), gray in zip(views.items, views.grays):
        for n, v in fids.items():
            z = v[2] if len(v) > 2 and v[2] is not None else part_z
            px = views.cal.project(head, [v[:2]], z, 0.0, views.zsign)[0]
            d = find_dot(gray, px)
            if d is not None:
                found.setdefault(n, []).append(views.cal.to_gantry(head, d[:2], z))
    meas = {n: np.mean(v, axis=0) for n, v in found.items()}
    names = [n for n in meas if n in local]
    while len(names) >= 2:
        R, t = _rigid([local[n] for n in names], [meas[n] for n in names])
        err = {n: float(np.hypot(*(R.dot(local[n]) + t - meas[n]))) for n in names}
        worst = max(err, key=err.get)
        if err[worst] <= SEARCH["dot_agree_mm"] or len(names) == 2:
            if err[worst] > SEARCH["dot_agree_mm"]:
                return fids, {}
            out = {}
            for n, v in fids.items():
                xy = R.dot(local[n]) + t
                out[n] = [float(xy[0]), float(xy[1])] + list(v[2:])
            return out, {n: len(found[n]) for n in names}
        names.remove(worst)
    return fids, {}


# ------------------------------------------------------------------ the search
def _search(views, P, N, o0, th0, shift, turn, step, tstep, level="fine"):
    best, scores = None, []
    rng = np.arange(-shift, shift + 1e-9, step)
    trng = np.arange(-turn, turn + 1e-9, tstep) if turn > 0 else [0.0]
    for dt in trng:
        th = th0 + math.radians(dt)
        for dx in rng:
            for dy in rng:
                o = (o0[0] + dx, o0[1] + dy)
                sc, n = views.score(P, N, o, th, level)
                if n < SEARCH["min_points"]:
                    continue
                scores.append(sc)
                if best is None or sc > best[0]:
                    best = (sc, o, th, n)
    return best, scores


def fit_pose(views, model, o0, th0):
    """The part's pose (origin, angle) near (o0, th0) that puts the outline on the strongest edges.
    Returns {"origin", "angle", "score", "contrast", "points"} or raises PartModelError."""
    P, N = outline(model)
    best, scores = _search(views, P, N, o0, th0, SEARCH["shift_mm"], SEARCH["turn_deg"], 1.5, 1.0, "coarse")
    if best is None:
        raise PartModelError("the part's outline is not in the pictures")
    contrast = best[0] / (float(np.median(scores)) + 1e-9)
    for shift, turn, step, tstep, level in ((1.5, 1.0, 0.3, 0.2, "mid"), (0.3, 0.2, 0.06, 0.04, "fine")):
        b, _ = _search(views, P, N, best[1], best[2], shift, turn, step, tstep, level)
        if b is not None:
            best = b
    return {"origin": [float(best[1][0]), float(best[1][1])], "angle": float(best[2]), "score": float(best[0]),
            "contrast": float(contrast), "points": int(best[3])}


def teach(kind, fids, pairs, cal, part_z=None, z_up_sign=-1, width_range=(150.0, 185.0)):
    """The model of a part type from one measured part (its fiducials) and webcam pictures of it:
    the hexagon's flat-to-flat W, centred on the fiducials (the board's shape), and the webcam's bias
    there (bias(): where the outline fit puts the part minus where the fiducials say). Later parts
    keep refining the bias (add_bias). Returns the model dict."""
    views = Views(cal, pairs, part_z, z_up_sign)
    o, th = frame(fids, kind)
    if kind in KNOWN_W:
        W = float(KNOWN_W[kind])
        f = fit_pose(views, {"W": W}, o, th)
        model = {"kind": kind, "W": W, "cu": 0.0, "cv": 0.0, "score": round(float(f["score"]), 2),
                 "fiducials": {k: [round(a, 4), round(b, 4)] for k, (a, b) in to_frame(fids, kind).items()},
                 "bias_xy": [0.0, 0.0], "bias_turn_deg": 0.0, "bias_n": 0, "bias_samples": [],
                 "time": datetime.datetime.now().isoformat(timespec="seconds")}
        add_bias(model, _bias_of(f, o, th, fids))
        return model
    best = None
    for W in np.arange(width_range[0], width_range[1] + 1e-9, 1.0):
        P, N = outline({"W": W})
        for dx in np.arange(-3.0, 3.0 + 1e-9, 1.0):          # the webcam's bias is not known yet
            for dy in np.arange(-3.0, 3.0 + 1e-9, 1.0):
                sc, n = views.score(P, N, (o[0] + dx, o[1] + dy), th, "coarse")
                if n >= SEARCH["min_points"] and (best is None or sc > best[0]):
                    best = (sc, W)
    if best is None:
        raise PartModelError("no outline seen in the pictures")
    W0, best = best[1], None
    for W in np.arange(W0 - 1.0, W0 + 1.0 + 1e-9, 0.2):
        f = fit_pose(views, {"W": W}, o, th)
        if best is None or f["score"] > best[0]:
            best = (f["score"], W, f)
    sc, W, f = best
    model = {"kind": kind, "W": round(float(W), 2), "cu": 0.0, "cv": 0.0, "score": round(float(sc), 2),
             "fiducials": {k: [round(a, 4), round(b, 4)] for k, (a, b) in to_frame(fids, kind).items()},
             "bias_xy": [0.0, 0.0], "bias_turn_deg": 0.0, "bias_n": 0, "bias_samples": [],
             "time": datetime.datetime.now().isoformat(timespec="seconds")}
    add_bias(model, _bias_of(f, o, th, fids))
    return model


def _bias_of(fit, o, th, fids):
    c = np.mean([np.asarray(v[:2], float) for v in fids.values()], axis=0)
    d = np.array([fit["origin"][0] - o[0], fit["origin"][1] - o[1]])
    cs, sn = math.cos(th), math.sin(th)
    # also kept in the part's own frame, for looking back (locate uses xy: on 2026-11-25 the
    # silicon's offset stayed with the table at position 2, turned 180 deg)
    uv = [float(cs * d[0] + sn * d[1]), float(-sn * d[0] + cs * d[1])]
    return {"xy": [float(d[0]), float(d[1])], "uv": uv,
            "turn_deg": float(math.degrees(fit["angle"] - th)), "at": [round(float(c[0]), 1), round(float(c[1]), 1)],
            "contrast": round(float(fit["contrast"]), 2)}


def bias(kind, model, fids, pairs, cal, part_z=None, z_up_sign=-1):
    """The webcam's bias at a measured part (its fiducials known): where the outline fit puts it minus
    where its fiducials say {"xy", "turn_deg", "at", "contrast"} (no correction applied)."""
    views = Views(cal, pairs, part_z, z_up_sign)
    o, th = frame(fids, kind)
    return _bias_of(fit_pose(views, {"W": model["W"], "cu": model.get("cu", 0.0), "cv": model.get("cv", 0.0)}, o, th),
                    o, th, fids)


def bias_at(model, xy, scale_mm=60.0):
    """The bias where a part is (gantry xy): the samples' mean, weighted by nearness (the webcam's
    bias changes across the table: component tray 2's ~0.8 mm from tray 1's on 2026-11-24)."""
    S = model.get("bias_samples") or []
    if not S:
        return list((model.get("bias_xy") or [0.0, 0.0])[:2]), float(model.get("bias_turn_deg", 0.0))
    w = np.array([1.0 / (math.hypot(x["at"][0] - xy[0], x["at"][1] - xy[1]) + scale_mm) ** 2 for x in S])
    w /= w.sum()
    return ([float(np.dot(w, [x["xy"][0] for x in S])), float(np.dot(w, [x["xy"][1] for x in S]))],
            float(np.dot(w, [x["turn_deg"] for x in S])))


def add_bias(model, b, keep=24):
    """Keep a bias sample (the newest `keep`); the model's bias is their mean."""
    S = (list(model.get("bias_samples", [])) + [b])[-keep:]
    model["bias_samples"] = S
    model["bias_xy"] = [round(float(np.mean([x["xy"][0] for x in S])), 3), round(float(np.mean([x["xy"][1] for x in S])), 3)]
    model["bias_turn_deg"] = round(float(np.mean([x["turn_deg"] for x in S])), 3)
    model["bias_n"] = len(S)
    return model


def locate(kind, model, prior_fids, pairs, cal, part_z=None, z_up_sign=-1):
    """Where the part is now, from pictures (pairs of (head, image)) and where it was (prior_fids):
    {"fiducials": {name: [x, y, z]}, "shift_mm", "turn_deg", "score", "contrast", "points"}.
    The fiducials keep the prior's Z."""
    views = Views(cal, pairs, part_z, z_up_sign)
    o0, th0 = frame(prior_fids, kind)
    # the prior frame's origin is the fiducials' mean; the model's fiducials say where they sit
    fit = fit_pose(views, model, o0, th0)
    if fit["contrast"] < SEARCH["min_contrast"]:
        raise PartModelError("the outline fit is not clear (contrast %.2f < %.2f)" % (fit["contrast"],
                                                                                      SEARCH["min_contrast"]))
    # the offset learned from measured parts taken off, in table coordinates, nearest weighing most.
    # (2026-11-25: tried it in the part's frame; the silicon at position 2, turned 180 deg, showed
    # the offset stays with the table -- (+1.14, -1.32) mm there vs (+0.60, -1.92) at position 1 --
    # so it is the camera's view at that height, not the part's shape.)
    (bx, by), bt = bias_at(model, fit["origin"])
    o = [fit["origin"][0] - bx, fit["origin"][1] - by]
    th = fit["angle"] - math.radians(bt)
    names = list(prior_fids)
    local = model.get("fiducials") or {}
    if all(n in local for n in names):
        pts = from_frame([local[n] for n in names], o, th)
    else:                                     # the prior's own layout, moved with the part
        prior_local = to_frame(prior_fids, kind)
        pts = from_frame([prior_local[n] for n in names], o, th)
    out = {n: [float(p[0]), float(p[1]), float(prior_fids[n][2]) if len(prior_fids[n]) > 2 else None]
           for n, p in zip(names, pts)}
    dots, corners = {}, None
    if CORNER["on"] and kind in CORNER["kinds"]:
        c_out, info = corners_locate(kind, model, fit, views, prior_fids, part_z)
        if c_out is not None:
            out, corners = c_out, info
        else:
            corners = {"failed": info}
    if kind in SEARCH["dot_kinds"]:
        lay = {n: np.asarray(local[n] if n in local else to_frame(prior_fids, kind)[n], float) for n in names}
        out, dots = refine_with_dots(views, out, lay, part_z)
    o2, th2 = frame(out, kind)
    return dict(fit, fiducials=out, shift_mm=[float(o2[0] - o0[0]), float(o2[1] - o0[1])],
                turn_deg=float(math.degrees(th2 - th0)), bias=[bx, by, bt], dots=dots, corners=corners)


# ------------------------------------------------------------------ centring the webcam on the FDs
# Operator 2026-11-24: the webcam's error grows toward the picture's edges (lens, ~3 deg tilt); at the
# centre it is one offset per height, the same anywhere. So: the head moves until an FD's dot is at
# the picture's centre (1-2 moves), its position is the head + that offset; two FDs far apart and
# the board's layout give all four. After a remount only the tray Calibrate and the offset at the
# part's height (learned from each measured board: center_corr) are needed.
CENTER = {
    "on": True,
    "tol_px": 3.0,             # the dot this close to the centre: done
    "max_moves": 3,
    "first_r_px": 18,          # look for the dot this far from where it should be (first picture)
    "next_r_px": 10,
}


def center_offset(cal, z, head_z=0.0):
    """Gantry point at the picture's centre minus the head (head at Z 0, or head_z), for a point at
    machine Z z."""
    if getattr(cal, "camera", None) is not None:
        return cal.camera.backproject((0.0, 0.0, float(head_z)), [cal.center], z)[0]
    return np.asarray(cal.to_gantry((0.0, 0.0), cal.center, z, head_z=head_z), float)


def _same_height(x, head_z):
    return abs(float(x.get("head_z", 0.0)) - float(head_z)) < 1e-6


def center_corr(model, head_z=0.0):
    """The learned correction of the centre offset at this part type's height (mm), from the
    centrings made with the head at head_z (each height its own: 2026-12-03, centring lowered)."""
    S = [x for x in ((model or {}).get("center_samples") or []) if _same_height(x, head_z)]
    if not S:
        return np.zeros(2)
    return np.mean([x["d"] for x in S], axis=0)


def add_center_sample(model, d, keep=24, head_z=0.0):
    """One more (microscope - webcam centred reading) for the part type; the newest `keep`."""
    S = (list(model.get("center_samples", [])) + [{"d": [float(d[0]), float(d[1])], "head_z": float(head_z),
                                                   "time": datetime.datetime.now().isoformat(timespec="seconds")}])
    model["center_samples"] = S[-keep:]
    c = center_corr(model, head_z)
    model["center_corr"] = [round(float(c[0]), 3), round(float(c[1]), 3)]
    return model


def _keep_missed(img, what, head):
    """A webcam picture where a centring found nothing, kept to look at (2026-12-03: a hexaboard's
    FD1 dot and a silicon's corner not found; the pictures were gone)."""
    _keep_picture(img, "missed_" + what, head)


def _keep_picture(img, what, head):
    """A webcam picture kept in out/images/webcam (<stamp>_<what>_X.._Y...jpg) to look at later
    (2026-12-03: the corner pictures of comp tray 2 were not kept, only the misses)."""
    try:
        import cv2
        os.makedirs(webcam.IMG_DIR, exist_ok=True)
        cv2.imwrite(os.path.join(webcam.IMG_DIR, "%s_%s_X%.3f_Y%.3f.jpg" % (
            datetime.datetime.now().strftime("%Y%m%d_%H%M%S"), what, head[0], head[1])), img)
    except Exception:                                 # noqa: BLE001 - only for looking at later
        pass


def keep_outline_pictures(label, heads, imgs):
    """The pictures the outline fit used, kept in out/images/webcam/<stamp>_outline_<label>/ as
    <name>_X.._Y...jpg (operator 2026-12-12: comp tray 1 pos 2's hexaboard on 12-11 was fitted
    turned the wrong way and only the missed dot's picture was left to look at). The folder, or None."""
    try:
        import cv2
        slug = "".join(ch if ch.isalnum() else "_" for ch in str(label)).strip("_")
        folder = os.path.join(webcam.IMG_DIR, "%s_outline_%s" % (datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),
                                                                 slug))
        os.makedirs(folder, exist_ok=True)
        for n, img in imgs.items():
            h = heads.get(n, (0.0, 0.0))
            cv2.imwrite(os.path.join(folder, "%s_X%.3f_Y%.3f.jpg" % (n, h[0], h[1])), img)
        return folder
    except Exception:                                 # noqa: BLE001 - only for looking at later
        return None


def center_on(g, cam, cal, xy, z, say=None, xlim=None, corr=(0.0, 0.0), take=None, head_z=0.0):
    """Move the head until the dot of the point near xy (machine Z z) is at the picture's centre;
    returns {"xy" (corrected), "raw" (head + centre offset, uncorrected), "head", "moves", "px",
    "head_z"} or None (no dot). take(head) -> image (default: webcam.take_pictures, the head at head_z,
    kept down between the centring pictures and up again at the end)."""
    try:
        return _center_on(g, cam, cal, xy, z, say, xlim, corr, take, head_z)
    finally:
        if head_z and g is not None:
            webcam.back_up(g, cam)


def _center_on(g, cam, cal, xy, z, say, xlim, corr, take, head_z):
    import cv2
    say = say or (lambda t: None)
    off = center_offset(cal, z, head_z)
    head = np.asarray(xy, float)[:2] - off
    clipped = False
    if xlim is not None and not (xlim[0] <= head[0] <= xlim[1]):
        head[0] = min(max(head[0], xlim[0]), xlim[1])
        clipped = True
    take = take or (lambda h: list(webcam.take_pictures(g, cam, {"FD": [float(h[0]), float(h[1])]}, say=say,
                                                        head_z=head_z, stay_low=True).values())[0])
    expect = cal.project(head, [xy], z, head_z=head_z)[0]
    zm = webcam.zoom(cal, z, head_z) if head_z else 1.0       # the same window in mm; the dot larger
    r = int(round(CENTER["first_r_px"] * zm))

    def to_g(h, px):
        return np.asarray(cal.to_gantry(h, px, z, head_z=head_z), float)
    for k in range(int(CENTER["max_moves"]) + 1):
        img = take(head)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        d = find_dot(gray, expect, r=r)
        if d is None:
            if g is not None:
                _keep_missed(img, "dot", head)
            return None
        if g is not None and webcam.KEEP_DEBUG_PICTURES and not getattr(g, "is_simulated", False):
            _keep_picture(img, "dot_move%d" % k, head)          # every centring picture (2026-12-03)
        err = np.array(d[:2]) - cal.center
        if clipped:                            # out of reach to centre: read it where it is
            p = to_g(head, d[:2])
            return {"xy": [float(p[0]), float(p[1])], "raw": [float(p[0]), float(p[1])], "head": head.tolist(),
                    "moves": k, "px": [d[0], d[1]], "centred": False, "head_z": float(head_z)}
        if math.hypot(*err) <= CENTER["tol_px"] * zm or k == CENTER["max_moves"]:
            # the dot at (or next to) the centre: the head + the centre offset (+ the small rest)
            rest = to_g(head, d[:2]) - to_g(head, cal.center)
            raw = head + off + rest
            out = raw + np.asarray(corr, float)
            return {"xy": [float(out[0]), float(out[1])], "raw": [float(raw[0]), float(raw[1])], "head": head.tolist(),
                    "moves": k, "px": [d[0], d[1]], "centred": True, "head_z": float(head_z)}
        # move so the dot comes to the centre
        head = head + (to_g(head, d[:2]) - to_g(head, cal.center))
        expect, r = cal.center, int(round(CENTER["next_r_px"] * zm))
    return None


def pick_pair(cal, fids, z, xlim=None, head_z=0.0):
    """The two fiducials to centre on: the two on the part's -X (left) side (operator 2026-11-24:
    the same on every tray and position; the webcam looks to -X of the microscope, so the left
    ones are always in reach, also on component tray 2 at X max). Position 1: FD1 and FD2;
    position 2 (turned 180 deg): FD5 and FD4."""
    off = center_offset(cal, z, head_z)
    ok = [n for n, v in fids.items() if xlim is None or xlim[0] <= v[0] - off[0] <= xlim[1]]
    return sorted(ok, key=lambda n: fids[n][0])[:2] if len(ok) >= 2 else []


def center_fds(g, cam, cal, kind, fids, layout, z, say=None, xlim=None, model=None, take=None, head_z=0.0):
    """Centre the webcam on two FDs (from fids, the outline/dots' estimate) and fit the layout
    {name: (a, b)} to them: (fids for all, {name: center_on result}) or (fids, {}) when it fails.
    head_z: the head lowered for the centring pictures (webcam.refine_head_z)."""
    say = say or (lambda t: None)
    names = pick_pair(cal, fids, z, xlim, head_z)
    if len(names) < 2:
        say("webcam: no two FDs reachable to centre on")
        return fids, {}
    corr = center_corr(model, head_z)
    got = {}
    for n in names:
        r = center_on(g, cam, cal, fids[n][:2], z, say=say, xlim=xlim, corr=corr, take=take, head_z=head_z)
        if r is None:
            say("webcam: %s's dot not found to centre on" % n)
            return fids, {}
        got[n] = r
        say("webcam: %s centred in %d move(s): X %.3f Y %.3f (%.2f mm from the estimate)" % (
            n, r["moves"], r["xy"][0], r["xy"][1], math.hypot(r["xy"][0] - fids[n][0], r["xy"][1] - fids[n][1])))
    a, b = names
    d_meas = math.hypot(got[a]["xy"][0] - got[b]["xy"][0], got[a]["xy"][1] - got[b]["xy"][1])
    d_lay = math.hypot(layout[a][0] - layout[b][0], layout[a][1] - layout[b][1])
    if abs(d_meas - d_lay) > 0.5:                # a neighbouring hole taken for one of them
        say("webcam: centred %s-%s %.2f mm apart, the board says %.2f: not taken" % (a, b, d_meas, d_lay))
        return fids, {}
    R, t = _rigid([layout[n] for n in names], [got[n]["xy"] for n in names])
    out = {}
    for n, v in fids.items():
        p = R.dot(np.asarray(layout[n], float)) + t
        out[n] = [float(p[0]), float(p[1])] + list(v[2:])
    return out, got


# ------------------------------------------------------------------ the silicon's corners
# Operator 2026-11-25: as the hexaboard's FDs, find something the webcam recognises next to the
# silicon's CH marks and centre on it. Each CH mark sits at one of the hexagon's cut corners. The
# reference point is the corner of the hexagon without its cut: where the two flats next to it
# meet. Each flat is a long straight edge (fitted between near_mm from the corner, past the cut),
# so their crossing is sharp. The tray pocket's tape and strip give a parallel edge ~1.5 mm further
# out: the innermost straight edge is taken. The corners' places relative to the CH marks are
# learned from measured silicons (model["corners"], in the CH frame), and two centred corners
# on the part's -X side give all four CH marks.
CORNER = {
    "kinds": ("LD Full sensor",),
    "on": True,
    "near_mm": (12.0, 40.0),   # edge points this far from the corner along each flat
    "step_mm": 0.5,
    "search_mm": 2.0,          # each flat looked for within +/- this of where it should be (the pictures
                               # after the outline fit: corners near their edges, read 0.4-1.5 mm off)
    "center_search_mm": 3.0,   # ... when centring on a corner (2026-12-03: the outline's estimate 1.2-2.75 mm
                               # off on comp tray 2 and silicon 100296; 100296's picture, estimate 2.75 mm off
                               # in 8 directions: +/-2 mm missed 3 and took a wrong edge 2.5-3.3 mm off in 3,
                               # +/-3 mm found all 8 within 0.35 mm)
    "ds_mm": 0.05,             # profile sampling across the edge
    "blur_px": 1.2,
    "min_grad": 60.0,          # an edge: at least this many grey levels per mm (silicon -> tray ~300)
    "min_frac": 0.3,           # and at least this fraction of the profile's strongest
    "tol_mm": 0.12,            # a point on the line within this
    "min_support": 0.4,        # a line through at least this fraction of the profiles
    "agree_mm": 0.5,           # two centred corners' distance vs the layout
    "use": ("0", "2", "3", "5"),   # the corners next to the CH marks (the top and bottom points, 1 and 4,
                               # read up to 0.9 mm off: the pocket's edges meet the flats there)
    "W": 165.74,               # the hexagon the corners make (flats' crossings), centred on the CH marks
    "max_res_mm": 0.5,         # corners further than this from the hexagon: not taken
}


def hexagon(W, o, th, cu=0.0, cv=0.0):
    """The hexagon's vertices (6, 2) in gantry X, Y; vertex k at 30 + 60 k deg in the part frame."""
    r = float(W) / math.sqrt(3.0)
    V = [(cu + r * math.cos(math.radians(30 + 60 * k)), cv + r * math.sin(math.radians(30 + 60 * k))) for k in range(6)]
    return from_frame(V, o, th)


def corner_geometry(V, k):
    """Corner k of vertices V (gantry): (vertex, [(along, outward normal) for its two flats])."""
    p = np.asarray(V[k], float)
    out = []
    for q in (V[(k + 1) % 6], V[(k - 1) % 6]):
        d = np.asarray(q, float) - p
        d /= np.linalg.norm(d)
        n = np.array([d[1], -d[0]])
        c = np.mean(V, axis=0)
        if np.dot(n, p - c) < 0:
            n = -n
        out.append((d, n))
    return p, out


def _edge_line(gray, cal, head, z, p, d, n, head_z=0.0, search_mm=None):
    """The flat leaving corner p along d (outward normal n): (a, b) with the edge at
    p + d t + n (a + b t), or None. The innermost straight edge (brighter outward), looked for
    within +/- search_mm (default CORNER["search_mm"]) of p."""
    import cv2
    C = CORNER
    sm = C["search_mm"] if search_mm is None else float(search_mm)
    ts = np.arange(C["near_mm"][0], C["near_mm"][1] + 1e-9, C["step_mm"])
    ss = np.arange(-sm, sm + 1e-9, C["ds_mm"])
    T, S = np.meshgrid(ts, ss, indexing="ij")
    pts = p[None, None, :] + d[None, None, :] * T[..., None] + n[None, None, :] * S[..., None]
    px = cal.project((head[0], head[1]), pts.reshape(-1, 2), z, head_z).reshape(len(ts), len(ss), 2)
    h, w = gray.shape
    inside = (px[..., 0] > 2) & (px[..., 0] < w - 3) & (px[..., 1] > 2) & (px[..., 1] < h - 3)
    prof = cv2.remap(gray if gray.dtype == np.float32 else gray.astype(np.float32), px[..., 0].astype(np.float32), px[..., 1].astype(np.float32), cv2.INTER_LINEAR)
    grad = np.gradient(prof.astype(np.float64), C["ds_mm"], axis=1)
    cand = []                                 # (t, s) of each profile's edges
    for i in range(len(ts)):
        if not inside[i].all():
            continue
        gi = grad[i]
        top = gi.max()
        if top < C["min_grad"]:
            continue
        for j in range(1, len(ss) - 1):
            if gi[j] >= gi[j - 1] and gi[j] > gi[j + 1] and gi[j] >= max(C["min_grad"], C["min_frac"] * top):
                den = gi[j - 1] - 2 * gi[j] + gi[j + 1]
                off = 0.5 * (gi[j - 1] - gi[j + 1]) / den if den < 0 else 0.0
                cand.append((ts[i], ss[j] + off * C["ds_mm"]))
    seen = len({t for t, _ in cand})
    if seen < 6:
        return None
    cand = np.array(cand)
    lines, left = [], cand.copy()
    rng = np.random.default_rng(0)
    for _ in range(4):                        # the straight edges, strongest support first
        if len(left) < 6:
            break
        best = None
        for _ in range(300):
            i, j = rng.choice(len(left), 2, replace=False)
            if abs(left[i, 0] - left[j, 0]) < 3.0:
                continue
            b = (left[j, 1] - left[i, 1]) / (left[j, 0] - left[i, 0])
            a = left[i, 1] - b * left[i, 0]
            if abs(b) > 0.05:                 # within ~3 deg of the predicted flat
                continue
            inl = np.abs(left[:, 1] - (a + b * left[:, 0])) < C["tol_mm"]
            sup = len(set(left[inl, 0]))
            if best is None or sup > best[0]:
                best = (sup, inl)
        if best is None or best[0] < C["min_support"] * len(ts):
            break
        sel = left[best[1]]
        b, a = np.polyfit(sel[:, 0], sel[:, 1], 1)
        r = sel[:, 1] - (a + b * sel[:, 0])
        keep = np.abs(r) < max(3 * np.std(r), 0.03)
        b, a = np.polyfit(sel[keep, 0], sel[keep, 1], 1)
        lines.append((float(a + b * np.mean(ts)), float(a), float(b), int(best[0])))
        left = left[~best[1]]
    if not lines:
        return None
    a_mid, a, b, sup = min(lines)             # the innermost (silicon, not the pocket's tape)
    return a, b, sup


def find_corner(gray, cal, head, z, V, k, head_z=0.0, search_mm=None):
    """Corner k (the flats' crossing) seen in one picture: {"xy", "support"} or None. V: the
    hexagon's vertices where they should be (gantry); search_mm: as _edge_line."""
    p, flats = corner_geometry(V, k)
    L = []
    for d, n in flats:
        r = _edge_line(gray, cal, head, z, p, d, n, head_z, search_mm=search_mm)
        if r is None:
            return None
        L.append((d, n, r))
    # each flat: points p + n a + (d + n b) t; cross the two
    (d1, n1, (a1, b1, s1)), (d2, n2, (a2, b2, s2)) = L
    q1, e1 = p + n1 * a1, d1 + n1 * b1
    q2, e2 = p + n2 * a2, d2 + n2 * b2
    M = np.array([e1, -e2]).T
    if abs(np.linalg.det(M)) < 1e-6:
        return None
    t = np.linalg.solve(M, q2 - q1)
    xy = q1 + e1 * t[0]
    return {"xy": [float(xy[0]), float(xy[1])], "support": [s1, s2], "shift": [float(a1), float(a2)]}


def ch_corners(fids, kind, W=None):
    """The hexagon's corners {k: xy} where the CH marks fids put them: the silicon's hexagon is
    centred on its CH marks and turned with them (2026-11-25, four silicons: centred to 0.01 mm,
    each corner within ~0.05 mm of the ideal hexagon of CORNER["W"])."""
    o, th = frame(fids, kind)
    V = hexagon(CORNER["W"] if W is None else W, o, th)
    return {str(k): [float(V[k][0]), float(V[k][1])] for k in range(6)}


def fids_from_corners(kind, model, corners, prior_fids):
    """The CH marks from corners {k: xy} (2 or more; corrected): the ideal corner layout fitted to
    them, the model's CH layout (its frame) carried along. (fids, worst corner residual mm)."""
    lay = {str(k): v for k, v in enumerate(hexagon(CORNER["W"], (0.0, 0.0), 0.0))}
    ks = [k for k in corners if k in lay]
    R, t = _rigid([lay[k] for k in ks], [corners[k] for k in ks])
    res = max(float(np.hypot(*(R.dot(lay[k]) + t - np.asarray(corners[k], float)))) for k in ks)
    local = model.get("fiducials") or to_frame(prior_fids, kind)
    out = {}
    for n, v in prior_fids.items():
        q = R.dot(np.asarray(local[n], float)) + t
        out[n] = [float(q[0]), float(q[1])] + list(v[2:])
    return out, res


def corner_corr(model, centred, head_z=0.0):
    """The webcam's offset on the corners (true - read, gantry mm) learned from measured parts:
    for centred readings (made with the head at head_z; a lowered height has its own, none -> 0),
    or for corners read anywhere in a picture (Z 0); at Z 0 the other kind's when a kind has none."""
    S = (model or {}).get("corner_bias_samples") or []
    if centred and head_z:
        use = [x["d"] for x in S if x.get("centred") and _same_height(x, head_z)]
        return np.mean(use, axis=0) if use else np.zeros(2)
    S = [x for x in S if _same_height(x, 0.0)]
    use = [x["d"] for x in S if bool(x.get("centred")) == bool(centred)] or [x["d"] for x in S]
    return np.mean(use, axis=0) if use else np.zeros(2)


def add_corner_bias(model, d, centred, at, note="", keep=24, head_z=0.0):
    S = list(model.get("corner_bias_samples", [])) + [{
        "d": [round(float(d[0]), 4), round(float(d[1]), 4)], "centred": bool(centred),
        "head_z": float(head_z), "at": [round(float(at[0]), 1), round(float(at[1]), 1)], "note": note,
        "time": datetime.datetime.now().isoformat(timespec="seconds")}]
    model["corner_bias_samples"] = S[-keep:]
    for c in (False, True):
        v = corner_corr(model, c, head_z if c else 0.0)
        model["corner_corr_centred" if c else "corner_corr"] = [round(float(v[0]), 3), round(float(v[1]), 3)]
    return model


def read_corners(V, pairs, cal, part_z, ks=None):
    """The corners ks (default CORNER["use"]) in pictures pairs [(head, image)], the hexagon V
    (gantry) saying where to look: ({k: xy} each the mean over the pictures that show it,
    {k: [xy per picture]})."""
    import cv2
    ks = CORNER["use"] if ks is None else ks
    found = {}
    for head, img in pairs:
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), CORNER["blur_px"])
        for k in ks:
            r = find_corner(gray, cal, head, part_z, V, int(k))
            if r is not None:
                found.setdefault(str(k), []).append(r["xy"])
    return {k: [float(x) for x in np.mean(v, axis=0)] for k, v in found.items()}, found


def corners_seen(kind, model, fids, pairs, cal, part_z):
    """A measured part's corners in pictures not centred on them (the ones after Measure all), and
    where its CH marks say they are: (read {k: xy}, true {k: xy})."""
    o, th = frame(fids, kind)
    (bx, by), _ = bias_at(model, o)
    V = hexagon(CORNER["W"], (o[0] + bx, o[1] + by), th)
    read, _ = read_corners(V, pairs, cal, part_z)
    return read, ch_corners(fids, kind)


def corners_locate(kind, model, fit, views, prior_fids, part_z):
    """After the outline fit: the corners in the same pictures, the webcam's learned offset taken
    off, and the CH marks from them: (fids, info) or (None, reason)."""
    V = hexagon(CORNER["W"], fit["origin"], fit["angle"])
    read, per = read_corners(V, list(zip([h for h, _, _ in views.items], views.grays)), views.cal, part_z)
    if len(read) < 2:
        return None, "%d corner(s) seen" % len(read)
    corr = corner_corr(model, False)
    cor = {k: list(np.asarray(v) + corr) for k, v in read.items()}
    out, res = fids_from_corners(kind, model, cor, prior_fids)
    if res > CORNER["max_res_mm"]:
        return None, "corners do not make the hexagon (%.2f mm off)" % res
    return out, {"corners": cor, "n": len(cor), "res_mm": res, "corr": [float(corr[0]), float(corr[1])]}


def center_on_corner(g, cam, cal, V, k, z, say=None, xlim=None, take=None, head_z=0.0):
    """Move the head until corner k (of the hexagon V as the webcam reads it) is at the picture's
    centre: {"xy" (read), "head", "moves", "px", "centred"} or None (not found). The head stays
    lowered between the centring pictures and goes up at the end."""
    try:
        return _center_on_corner(g, cam, cal, V, k, z, say, xlim, take, head_z)
    finally:
        if head_z and g is not None:
            webcam.back_up(g, cam)


def _center_on_corner(g, cam, cal, V, k, z, say, xlim, take, head_z):
    import cv2
    say = say or (lambda t: None)
    V = np.asarray(V, float).copy()
    k = int(k)
    off = center_offset(cal, z, head_z)
    head = V[k] - off
    clipped = False
    if xlim is not None and not (xlim[0] <= head[0] <= xlim[1]):
        head[0] = min(max(head[0], xlim[0]), xlim[1])
        clipped = True
    take = take or (lambda h: list(webcam.take_pictures(g, cam, {"corner": [float(h[0]), float(h[1])]}, say=say,
                                                        head_z=head_z, stay_low=True).values())[0])
    zm = webcam.zoom(cal, z, head_z) if head_z else 1.0
    for m in range(int(CENTER["max_moves"]) + 1):
        img = take(head)
        gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), CORNER["blur_px"])
        r = find_corner(gray, cal, head, z, V, k, head_z=head_z, search_mm=CORNER["center_search_mm"])
        if r is None:
            if g is not None:
                _keep_missed(img, "corner%d" % k, head)
            return None
        if g is not None and webcam.KEEP_DEBUG_PICTURES and not getattr(g, "is_simulated", False):
            _keep_picture(img, "corner%d_move%d" % (k, m), head)   # every centring picture (2026-12-03)
        xy = np.asarray(r["xy"], float)
        px = cal.project(head, [xy], z, head_z=head_z)[0]
        err = px - np.asarray(cal.center, float)
        if clipped or math.hypot(*err) <= CENTER["tol_px"] * zm or m == CENTER["max_moves"]:
            return {"xy": [float(xy[0]), float(xy[1])], "raw": [float(xy[0]), float(xy[1])], "head": head.tolist(),
                    "moves": m, "px": [float(px[0]), float(px[1])], "centred": not clipped, "corner": str(k),
                    "head_z": float(head_z)}
        V = V + (xy - V[k])
        head = xy - off
    return None


def center_corners(g, cam, cal, kind, model, fids, z, say=None, xlim=None, take=None, head_z=0.0):
    """Centre the webcam on the two corners on the part's -X side (as the hexaboard's two left
    FDs) and fit the CH marks to them: (fids, {"K<k>": center_on_corner result}) or (fids, {}).
    Its messages go to the log file too (2026-12-03: they were only in the GUI's)."""
    show = say or (lambda t: None)

    def say(t):
        show(t)
        if g is not None and getattr(g, "log", None) is not None:
            g.log.info(t)
    corr = corner_corr(model, True, head_z)
    o, th = frame(fids, kind)
    V = hexagon(CORNER["W"], o, th) - corr            # where the webcam reads them
    off = center_offset(cal, z, head_z)
    ok = [k for k in CORNER["use"] if xlim is None or xlim[0] <= V[int(k)][0] - off[0] <= xlim[1]]
    ks = sorted(ok, key=lambda k: V[int(k)][0])[:2]
    if len(ks) < 2:
        say("webcam: no two corners reachable to centre on")
        return fids, {}
    got = {}
    V0 = V.copy()
    # every corner is tried, and a missed one once more from where a found one puts the part
    # (2026-12-03 13:37, comp 1 pos 2: corner 0 2.75 mm off the outline's estimate, past the search;
    # corner 5 was then never tried)
    missed = []
    for again, todo in ((False, list(ks)), (True, missed)):
        if again and not got:
            break
        for k in list(todo):
            r = center_on_corner(g, cam, cal, V, k, z, say=say, xlim=xlim, take=take, head_z=head_z)
            if r is None:
                say("webcam: corner %s not found to centre on%s" % (k, " (second try)" if again else ""))
                if not again:
                    missed.append(k)
                continue
            got["K" + k] = r
            say("webcam: corner %s centred in %d move(s): X %.3f Y %.3f (%.2f mm from the estimate)" % (
                k, r["moves"], r["xy"][0] + corr[0], r["xy"][1] + corr[1],
                math.hypot(r["xy"][0] - V0[int(k)][0], r["xy"][1] - V0[int(k)][1])))
            # the next corner from where this one is: the outline's estimate can be 2.5 mm off (2026-12-03,
            # comp 1 pos 1: corner 3 centred 1.7 mm from it, corner 2 then past the 2 mm search)
            V = V + (np.asarray(r["xy"], float) - V[int(k)])
    if len(got) == 1:
        # one corner: the estimate moved onto it (its turn kept), as the run guessed before from both
        r = list(got.values())[0]
        d = np.asarray(r["xy"], float) - V0[int(r["corner"])]
        say("webcam: one corner centred: the estimate moved (%+.2f, %+.2f) mm onto it" % (d[0], d[1]))
        return {n: [float(v[0] + d[0]), float(v[1] + d[1])] + list(v[2:]) for n, v in fids.items()}, got
    if len(got) < 2:
        return fids, {}
    cor = {r["corner"]: list(np.asarray(r["xy"]) + corr) for r in got.values()}
    out, res = fids_from_corners(kind, model, cor, fids)
    a, b = list(cor)
    d_meas = math.hypot(*np.subtract(cor[a], cor[b]))
    lay = hexagon(CORNER["W"], (0.0, 0.0), 0.0)
    d_lay = math.hypot(*np.subtract(lay[int(a)], lay[int(b)]))
    if abs(d_meas - d_lay) > CORNER["agree_mm"]:
        say("webcam: centred corners %s-%s %.2f mm apart, the silicon says %.2f: not taken" % (a, b, d_meas, d_lay))
        return fids, {}
    return out, got


# ------------------------------------------------------------------ the models' file
def load(kind=None, path=None):
    try:
        with open(path or MODEL_FILE) as f:
            d = json.load(f)
    except (OSError, ValueError):
        d = {}
    return d.get(kind) if kind else d


def save(model, path=None):
    path = path or MODEL_FILE
    d = load(path=path) or {}
    d[model["kind"]] = model
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f, indent=1)
    os.replace(tmp, path)
    return path


# what the webcam learns per part type on top of the calibration; all of it depends on how the
# webcam sits on the head: samples key -> the values made from them, and their reset
MOUNT_LEARNED = {
    "center_samples": {"center_corr": [0.0, 0.0]},                       # hexaboard: centred on FD dots
    "corner_bias_samples": {"corner_corr": [0.0, 0.0], "corner_corr_centred": [0.0, 0.0]},   # silicon corners
    "bias_samples": {"bias_xy": [0.0, 0.0], "bias_turn_deg": 0.0, "bias_n": 0},              # outline fit
}


def set_aside_mount_corrections(path=None, note=""):
    """After a webcam remount (a new tray calibration at the travel height): every type's learned
    corrections of the webcam (MOUNT_LEARNED: the hexaboard's centre offset, the silicon's corner
    offsets, the outline bias) belonged to the old mount. They are set aside (kept under
    "mount_set_aside") and learned again from the next measured parts. Returns {kind: [keys]}."""
    d = load(path=path) or {}
    done = {}
    for kind, m in d.items():
        if not isinstance(m, dict):
            continue
        keys = [k for k in MOUNT_LEARNED if m.get(k)]
        if not keys:
            continue
        kept = {"time": datetime.datetime.now().isoformat(timespec="seconds"), "note": note}
        for k in keys:
            kept[k] = m[k]
            m[k] = []
            for v, reset in MOUNT_LEARNED[k].items():
                if v in m:
                    kept[v] = m[v]
                m[v] = reset
        m.setdefault("mount_set_aside", []).append(kept)
        save(m, path=path)
        done[kind] = keys
    return done
