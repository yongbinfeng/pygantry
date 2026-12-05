"""Find a fiducial in one camera image. Pure image processing: no motion, no mm.

Two detectors, chosen per feature in features.json:

* "circle"   - a round mark that is brighter or darker than its surroundings
               (tray dots, hexaboard FD holes). Found as a round blob, then the
               center is refined to sub-pixel by fitting a circle to edge points.
* "template" - any other mark (sensor crosses, CH1 marks, ...). Normalized
               cross-correlation against a template image, searched over a small
               range of angles, refined to sub-pixel at full resolution.

Every detector returns a Detection with pixel coordinates in the full-resolution
image and a score in [0, 1]; thresholds live in features.json, not in code.
"""
import math

import cv2
import numpy as np


class Detection(object):
    def __init__(self, found, x=float("nan"), y=float("nan"), score=0.0,
                 message="", **extra):
        self.found = bool(found)
        self.x = float(x)          # pixel column, full-res image
        self.y = float(y)          # pixel row, full-res image
        self.score = float(score)  # 0..1, higher is better
        self.message = message
        self.extra = extra         # detector-specific: radius, angle, rms, ...

    def to_dict(self):
        d = {"found": self.found, "x_px": self.x, "y_px": self.y,
             "score": self.score, "message": self.message}
        d.update(self.extra)
        return d

    def __repr__(self):
        return "Detection(%s)" % ", ".join("%s=%r" % kv for kv in sorted(self.to_dict().items()))


# --------------------------------------------------------------------------- image io

def to_gray(image):
    """Path or array (gray/BGR, 8 or 16 bit) -> uint8 grayscale array."""
    if isinstance(image, str):
        img = cv2.imread(image, cv2.IMREAD_UNCHANGED)
        if img is None:
            raise IOError("Could not read image: %s" % image)
    else:
        img = np.asarray(image)
    if img.ndim == 3:
        if img.shape[2] == 4:
            img = cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
        else:
            img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if img.dtype != np.uint8:
        img = cv2.normalize(img.astype(np.float32), None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    return img


def _crop_roi(gray, roi):
    """roi = [x, y, w, h] in pixels, or None. Returns (crop, (x0, y0))."""
    if not roi:
        return gray, (0, 0)
    x, y, w, h = [int(round(v)) for v in roi]
    H, W = gray.shape
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(W, x + w), min(H, y + h)
    return gray[y0:y1, x0:x1], (x0, y0)


# --------------------------------------------------------------------------- focus

def focus_score(image, roi_frac=0.5):
    """Sharpness of the central part of the image (variance of the Laplacian).

    Larger is sharper. Only meaningful relative to other images of the same
    scene, e.g. during a Z sweep.
    """
    gray = to_gray(image)
    H, W = gray.shape
    h, w = int(H * roi_frac), int(W * roi_frac)
    c = gray[(H - h) // 2:(H + h) // 2, (W - w) // 2:(W + w) // 2]
    return float(cv2.Laplacian(c, cv2.CV_64F, ksize=3).var())


def best_focus(z_values, scores):
    """Z of maximum sharpness: parabola through the best sample and its neighbours."""
    z = np.asarray(z_values, float)
    s = np.asarray(scores, float)
    order = np.argsort(z)
    z, s = z[order], s[order]
    i = int(np.argmax(s))
    if i == 0 or i == len(z) - 1:
        return float(z[i])  # peak at the edge of the sweep: widen the sweep
    a, b, _ = np.polyfit(z[i - 1:i + 2], s[i - 1:i + 2], 2)
    if a >= 0:
        return float(z[i])
    return float(-b / (2 * a))


# --------------------------------------------------------------------------- circle

def _bilinear(img, xs, ys):
    """Sample img (float) at fractional coordinates; out-of-bounds -> nan."""
    H, W = img.shape
    x0 = np.floor(xs).astype(int)
    y0 = np.floor(ys).astype(int)
    ok = (x0 >= 0) & (y0 >= 0) & (x0 < W - 1) & (y0 < H - 1)
    x0c, y0c = np.clip(x0, 0, W - 2), np.clip(y0, 0, H - 2)
    fx, fy = xs - x0c, ys - y0c
    v = (img[y0c, x0c] * (1 - fx) * (1 - fy) + img[y0c, x0c + 1] * fx * (1 - fy)
         + img[y0c + 1, x0c] * (1 - fx) * fy + img[y0c + 1, x0c + 1] * fx * fy)
    return np.where(ok, v, np.nan)


def _fit_circle(px, py, w=None):
    """Weighted algebraic (Kasa) least-squares circle fit -> (cx, cy, r)."""
    A = np.column_stack([px, py, np.ones_like(px)])
    b = px ** 2 + py ** 2
    if w is not None:
        sw = np.sqrt(w)
        A, b = A * sw[:, None], b * sw
    sol = np.linalg.lstsq(A, b, rcond=None)[0]
    cx, cy = sol[0] / 2.0, sol[1] / 2.0
    r = math.sqrt(max(sol[2] + cx * cx + cy * cy, 0.0))
    return cx, cy, r


def refine_circle(gray, cx, cy, r, polarity="bright", n_rays=360, band=0.35):
    """Sub-pixel circle from the strongest radial edge along n_rays rays.

    Edge points off the circle (dust, scratches, reflections) are down-weighted
    smoothly (Tukey biweight, iterated) rather than cut, so a tiny image shift
    cannot flip points in or out and jump the center.

    Returns (cx, cy, r, rms_px, inlier_fraction).
    """
    img = cv2.GaussianBlur(gray, (0, 0), max(1.0, r / 150.0)).astype(np.float32)
    sign = -1.0 if polarity == "bright" else 1.0   # bright inside -> intensity drops outward
    radii = np.linspace(r * (1 - band), r * (1 + band), max(24, int(2 * band * r)))
    pts = []
    for ang in np.linspace(0, 2 * np.pi, n_rays, endpoint=False):
        ca, sa = math.cos(ang), math.sin(ang)
        prof = _bilinear(img, cx + radii * ca, cy + radii * sa)
        if np.isnan(prof).any():
            continue
        g = sign * np.gradient(prof)
        k = int(np.argmax(g))
        if g[k] <= 0 or k == 0 or k == len(g) - 1:
            continue
        # parabola through the gradient peak for sub-sample edge position
        den = g[k - 1] - 2 * g[k] + g[k + 1]
        off = 0.5 * (g[k - 1] - g[k + 1]) / den if den != 0 else 0.0
        rr = radii[k] + off * (radii[1] - radii[0])
        pts.append((cx + rr * ca, cy + rr * sa))
    if len(pts) < 12:
        return cx, cy, r, float("inf"), 0.0
    p = np.array(pts)
    w = np.ones(len(p))
    for _ in range(8):
        fcx, fcy, fr = _fit_circle(p[:, 0], p[:, 1], w)
        d = np.hypot(p[:, 0] - fcx, p[:, 1] - fcy) - fr
        scale = max(1.4826 * np.median(np.abs(d[w > 0])), 0.3)
        c = 4.685 * scale
        w = np.where(np.abs(d) < c, (1 - (d / c) ** 2) ** 2, 0.0)
        if (w > 0).sum() < 12:
            return cx, cy, r, float("inf"), 0.0
    fcx, fcy, fr = _fit_circle(p[:, 0], p[:, 1], w)
    d = np.hypot(p[:, 0] - fcx, p[:, 1] - fcy) - fr
    rms = float(np.sqrt(np.sum(w * d ** 2) / np.sum(w)))
    return fcx, fcy, fr, rms, float((w > 0.5).sum()) / n_rays


def detect_circle(gray, s):
    """Round blob of the given polarity with radius in s['radius_px'] = [rmin, rmax]."""
    rmin, rmax = [float(v) for v in s["radius_px"]]
    polarity = s.get("polarity", "bright")
    min_circ = float(s.get("min_circularity", 0.75))
    # work at reduced resolution for the coarse search: smallest target ~ 15 px radius
    f = min(1.0, max(0.05, 15.0 / rmin))
    small = cv2.resize(gray, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
    small = cv2.GaussianBlur(small, (0, 0), 1.5)
    # black letterbox padding (LabVIEW rotation) is never part of a mark; saturated
    # pixels are ignored only when choosing the threshold (a bright mark may be saturated)
    padding = small <= 2
    if polarity == "dark":
        small = 255 - small
    expected_r = s.get("expected_radius_px")
    if s.get("method", "blob") == "hough":
        cands = _hough_candidates(small, f, rmin, rmax, expected_r,
                                  s.get("hough_param1", 60), s.get("hough_param2", 20))
    else:
        cands = _blob_candidates(small, padding, f, rmin, rmax, min_circ, expected_r)
    if not cands:
        return Detection(False, message="no round %s mark with radius %g-%g px" % (polarity, rmin, rmax))
    cands.sort(reverse=True)
    # textured marks (e.g. speckled tray dots): blur before the edge fit so texture
    # inside the mark does not produce edges stronger than the mark's own rim
    blur = float(s.get("edge_blur_px", 0))
    edge_img = cv2.GaussianBlur(gray, (0, 0), blur) if blur > 0 else gray
    # try the best few candidates; the first one with a clean circular edge wins
    first = None
    for _, cx, cy, r, circ in cands[:max(1, int(s.get("max_candidates", 5)))]:
        d = _check_circle(edge_img, s, polarity, rmin, rmax, cx, cy, r, circ, len(cands))
        if d.found:
            return d
        first = first or d
    return first


def _check_circle(gray, s, polarity, rmin, rmax, cx, cy, r, circ, n_cands):
    fcx, fcy, fr, rms, inl = refine_circle(gray, cx, cy, r, polarity)
    # edge roughness allowed: absolute px, or relative to radius, whichever is larger
    max_rms = max(float(s.get("max_fit_rms_px", 2.0)), float(s.get("max_fit_rms_rel", 0.02)) * fr)
    score = inl * circ
    common = dict(radius_px=fr, fit_rms_px=rms, inlier_fraction=inl, circularity=circ, n_candidates=n_cands)
    if not (rmin * 0.8 <= fr <= rmax * 1.2) or inl < 0.3:
        return Detection(False, cx, cy, 0.0, message="edge fit failed (inliers %.0f%%)" % (100 * inl), **common)
    if rms > max_rms:
        return Detection(False, fcx, fcy, score, message="edge too rough (rms %.1f px > %.1f)" % (rms, max_rms),
                         **common)
    return Detection(True, fcx, fcy, score, message="ok", **common)


def _blob_candidates(small, padding, f, rmin, rmax, min_circ, expected_r):
    """Otsu threshold -> round connected blobs. Candidate = (rank, cx, cy, r, circularity)."""
    for_threshold = ~padding & (small > 2) & (small < 253)
    if for_threshold.sum() < 100:
        for_threshold = ~padding
    t, _ = cv2.threshold(small[for_threshold].reshape(1, -1), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    bw = np.where((small > t) & ~padding, 255, 0).astype(np.uint8)
    k = max(3, int(rmin * f / 4) | 1)
    kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, kern)
    bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, kern)
    found = cv2.findContours(bw, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    contours = found[0] if len(found) == 2 else found[1]  # OpenCV 4 vs 3
    cands = []
    for c in contours:
        hull = cv2.convexHull(c)
        area = cv2.contourArea(hull)
        if area <= 0:
            continue
        r_eq = math.sqrt(area / math.pi) / f
        if not (rmin <= r_eq <= rmax):
            continue
        per = cv2.arcLength(hull, True)
        circ = 4 * math.pi * area / (per * per) if per > 0 else 0
        if circ < min_circ:
            continue
        solidity = cv2.contourArea(c) / area
        m = cv2.moments(hull)
        rank = circ * min(1.0, solidity / 0.8)
        if expected_r:
            rank *= math.exp(-abs(r_eq - expected_r) / (0.2 * expected_r))
        cands.append((rank, m["m10"] / m["m00"] / f, m["m01"] / m["m00"] / f, r_eq, circ))
    return cands


def _hough_candidates(small, f, rmin, rmax, expected_r, param1=60, param2=20):
    """Gradient Hough transform: for low-contrast rings where thresholding fails.

    param1 = edge (Canny) threshold, param2 = accumulator votes needed; lower both
    to find fainter circles at the cost of more false candidates.
    """
    circles = cv2.HoughCircles(small, cv2.HOUGH_GRADIENT, dp=1, minDist=max(1.0, rmin * f),
                               param1=param1, param2=param2,
                               minRadius=int(rmin * f), maxRadius=int(math.ceil(rmax * f)))
    cands = []
    if circles is None:
        return cands
    for i, (x, y, r) in enumerate(circles[0]):
        rank = 1.0 / (1 + i)  # OpenCV returns strongest accumulator first
        if expected_r:
            rank *= math.exp(-abs(r / f - expected_r) / (0.2 * expected_r))
        cands.append((rank, x / f, y / f, r / f, 1.0))
    return cands


# --------------------------------------------------------------------------- template

_TEMPLATE_CACHE = {}


def _load_template(s):
    key = (s["template"], tuple(s.get("template_roi") or ()))
    if key not in _TEMPLATE_CACHE:
        t, _ = _crop_roi(to_gray(s["template"]), s.get("template_roi"))
        _TEMPLATE_CACHE[key] = t
    return _TEMPLATE_CACHE[key]


def _rotate(img, angle_deg):
    if abs(angle_deg) < 1e-9:
        return img
    h, w = img.shape
    M = cv2.getRotationMatrix2D((w / 2.0, h / 2.0), angle_deg, 1.0)
    return cv2.warpAffine(img, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def _subpixel_peak(res, x, y):
    def para(a, b, c):
        den = a - 2 * b + c
        return 0.5 * (a - c) / den if den != 0 else 0.0
    dx = para(res[y, x - 1], res[y, x], res[y, x + 1]) if 0 < x < res.shape[1] - 1 else 0.0
    dy = para(res[y - 1, x], res[y, x], res[y + 1, x]) if 0 < y < res.shape[0] - 1 else 0.0
    return x + dx, y + dy


def detect_template(gray, s):
    tmpl = _load_template(s)
    th, tw = tmpl.shape
    H, W = gray.shape
    if th >= H or tw >= W:
        return Detection(False, message="template (%dx%d) larger than image" % (tw, th))
    a0, a1, astep = s.get("angles_deg", [0, 0, 1])
    angles = np.arange(a0, a1 + 1e-9, astep) if astep > 0 else np.array([a0])
    # coarse search at reduced resolution: template ~ 64 px on its short side
    f = min(1.0, max(0.05, 64.0 / min(th, tw)))
    gs = cv2.resize(gray, None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
    best = None
    for a in angles:
        ts = cv2.resize(_rotate(tmpl, a), None, fx=f, fy=f, interpolation=cv2.INTER_AREA)
        res = cv2.matchTemplate(gs, ts, cv2.TM_CCOEFF_NORMED)
        _, mx, _, loc = cv2.minMaxLoc(res)
        if best is None or mx > best[0]:
            best = (mx, a, loc, res)
    mx_c, ang, loc, res_c = best
    # uniqueness: best peak vs best peak elsewhere (a repeated pattern is ambiguous)
    sup = res_c.copy()
    rx, ry = max(1, int(tw * f / 2)), max(1, int(th * f / 2))
    sup[max(0, loc[1] - ry):loc[1] + ry + 1, max(0, loc[0] - rx):loc[0] + rx + 1] = -1
    second = float(sup.max()) if sup.size else -1.0

    # full-resolution refinement in a window around the coarse hit
    pad = int(math.ceil(2.0 / f)) + 2
    x0 = int(round(loc[0] / f)) - pad
    y0 = int(round(loc[1] / f)) - pad
    xs, ys = max(0, x0), max(0, y0)
    xe, ye = min(W, x0 + tw + 2 * pad), min(H, y0 + th + 2 * pad)
    tr = _rotate(tmpl, ang)
    win = gray[ys:ye, xs:xe]
    if win.shape[0] < th or win.shape[1] < tw:
        return Detection(False, message="match too close to image border")
    res = cv2.matchTemplate(win, tr, cv2.TM_CCOEFF_NORMED)
    _, mx, _, l2 = cv2.minMaxLoc(res)
    px, py = _subpixel_peak(res, l2[0], l2[1])
    ax, ay = s.get("anchor_px", [tw / 2.0, th / 2.0])  # point of interest inside the template
    # anchor rotates with the template about the template center
    ca, sa = math.cos(math.radians(-ang)), math.sin(math.radians(-ang))
    dx, dy = ax - tw / 2.0, ay - th / 2.0
    cx = xs + px + tw / 2.0 + dx * ca - dy * sa
    cy = ys + py + th / 2.0 + dx * sa + dy * ca
    score = max(0.0, float(mx))
    margin = float(mx_c) - second
    min_margin = float(s.get("min_uniqueness", 0.05))
    if margin < min_margin:
        return Detection(False, cx, cy, score, message="ambiguous match (2nd peak %.2f vs %.2f)" % (second, mx_c),
                         angle_deg=float(ang), uniqueness=margin)
    return Detection(True, cx, cy, score, message="ok", angle_deg=float(ang), uniqueness=margin)


# --------------------------------------------------------------------------- dispatch

DETECTORS = {"circle": detect_circle, "template": detect_template}


def detect(image, feature):
    """Run the detector configured for `feature` (a settings dict from features.json)."""
    gray = to_gray(image)
    sub, (ox, oy) = _crop_roi(gray, feature.get("search_roi"))
    kind = feature.get("detector")
    if kind not in DETECTORS:
        raise ValueError("feature has unknown detector %r (use one of %s)" % (kind, sorted(DETECTORS)))
    d = DETECTORS[kind](sub, feature)
    d.x += ox
    d.y += oy
    d.extra["image_size"] = [gray.shape[1], gray.shape[0]]
    if d.found and d.score < float(feature.get("min_score", 0.5)):
        d.found = False
        d.message = "score %.2f below min_score %.2f" % (d.score, feature.get("min_score", 0.5))
    return d
