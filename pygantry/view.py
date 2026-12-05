"""Render the operator view: downscaled camera image + crosshair + detection overlay."""
import cv2
import numpy as np


def render(img, crosshair_px, det=None, width=960, info=None, guide_r_px=None):
    """img: 2D uint8 full-resolution frame. Returns a BGR image `width` wide.
    guide_r_px: the expected fiducial radius (full-res px), drawn around the crosshair as a guide
    for centering by eye."""
    h, w = img.shape[:2]
    s = width / float(w)
    small = cv2.resize(img, (width, int(round(h * s))), interpolation=cv2.INTER_AREA)
    out = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR) if small.ndim == 2 else small.copy()
    cx, cy = crosshair_px[0] * s, crosshair_px[1] * s
    green = (0, 220, 0)
    cv2.line(out, (int(cx), 0), (int(cx), out.shape[0]), green, 1)
    cv2.line(out, (0, int(cy)), (out.shape[1], int(cy)), green, 1)
    cv2.circle(out, (int(round(cx)), int(round(cy))), 12, green, 1)
    if guide_r_px:
        cv2.circle(out, (int(round(cx)), int(round(cy))), max(2, int(round(guide_r_px * s))), (255, 200, 0), 1,
                   cv2.LINE_AA)
    if det is not None and getattr(det, "found", False):
        mag = (255, 0, 255)
        r = det.extra.get("radius_px")
        p = (int(round(det.x * s)), int(round(det.y * s)))
        if r:
            cv2.circle(out, p, max(2, int(round(r * s))), mag, 1)
        cv2.drawMarker(out, p, mag, cv2.MARKER_CROSS, 18, 1)
        cv2.line(out, (int(cx), int(cy)), p, mag, 1)
    for i, line in enumerate(info or []):
        cv2.putText(out, line, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
        cv2.putText(out, line, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
    return out


def to_ppm(bgr):
    """BGR array -> PPM bytes, which tkinter.PhotoImage reads without Pillow."""
    rgb = np.ascontiguousarray(bgr[:, :, ::-1])
    h, w = rgb.shape[:2]
    return b"P6 %d %d 255\n" % (w, h) + rgb.tobytes()
