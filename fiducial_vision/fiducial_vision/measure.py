"""Measure fiducials in gantry coordinates: locate -> (gantry moves) -> confirm.

Stateless functions (locate, confirm, check_distance) are what LabVIEW calls;
each takes the image the gantry just grabbed plus the gantry position at that
moment. `align` is the same loop for a Python-driven gantry or the simulator.

Every call is logged as one JSON line (logs/<date>/measurements.jsonl): position, score,
decision. Images are not saved by default (pygantry 2026-11-12: one ~2.3 MB raw PNG + JPEG per
detection filled 4 GB in a day); set "save_images": true (annotated JPEG) and/or
"keep_raw_images": true (raw PNG) in a feature's settings to keep them while tuning it.
"""
import datetime
import json
import math
import os
import shutil

import cv2

from . import config
from .detect import detect, to_gray


# --------------------------------------------------------------------------- logging

def log_dir():
    d = os.environ.get("FIDUCIAL_VISION_LOG") or os.path.join(config.config_dir(), "..", "logs")
    d = os.path.normpath(os.path.join(d, datetime.date.today().isoformat()))
    if not os.path.isdir(d):
        os.makedirs(d)
    return d


def annotate(gray, det, cal, text_lines, max_width=1280):
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    H, W = gray.shape
    lw = max(2, W // 640)
    cx, cy = [int(round(v)) for v in cal.crosshair_px]
    cv2.line(img, (cx - W // 30, cy), (cx + W // 30, cy), (0, 255, 255), lw)
    cv2.line(img, (cx, cy - W // 30), (cx, cy + W // 30), (0, 255, 255), lw)
    if det.found or not math.isnan(det.x):
        color = (0, 220, 0) if det.found else (0, 0, 255)
        p = (int(round(det.x)), int(round(det.y)))
        r = det.extra.get("radius_px")
        if r:
            cv2.circle(img, p, int(round(r)), color, lw)
        cv2.drawMarker(img, p, color, cv2.MARKER_TILTED_CROSS, W // 40, lw)
    for i, t in enumerate(text_lines):
        cv2.putText(img, t, (20, 50 + 45 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 6)
        cv2.putText(img, t, (20, 50 + 45 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
    if W > max_width:
        img = cv2.resize(img, None, fx=max_width / float(W), fy=max_width / float(W), interpolation=cv2.INTER_AREA)
    return img


def _log(kind, image, gray, feature_name, det, cal, result, settings):
    if not settings.get("log", True):
        return
    d = log_dir()
    stamp = datetime.datetime.now().strftime("%H%M%S_%f")
    base = "%s_%s_%s" % (stamp, kind, feature_name.replace(" ", "_").replace("/", "-"))
    lines = ["%s %s: %s" % (kind, feature_name, "OK" if result.get("ok") else "FAIL"),
             "score %.2f  offset %.1f um" % (det.score, result.get("offset_um", float("nan"))),
             result.get("message") or det.message]
    ann_path = None
    if settings.get("save_images", False):
        ann_path = os.path.join(d, base + "_annotated.jpg")
        cv2.imwrite(ann_path, annotate(gray, det, cal, lines))
    raw_path = None
    if settings.get("keep_raw_images", False):
        raw_path = os.path.join(d, base + "_raw.png")
        if isinstance(image, str):
            shutil.copyfile(image, raw_path)
        else:
            cv2.imwrite(raw_path, gray)
    rec = dict(result)
    rec.update({"time": datetime.datetime.now().isoformat(), "kind": kind, "feature": feature_name,
                "detection": det.to_dict(), "annotated": ann_path, "raw": raw_path,
                "source_image": image if isinstance(image, str) else None})
    with open(os.path.join(d, "measurements.jsonl"), "a") as f:
        f.write(json.dumps(rec) + "\n")
    result["annotated"] = ann_path
    result["log"] = os.path.join(d, "measurements.jsonl")


# --------------------------------------------------------------------------- core

def _setup(feature_name, cal, features):
    features = features if features is not None else config.load_features()
    feat = config.get_feature(feature_name, features)
    cal = cal if cal is not None else config.load_calibration()
    if not cal.calibrated:
        raise RuntimeError("Camera is not calibrated: run the calibration procedure (see README) first.")
    return feat, cal


def _measure(kind, image, feature_name, stage_x, stage_y, cal, features):
    feat, cal = _setup(feature_name, cal, features)
    gray = to_gray(image)
    if list(gray.shape[::-1]) != list(cal.image_size):
        raise ValueError("image is %dx%d but calibration is for %dx%d" % (
            gray.shape[1], gray.shape[0], cal.image_size[0], cal.image_size[1]))
    det = detect(gray, feat)
    res = {"found": det.found, "score": det.score, "message": det.message,
           "stage_x": stage_x, "stage_y": stage_y}
    max_move = float(feat.get("max_move_mm", 6.0))
    if det.found and math.hypot(*cal.offset_mm(det.x, det.y)) > max_move:
        # anything in the field of view is closer than this; a larger move means a bad calibration
        det.found = False
        det.message = "refused: implied move %.2f mm > max_move_mm %.1f (check calibration)" % (
            math.hypot(*cal.offset_mm(det.x, det.y)), max_move)
        res.update({"found": False, "message": det.message})
    if det.found:
        dx, dy = cal.offset_mm(det.x, det.y)
        res.update({"fid_x": stage_x + dx, "fid_y": stage_y + dy, "move_dx": dx, "move_dy": dy,
                    "offset_um": 1000.0 * math.hypot(dx, dy)})
    else:
        res.update({"fid_x": float("nan"), "fid_y": float("nan"), "move_dx": 0.0, "move_dy": 0.0,
                    "offset_um": float("nan")})
    return feat, cal, gray, det, res


def locate(image, feature_name, stage_x, stage_y, cal=None, features=None):
    """Where is the fiducial in gantry XY? Image taken with the gantry at (stage_x, stage_y).

    Returns dict: found, fid_x, fid_y (mm), move_dx, move_dy (mm), offset_um, score, message.
    """
    feat, cal, gray, det, res = _measure("locate", image, feature_name, stage_x, stage_y, cal, features)
    res["ok"] = det.found
    _log("locate", image, gray, feature_name, det, cal, res, feat)
    return res


def confirm(image, feature_name, stage_x, stage_y, tol_um=None, cal=None, features=None):
    """Is the crosshair on the fiducial? Call after the gantry moved to locate()'s fid_x/fid_y.

    ok = found and offset <= tol_um (default: feature's confirm_tol_um, else 10 um).
    fid_x/fid_y is the refined position to record (gantry position + residual offset).
    """
    feat, cal, gray, det, res = _measure("confirm", image, feature_name, stage_x, stage_y, cal, features)
    tol = float(tol_um if tol_um is not None else feat.get("confirm_tol_um", 10.0))
    res["tol_um"] = tol
    res["ok"] = bool(det.found and res["offset_um"] <= tol)
    if det.found and not res["ok"]:
        res["message"] = "off by %.1f um (> %.1f um): move to fid_x/fid_y and confirm again" % (res["offset_um"], tol)
    _log("confirm", image, gray, feature_name, det, cal, res, feat)
    return res


def check_distance(x1, y1, x2, y2, expected_mm, tol_mm=0.05):
    """Sanity check between two measured fiducials (LabVIEW does the same for tray fiducials)."""
    d = math.hypot(x2 - x1, y2 - y1)
    return {"ok": abs(d - expected_mm) <= tol_mm, "distance_mm": d,
            "error_mm": d - expected_mm, "expected_mm": expected_mm, "tol_mm": tol_mm}


# --------------------------------------------------------------------------- python-driven loop

def align(gantry, camera, feature_name, start_xy, max_iter=4, search_offsets_mm=None,
          tol_um=None, cal=None, features=None):
    """Full loop for a Python-controlled gantry (or the simulator).

    gantry: object with move_xy(x, y) and position() -> (x, y)
    camera: object with grab() -> image array (or path)
    search_offsets_mm: relative moves tried in turn if the fiducial is not in view
        at start_xy (e.g. the pattern in Assembly Data/Controllers/Scan.txt).
    Returns the last confirm() result plus 'history' and 'iterations'.
    """
    history = []
    gantry.move_xy(*start_xy)
    x, y = gantry.position()
    r = locate(camera.grab(), feature_name, x, y, cal, features)
    history.append(r)
    for off in (search_offsets_mm or []):
        if r["found"]:
            break
        x, y = gantry.position()
        gantry.move_xy(x + off[0], y + off[1])
        x, y = gantry.position()
        r = locate(camera.grab(), feature_name, x, y, cal, features)
        history.append(r)
    if not r["found"]:
        r = dict(r, ok=False, history=history, iterations=0, message="fiducial not found: " + r["message"])
        return r
    for i in range(max_iter):
        gantry.move_xy(r["fid_x"], r["fid_y"])
        x, y = gantry.position()
        r = confirm(camera.grab(), feature_name, x, y, tol_um, cal, features)
        history.append(r)
        if r["ok"] or not r["found"]:
            break
    r = dict(r, history=history, iterations=i + 1)
    return r
