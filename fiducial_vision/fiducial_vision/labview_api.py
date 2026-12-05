"""Flat functions for LabVIEW's Python Node.

The Python Node passes numbers, strings and 1D arrays reliably, so every function
takes plain arguments and returns a 1D array of doubles in a fixed order.
Element 0 is always a status code:

     1  success / confirmed
     0  ran fine, but not found / not confirmed
    -1  error (bad config, missing file, not calibrated, ...)

Call lv_message() right after any call for a human-readable explanation and
lv_last_json() for everything (including the path of the annotated image).

In LabVIEW: Open Python Session -> Python Node (module path = this file,
function name = e.g. "lv_locate") -> Close Python Session. Add the package's
parent folder to sys.path once with lv_init(<path to the fiducial_vision folder>)
if this file is not called in place.
"""
import json
import os
import sys
import traceback

_HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.dirname(_HERE) not in sys.path:
    sys.path.insert(0, os.path.dirname(_HERE))

from fiducial_vision import config, measure  # noqa: E402
from fiducial_vision.calibration import fit_calibration  # noqa: E402
from fiducial_vision.detect import detect, focus_score, best_focus  # noqa: E402

NAN = float("nan")
_last = {"message": "", "result": {}}


def _ret(status, values, result, message=None):
    _last["result"] = result
    _last["message"] = message if message is not None else result.get("message", "")
    out = [float(status)]
    for v in values:
        try:
            out.append(float(v))
        except (TypeError, ValueError):
            out.append(NAN)
    return out


def _err(n_values, exc):
    msg = "%s: %s" % (type(exc).__name__, exc)
    return _ret(-1, [NAN] * n_values, {"error": msg, "traceback": traceback.format_exc()}, msg)


def lv_init(package_parent_dir=""):
    """Optional: add the folder that contains the fiducial_vision package to sys.path."""
    if package_parent_dir and package_parent_dir not in sys.path:
        sys.path.insert(0, package_parent_dir)
    return 1.0


def lv_message():
    return str(_last["message"])


def lv_last_json():
    return json.dumps(_last["result"], default=str)


def lv_detect(image_path, feature):
    """Pixel position only; needs no calibration. -> [status, x_px, y_px, score, width_px, height_px]

    For testing the LabVIEW wiring and for checking the crosshair: center a fiducial
    with the joystick, save the image, and x_px/y_px should equal crosshair_px.
    """
    try:
        d = detect(image_path, config.get_feature(feature))
        w, h = d.extra.get("image_size", [NAN, NAN])
        return _ret(1 if d.found else 0, [d.x, d.y, d.score, w, h], d.to_dict(), d.message)
    except Exception as e:
        return _err(5, e)


def lv_locate(image_path, feature, stage_x, stage_y):
    """-> [status, fid_x, fid_y, move_dx, move_dy, offset_um, score]"""
    try:
        r = measure.locate(image_path, feature, float(stage_x), float(stage_y))
        return _ret(1 if r["found"] else 0,
                    [r["fid_x"], r["fid_y"], r["move_dx"], r["move_dy"], r["offset_um"], r["score"]], r)
    except Exception as e:  # report to LabVIEW instead of raising a cryptic Python Node error
        return _err(6, e)


def lv_confirm(image_path, feature, stage_x, stage_y, tol_um=0.0):
    """-> [status, fid_x, fid_y, move_dx, move_dy, offset_um, score]

    status 1 = confirmed: record fid_x/fid_y. status 0 with a finite fid_x:
    move to fid_x/fid_y and call lv_confirm again (2-3 rounds max).
    tol_um <= 0 uses the feature's confirm_tol_um from features.json.
    """
    try:
        tol = float(tol_um) if tol_um and float(tol_um) > 0 else None
        r = measure.confirm(image_path, feature, float(stage_x), float(stage_y), tol)
        return _ret(1 if r["ok"] else 0,
                    [r["fid_x"], r["fid_y"], r["move_dx"], r["move_dy"], r["offset_um"], r["score"]], r)
    except Exception as e:
        return _err(6, e)


def lv_check_distance(x1, y1, x2, y2, expected_mm, tol_mm):
    """-> [status, distance_mm, error_mm]"""
    try:
        r = measure.check_distance(float(x1), float(y1), float(x2), float(y2), float(expected_mm), float(tol_mm))
        msg = "distance %.4f mm, expected %.4f +/- %.4f" % (r["distance_mm"], expected_mm, tol_mm)
        return _ret(1 if r["ok"] else 0, [r["distance_mm"], r["error_mm"]], r, msg)
    except Exception as e:
        return _err(2, e)


def lv_focus_score(image_path):
    """-> [status, sharpness]  (compare across a Z sweep; larger is sharper)"""
    try:
        s = focus_score(image_path)
        return _ret(1, [s], {"focus_score": s}, "ok")
    except Exception as e:
        return _err(1, e)


def lv_best_focus(z_values, scores):
    """-> [status, best_z]. status 0 if the peak is at the edge of the sweep (widen it)."""
    try:
        z = best_focus(list(z_values), list(scores))
        at_edge = z in (min(z_values), max(z_values))
        msg = "peak at edge of sweep; widen the Z range" if at_edge else "ok"
        return _ret(0 if at_edge else 1, [z], {"best_z": z}, msg)
    except Exception as e:
        return _err(1, e)


# ---- calibration, stateless: points are appended to a file between calls

def _cal_points_path():
    return os.path.join(config.config_dir(), "calibration_points.json")


def lv_calibration_reset():
    """Start a new calibration: forget collected points. -> [status]"""
    try:
        p = _cal_points_path()
        if os.path.exists(p):
            os.remove(p)
        return _ret(1, [], {}, "calibration points cleared")
    except Exception as e:
        return _err(0, e)


def lv_calibration_add(image_path, feature, stage_x, stage_y):
    """Add one view of a FIXED fiducial. -> [status, x_px, y_px, score, n_points]"""
    try:
        feat = config.get_feature(feature)
        d = detect(image_path, feat)
        if not d.found:
            return _ret(0, [d.x, d.y, d.score, NAN], d.to_dict(), "not found: " + d.message)
        p = _cal_points_path()
        pts = json.load(open(p)) if os.path.exists(p) else []
        pts.append({"stage": [float(stage_x), float(stage_y)], "pixel": [d.x, d.y],
                    "image_size": d.extra["image_size"], "image": image_path, "feature": feature})
        with open(p, "w") as f:
            json.dump(pts, f, indent=1)
        return _ret(1, [d.x, d.y, d.score, len(pts)], d.to_dict(), "point %d added" % len(pts))
    except Exception as e:
        return _err(4, e)


def _current_crosshair(image_size):
    """Keep the crosshair from the existing calibration.json when the image size matches."""
    try:
        old = config.load_calibration()
        if list(old.image_size) == list(image_size):
            return list(old.crosshair_px)
    except Exception:
        pass
    return None


def lv_calibration_finish(save=1, max_rms_um=5.0):
    """Fit and (if save and fit rms <= max_rms_um) write calibration.json.

    -> [status, um_per_px, rotation_deg, mirrored, rms_um, n_points]
    """
    try:
        pts = json.load(open(_cal_points_path()))
        cal, resid, fid = fit_calibration([p["stage"] for p in pts], [p["pixel"] for p in pts],
                                          pts[0]["image_size"], crosshair_px=_current_crosshair(pts[0]["image_size"]),
                                          notes="from LabVIEW, feature %s" % pts[0]["feature"])
        good = cal.rms_um <= float(max_rms_um)
        if good and save:
            config.save_calibration(cal)
        msg = cal.summary() + ("" if good else "  -> NOT saved: rms above %.1f um" % max_rms_um)
        return _ret(1 if good else 0, [cal.um_per_px, cal.rotation_deg, int(cal.mirrored), cal.rms_um, cal.n_points],
                    dict(cal.to_dict(), residuals_um=list(resid), fiducial_xy=fid), msg)
    except Exception as e:
        return _err(5, e)


if __name__ == "__main__":  # quick manual check:  python labview_api.py image.png "Hexaboard FD" 0 0
    print(lv_locate(sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4])), lv_message())
