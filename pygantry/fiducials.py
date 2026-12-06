"""Camera + motion operations for fiducials, built on ../fiducial_vision.

Every move goes through pygantry.gantry.Gantry, so the safety checks apply. Nothing here
talks to a driver directly.

    detect(g, feature)                  image only, no motion
    center(g, feature)                  locate -> move -> confirm (<= max_iter), refuses big moves
    calibrate(g, feature, step_mm=0.1)  3x3 grid on one fiducial -> camera calibration
    focus_sweep(g, half_range_mm, n)    Z sweep around the current Z, moves to the sharpest
    record(g, label, path)              append the current position to a CSV
    exposure_series(g, feature)         images at several exposures/gains, no motion
"""
import csv
import datetime
import json
import math
import os
import sys

import numpy as np

from . import config as config_mod

_FV = config_mod.FIDUCIAL_VISION_DIR
if _FV not in sys.path:
    sys.path.insert(0, _FV)

from fiducial_vision import config as fv_config  # noqa: E402
from fiducial_vision import measure  # noqa: E402
from fiducial_vision.calibration import calibration_moves, fit_calibration  # noqa: E402

NL = chr(10)                                   # newline for confirmation texts
from fiducial_vision.detect import best_focus, detect as fv_detect, focus_score  # noqa: E402

RECORDS_CSV = os.path.join(config_mod.PYGANTRY_DIR, "out", "recorded_positions.csv")
# the camera setting that last found each feature, kept for the day: a GUI restart started over at
# the feature's own 15 ms while 5 ms was the one working (Gary_the_gantry 2026-11-25). The
# microscope's light is set by hand and can change between days: another day starts over.
GOOD_CAMERA_FILE = os.path.join(config_mod.PYGANTRY_DIR, "out", "good_camera.json")


def _good_cameras(g):
    """g.good_camera, loaded from the file the first time (real gantry only): each feature's last
    setting that found it, whatever the day (operator 2026-11-25: start there; the microscope's
    light is set by hand, so when it changed the detect's fallbacks find the new setting)."""
    if getattr(g, "good_camera", None) is None and not getattr(g, "_good_camera_loaded", False):
        g._good_camera_loaded = True
        if not getattr(g, "is_simulated", True):
            try:
                with open(GOOD_CAMERA_FILE) as f:
                    d = json.load(f)
                if d.get("features"):
                    g.good_camera = dict(d["features"])
            except (OSError, ValueError):
                pass
    return getattr(g, "good_camera", None)


def _save_good_cameras(g):
    if getattr(g, "is_simulated", True):
        return
    try:
        os.makedirs(os.path.dirname(GOOD_CAMERA_FILE), exist_ok=True)
        with open(GOOD_CAMERA_FILE, "w") as f:
            json.dump({"date": datetime.date.today().isoformat(), "features": g.good_camera}, f, indent=1)
    except OSError:
        pass


class FiducialError(RuntimeError):
    pass


def features():
    return sorted(fv_config.load_features())


def load_calibration():
    return fv_config.load_calibration()


def _fresh_frame(g, exposure_us, settle_s=0.3):
    """A frame taken with the camera settings just set (the first one may still have the old)."""
    import time
    if not getattr(g, "is_simulated", False):
        time.sleep(max(settle_s, 3e-6 * float(exposure_us or 0)))
    g.grab()
    return g.grab()


def detect(g, feature, fallbacks=True):
    """Detect `feature` in a fresh image. No motion. Returns (Detection, image).
    The first picture uses today's setting that found this feature (out/good_camera.json), unless
    one was chosen for this fiducial (g.camera_choice) or set by hand.
    fallbacks=False: only that one picture (the look-around's images: 2026-11-25 each image tried
    5 exposures, ~10 s per image, 24 images ~4 min).

    Not found with the feature's camera setting: the feature's fallback settings (machine.json
    camera.features.<feature>.fallback) are tried in turn, and the first that finds it is kept
    (g.camera_choice) for the Center and Record of this fiducial. The brightness of a fiducial
    depends on where it sits (hexaboards are lit from below, through the tray, operator
    2026-11-14). With camera settings set by hand (Set), only those are used."""
    cur = g.apply_camera_for(feature)
    p = g.positions()
    good = (_good_cameras(g) or {}).get(feature)
    chosen = g.camera_choice is not None and g.camera_choice[0] == feature
    if (good and not chosen and not getattr(g, "camera_manual", False) and g.camera is not None
            and (abs(float(good.get("exposure_us", 0)) - float((cur or {}).get("exposure_us", 0))) >= 1
                 or abs(float(good.get("gain", 0)) - float((cur or {}).get("gain", 0))) > 1e-6)):
        # first the setting that last found this feature today (the microscope's own light is
        # set by hand and changes between days, operator 2026-11-25). Every detect, not only a
        # look-around's: 2026-11-25 after a restart CH1 was found at the feature's 15 ms near the
        # picture's edge, then lost, overexposed, at the centre (today's 5 ms finds it there).
        g.set_camera(exposure_us=good.get("exposure_us"), gain=good.get("gain"))
        img = _fresh_frame(g, good.get("exposure_us"))
        cur = dict(good)
    else:
        img = g.grab()
    feat = fv_config.get_feature(feature)
    det = fv_detect(img, feat)
    used = dict(cur or {})
    if fallbacks and not det.found and not getattr(g, "camera_manual", False) and g.camera is not None:
        tried = [used]
        for st in ([dict(good)] if good else []) + [g.camera_for(feature)] + g.camera_fallbacks(feature):
            if any(abs(float(st.get("exposure_us", 0)) - float(t.get("exposure_us", 0))) < 1
                   and abs(float(st.get("gain", 0)) - float(t.get("gain", 0))) < 1e-6 for t in tried):
                continue
            tried.append(st)
            g.set_camera(exposure_us=st.get("exposure_us"), gain=st.get("gain"))
            img2 = _fresh_frame(g, st.get("exposure_us"))
            d2 = fv_detect(img2, feat)
            g.log.info("detect %s: retry with %.0f ms, gain %g: %s", feature, float(st.get("exposure_us", 0)) / 1000.0,
                       float(st.get("gain", 0)), "found" if d2.found else d2.message)
            if d2.found:
                det, img, used = d2, img2, dict(st)
                g.camera_choice = (feature, dict(st))
                break
        else:
            g.camera_choice = None                   # nothing found: back to the feature's own
            g.apply_camera_for(feature)
    det.extra["camera"] = used
    if det.found and good and used == dict(good):
        g.camera_choice = (feature, dict(good))   # Center and Record of this fiducial use it too
    if det.found and used:
        if _good_cameras(g) is None:
            g.good_camera = {}
        if g.good_camera.get(feature) != dict(used):
            g.good_camera[feature] = dict(used)  # this feature's setting that works today
            _save_good_cameras(g)
    where = " ".join("%s=%.4f" % (k.upper(), p[k]) for k in ("x", "y", "z") if k in p)
    if det.found:
        g.log.info("detect %s at %s: (%.2f, %.2f) px, r %.1f px, score %.3f",
                   feature, where, det.x, det.y, float(det.extra.get("radius_px", float("nan"))), det.score)
    else:
        g.log.info("detect %s at %s: not found (%s)", feature, where, det.message)
    return det, img


def center(g, feature, max_iter=3, max_move_mm=0.8, tol_um=None, cal=None):
    """Put the crosshair on the fiducial currently in view.

    Refuses (no motion) if the fiducial is not found or the first correction is larger than
    max_move_mm. Returns the last fiducial_vision confirm() result, with 'iterations'.
    """
    cal = cal or load_calibration()
    g.apply_camera_for(feature)
    p = g.positions()
    r = measure.locate(g.grab(), feature, p["x"], p["y"], cal=cal)
    if not r["found"]:
        raise FiducialError("not found: %s" % r["message"])
    for i in range(max_iter):
        step = math.hypot(r["fid_x"] - p["x"], r["fid_y"] - p["y"])
        if step > max_move_mm:
            raise FiducialError("correction %.3f mm > %.1f mm: refused (check calibration / view)"
                                % (step, max_move_mm))
        g.confirm("Center (move %d)" % (i + 1),
                  "fiducial %.1f um from the crosshair%s" % (1000 * step, NL)
                  + g.describe(g.plan_move({"x": r["fid_x"], "y": r["fid_y"]})))
        g.move(x=r["fid_x"], y=r["fid_y"])
        p = g.positions()
        r = measure.confirm(g.grab(), feature, p["x"], p["y"], tol_um=tol_um, cal=cal)
        if not r["found"]:
            # lost after the move: the light differs across the picture (2026-11-25: CH1 found
            # near the edge at 15 ms, overexposed at the centre), so the other exposures once
            det, _ = detect(g, feature)
            if det.found:
                g.log.info("center %s: lost after the move, found again with %s", feature, det.extra.get("camera"))
                r = measure.confirm(_fresh_frame(g, (det.extra.get("camera") or {}).get("exposure_us")),
                                    feature, p["x"], p["y"], tol_um=tol_um, cal=cal)
        if r["ok"] or not r["found"]:
            break
    r["iterations"] = i + 1
    return r


def calibrate(g, feature, step_mm=0.1, save=True, max_rms_um=5.0, keep_crosshair=True):
    """Camera calibration: view ONE fixed fiducial from a 3x3 grid of positions.

    Returns (Calibration, residuals_um). Saves fiducial_vision/config/calibration.json only if
    save and rms <= max_rms_um. Returns to the start position afterwards.
    """
    feat = fv_config.get_feature(feature)
    g.apply_camera_for(feature)
    start = g.positions()
    moves = calibration_moves(step_mm)
    grid = [{"x": start["x"] + dx, "y": start["y"] + dy} for dx, dy in moves]
    g.confirm("Calibrate", "3x3 grid, %.3f mm steps, then back to the start" % step_mm + NL
              + g.describe(grid + [{"x": start["x"], "y": start["y"]}], merge=False))
    stage, pix, size = [], [], None
    try:
        for dx, dy in moves:
            g.move(x=start["x"] + dx, y=start["y"] + dy)
            img = g.grab()
            d = fv_detect(img, feat)
            if not d.found:
                raise FiducialError("calibration point (%+.2f, %+.2f): not found: %s" % (dx, dy, d.message))
            p = g.positions()
            stage.append((p["x"], p["y"]))
            pix.append((d.x, d.y))
            size = [img.shape[1], img.shape[0]]
    finally:
        g.move(x=start["x"], y=start["y"])
    cross = None
    if keep_crosshair:
        try:
            old = load_calibration()
            if list(old.image_size) == list(size):
                cross = list(old.crosshair_px)
        except Exception:
            pass
    cal, resid, _ = fit_calibration(stage, pix, size, crosshair_px=cross,
                                    notes="pygantry calibrate(), feature %s, step %.3f mm" % (feature, step_mm))
    if save and cal.rms_um <= max_rms_um:
        fv_config.save_calibration(cal)
    return cal, resid


def ring_sharpness(img, n_angles=72):
    """Sharpness of a backlit hole's edge (hexaboard FDs, operator 2026-11-21: "look at the edge
    ring, it should become clear when it is focused"): 1000 / the median bright-to-dark width in
    pixels (80% -> 20% of the step from the bright core to its surroundings) along radial lines from
    the core's centre. 0 when there is no bright core. The whole-image sharpness fails on hexaboards:
    another surface (scratches) comes into focus 0.6 mm above the FD (live 2026-11-21: it rose toward
    Z 63.45 while the FD's focus was 64.35). Live FD1: 44 in focus, 5 at 0.6 mm off."""
    import cv2
    g = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = cv2.resize(g, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA).astype(np.float32)
    g = cv2.GaussianBlur(g, (0, 0), 1.0)
    hi = float(np.percentile(g, 99.5))
    lo = float(np.percentile(g, 30))
    if hi - lo < 40:
        return 0.0
    core = (g > lo + 0.8 * (hi - lo)).astype(np.uint8)
    n, lab, st, cen = cv2.connectedComponentsWithStats(core)
    if n < 2:
        return 0.0
    i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    area = st[i, cv2.CC_STAT_AREA]
    if area < 200:
        return 0.0
    cx, cy = cen[i]
    r0 = math.sqrt(area / math.pi)
    rs = np.arange(0.3 * r0, 2.2 * r0, 0.5, dtype=np.float32)
    widths = []
    for a in np.linspace(0, 2 * math.pi, n_angles, endpoint=False):
        xs = (cx + rs * math.cos(a)).astype(np.float32)
        ys = (cy + rs * math.sin(a)).astype(np.float32)
        ok = (xs >= 0) & (ys >= 0) & (xs < g.shape[1] - 1) & (ys < g.shape[0] - 1)
        if ok.mean() < 0.9:
            continue
        p = cv2.remap(g, xs.reshape(1, -1), ys.reshape(1, -1), cv2.INTER_LINEAR).ravel()
        pin = float(np.max(p[: max(3, len(p) // 5)]))
        pout = float(np.median(p[-len(p) // 4:]))
        if pin - pout < 30:
            continue
        q = (p - pout) / (pin - pout)
        k80, k20 = int(np.argmax(q < 0.8)), int(np.argmax(q < 0.2))
        if q[k80] >= 0.8 or q[k20] >= 0.2 or k20 <= k80:
            continue
        widths.append(float(rs[k20] - rs[k80]) * 2.0)      # full-resolution pixels
    if len(widths) < n_angles // 3:
        return 0.0
    return 1000.0 / max(1.0, float(np.median(widths)))


# per feature: the sharpness used to focus, the stepping plan of a part's first fiducial, and
# the careful sweep (+/- mm, images). A hexaboard can sit 0.6 mm from its record (live 2026-11-21,
# 63.75 recorded, 64.35 true), beyond the default +/- 0.3 mm.
FOCUS_BY_FEATURE = {
    # flat_check off: the ring's score is flat only within ~0.05 mm of focus (its edge is never
    # sharper than ~22 px: 44.4 / 42.6 / 43.5 at 0 / 0.02 / 0.05 mm), and 0 with no ring in view
    # "later": the other FDs need the coarse steps too: a hexaboard's FDs differ by up to 0.4 mm in Z
    # (warped boards; live 2026-11-21: 64.07-64.48 on one board), beyond the 0.2 mm the fine steps
    # reach, so they fell back to 24-25-image sweeps
    "Hexaboard FD": {"score": ring_sharpness, "first": [(0.10, 8), (0.05, 4)], "later": [(0.10, 8), (0.05, 4)],
                     "sweep": (0.9, 19), "flat_check": False},
}
FOCUS_DEFAULT = {"score": None, "first": [(0.10, 4), (0.05, 4)], "later": [(0.05, 4)], "sweep": (0.3, 13),
                 "flat_check": True}


def focus_setup(feature=None):
    s = dict(FOCUS_DEFAULT)
    s.update(FOCUS_BY_FEATURE.get(feature or "", {}))
    if s["score"] is None:
        s["score"] = focus_score
    return s


def focus_sweep(g, half_range_mm=0.3, n=13, speed=None, score_fn=None):
    """Sweep Z over current +/- half_range in n steps, measure sharpness, go to the best Z.

    Returns (best_z, list of (z, score)). If the peak is at the edge of the sweep, it stays
    there and the caller should widen the range.
    """
    z0 = g.positions()["z"]
    zs = list(np.linspace(z0 - half_range_mm, z0 + half_range_mm, n))
    from .gantry import format_waypoints
    here = g.positions()
    g.confirm("Focus", "Z sweep in %d steps of %.3f mm, then to the sharpest Z" % (n, zs[1] - zs[0]) + NL
              + format_waypoints([("now", here, ""),
                                  ("->", dict(here, z=float(zs[0])), "sweep start"),
                                  ("->", dict(here, z=float(zs[-1])), "sweep end")]))
    scores = []
    score_fn = score_fn or focus_score
    for z in zs:
        g.move(z=float(z), speed=speed)
        scores.append(score_fn(g.grab()))
    zb = float(best_focus(zs, scores))
    g.move(z=zb, speed=speed)
    return zb, list(zip(zs, scores))


CLIMB_MIN_CONTRAST = 0.15    # the sharpest of the stepped images at least 15% above the weakest (far off
                             #   it is flat). 0.30 (2026-11-16, from the simulator) was too strict for the
                             #   real camera: Gloria's run 2026-11-17 fell back to the careful sweep often
PEAK_MIN_DROP = 0.05         # ... unless it is a clear peak: the sharpest image between two others that are
                             #   each at least 5% less sharp (live 2026-11-21, silicon CH1 at 0.05 mm steps:
                             #   797 / 879 / 790, 10% spread, called flat; the careful sweep's 19 images
                             #   then ended 5 um from it)


def focus_climb(g, step_mm=0.05, max_steps=4, speed=None, confirm=True, score_fn=None, flat_check=True):
    """Focus by stepping until the image gets worse (operator 2026-11-16: fewer Z moves than a
    fixed sweep): an image here, one step each way, then on in the better direction while the
    images get sharper, at most max_steps. The sharpest Z is fitted through the best image and
    its neighbours, and the head goes there.

    Returns (best_z, [(z, score)], not_settled): not_settled = still improving after max_steps,
    or the images hardly differ (far from focus everything is equally blurred, so the steps
    cannot tell which way is better): the caller sweeps wider."""
    from .gantry import format_waypoints
    here = g.positions()
    z0 = here["z"]
    if confirm:
        g.confirm("Focus", "Z steps of %.3f mm from here, while the image gets sharper (at most %d each way), "
                  "then to the sharpest Z" % (step_mm, max_steps) + NL
                  + format_waypoints([("now", here, ""),
                                      ("->", dict(here, z=z0 - max_steps * step_mm), "furthest one way"),
                                      ("->", dict(here, z=z0 + max_steps * step_mm), "furthest the other")]))
    pts = {}
    score_fn = score_fn or focus_score

    def at(z):
        z = round(float(z), 6)
        if z not in pts:
            g.move(z=z, speed=speed)
            pts[z] = score_fn(g.grab())
        return pts[z]
    s0 = at(z0)
    direction = 0
    if at(z0 + step_mm) > s0:
        direction = 1
    elif at(z0 - step_mm) > s0:
        direction = -1
    k, limit = 1, False
    while direction:
        nxt = z0 + direction * (k + 1) * step_mm
        if k >= max_steps:
            limit = True
            break
        prev = at(z0 + direction * k * step_mm)
        if at(nxt) <= prev:
            break
        k += 1
    zs = sorted(pts)
    sc = [pts[z] for z in zs]
    i = sc.index(max(sc))
    peak = (0 < i < len(sc) - 1 and sc[i] > 0 and sc[i - 1] <= (1 - PEAK_MIN_DROP) * sc[i]
            and sc[i + 1] <= (1 - PEAK_MIN_DROP) * sc[i])
    if max(sc) <= 0 or (flat_check and (max(sc) - min(sc)) / max(sc) < CLIMB_MIN_CONTRAST and not peak):
        limit = True                     # flat: no peak to climb (simulator 0.6 mm off: 5.35 vs 5.19)
    zb = float(best_focus(zs, sc))
    g.move(z=zb, speed=speed)
    return zb, [(z, pts[z]) for z in zs], limit


def focus_auto(g, first=True, say=None, what="focus", feature=None):
    """The focus every routine uses: step until worse (focus_climb), 0.1 then 0.05 mm for the
    first fiducial of a part, 0.05 mm for the others (their Z is predicted). When that does not
    settle, back to the starting Z, the predicted one, and the careful sweep around it (+/- 0.3 mm,
    13 images). Gloria's run 2026-11-17: the careful sweep had started where the stepping had
    wandered to, and ended 0.1-0.13 mm from where the detector works.
    Every image's Z and sharpness goes to the log, to tune this on the real camera.
    feature: its own sharpness and ranges (FOCUS_BY_FEATURE; hexaboards: the FD ring's edge).
    Returns (best_z, images, "steps" or "sweep")."""
    say = say or (lambda t: None)
    z0 = g.positions()["z"]
    setup = focus_setup(feature)
    plan = setup["first"] if first else setup["later"]
    images, seen = 0, []
    for k, (step, most) in enumerate(plan):
        zb, pts, limit = focus_climb(g, step_mm=step, max_steps=most, confirm=(k == 0), score_fn=setup["score"],
                                     flat_check=setup["flat_check"])
        images += len(pts)
        seen += pts
        g.log.info("%s: %.2f mm steps from Z %.4f: %s%s", what, step, z0,
                   ", ".join("%.4f:%.1f" % p for p in pts), " (not settled)" if limit else "")
        if limit:
            say("%s: not settled after %d images: careful sweep around Z %.4f" % (what, images, z0))
            zb, sc, empty = careful_sweep(g, z0, say=say, what=what, feature=feature)
            return zb, images + len(sc), "nothing" if empty else "sweep"
    v = _focus_fit(seen, 1.5 * plan[0][0])
    if v is not None and abs(v - zb) > 0.002:
        g.log.info("%s: all %d images near the sharpest: Z %.4f (the last steps gave %.4f)", what, len(seen), v, zb)
        g.move(z=v)
        zb = v
    return zb, images, "steps"


def _focus_fit(images, window_mm):
    """The sharpest Z from every image within window_mm of the sharpest one, all stages together:
    a least-squares parabola (Gary_the_gantry 2026-11-25, a flat hexaboard FD1: the 0.05 mm
    steps read 23.8 / 23.8 / 23.3, the tie went to the lowest Z, at the edge, and the focus
    stayed 0.05 mm below the peak the 0.1 mm steps showed). None: no peak inside those images."""
    if len(images) < 3:
        return None
    zb, _ = max(images, key=lambda p: p[1])
    near = [(float(z), float(s)) for z, s in images if abs(z - zb) <= window_mm + 1e-9]
    if len({round(z, 4) for z, _ in near}) < 3:
        return None
    z = np.array([p[0] for p in near])
    s = np.array([p[1] for p in near])
    zm = float(z.mean())
    a, b, _ = np.polyfit(z - zm, s, 2)
    if a >= 0:
        return None
    v = zm - b / (2 * a)
    return float(v) if z.min() <= v <= z.max() else None


SWEEP_CLIMB_STEPS = 3        # the sweep's last images rising, each sharper than the one before ...
SWEEP_CLIMB_ABOVE = 1.15     # ... and the end image 15% sharper than the sweep's median: the focus is just past
                             #   the end, so the sweep goes on (live 2026-12-06, hexaboard FD5 predicted 1.1 mm
                             #   high: 0, ..., 0, 20.4, 24.4, 27.8, 37.0 at the end, 63.06; the focus was 63.30)


def _climbing_at_end(sc):
    """+1 / -1: the sweep's images get sharper towards its high-Z / low-Z end, the end being the
    sharpest (a real climb, not noise: SWEEP_CLIMB_STEPS rising, the end SWEEP_CLIMB_ABOVE x the
    median); 0 otherwise."""
    s = [float(v) for _, v in sc]
    k = SWEEP_CLIMB_STEPS
    if len(s) < k + 2:
        return 0
    med = float(np.median(s))
    for d, tail in ((1, s[-(k + 1):]), (-1, s[k::-1])):
        end = tail[-1]
        if (end > 0 and end >= max(s) and all(b > a for a, b in zip(tail, tail[1:]))
                and end >= SWEEP_CLIMB_ABOVE * med):
            return d
    return 0


def careful_sweep(g, z0, say=None, what="focus", feature=None):
    """The careful sweep around z0 (+/- 0.3 mm, 13 images; per feature, FOCUS_BY_FEATURE: hexaboards
    +/- 0.9 mm, 19 images, on the FD ring's edge). When its sharpest image is at either
    end, nothing in view gives a focus (Gloria's run 2026-11-17: off the sensor, the sweep chose
    its end, 0.3 mm too high, and the look-around then ran there): back to z0, the predicted Z.
    Unless the images clearly get sharper towards that end (_climbing_at_end): then the sweep goes
    on that way, one step at a time while the images get sharper, at most as far again (live
    2026-12-06: a hexaboard FD 1.1 mm from its predicted Z, the sweep stopping 0.24 mm short).
    Returns (z, [(z, score)], nothing_in_view)."""
    say = say or (lambda t: None)
    g.move(z=z0)
    setup = focus_setup(feature)
    half, n = setup["sweep"]
    zb, sc = focus_sweep(g, half_range_mm=half, n=n, score_fn=setup["score"])
    d = _climbing_at_end(sc)
    if d:
        sc = _sweep_on(g, sc, d, half, n, setup["score"], what)
        zb = float(best_focus([z for z, _ in sc], [v for _, v in sc]))
        g.move(z=zb)
    best = max(range(len(sc)), key=lambda i: sc[i][1]) if sc else None
    empty = best in (0, len(sc) - 1)
    g.log.info("%s: careful sweep around Z %.4f: %s -> Z %.4f%s", what, z0,
               ", ".join("%.4f:%.1f" % p for p in sc), zb, " (sharpest at an end: nothing in view, back to Z %.4f)"
               % z0 if empty else "")
    if empty:
        say("%s: nothing to focus on here (sharpest at the end of the sweep): back to Z %.4f" % (what, z0))
        g.move(z=z0)
        return z0, sc, True
    return zb, sc, False


def _sweep_on(g, sc, d, half, n, score_fn, what):
    """The careful sweep's images go on past its end in direction d (+1: higher Z), its own step,
    while each image is sharper than the last, at most `half` further. Returns all images,
    sorted by Z."""
    from .gantry import format_waypoints
    pts = sorted((float(z), float(v)) for z, v in sc)
    step = (pts[-1][0] - pts[0][0]) / max(1, n - 1)
    most = max(1, int(round(half / step)))
    z_end, last = (pts[-1] if d > 0 else pts[0])
    here = g.positions()
    g.confirm("Focus", "the images get sharper towards the sweep's end: on that way in steps of %.3f mm while they "
              "get sharper (at most %d)" % (step, most) + NL
              + format_waypoints([("now", here, ""), ("->", dict(here, z=z_end + d * most * step), "furthest")]))
    added = []
    for k in range(1, most + 1):
        z = z_end + d * k * step
        g.move(z=z)
        v = float(score_fn(g.grab()))
        added.append((z, v))
        if v <= last:
            break
        last = v
    g.log.info("%s: the sweep went on past Z %.4f: %s", what, z_end, ", ".join("%.4f:%.1f" % p for p in added))
    return sorted(pts + added)


def record(g, label, path=RECORDS_CSV, feature=""):
    """Append the current gantry position to a CSV (time, label, feature, x, y, z, u)."""
    p = g.positions()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "label", "feature", "x", "y", "z", "u"])
        w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), label, feature]
                   + ["%.5f" % p.get(k, float("nan")) for k in ("x", "y", "z", "u")])
    return p


# (exposure ms, gain): from short to long, then the same at gain 2 (2026-11-14: hexaboard holes
# over-exposed at 50 ms / gain 2 are not found; this shows which settings give a clean edge)
SERIES = ((5, 1.0), (10, 1.0), (20, 1.0), (35, 1.0), (50, 1.0), (10, 2.0), (20, 2.0), (50, 2.0))
SERIES_DIR = os.path.join(config_mod.PYGANTRY_DIR, "out", "images")


def exposure_series(g, feature, settings=SERIES, out_dir=None, say=None, settle_s=0.3):
    """At the current position (no motion): for each (exposure ms, gain) set the camera, wait
    for a frame taken with it, save the image and run the detector on it. The camera settings
    of before are restored at the end (also on an error). Returns (folder, [rows])."""
    import time
    import cv2
    say = say or (lambda t: None)
    if g.camera is None:
        raise FiducialError("no camera")
    folder = os.path.join(out_dir or SERIES_DIR, "series_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(folder, exist_ok=True)
    before = g.camera_settings()
    p = g.positions()
    where = " ".join("%s=%.4f" % (k.upper(), p[k]) for k in ("x", "y", "z") if k in p)
    feat = fv_config.get_feature(feature)
    rows = []
    try:
        for exp_ms, gain in settings:
            g.set_camera(exposure_us=1000.0 * exp_ms, gain=gain)
            if not getattr(g, "is_simulated", False):
                time.sleep(max(settle_s, 3 * exp_ms / 1000.0))
            g.grab()                                 # a frame that may still have the old settings
            img = g.grab()
            name = "exp%03dms_gain%.0f.png" % (exp_ms, gain)
            cv2.imwrite(os.path.join(folder, name), img)
            det = fv_detect(img, feat)
            gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            sat = 100.0 * float((gray >= 250).mean())
            row = {"file": name, "exposure_ms": exp_ms, "gain": gain, "found": det.found, "x_px": det.x,
                   "y_px": det.y, "radius_px": det.extra.get("radius_px"), "fit_rms_px": det.extra.get("fit_rms_px"),
                   "saturated_pct": sat, "message": det.message}
            rows.append(row)
            say("series %4g ms gain %g: %s (saturated %.1f%%)" % (
                exp_ms, gain, ("found x %.1f y %.1f r %.0f rms %.1f" % (det.x, det.y, row["radius_px"],
                                                                          row["fit_rms_px"]))
                if det.found else det.message, sat))
    finally:
        if before:
            g.set_camera(exposure_us=before.get("exposure_us"), gain=before.get("gain"))
    with open(os.path.join(folder, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]) if rows else ["file"])
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(folder, "info.txt"), "w") as f:
        f.write("feature %s%sposition %s%scamera before %s%s" % (feature, NL, where, NL, before, NL))
    g.log.info("exposure series %s at %s: %s", feature, where, folder)
    return folder, rows
