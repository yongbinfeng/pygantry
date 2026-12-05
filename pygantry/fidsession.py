"""One fiducial measurement session, shared by the assembly tray and the component tray.

For each fiducial, as the operator does it in LabVIEW:

    go_to  -> travel to the last recorded position (Z up, XY, Z down; shown and confirmed)
    align  -> Focus, Detect, Center (each motion shown and confirmed)
    record -> a fresh Detect must show the fiducial on the crosshair; the position is kept

Subclasses (tray.TraySession, components.ComponentSession) define the fiducial names, where
the last positions come from, and compute(). The parts are reseated for every assembly, so
each fiducial is found again in the image; the last record is only where to start looking.
"""
import math
import time

from . import fiducials


def view_half_mm(cal, n_st):
    """How far (mm) from the crosshair along n the nearer side of the image is, either way (the
    look-around's step; it was edgefind's, removed 2026-12-03)."""
    import numpy as np
    A = np.asarray(cal.A, float)
    w, h = cal.image_size
    c = np.asarray(cal.crosshair_px, float)
    d = np.linalg.solve(A, np.asarray(n_st, float))          # px per mm along n
    out = []
    for sgn in (1.0, -1.0):
        ts = []
        for k, lim in ((0, w - 1), (1, h - 1)):
            if abs(d[k]) > 1e-12:
                ts.append(((lim if sgn * d[k] > 0 else 0.0) - c[k]) / (sgn * d[k]))
        out.append(min(ts))
    return float(min(out))


class StepError(RuntimeError):
    """A measuring step stopped. Nothing more was moved after the reason given."""


class FiducialSession:
    NAMES = ()
    Error = StepError
    WARN_MM = 10.0          # Go to warns when the target is this far from the last record, in X or Y
    LOCAL_MM = 0.0          # Go to: no Z travel for a target this close (Gantry.travel_steps); per kind

    def __init__(self, label, last, feature, cal=None, record_tol_um=10.0, say=None):
        self.label = label                    # e.g. "tray 3", "component tray 1 pos 1 sensor"
        self.last = dict(last)                # name -> [x, y, z], where to start looking
        self.feature = feature
        self.cal = cal
        self.record_tol_um = record_tol_um
        self.say = say or (lambda s: None)
        self.measured = {}                    # name -> [x, y, z], recorded this session
        self.manual = set()                   # names recorded by eye (no detection check)
        self.recorded_at = {}                 # name -> "HH:MM:SS" of its record
        self.warned = set()                   # names recorded where another fiducial was expected
        self.scores = {}                      # name -> detection score at its record (look-around reference)
        self.result = None
        self.guess = {}                       # name -> [x, y, z] from the webcam, else {}
        self.guess_from = "edge search"       # what self.guess came from
        self.own_guess = set()                # names whose guess was found on its own (a tray mark's webcam
                                              # picture): not shifted by another's measurement
        self.interrupt = None                 # callable -> True: stop a look-around now (the operator took control)

    def _cal(self):
        return self.cal or fiducials.load_calibration()

    def _title(self):
        return self.label[:1].upper() + self.label[1:]

    # -- 0. where to look: the last record (or where the edge search put the part), updated from
    #       the fiducials recorded so far
    def base(self):
        """(positions by name, what they are): the edge search's or the webcam's positions when one
        found the part (webcam), else the last record."""
        if self.guess and all(n in self.guess for n in self.last):
            return self.guess, self.guess_from
        return self.last, "last record"

    def new_placement(self):
        """A new measurement of all fiducials (the part may have been reseated): the last measured
        positions become the start positions, nothing is kept, the edge search result is dropped."""
        self.last.update({n: list(p) for n, p in self.measured.items() if n in self.last})
        self.measured.clear()
        self.recorded_at.clear()
        self.manual.clear()
        self.warned.clear()
        self.scores.clear()
        self.result = None
        self.guess = {}
        self.guess_from = "edge search"
        self.own_guess = set()

    def predicted(self, name):
        """(x, y, z, how) for `name`. Like LabVIEW's prediction update after CH1:
        no fiducial recorded yet -> the last record; one -> the last record shifted by how far
        that one moved; two or more -> a best-fit rotation + shift (last records -> measured)
        applied to the last record. Z moves by the mean Z change of the recorded ones."""
        if name in self.measured:
            x, y, z = self.measured[name]
            return x, y, z, "recorded"
        base, what = self.base()
        x0, y0, z0 = base[name]
        done = [n for n in self.NAMES if n in self.measured and n in base]
        if not done:
            return x0, y0, z0, what
        dz = sum(self.measured[n][2] - base[n][2] for n in done) / len(done)
        if what != "last record" and name in getattr(self, "own_guess", ()):
            # found on its own (a tray mark in its own webcam picture): another mark's error says nothing
            # about it (2026-12-03: tray 2 BF 41 um from the webcam, 271 um after TF's shift)
            return x0, y0, z0 + dz, "%s (its own)" % what
        if len(done) == 1:
            n = done[0]
            dx, dy = self.measured[n][0] - base[n][0], self.measured[n][1] - base[n][1]
            return x0 + dx, y0 + dy, z0 + dz, "%s shifted like %s" % (what, n)
        # 2D rigid fit (Kabsch): measured = R * base + t
        P = [(base[n][0], base[n][1]) for n in done]
        Q = [(self.measured[n][0], self.measured[n][1]) for n in done]
        pcx, pcy = sum(p[0] for p in P) / len(P), sum(p[1] for p in P) / len(P)
        qcx, qcy = sum(q[0] for q in Q) / len(Q), sum(q[1] for q in Q) / len(Q)
        sxx = sum((p[0] - pcx) * (q[0] - qcx) + (p[1] - pcy) * (q[1] - qcy) for p, q in zip(P, Q))
        sxy = sum((p[0] - pcx) * (q[1] - qcy) - (p[1] - pcy) * (q[0] - qcx) for p, q in zip(P, Q))
        th = math.atan2(sxy, sxx)
        c, s = math.cos(th), math.sin(th)
        x = qcx + c * (x0 - pcx) - s * (y0 - pcy)
        y = qcy + s * (x0 - pcx) + c * (y0 - pcy)
        return x, y, z0 + dz, "fitted to %s (turned %.3f deg)" % (", ".join(done), math.degrees(th))

    # -- 1. go to the predicted position (Z up, XY, Z down; confirmed)
    def go_to(self, g, name, strict=False):
        """strict (Measure all): a target past WARN_MM from where the part was just located (webcam,
        edge search) is refused, not moved to: a recorded fiducial is wrong. From the last record
        (the part may have been moved far) it only warns, as the Go to button."""
        x, y, z, how = self.predicted(name)
        base, what = self.base()
        x0, y0, _ = base[name]
        far = abs(x - x0) > self.WARN_MM or abs(y - y0) > self.WARN_MM
        if strict and far and what != "last record":
            # 2026-12-03: a wrong FD2 record fitted FD4 62 mm / 71 mm off its webcam guess, and it went there
            raise self.Error("%s %s: not moving: %s puts it %+.1f mm in X, %+.1f mm in Y from its %s (limit %.0f "
                             "mm each). A recorded fiducial is wrong: Clear it and measure again."
                             % (self.label, name, how, x - x0, y - y0, what, self.WARN_MM))
        steps = g.travel_steps(x, y, z, local_mm=self.LOCAL_MM)
        moved = math.hypot(x - x0, y - y0)
        note = how if how == what else "%s, %.0f um from the %s" % (how, 1000 * moved, what)
        if far:
            note += (chr(10) + "!! WARNING: %+.1f mm in X, %+.1f mm in Y from %s's %s (limit %.0f mm "
                     "each) - is a recorded fiducial wrong?" % (x - x0, y - y0, name, what, self.WARN_MM))
        g.confirm("%s: go to %s" % (self._title(), name),
                  "%s: %s%s%s" % (name, note, chr(10), g.describe(steps)))
        self.say("%s: going to %s (%s)" % (self.label, name, note))
        g.travel_to(x, y, z, steps=steps)

    # -- focus: step until worse; the careful sweep only when that does not settle (operator 2026-11-16)
    FOCUS_FIRST = (0.3, 13)       # +/- mm, images: the careful sweep (around the predicted Z)

    def focus(self, g, name):
        """Z to the sharpest image (fiducials.focus_auto): stepping until it gets worse, 0.1 then
        0.05 mm for the first fiducial of the part, 0.05 mm for the others from their predicted Z
        (typically 3 images); when that does not settle, the careful sweep around the predicted Z."""
        # the first fiducial of a part gets the coarse steps too, unless the webcam located the part:
        # then its Z is the last part's at this position (operator 2026-11-21: compare with before)
        first = not any(n in self.measured for n in self.NAMES) and self.base()[1] != "webcam"
        self._focus_z0 = g.positions()["z"]
        zb, images, how = fiducials.focus_auto(g, first=first, say=self.say, what="%s %s focus" % (self.label, name),
                                               feature=self.feature)
        self._focus_how = how
        self.say("%s %s: focus in %d images (%s%s)" % (
            self.label, name, images, {"steps": "stepping", "sweep": "careful sweep"}.get(
                how, "nothing in view: the predicted Z kept"), ", first fiducial" if first else ""))
        return zb

    def _careful_focus(self, g, name):
        """The careful sweep around the Z focusing started from (the predicted one)."""
        z0 = getattr(self, "_focus_z0", g.positions()["z"])
        zb, sc, empty = fiducials.careful_sweep(g, z0, say=self.say, what="%s %s" % (self.label, name),
                                                feature=self.feature)
        self._focus_how = "nothing" if empty else "sweep"
        return zb

    # -- not in view where predicted: a few images around (Gloria's run 2026-11-17: the tray's BF
    #    0.52 mm off after the tray was reseated turned, the sensor's CH1 0.75 mm off)
    SEARCH_OVERLAP = 0.8          # the images overlap: steps of 0.8 x the view
    SEARCH_RINGS = 1              # 1 ring = the 8 images around (about +/- 1.5 x 1.1 mm)
    # a part's first fiducial where the webcam put it: 2 rings (24 images, about +/- 2.4 x 1.8 mm).
    # The C922 lands within ~1 mm (tray fiducials 2026-11-24: TF 0.1-0.6 mm, BF ~1 mm, repeatable to
    # < 0.1 mm); the operator: ~1 mm is good enough if the microscope looks around that region
    SEARCH_RINGS_WEBCAM = 2
    LOOK_MIN_SCORE = 0.80         # a match found by looking around scores at least this ...
    LOOK_SCORE_FRAC = 0.90        # ... and 90% of the best this part's own fiducials scored

    LOOK_WEAK_SCORE = 0.50        # below the need but this good: moved onto and looked at again
    LOOK_WEAK_TRIES = 2           # this many weak spots (the best first, at least 0.3 mm apart)

    def _try_weak(self, g, name, weak, need, p0, reach):
        """The look-around found only weak matches: move onto each (best first) and detect again
        (all camera settings). (det, image no., x, y) or None."""
        tried = []
        for sc, fx, fy, k in sorted(weak, reverse=True):
            if len(tried) >= self.LOOK_WEAK_TRIES:
                break
            if any(math.hypot(fx - a, fy - b) < 0.3 for a, b in tried):
                continue
            if abs(fx - p0["x"]) > reach[0] or abs(fy - p0["y"]) > reach[1]:   # outside the looked-at area
                continue
            tried.append((fx, fy))
            self.say("%s %s: image %d saw part of a match (score %.3f): a second look there" % (self.label, name, k, sc))
            g.move(x=fx, y=fy)
            det, _ = fiducials.detect(g, self.feature)
            g.log.info("%s %s: second look at X %.4f Y %.4f: %s", self.label, name, fx, fy,
                       "score %.3f (needed %.3f)" % (det.score, need) if det.found else "nothing")
            if det.found and det.score >= need:
                return det, k, fx, fy
        return None

    WEAK_FIRST = 0.40             # the first picture's match below min_score but this good: moved onto
    WEAK_FIRST_MM = 0.8           # ... when this close (half the view's width)

    def _weak_first(self, g, name, det):
        """The first picture's best match was below min_score (2026-12-03, hexaboard FD1: 0.49, the disc
        ~0.3 mm off the centre, the 0.43 mm disc near the picture's edge; centred it scored well, and
        the look-around's images, 0.9 x 0.7 mm apart, never showed it whole): move onto it and detect
        again. Returns the new detection, or `det` (and back where it was) when that does not find it."""
        if det.found or "below min_score" not in (det.message or "") or not det.score or det.score < self.WEAK_FIRST:
            return det
        try:
            dx, dy = self._cal().offset_mm(det.x, det.y)
        except Exception:                             # noqa: BLE001 - only a hint
            return det
        if math.hypot(dx, dy) > self.WEAK_FIRST_MM:
            return det
        p = g.positions()
        self.say("%s %s: a weak match (score %.2f) %.0f um off the centre: a second look on it" % (
            self.label, name, det.score, 1000 * math.hypot(dx, dy)))
        g.move(x=p["x"] + dx, y=p["y"] + dy)
        d2, _ = fiducials.detect(g, self.feature)
        g.log.info("%s %s: second look on the first picture's weak match (%.3f): %s", self.label, name, det.score,
                   "score %.3f" % d2.score if d2.found else d2.message)
        if d2.found:
            return d2
        g.move(x=p["x"], y=p["y"])
        return det

    def _search_rings(self):
        first = not any(n in self.measured for n in self.NAMES)
        return self.SEARCH_RINGS_WEBCAM if first and self.base()[1] == "webcam" else self.SEARCH_RINGS

    def _search_near(self, g, name, rings=None):
        """Images around the current position, ring by ring and nearest first, until the fiducial
        is detected (the moves are shorter than travel_min_mm: no Z travel). The best match of the
        nearest ring that has one wins. Returns the detection or None."""
        cal = self._cal()
        rings = self._search_rings() if rings is None else int(rings)
        hx = view_half_mm(cal, (1.0, 0.0))
        hy = view_half_mm(cal, (0.0, 1.0))
        sx, sy = 2 * hx * self.SEARCH_OVERLAP, 2 * hy * self.SEARCH_OVERLAP
        p0 = g.positions()
        spots = sorted(((i, j) for i in range(-rings, rings + 1)
                        for j in range(-rings, rings + 1) if (i, j) != (0, 0)),
                       # ring by ring, walking around each ring: every move goes to a neighbouring
                       # image (<= 1 step in X and Y), well under travel_min_mm at this height
                       key=lambda ij: (max(abs(ij[0]), abs(ij[1])), math.atan2(ij[1], ij[0]) % (2 * math.pi)))
        ring_of = [max(abs(i), abs(j)) for i, j in spots]
        pts = [(p0["x"] + i * sx, p0["y"] + j * sy) for i, j in spots]
        from .gantry import format_waypoints
        g.confirm("%s: look around for %s" % (self._title(), name),
                  "%s not in view: up to %d images around, %.2f x %.2f mm apart, at this height" % (
                      name, len(pts), sx, sy) + chr(10)
                  + format_waypoints([("now", p0, "")] + [("->", dict(p0, x=x, y=y), "") for x, y in pts]))
        # a match must score like this part's fiducials did (Gary_the_gantry's module run
        # 2026-11-17: a look-alike hole scored 0.77 and was taken for FD5; the real FDs 0.93-0.99)
        ref = max(self.scores.values()) if self.scores else None
        need = self.LOOK_MIN_SCORE if ref is None else max(self.LOOK_MIN_SCORE, self.LOOK_SCORE_FRAC * ref)
        best, weak = None, []
        for k, (x, y) in enumerate(pts, start=1):
            if best is not None and ring_of[k - 1] > ring_of[best[1] - 1]:
                break                                   # the nearest ring with a match wins
            if self.interrupt is not None and self.interrupt():
                self.say("%s %s: look-around stopped (the operator took control)" % (self.label, name))
                break
            g.move(x=x, y=y)
            det, _ = fiducials.detect(g, self.feature, fallbacks=False)
            if not det.found:
                continue
            g.log.info("%s %s: looking around, image %d at X %.4f Y %.4f: a match scoring %.3f (needed %.3f)",
                       self.label, name, k, x, y, det.score, need)
            if det.score >= need and (best is None or det.score > best[0].score):
                best = (det, k, x, y)
            elif det.score >= self.LOOK_WEAK_SCORE:
                # a weak match: often the fiducial cut by the picture's edge (Gary_the_gantry
                # 2026-11-25: CH1 between two images, 0.56 and 0.64); where it would be
                try:
                    dx, dy = cal.offset_mm(det.x, det.y)
                    weak.append((float(det.score), x + dx, y + dy, k))
                except Exception:                         # noqa: BLE001 - only a hint
                    pass
            if best is not None and ref is not None and best[0].score >= ref - 0.03:
                break                                   # as good as this part's own: no need to go on
        if best is None and weak and not (self.interrupt is not None and self.interrupt()):
            best = self._try_weak(g, name, weak, need, p0, (rings * sx + hx, rings * sy + hy))
            if best is not None:
                det, k, x, y = best
                self.say("%s %s: found on a second look where image %d saw part of it (%.2f, %.2f mm from "
                         "where predicted; score %.3f)" % (self.label, name, k, x - p0["x"], y - p0["y"], det.score))
                g.log.info("%s %s: found on a second look at X %.4f Y %.4f, score %.3f", self.label, name, x, y, det.score)
                return det
        if best is None:
            g.move(x=p0["x"], y=p0["y"])
            return None
        det, k, x, y = best
        if (x, y) != (g.positions()["x"], g.positions()["y"]):
            g.move(x=x, y=y)
            det, _ = fiducials.detect(g, self.feature)
        self.say("%s %s: found in image %d of %d around (%.2f, %.2f mm from where predicted; score %.3f)"
                 % (self.label, name, k, len(pts), x - p0["x"], y - p0["y"], det.score))
        g.log.info("%s %s: found by looking around, image %d, at X %.4f Y %.4f, score %.3f", self.label, name, k, x,
                   y, det.score)
        return det if det.found else None

    # -- 2. align: Focus, Detect, Center (each motion confirmed)
    def align(self, g, name, focus=True):
        if g.dry_run:
            self.say("%s %s: align skipped in dry-run (the image does not change)" % (self.label, name))
            return None
        g.camera_choice = None                    # a new fiducial: start from the feature's own setting
        g.apply_camera_for(self.feature)          # this feature's exposure, before Focus too
        if focus:
            zb = self.focus(g, name)
            self.say("%s %s: best Z %.4f" % (self.label, name, zb))
        det, _ = fiducials.detect(g, self.feature)
        if not det.found and focus and getattr(self, "_focus_how", "") == "steps":
            self.say("%s %s: not detected after stepping the focus: careful sweep" % (self.label, name))
            self._careful_focus(g, name)
            det, _ = fiducials.detect(g, self.feature)
        if not det.found:
            det = self._weak_first(g, name, det)
        if not det.found:
            near = self._search_near(g, name)
            if near is not None:
                det = near
        if not det.found:
            raise self.Error("%s %s: not found in view (%s), nor in the images around. Jog onto the fiducial and "
                             "center it (Focus, Detect, Center), or by hand, and press Record." % (self.label, name, det.message))
        dx, dy = self._cal().offset_mm(det.x, det.y)
        cam = det.extra.get("camera") or {}
        self.say("%s %s: detected at (%.1f, %.1f) px, %.1f um from the crosshair (%.0f ms, gain %g)"
                 % (self.label, name, det.x, det.y, 1000 * math.hypot(dx, dy),
                    float(cam.get("exposure_us", 0)) / 1000.0, float(cam.get("gain", 0))))
        try:
            r = fiducials.center(g, self.feature, cal=self._cal())
        except fiducials.FiducialError as e:
            raise self.Error("%s %s: %s. Jog closer and press Center again, or center by hand and press "
                             "Record." % (self.label, name, e))
        if not r.get("ok"):
            raise self.Error("%s %s: not centered after %s moves (%.1f um off). Press Center again."
                             % (self.label, name, r.get("iterations"), r.get("offset_um", float("nan"))))
        self.say("%s %s: centered (%.1f um)" % (self.label, name, r.get("offset_um", float("nan"))))
        return r

    # -- which fiducial is this? decided by position, not by which button was pressed
    def expected(self, name):
        """Where `name` is expected now: its recorded position, else the prediction."""
        if name in self.measured:
            return self.measured[name][:2]
        x, y, _, _ = self.predicted(name)
        return [x, y]

    def identify(self, x, y):
        """(name, distance_mm, unambiguous) for the fiducial nearest to (x, y). Unambiguous when
        that one is clearly the nearest: within 0.4 x the smallest spacing between fiducials."""
        exp = {n: self.expected(n) for n in self.NAMES if n in self.last}
        d = sorted((math.hypot(x - p[0], y - p[1]), n) for n, p in exp.items())
        pts = list(self.last.values())
        spacing = min((math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(pts) for b in pts[i + 1:]),
                      default=float("inf"))
        return d[0][1], d[0][0], d[0][0] < 0.4 * spacing

    # -- 3. record: check with a fresh Detect that the fiducial is on the crosshair, then keep it
    def record(self, g, name, manual=False, strict=False):
        """Keep the position of the fiducial under the crosshair.

        It is recorded under `name` (the button pressed). If the position looks like a different
        fiducial's (e.g. the wrong row's Record was pressed), a WARNING says so; Clear undoes it.
        manual=True: no detection check (the operator centered the fiducial by eye).
        strict=True (Measure all): refused when it is clearly another fiducial's position."""
        p = g.positions()
        if g.dry_run:
            self.measured[name] = [p["x"], p["y"], p["z"]]
            self.result = None
            return self.measured[name]
        if manual:
            pos, how = [p["x"], p["y"], p["z"]], "BY EYE (no detection check)"
        else:
            det, _ = fiducials.detect(g, self.feature)
            if not det.found:
                raise self.Error("%s %s: record refused: fiducial not found in view (%s)"
                                 % (self.label, name, det.message))
            dx, dy = self._cal().offset_mm(det.x, det.y)
            off_um = 1000 * math.hypot(dx, dy)
            if off_um > self.record_tol_um:
                raise self.Error("%s %s: record refused: fiducial is %.1f um from the crosshair (limit %.0f). "
                                 "Press Align or Center first." % (self.label, name, off_um, self.record_tol_um))
            # the fiducial position: gantry position plus the (small) remaining image offset
            pos, how = [p["x"] + dx, p["y"] + dy, p["z"]], "(%.1f um off the crosshair)" % off_um
            self.scores[name] = float(det.score)
        # recorded under the button's name, always; a warning if the position looks like another
        # fiducial's (the operator decides: keep it, or Clear and record again)
        actual, dist, sure = self.identify(pos[0], pos[1])
        ex = self.expected(name)
        d_req = math.hypot(pos[0] - ex[0], pos[1] - ex[1])
        if strict and actual != name and sure:
            # Measure all (2026-12-03): after a hand-back FD2 was recorded where the operator had left the head, on FD5
            raise self.Error("%s %s: record refused: this is %s (%.3f mm from its expected position, %.1f mm from "
                             "%s's)." % (self.label, name, actual, dist, d_req, name))
        if actual != name:
            msg = ("WARNING %s: recorded as %s, but this position is %.3f mm from %s's expected position and "
                   "%.1f mm from %s's. Wrong row? Press Clear on %s to undo."
                   % (self.label, name, dist, actual, d_req, name, name))
            g.log.warning(msg)
            self.say(msg)
            self.warned.add(name)
        else:
            self.warned.discard(name)
        self.measured[name] = pos
        self.recorded_at[name] = time.strftime("%H:%M:%S")
        self.result = None                    # a new record: compute again
        if manual:
            self.manual.add(name)
        else:
            self.manual.discard(name)
        x0, y0, _ = self.last[name]
        log = g.log.warning if manual else g.log.info
        log("%s: RECORD %s %s at X=%.4f Y=%.4f Z=%.4f (%.1f um from the last record)", self.label, name, how,
            pos[0], pos[1], pos[2], 1000 * math.hypot(pos[0] - x0, pos[1] - y0))
        self.say("%s: recorded %s%s  X %.4f  Y %.4f  Z %.4f" % ((self.label, name, " by eye" if manual else "")
                                                                 + tuple(pos)))
        return self.measured[name]

    def start_measure_all(self):
        """What Measure all (auto) does: (to measure, kept). Fiducials recorded since the last
        Compute are kept (operator 2026-11-14: record the first ones by hand, then auto the
        rest; the rest start from the prediction fitted to them). After a Compute, a new
        measurement of all of them starts (the part may have been reseated): the last
        measured positions become the start positions and nothing is kept."""
        if self.result is not None:
            self.new_placement()
            return self._order(list(self.NAMES), []), []
        kept = [n for n in self.NAMES if n in self.measured]
        return self._order([n for n in self.NAMES if n not in self.measured], kept), kept

    def _order(self, todo, kept):
        """The order to measure `todo` in: the first fiducial as listed, then, while only one is
        known, the one nearest to it; the rest as listed. From one fiducial the prediction is a
        shift only and a turned part puts the far ones off by the turn times the distance (Gary's
        hexaboard 2026-11-24: turned ~0.6 deg, FD5 160 mm from FD1 predicted 1.7 mm off; the look-
        around took a neighbouring hole). The short side (FD2/CH8, ~70 mm) is off less than half
        as much, and with two recorded the turn is known for the others."""
        base = self.base()[0]
        known, rest, out = list(kept), list(todo), []
        while rest:
            if len(known) == 1 and known[0] in base and all(n in base for n in rest):
                a = base[known[0]]
                nxt = min(rest, key=lambda n: (math.hypot(base[n][0] - a[0], base[n][1] - a[1]), rest.index(n)))
            else:
                nxt = rest[0]
            rest.remove(nxt)
            out.append(nxt)
            known.append(nxt)
        return out

    def clear(self, g, name):
        """Forget the measurement of `name` (e.g. recorded with the wrong button). The
        predictions of the other fiducials no longer use it."""
        had = self.measured.pop(name, None)
        self.recorded_at.pop(name, None)
        self.scores.pop(name, None)
        self.manual.discard(name)
        self.warned.discard(name)
        self.result = None                    # a computed result no longer matches
        if had is not None:
            g.log.info("%s: CLEAR %s (was X=%.4f Y=%.4f Z=%.4f)", self.label, name, had[0], had[1], had[2])
            self.say("%s: cleared %s" % (self.label, name))
        return had

    def missing(self):
        return [n for n in self.NAMES if n not in self.measured]

    def status(self):
        lines = []
        for n in self.NAMES:
            v = self.measured.get(n)
            lines.append("  %s %s" % (n, "X %.4f  Y %.4f  Z %.4f" % tuple(v) if v else "not recorded"))
        return lines
