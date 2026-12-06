"""Gantry: the one object the rest of pygantry uses to reach the hardware.

Safe by default:

* dry_run=True unless asked otherwise: moves and actuations are checked and logged, never sent.
* Outside dry-run, nothing that moves or actuates runs until arm() is called. disarm() undoes it.
* Every move passes pygantry.safety.Guard; abort() is always allowed.
* Every request (allowed, refused or dry-run) is logged to pygantry/logs/<date>.log.

Axes are logical names: "x", "y", "z", "u" (mapped to controller names in machine.json).

    from pygantry.gantry import Gantry
    g = Gantry.hardware()            # connects; read-only until dry_run=False and arm()
    g.positions(); g.sensors(); g.grab()
"""
import datetime
import logging
import os
import threading
import time

from . import config as config_mod
from .safety import Cancelled, Guard, SafetyError  # noqa: F401  (Cancelled re-exported)

LOG_DIR = os.path.join(config_mod.PYGANTRY_DIR, "logs")


def format_waypoints(points):
    """[(label, {x, y, z, u}, note), ...] -> fixed-width coordinate list (one waypoint per line)."""
    lines = ["%-5s %11s %11s %11s %11s" % ("", "X", "Y", "Z", "U")]
    for label, p, note in points:
        coords = ", ".join("%10.4f" % p.get(k, float("nan")) for k in ("x", "y", "z", "u"))
        lines.append(("%-5s (%s)   %s" % (label, coords, note)).rstrip())
    return chr(10).join(lines)


def _logger():
    log = logging.getLogger("pygantry")
    if not log.handlers:
        os.makedirs(LOG_DIR, exist_ok=True)
        h = logging.FileHandler(os.path.join(LOG_DIR, datetime.date.today().isoformat() + ".log"))
        h.setFormatter(logging.Formatter("%(asctime)s %(levelname)s %(message)s"))
        log.addHandler(h)
        log.setLevel(logging.INFO)
    return log


class Gantry:
    def __init__(self, cfg, motion, io, dispenser=None, camera=None, dry_run=True, simulated=False):
        self.cfg = cfg
        self.motion = motion
        self.io = io
        self.dispenser = dispenser
        self.camera = camera
        self.dry_run = dry_run
        self.is_simulated = simulated
        self.guard = Guard(cfg, motion, io)
        self._armed = False
        self.abort_count = 0          # ABORTs so far; a job started before the last one is over
        self._job = threading.local() # per thread: abort_count when its job (begin_job) started
        self._planned = {}            # dry-run: logical axis -> planned position
        self.plan = []                # dry-run: list of planned actions
        self._cam_lock = threading.Lock()
        self._io_lock = threading.Lock()       # DAQ reads/writes from the GUI poller and jobs
        self._disp_lock = threading.Lock()     # dispenser serial line (a job and ABORT)
        self.dispensing = False       # True after a toggle that started glue (DI toggles)
        self.joystick_active = False
        self.confirm_fn = None        # GUI: callable(title, text) -> bool, asked before motion
        self.log = _logger()
        self.log.info("gantry created: %s, dry_run=%s", "simulated" if simulated else "hardware", dry_run)

    # ------------------------------------------------------------------ construction
    @classmethod
    def simulated(cls, cfg=None, dry_run=False, scene=None, mm_per_px=None, scene_origin=(0.0, 0.0), focus_z=None):
        from .camera import SimCamera
        from .dispenser import SimUltimusTransport, Ultimus
        from .io import SimIO
        from .motion import SimMotion
        cfg = cfg or config_mod.load()
        names = tuple(a.name for a in cfg.axes.values())
        motion = SimMotion(names)
        io = SimIO(cfg.sensors, cfg.valves)
        if cfg.compression_sensor in io.sensor_state:     # the tool's compression sensor at rest
            io.sensor_state[cfg.compression_sensor] = not cfg.compression_pressed_state
        disp = Ultimus(SimUltimusTransport())
        g = cls(cfg, motion, io, disp, None, dry_run=dry_run, simulated=True)
        if scene is not None:
            g.camera = SimCamera(scene, mm_per_px, scene_origin, lambda: (g.positions()["x"], g.positions()["y"]),
                                 z_fn=lambda: g.positions()["z"], focus_z=focus_z)
        return g

    @classmethod
    def hardware(cls, cfg=None, dry_run=True, camera=True, dispenser=True):
        """Connect to the real gantry. Connecting is read-only; nothing moves."""
        from .dispenser import Ultimus, serial_transport
        from .drivers.a3200 import A3200Motion
        from .drivers.nidaq import NidaqIO
        cfg = cfg or config_mod.load()
        motion = A3200Motion(tuple(a.name for a in cfg.axes.values()))
        io = NidaqIO(cfg.sensors, cfg.valves)
        disp = None
        if dispenser:
            try:
                disp = Ultimus(serial_transport(cfg.dispenser_port))
            except Exception as e:                 # e.g. the port is held by LabVIEW
                _logger().warning("dispenser on %s not available (%s): starting without it; dispense "
                                  "commands are refused until pygantry is restarted with the port free",
                                  cfg.dispenser_port, e)
        cam = None
        if camera:
            from .drivers.imaqdx import ImaqdxCamera
            cam = ImaqdxCamera(cfg.camera_name, cfg.screen_rotation, cfg.screen_mirror)
        return cls(cfg, motion, io, disp, cam, dry_run=dry_run)

    def close(self):
        for part in (self.camera, self.motion, self.io):
            if part is not None:
                try:
                    part.close()
                except Exception:
                    self.log.exception("close failed")
        if self.dispenser is not None and hasattr(self.dispenser.t, "close"):
            self.dispenser.t.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ------------------------------------------------------------------ arm switch
    @property
    def armed(self):
        """Armed, as the calling thread sees it: False inside a job that an ABORT ended, even
        after Arm again (job_aborted)."""
        return self._armed and not self.job_aborted

    def begin_job(self):
        """The calling thread starts a job (a GUI step or run): an ABORT from now on ends it.
        Found live 2026-12-06: ABORT while a run read a hexaboard label (no motion for ~50 s),
        Arm pressed meanwhile, and the run found the gantry armed at its next move and went on."""
        self._job.abort_count = self.abort_count

    def end_job(self):
        self._job.abort_count = None

    @property
    def job_aborted(self):
        """True in a thread whose job (begin_job) saw an ABORT: its commands are refused, Arm or not."""
        n = getattr(self._job, "abort_count", None)
        return n is not None and n != self.abort_count

    def arm(self):
        """Allow real motion/actuation (no effect in dry-run). Checks interlocks first."""
        if self.dry_run:
            self.log.info("arm ignored: dry-run")
            return
        self.guard.check_interlocks()
        self.check_drives()
        self._armed = True
        self.log.warning("ARMED")

    def check_drives(self):
        """Refuse when the motion controller only simulates axes (no drive behind them).
        The simulator is exempt; a failed check refuses too."""
        if self.is_simulated:
            return
        try:
            virtual = self.motion.virtual_axes()
        except Exception as e:
            self.log.error("arm refused: could not read the controller's axis types: %s", e)
            raise SafetyError("arm refused: could not read the controller's axis types (%s: %s)"
                              % (type(e).__name__, e))
        if virtual:
            self.log.error("arm refused: virtual axes %s", ", ".join(virtual))
            raise SafetyError(
                "arm refused: the motion controller runs %s as VIRTUAL (no drive found), so moves would "
                "'complete' without the gantry moving. Power the drives, check the FireWire cable, reset "
                "the A3200 controller, then Arm again." % ", ".join(virtual))

    def disarm(self):
        self._armed = False
        self.log.warning("disarmed")

    def _require_armed(self, what):
        if self.job_aborted:
            self.log.warning("refused %s: ABORT during this job", what)
            raise SafetyError("%s refused: ABORT was pressed during this step, so it ends here "
                              "(Arm does not resume it; start it again)" % what)
        if self.dry_run:
            return False                               # caller records the plan instead
        if not self._armed:
            self.log.warning("refused %s: not armed", what)
            raise SafetyError("%s refused: gantry is not armed (call arm() first)" % what)
        return True

    def _plan(self, *action):
        self.plan.append(action)
        self.log.info("DRY-RUN %s", action)

    # ------------------------------------------------------------------ read-only
    def _map(self, by_name):
        return {k: by_name[a.name] for k, a in self.cfg.axes.items() if a.name in by_name}

    def positions(self):
        pos = self._map(self.motion.positions())
        if self.dry_run:
            pos.update(self._planned)
        return pos

    def status(self):
        return self._map(self.motion.status())

    def sensors(self):
        with self._io_lock:
            return self.io.read_sensors()

    def estop_active(self):
        return self.motion.estop_active()

    def compression_pressed(self):
        """True when the pick-up tool's compression sensor is pressed.
        TTU wiring is inverted: the line reads ON at rest and OFF when pressed (machine.json)."""
        with self._io_lock:
            state = self.io.read_sensor(self.cfg.compression_sensor)
        return state == self.cfg.compression_pressed_state

    def grab(self):
        if self.camera is None:
            raise RuntimeError("no camera")
        with self._cam_lock:                    # live view and fiducial operations share it
            return self.camera.grab()

    # ------------------------------------------------------------------ camera settings
    def camera_settings(self):
        if self.camera is None:
            return {}
        with self._cam_lock:
            self.cam_settings = self.camera.get_settings()
        return dict(self.cam_settings)

    def set_camera(self, exposure_us=None, gain=None):
        """Exposure (us) and/or gain. Not motion: allowed unarmed and in dry-run."""
        if self.camera is None:
            raise RuntimeError("no camera")
        with self._cam_lock:
            before = self.camera.get_settings()
            after = self.camera.set_settings(exposure_us=exposure_us, gain=gain)
        self.cam_settings = after
        if before != after:
            self.log.info("camera: exposure %.0f us, gain %.2f (was %.0f us, %.2f)", after["exposure_us"],
                          after["gain"], before["exposure_us"], before["gain"])
        return after

    camera_manual = False   # True: the operator set exposure/gain by hand; detection keeps them
    camera_choice = None    # (feature, {exposure_us, gain}): the setting that found the fiducial in
                            # view (fiducials.detect tried the fallbacks); kept for its Center/Record

    def camera_for(self, feature):
        """{exposure_us, gain} of `feature` (machine.json camera.default + camera.features)."""
        want = dict(getattr(self.cfg, "camera_default", {}) or {})
        f = dict((getattr(self.cfg, "camera_features", {}) or {}).get(feature, {}))
        f.pop("fallback", None)
        want.update(f)
        return want

    def camera_fallbacks(self, feature):
        """The settings to try when `feature` is not found with its own (machine.json
        camera.features.<feature>.fallback), each completed with camera.default."""
        out = []
        for st in ((getattr(self.cfg, "camera_features", {}) or {}).get(feature, {}).get("fallback") or []):
            want = dict(getattr(self.cfg, "camera_default", {}) or {})
            want.update(st)
            out.append(want)
        return out

    def apply_camera_for(self, feature):
        """The camera settings for `feature` (machine.json camera.default + camera.features),
        unless the operator set them by hand (camera_manual): then they are kept. A setting that
        found this feature's fiducial in view (camera_choice) is kept until another is chosen."""
        if self.camera is None:
            return {}
        if self.camera_manual:
            self.log.info("camera: keeping the manual settings for %s", feature)
            return self.camera_settings()
        if self.camera_choice is not None and self.camera_choice[0] == feature:
            want = dict(self.camera_choice[1])
        else:
            # the last setting that found this feature (out/good_camera.json), else the feature's
            # own (operator 2026-11-25: every fiducial still started at 15 ms, then went to 5)
            try:
                from . import fiducials
                good = (fiducials._good_cameras(self) or {}).get(feature)
            except Exception:                          # noqa: BLE001 - the feature's own then
                good = None
            want = dict(good) if good else self.camera_for(feature)
        if not want:
            return self.camera_settings()
        return self.set_camera(exposure_us=want.get("exposure_us"), gain=want.get("gain"))

    # ------------------------------------------------------------------ operator confirmation
    def confirm(self, title, text):
        """Show the operator where the next motion goes; raise Cancelled on No.

        Uses confirm_fn(title, text) -> bool (the GUI sets it). Without one (scripts, tests),
        or in dry-run (nothing moves), it does not ask."""
        fn = getattr(self, "confirm_fn", None)
        if fn is None or self.dry_run:
            return
        self.log.info("confirm? %s: %s", title, " | ".join(text.splitlines()))
        if not fn(title, text):
            self.log.warning("cancelled by the operator: %s", title)
            raise Cancelled("%s: cancelled by the operator" % title)
        self.log.info("confirmed: %s", title)

    # ------------------------------------------------------------------ motion planning
    # how far below travel_z the head may read and still count as "at the travel height": the
    # Z encoder never reads exactly 0 (live 2026-11-14: a 1e-6 tolerance refused Go to FD1 right
    # after homing, as an XY move longer than max_step_mm)
    TRAVEL_Z_TOL_MM = 0.05

    def _head_below_travel(self, cur):
        tz = getattr(self.cfg, "travel_z", None)
        return tz is not None and getattr(self.cfg, "z_up_sign", 1) * (cur["z"] - tz) < -self.TRAVEL_Z_TOL_MM

    def plan_move(self, targets, travel=None, chunk=False):
        """The exact list of moves that move()/travel_to() will send, each a {axis: target} dict.

        An XY move is a TRAVEL when travel=True, or (travel=None) when it is longer than
        travel_min_mm while the head is below travel_z_mm, or ends below it (2026-11-21: from
        the travel height, Go to a tray fiducial's X, Y and focus Z was one coordinated move, a
        long diagonal descent). A travel is: Z up to travel_z_mm (if below it), then XY in one
        move (chunk is ignored: XY travel is stable, operator 2026-11-12), then Z to the target
        Z, or back to the Z it started from. Anything else is one coordinated move."""
        import math
        cur = self.positions()
        t = {k: float(v) for k, v in targets.items()}
        xy = "x" in t or "y" in t
        tx, ty = t.get("x", cur["x"]), t.get("y", cur["y"])
        dist = math.hypot(tx - cur["x"], ty - cur["y"])
        if travel is None:
            ends_below = "z" in t and self._head_below_travel({"z": t["z"]})
            travel = xy and dist > getattr(self.cfg, "travel_min", 1.0) and (self._head_below_travel(cur) or ends_below)
        if not (travel and xy):
            return [t]
        steps, z_now = [], cur["z"]
        if self._head_below_travel(cur):
            steps.append({"z": float(self.cfg.travel_z)})
            z_now = float(self.cfg.travel_z)
        n = 1                                     # one XY move (no 50 mm steps any more)
        for i in range(1, n + 1):
            steps.append({"x": cur["x"] + (tx - cur["x"]) * i / n, "y": cur["y"] + (ty - cur["y"]) * i / n})
        z_end = t.get("z", cur["z"])
        if abs(z_end - z_now) > 1e-9:
            steps.append({"z": z_end})
        return steps

    def waypoints(self, steps, merge=True):
        """The positions the head passes through for a list of moves from plan_move:
        [(label, {x, y, z, u}, note), ...], starting with ("now", current, "").
        Consecutive XY steps of one straight travel are merged into their end point."""
        import math
        cur = dict(self.positions())
        up = getattr(self.cfg, "z_up_sign", 1)
        out = [("now", dict(cur), "")]
        i = 0
        while i < len(steps):
            s = steps[i]
            j = i
            if merge and set(s) <= {"x", "y"}:
                while j + 1 < len(steps) and set(steps[j + 1]) <= {"x", "y"}:
                    j += 1
            end = steps[j]
            new = dict(cur)
            new.update({k: float(v) for k, v in end.items()})
            moved = [k for k in ("x", "y", "z", "u") if k in new and abs(new[k] - cur.get(k, new[k])) > 1e-9]
            if moved == ["z"]:
                note = "Z up" if up * (new["z"] - cur["z"]) > 0 else "Z down"
            elif set(moved) <= {"x", "y"} and moved:
                note = "XY %.3f mm" % math.hypot(new["x"] - cur["x"], new["y"] - cur["y"])
                if j > i:
                    note += ", %d steps" % (j - i + 1)
            else:
                note = " ".join(k.upper() for k in moved)
            out.append(("->", new, note))
            cur = new
            i = j + 1
        return out

    def describe(self, steps, merge=True):
        """The waypoints as a coordinate list, one per line, for the confirmation:
                    X           Y           Z           U
            now   (  428.5971,   715.4483,    80.8318,    90.0000)
             ->   (  428.5971,   715.4483,     0.0000,    90.0000)   Z up
        """
        return format_waypoints(self.waypoints(steps, merge=merge))

    # ------------------------------------------------------------------ motion
    def move(self, speed=None, wait=True, timeout_s=120.0, **targets):
        """Absolute move, e.g. move(x=100, y=200). Speed defaults to the slowest default_speed
        of the axes involved. An XY move longer than travel_min_mm with the head below
        travel_z_mm is made as a travel: Z up, XY, Z back down (see plan_move)."""
        steps = self.plan_move(targets)
        if len(steps) > 1:
            self.log.info("travel: %s", steps)
        for s in steps:
            travel_z = len(steps) > 1 and set(s) == {"z"}
            self._move_now(s, self.z_travel_speed(s["z"]) if travel_z else speed, wait, timeout_s)

    def _move_now(self, targets, speed=None, wait=True, timeout_s=120.0, long_ok=False):
        """One checked move, sent as is. long_ok=True lifts max_step_mm for this move (glue
        lines of a pattern the operator confirmed as a whole)."""
        targets = {k: float(v) for k, v in targets.items()}
        if speed is None:
            speed = min(self.cfg.axes[k].default_speed for k in targets) if targets else None
        current = self.positions()
        # max_step_mm guards XY moves at working height; with the head up at the travel height
        # (and nothing else in the move) a long XY move is allowed in one go
        tz = getattr(self.cfg, "travel_z", None)
        long_ok = long_ok or (set(targets) <= {"x", "y"} and tz is not None
                              and getattr(self.cfg, "z_up_sign", 1) * (current["z"] - tz) >= -self.TRAVEL_Z_TOL_MM)
        try:
            self.guard.check_move(current, targets, speed, check_drive_state=not self.dry_run, long_ok=long_ok)
        except SafetyError as e:
            self.log.warning("refused move %s @%s: %s", targets, speed, e)
            raise
        if not self._require_armed("move"):
            self._planned.update(targets)
            self._plan("move", targets, speed)
            return
        names = {self.cfg.axes[k].name: v for k, v in targets.items()}
        self.log.info("move %s @%s", names, speed)
        t0 = time.monotonic()
        try:
            self._watch(lambda: self.motion.move_abs(names, speed), "move", timeout_s)
            if wait:
                self._watch(lambda: self.motion.wait_done(list(names), timeout_s), "move", timeout_s)
        except Exception as e:
            self.log.error("move FAILED after %.2f s: %s: %s", time.monotonic() - t0, type(e).__name__, e)
            raise
        if wait:
            self.log.info("move done in %.2f s", time.monotonic() - t0)

    WATCH_POLL_S = 0.05

    def _watch(self, call, what, timeout_s):
        """Run a controller call that may block (send a move, wait for it, home) in a helper
        thread, and stop waiting on E-stop, an axis fault, ABORT (disarmed) or the timeout.

        Found live 2026-11-14: the E-stop pressed during a Z move left the A3200 call blocked
        past its 120 s timeout and through ABORT, so the GUI stayed "busy" until restarted.
        The call returns at once when it is done (join wakes on it): no delay for normal moves.
        On E-stop, fault or timeout the axes are aborted and the gantry is disarmed; a call that
        stays blocked is left in its (daemon) thread."""
        box = {}

        def run():
            try:
                box["result"] = call()
            except BaseException as e:          # handed to the caller
                box["error"] = e
        t = threading.Thread(target=run, daemon=True, name="motion-call")
        t.start()
        end = time.monotonic() + timeout_s + 1.0       # the controller's own timeout comes first
        while True:
            t.join(self.WATCH_POLL_S)
            if not t.is_alive():
                if "error" in box:
                    raise box["error"]
                return box.get("result")
            why = self._stop_reason()
            if why is None and time.monotonic() > end:
                why = "not done within %.0f s" % timeout_s
            if why is None:
                continue
            if why != "ABORT":
                self._armed = False
                try:
                    self.motion.abort()
                except Exception as e:
                    self.log.error("%s: abort after %s failed: %s", what, why, e)
            self.log.error("%s STOPPED: %s (disarmed)", what, why)
            raise SafetyError("%s stopped: %s; the gantry is disarmed. Check it, Ack faults if needed, "
                              "then Arm again" % (what, why))

    def _stop_reason(self):
        """Why a running move must be given up (None: carry on)."""
        if not self._armed or self.job_aborted:
            return "ABORT"
        try:
            if self.motion.estop_active():
                return "E-stop"
            faults = {k: s.fault for k, s in self.status().items() if s.fault}
        except Exception as e:                  # a failed read is not a reason to stop
            self.log.warning("move watch: status read failed: %s", e)
            return None
        if faults:
            return "axis fault %s" % ", ".join("%s %s" % (k.upper(), v) for k, v in sorted(faults.items()))
        return None

    def wait_done(self, axes=("x", "y", "z"), timeout_s=120.0):
        """Wait for a move sent with wait=False (nothing to wait for in dry-run)."""
        if self.dry_run:
            return
        t0 = time.monotonic()
        names = [self.cfg.axes[a].name for a in axes]
        try:
            self._watch(lambda: self.motion.wait_done(names, timeout_s), "move", timeout_s)
        except Exception as e:
            self.log.error("move FAILED after %.2f s: %s: %s", time.monotonic() - t0, type(e).__name__, e)
            raise
        self.log.info("move done in %.2f s", time.monotonic() - t0)

    def stop_axes(self, axes=("z",)):
        """Stop these axes where they are, without disarming (e.g. the tool touched: LabVIEW's
        Lower Compress Stop aborts the axes). ABORT is abort()."""
        if self.dry_run:
            return self._plan("stop", tuple(axes))
        self.motion.abort([self.cfg.axes[a].name for a in axes])
        self.log.info("stop %s", ",".join(axes))

    def wait_sensor(self, name, state, timeout_s=15.0, poll_s=0.05):
        """Wait until sensor `name` reads `state` (LabVIEW ReadWait polls every 150 ms and waits
        forever; pygantry gives up after timeout_s and raises SafetyError). Dry-run: no wait."""
        if self.dry_run:
            return self._plan("wait_sensor", name, bool(state))
        end = time.monotonic() + timeout_s
        while True:
            with self._io_lock:
                v = self.io.read_sensor(name)
            if bool(v) == bool(state):
                self.log.info("sensor %s reads %s", name, "ON" if v else "off")
                return True
            if time.monotonic() > end:
                raise SafetyError("%s did not read %s within %.0f s (vacuum leak? part missing?)"
                                  % (name, "ON" if state else "off", timeout_s))
            time.sleep(poll_s)

    def move_rel(self, speed=None, wait=True, **deltas):
        cur = self.positions()
        return self.move(speed=speed, wait=wait, **{k: cur[k] + float(v) for k, v in deltas.items()})

    LOCAL_DZ_MM = 1.0       # a local move (below) changes Z by at most this much

    def travel_steps(self, x, y, z=None, local_mm=0.0):
        """The moves travel_to(x, y, z) will send (for showing them before confirming).

        local_mm: a target at most this far in XY (and at most LOCAL_DZ_MM in Z) is reached at the
        working height, without the Z travel: Z first if it goes up, else XY first (operator
        2026-11-16: up to 10 mm on the components, 5 mm on the assembly tray, where BF has
        obstacles near it). Farther: Z up, XY, Z down, as always."""
        import math
        t = {"x": float(x), "y": float(y)}
        if z is not None:
            t["z"] = float(z)
        cur = self.positions()
        dz = 0.0 if z is None else float(z) - cur["z"]
        if (local_mm and self._head_below_travel(cur) and abs(dz) <= self.LOCAL_DZ_MM
                and math.hypot(float(x) - cur["x"], float(y) - cur["y"]) <= float(local_mm)):
            xy = {"x": float(x), "y": float(y)}
            if abs(dz) < 1e-9:
                return [xy]
            zs = {"z": float(z)}
            up = getattr(self.cfg, "z_up_sign", 1) * dz > 0
            return [zs, xy] if up else [xy, zs]
        return self.plan_move(t, travel=True, chunk=True)

    def travel_to(self, x, y, z=None, speed=None, steps=None, local_mm=0.0):
        """Go to a far-away XY (e.g. a fiducial from a file) as a series of ordinary checked moves:
        Z up to travel_z_mm (if the head is below it), XY in steps of at most max_step_mm, then
        Z to `z` (or back to the starting Z). ABORT stops it at the next step. `steps` (from
        travel_steps) runs exactly what was shown to the operator."""
        steps = steps or self.travel_steps(x, y, z, local_mm=local_mm)
        if speed is None:                         # LabVIEW's ClearXYZTheta Go speed (machine.json)
            speed = getattr(self.cfg, "travel_xy_speed", None)
        self.log.info("travel to X=%.4f Y=%.4f%s: %d moves", x, y, "" if z is None else " Z=%.4f" % z, len(steps))
        self.run_steps(steps, speed)

    def run_steps(self, steps, speed=None):
        """Send a list of moves from plan_move/travel_steps, in order, each checked as usual.
        Z-only steps of a multi-step travel use the travel Z speeds (LabVIEW's: up 30, down 15)."""
        for s in steps:
            travel_z = len(steps) > 1 and set(s) == {"z"}
            self._move_now(s, self.z_travel_speed(s["z"]) if travel_z else speed)

    def z_travel_speed(self, z):
        """Speed for a travel Z move to `z`: machine.json travel_z_speeds up/down (LabVIEW Clear.vi
        and ClearXYZTheta Go.vi), else the Z default speed."""
        up = getattr(self.cfg, "z_up_sign", 1) * (float(z) - self.positions()["z"]) > 0
        sp = (getattr(self.cfg, "travel_z_speeds", None) or {}).get("up" if up else "down")
        return float(sp) if sp else self.cfg.axes["z"].default_speed

    def jog(self, axis, delta, speed=None):
        """One jog step on one axis (relative move, same checks as any move)."""
        if self.joystick_active:
            raise SafetyError("jog refused: hardware joystick is active")
        return self.move_rel(speed=speed, **{axis: delta})

    def joystick_on(self):
        """Hand X/Y (stick) and Z (knob) to the Aerotech joystick, as LabVIEW Joystick.vi does.
        The controller's own soft limits apply; pygantry's per-move checks cannot. EXPERIMENTAL:
        not yet run on the gantry."""
        if not self._require_armed("joystick"):
            return self._plan("joystick_on",)
        self.guard.check_interlocks()
        st = self.status()
        for k in ("x", "y", "z"):
            if not (st[k].enabled and st[k].homed):
                raise SafetyError("joystick refused: axis %s not enabled and homed" % k)
        self.log.warning("joystick ON")
        self.motion.joystick_on()
        self.joystick_active = True

    def joystick_off(self):
        """Stop joystick mode (aborts X, Y, Z like LabVIEW). Always allowed."""
        self.log.warning("joystick OFF")
        if not self.dry_run:
            self.motion.joystick_off()
        self.joystick_active = False

    def enable(self, axes=("x", "y", "z", "u")):
        if not self._require_armed("enable"):
            return self._plan("enable", tuple(axes))
        self.guard.check_interlocks()
        self.log.info("enable %s", axes)
        self.motion.enable([self.cfg.axes[k].name for k in axes])

    def disable(self, axes=("x", "y", "z", "u")):
        if not self._require_armed("disable"):
            return self._plan("disable", tuple(axes))
        self.log.info("disable %s", axes)
        self.motion.disable([self.cfg.axes[k].name for k in axes])

    def home(self, timeout_s=180.0):
        """Run the machine's home procedure from machine.json "home" (TTU default:
        G90 / G54 X0 Y0 Z0 U0 / HOME Z / G1 U2 / HOME X U Y / G1 U90).

        Preamble lines go to the controller as written. Each "home" step homes its axes
        together in one command and waits; each "move" step is checked for limits, speed and
        interlocks but not for "homed", since it may run before its axis is homed (U2 above).
        """
        steps = self.cfg.home_steps
        if not self._require_armed("home"):
            for line in self.cfg.home_preamble:
                self._plan("execute", line)
            for k, v in self.cfg.home_speeds.items():
                self._plan("home_speed", k, v)
            for st in steps:
                kind = "home" if "home" in st else "move"
                self._plan(kind, st[kind], st.get("speed"))
            return
        self.guard.check_interlocks()
        involved = {k for st in steps for k in (st.get("home") or st.get("move"))}
        status = self.status()
        off = sorted(k for k in involved if not status[k].enabled)
        if off:
            raise SafetyError("home refused: axes not enabled: %s" % ", ".join(off))
        # temporary (slower) controller home speeds, always restored afterwards
        saved = {}
        try:
            for k, v in self.cfg.home_speeds.items():
                name = self.cfg.axes[k].name
                saved[name] = self.motion.get_home_speed(name)
                self.log.info("home: HomeSpeed %s %g -> %g (temporary)", name, saved[name], v)
                self.motion.set_home_speed(name, v)
            for line in self.cfg.home_preamble:
                self.log.info("home: execute %r", line)
                self.motion.execute(line)
            for st in steps:
                self.guard.check_interlocks()
                if "home" in st:
                    names = [self.cfg.axes[k].name for k in st["home"]]
                    self.log.info("home: HOME %s", " ".join(names))
                    self._watch(lambda: self.motion.home(names), "home", timeout_s)
                    self._watch(lambda: self.motion.wait_done(names, timeout_s), "home", timeout_s)
                else:
                    targets = {k: float(v) for k, v in st["move"].items()}
                    speed = float(st.get("speed") or min(self.cfg.axes[k].default_speed for k in targets))
                    self.guard.check_move(self.positions(), targets, speed, check_drive_state=False)
                    names = {self.cfg.axes[k].name: v for k, v in targets.items()}
                    self.log.info("home: move %s @%s", names, speed)
                    self._watch(lambda: self.motion.move_abs(names, speed), "home", timeout_s)
                    self._watch(lambda: self.motion.wait_done(list(names), timeout_s), "home", timeout_s)
        finally:
            for name, v in saved.items():
                try:
                    self.motion.set_home_speed(name, v)
                    self.log.info("home: HomeSpeed %s restored to %g", name, v)
                except Exception:
                    self.log.exception("home: could not restore HomeSpeed %s to %g", name, v)

    def acknowledge_faults(self):
        if not self._require_armed("acknowledge faults"):
            return self._plan("acknowledge_faults",)
        self.log.info("acknowledge faults")
        self.motion.acknowledge_faults()

    def abort(self):
        """Stop all motion now. Always allowed, armed or not, dry-run or not."""
        self.log.warning("ABORT")
        self._armed = False
        self.abort_count += 1                           # the running job ends, Arm or not (begin_job)
        self.joystick_active = False
        if not self.dry_run:
            self.motion.abort()
        try:
            self.dispense_off()
        except Exception as e:                          # motion is stopped either way
            self.log.error("ABORT: could not stop the dispenser: %s", e)

    # ------------------------------------------------------------------ vacuum + dispenser
    def valves(self):
        """{valve name: on} as read back from the outputs (dry-run: what is planned)."""
        with self._io_lock:
            return self.io.read_valves()

    def valve(self, name, on):
        self.io.valves.channel(name)                   # unknown names fail even in dry-run
        if not self._require_armed("valve"):
            return self._plan("valve", name, bool(on))
        self.log.info("valve %s %s", name, "ON" if on else "off")
        with self._io_lock:
            self.io.set_valve(name, on)

    def all_valves_off(self):
        """Every valve OFF. The safe direction, so allowed without Arm (like ABORT), but it
        releases anything held by vacuum. Dry-run only plans it."""
        if self.dry_run:
            return self._plan("all_valves_off",)
        self.log.warning("all valves off")
        with self._io_lock:
            self.io.all_valves_off()

    def toggle_dispense(self):
        """DI: starts glue if stopped, stops it if running (dispenser in steady mode)."""
        if not self._require_armed("dispense"):
            self._plan("toggle_dispense",)
            self.dispensing = not self.dispensing
            return
        self._require_dispenser()
        with self._disp_lock:
            self.dispenser.toggle_dispense()
            self.dispensing = not self.dispensing
        self.log.info("dispense %s", "ON" if self.dispensing else "off")

    def dispense_off(self):
        """Stop the glue if pygantry started it. The safe direction, so allowed without Arm
        (ABORT calls it). Dry-run only plans it."""
        if not self.dispensing:
            return
        if self.dry_run or self.dispenser is None:
            self._plan("toggle_dispense",)
            self.dispensing = False
            return
        with self._disp_lock:
            self.dispenser.toggle_dispense()
            self.dispensing = False
        self.log.warning("dispense off")

    def dispenser_check(self):
        """Read-only check of the dispenser (allowed unarmed and in dry-run: nothing is sent that
        changes it): the ENQ/ACK handshake, the dispense parameters (UD) and the alarm options
        (EJ). Returns {"ok", "params", "alarms", "pressure"} (pressure parsed from a "PD" field
        when the reply has one: the 4 digits / 10, LabVIEW's scale), or raises DispenserError."""
        import re
        if self.dispenser is None:
            raise SafetyError("dispenser not connected (COM port busy at start? close LabVIEW and restart)")
        with self._disp_lock:
            self.dispenser.ping()
            params = self.dispenser.read_dispense_parameters()
            alarms = self.dispenser.read_alarm_options()
        m = re.search(r"PD(\d{4})", params or "")
        out = {"ok": True, "params": params, "alarms": alarms,
               "pressure": int(m.group(1)) / 10.0 if m else None}
        self.log.info("dispenser check: %s", out)
        return out

    def dispenser_parameters(self):
        """The dispenser's own settings (UD query; read only). None without a dispenser."""
        if self.dispenser is None:
            return None
        with self._disp_lock:
            return self.dispenser.read_dispense_parameters()

    def set_pressure_raw(self, value):
        if not self._require_armed("set pressure"):
            return self._plan("set_pressure_raw", int(value))
        self._require_dispenser()
        self.log.info("pressure raw %d", int(value))
        with self._disp_lock:
            self.dispenser.set_pressure_raw(value)

    def set_pressure(self, pressure):
        """Dispenser pressure in the unit's own units (psi at TTU), sent as LabVIEW does:
        PS + %04d of pressure x 10 (LabVIEW Pressure.vi)."""
        pressure = float(pressure)
        if not 0.0 < pressure <= 100.0:
            raise SafetyError("pressure %g out of range (0-100)" % pressure)
        return self.set_pressure_raw(int(round(10 * pressure)))

    def _require_dispenser(self):
        if self.dispenser is None:
            raise SafetyError("dispenser not connected (its COM port was busy at start: close LabVIEW and "
                              "restart pygantry)")
