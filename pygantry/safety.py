"""Safety checks applied to every motion and actuation request before it reaches a driver.

The controller has its own soft limits and speed clamps; these checks sit inside them so a
bad request is refused before anything is sent:

* e-stop input (from the drives) and the optional light curtain (Sensors.txt line)
* per-axis soft limits from pygantry/config/machine.json
* per-axis speed caps
* longest single XY move (max_step_mm), to catch wrong coordinates / bad calibration
* optional safe-Z interlock: XY moves only with the head at or above the z_safe_mm height
  (z_up_sign says which way is up: -1 at TTU, where Z+ is down)
* axes must be enabled and homed before a move (skipped in dry-run)
"""
import math


class SafetyError(RuntimeError):
    """A request was refused. Nothing was sent to the hardware."""


class Cancelled(SafetyError):
    """The operator answered No when shown the target. Nothing more was sent."""


class Guard:
    def __init__(self, cfg, motion, io):
        self.cfg = cfg
        self.motion = motion
        self.io = io

    # -- interlocks
    def check_interlocks(self):
        if self.motion.estop_active():
            raise SafetyError("e-stop is active")
        lc = self.cfg.light_curtain_sensor
        if lc:
            if not self.io.read_sensor(lc):
                raise SafetyError("light curtain %r is broken" % lc)

    # -- motion
    def check_move(self, current, targets, speed, check_drive_state=True, long_ok=False):
        """current/targets: logical axis -> position; speed: units/s for the whole move.
        long_ok: an XY move with the head up at the travel height, which may be longer than
        max_step_mm (Gantry decides; see Gantry._move_now)."""
        if not targets:
            raise SafetyError("empty move")
        for k, v in targets.items():
            if k not in self.cfg.axes:
                raise SafetyError("unknown axis %r" % k)
            if v is None or not math.isfinite(float(v)):
                raise SafetyError("target for %s is not a number: %r" % (k, v))
            ax = self.cfg.axes[k]
            if ax.low is not None and v < ax.low:
                raise SafetyError("%s=%.4f below limit %.4f" % (k, v, ax.low))
            if ax.high is not None and v > ax.high:
                raise SafetyError("%s=%.4f above limit %.4f" % (k, v, ax.high))
        rotary = [k for k in targets if self.cfg.axes[k].name in ("U", "A")]
        if rotary and len(targets) > 1:
            raise SafetyError("move rotary axis %s on its own: the controller ignores the speed of a "
                              "coordinated move for rotary axes" % ", ".join(rotary))
        if speed is None or not (0 < float(speed) <= min(self.cfg.axes[k].max_speed for k in targets)):
            raise SafetyError("speed %r outside (0, %g] for axes %s"
                              % (speed, min(self.cfg.axes[k].max_speed for k in targets), sorted(targets)))
        xy = [k for k in ("x", "y") if k in targets]
        if xy and self.cfg.max_step is not None and not long_ok:
            dx = targets.get("x", current["x"]) - current["x"]
            dy = targets.get("y", current["y"]) - current["y"]
            step = math.hypot(dx, dy)
            if step > self.cfg.max_step:
                raise SafetyError("XY move of %.3f mm exceeds max_step_mm %.1f" % (step, self.cfg.max_step))
        if xy and self.cfg.z_safe is not None:
            z_now = current["z"]
            z_end = targets.get("z", z_now)
            up = getattr(self.cfg, "z_up_sign", 1)
            if up * (z_now - self.cfg.z_safe) < 0 or up * (z_end - self.cfg.z_safe) < 0:
                raise SafetyError("XY move needs Z at or above the safe height: Z %s %.3f (Z now %.3f, target %.3f)"
                                  % (">=" if up > 0 else "<=", self.cfg.z_safe, z_now, z_end))
        self.check_interlocks()
        if check_drive_state:
            st = self.motion.status()
            for k in targets:
                name = self.cfg.axes[k].name
                s = st[name]
                if s.fault:
                    raise SafetyError("axis %s has fault 0x%X" % (name, s.fault))
                if not s.enabled:
                    raise SafetyError("axis %s is not enabled" % name)
                if not s.homed:
                    raise SafetyError("axis %s is not homed" % name)
