"""Motion controller interface and a simulator.

Axis names here are the controller's names ("X", "Y", "Z", "U"). Positions in mm (deg for
rotary axes), speeds in units/s. Callers should go through pygantry.gantry.Gantry, which
applies the safety checks; drivers do no safety checking of their own.
"""
import abc
import time
from dataclasses import dataclass
from typing import Dict, Iterable, Optional


@dataclass
class AxisState:
    position: float
    enabled: bool
    homed: bool
    fault: int          # 0 = no fault
    moving: bool


class Motion(abc.ABC):
    """What the rest of pygantry needs from a motion controller."""

    axes: tuple = ()

    @abc.abstractmethod
    def positions(self) -> Dict[str, float]: ...

    @abc.abstractmethod
    def status(self) -> Dict[str, AxisState]: ...

    @abc.abstractmethod
    def estop_active(self) -> bool: ...

    @abc.abstractmethod
    def enable(self, axes: Iterable[str]) -> None: ...

    @abc.abstractmethod
    def disable(self, axes: Iterable[str]) -> None: ...

    @abc.abstractmethod
    def home(self, axes: Iterable[str]) -> None: ...

    @abc.abstractmethod
    def acknowledge_faults(self) -> None: ...

    @abc.abstractmethod
    def move_abs(self, targets: Dict[str, float], speed: float) -> None:
        """Coordinated straight-line move to absolute targets; returns when started."""

    @abc.abstractmethod
    def wait_done(self, axes: Iterable[str], timeout_s: float = 60.0) -> None: ...

    @abc.abstractmethod
    def abort(self, axes: Optional[Iterable[str]] = None) -> None: ...

    def get_home_speed(self, axis: str) -> float:
        raise NotImplementedError

    def set_home_speed(self, axis: str, speed: float) -> None:
        raise NotImplementedError

    def virtual_axes(self) -> list:
        """Axes the controller only simulates (no drive behind them): moves "complete" but
        nothing moves. A driver that cannot tell returns []."""
        return []

    def execute(self, command: str) -> None:
        """Send one controller command as written (used for the home procedure preamble)."""
        raise NotImplementedError("execute not supported by this controller")

    def joystick_on(self) -> None:
        raise NotImplementedError("joystick not supported by this controller")

    def joystick_off(self) -> None:
        raise NotImplementedError("joystick not supported by this controller")

    def close(self) -> None:
        pass


class SimMotion(Motion):
    """In-memory motion controller. Moves complete instantly (or after `move_time_s`)."""

    def __init__(self, axes=("X", "Y", "Z", "U"), start=None, move_time_s=0.0):
        self.axes = tuple(axes)
        self._pos = {a: 0.0 for a in self.axes}
        if start:
            self._pos.update(start)
        self._enabled = {a: False for a in self.axes}
        self._homed = {a: False for a in self.axes}
        self._fault = {a: 0 for a in self.axes}
        self.estop = False
        self.move_time_s = move_time_s
        self.history = []                  # every command, for tests and dry-run review
        # realtime=True: moves take (distance / speed / speed_scale) seconds, positions() is
        # interpolated, wait_done() waits and abort() stops where the axis is (for routines that
        # watch a sensor while moving, e.g. lowering until the compression sensor trips)
        self.realtime = False
        self.speed_scale = 1.0
        self.settle_error = 0.0            # realtime: feedback stops this far from the target (a real servo)
        self._seg = {}                     # axis -> (start, end, t0, duration)

    def _log(self, *cmd):
        self.history.append(cmd)

    def _now(self, a):
        seg = self._seg.get(a)
        if seg is None:
            return self._pos[a]
        p0, p1, t0, dur = seg
        f = 1.0 if dur <= 0 else min(1.0, (time.monotonic() - t0) / dur)
        if f >= 1.0:
            del self._seg[a]
            return p1
        return p0 + (p1 - p0) * f

    def positions(self):
        if self.realtime:
            out = {a: self._now(a) for a in self.axes}
            if self.settle_error:
                out = {a: (v if a in self._seg else v + self.settle_error) for a, v in out.items()}
            return out
        return dict(self._pos)

    def status(self):
        pos = self.positions()
        return {a: AxisState(pos[a], self._enabled[a], self._homed[a], self._fault[a], a in self._seg)
                for a in self.axes}

    def estop_active(self):
        return self.estop

    def enable(self, axes):
        for a in axes:
            self._enabled[a] = not self.estop
        self._log("enable", tuple(axes))

    def disable(self, axes):
        for a in axes:
            self._enabled[a] = False
        self._log("disable", tuple(axes))

    def home(self, axes):
        for a in axes:
            if not self._enabled[a]:
                raise RuntimeError("sim: home %s while disabled" % a)
            self._pos[a] = 0.0
            self._homed[a] = True
        self._log("home", tuple(axes))

    def acknowledge_faults(self):
        self._fault = {a: 0 for a in self.axes}
        self._log("ack",)

    def move_abs(self, targets, speed):
        for a in targets:
            if not self._enabled[a]:
                raise RuntimeError("sim: move %s while disabled" % a)
        self._log("move_abs", dict(targets), speed)
        if self.realtime:
            now = time.monotonic()
            start = {a: self._now(a) for a in targets}
            dist = max(abs(float(targets[a]) - start[a]) for a in targets) if targets else 0.0
            dur = dist / (float(speed) * self.speed_scale) if speed else 0.0
            for a in targets:
                self._seg[a] = (start[a], float(targets[a]), now, dur)
                self._pos[a] = float(targets[a])
            return
        if self.move_time_s:
            time.sleep(self.move_time_s)
        self._pos.update(targets)

    def wait_done(self, axes, timeout_s=60.0):
        self._log("wait", tuple(axes))
        if self.realtime:
            end = time.monotonic() + timeout_s
            while any(a in self._seg for a in axes) and time.monotonic() < end:
                for a in list(axes):
                    self._now(a)
                time.sleep(0.001)

    def abort(self, axes=None):
        self._log("abort", tuple(axes) if axes else None)
        for a in (axes or self.axes):
            if a in self._seg:
                self._pos[a] = self._now(a)
                self._seg.pop(a, None)

    def get_home_speed(self, axis):
        return getattr(self, "_home_speed", {}).get(axis, 45.0 if axis == "U" else 50.0)

    def set_home_speed(self, axis, speed):
        if not hasattr(self, "_home_speed"):
            self._home_speed = {}
        self._home_speed[axis] = float(speed)
        self._log("home_speed", axis, float(speed))

    def execute(self, command):
        self._log("execute", command)

    def joystick_on(self):
        self._log("joystick_on",)

    def joystick_off(self):
        self._log("joystick_off",)
