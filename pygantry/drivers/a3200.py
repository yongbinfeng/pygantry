"""Aerotech A3200 driver through Aerotech.A3200.dll (.NET) and pythonnet.

Implements pygantry.motion.Motion. This driver does NO safety checking: use it only through
pygantry.gantry.Gantry, which enforces limits, the arm switch and the interlocks.

Verified read-only on the TTU gantry (2026-11-11): connect, diagnostics, parameters.
The motion calls (enable, home, move, abort) first ran on the TTU gantry on 2026-11-11 and
have run in every live session since.
"""
import os
import sys

from ..motion import AxisState, Motion

A3200_BIN = r"C:\Program Files (x86)\Aerotech\A3200\Bin"
_loaded = False


def _load():
    global _loaded, Controller, String, Double, Array, WaitOption
    if _loaded:
        return
    os.environ["PATH"] = A3200_BIN + os.pathsep + os.environ["PATH"]
    if hasattr(os, "add_dll_directory"):
        os.add_dll_directory(A3200_BIN)
    sys.path.append(A3200_BIN)
    import clr
    clr.AddReference("Aerotech.A3200")
    from Aerotech.A3200 import Controller as _C          # noqa: N813
    from Aerotech.A3200.Commands import WaitOption as _W  # noqa: N813
    from System import Array as _A, Double as _D, String as _S
    Controller, WaitOption, Array, Double, String = _C, _W, _A, _D, _S
    _loaded = True


def _names(axes):
    return Array[String](list(axes))


class A3200Motion(Motion):
    def __init__(self, axes=("X", "Y", "Z", "U")):
        _load()
        self.axes = tuple(axes)
        self.ctrl = Controller.Connect()

    # -- read-only
    def _diag(self):
        d = self.ctrl.DataCollection.RetrieveDiagnostics()
        return {ax.AxisName: ax for ax in d.Axes if ax.AxisName in self.axes}

    def positions(self):
        return {name: float(ax.PositionFeedback) for name, ax in self._diag().items()}

    def status(self):
        out = {}
        for name, ax in self._diag().items():
            st, ds = ax.AxisStatus, ax.DriveStatus
            moving = not bool(st.MoveDone)
            fault = int(ax.AxisFault.MaskValue) if hasattr(ax.AxisFault, "MaskValue") else int(ax.AxisFault)
            out[name] = AxisState(float(ax.PositionFeedback), bool(ds.Enabled), bool(st.Homed), fault, moving)
        return out

    def estop_active(self):
        return any(bool(ax.DriveStatus.EmergencyStopInput) for ax in self._diag().values())

    def virtual_axes(self):
        """Axes the A3200 runs as Virtual (no drive found): found live 2026-11-14, after the
        controller came up without its drives, every move and home "completed" at once in
        software (enabled, homed, in position, no fault) while the gantry stood still."""
        return [a.Name for a in self.ctrl.Information.Axes
                if a.Name in self.axes and str(a.AxisType) == "Virtual"]

    def soft_limits(self):
        """Controller soft limits per axis: {name: (low, high)} (0, 0 = none)."""
        out = {}
        for a in self.ctrl.Parameters.Axes:
            if a.AxisName in self.axes:
                lim = a.Limits
                out[a.AxisName] = (float(lim.SoftwareLimitLow.Value), float(lim.SoftwareLimitHigh.Value))
        return out

    # -- actuating (never call directly; go through Gantry)
    def enable(self, axes):
        self.ctrl.Commands.Motion.Enable(_names(axes))

    def disable(self, axes):
        self.ctrl.Commands.Motion.Disable(_names(axes))

    def home(self, axes):
        self.ctrl.Commands.Motion.Home(_names(axes))

    def acknowledge_faults(self):
        self.ctrl.Commands.AcknowledgeAll()

    def _axis_params(self, axis):
        for a in self.ctrl.Parameters.Axes:
            if a.AxisName == axis:
                return a
        raise KeyError("no axis %r on the controller" % axis)

    def get_home_speed(self, axis):
        return float(self._axis_params(axis).Motion.Home.HomeSpeed.Value)

    def set_home_speed(self, axis, speed):
        """Controller HomeSpeed parameter (runtime value; not saved to the parameter file)."""
        self._axis_params(axis).Motion.Home.HomeSpeed.Value = float(speed)

    def execute(self, command):
        """One AeroBasic line on the default task (e.g. "G90"). Blocks until it completes."""
        self.ctrl.Commands.Execute(command)

    ROTARY = ("U", "A")

    def move_abs(self, targets, speed):
        """Single axis -> MoveAbs(axis, position, speed): the speed applies to that axis.
        Several axes -> Linear (coordinated, absolute).

        Found live 2026-11-11: a rotary-only Linear move ignores the speed argument and runs at
        the axis DefaultSpeed (U 45 deg/s; U to 90 deg took 2.6 s instead of 18 s at 5 deg/s).
        Rotary axes are therefore never put in a coordinated Linear move."""
        names = list(targets)
        if len(names) == 1:
            n = names[0]
            self.ctrl.Commands.Motion.MoveAbs(String(n), Double(float(targets[n])), Double(float(speed)))
            return
        if any(n in self.ROTARY for n in names):
            raise ValueError("move rotary axes on their own (got %s): coordinated speed does not apply to them"
                             % ", ".join(names))
        self.ctrl.Commands.Motion.Setup.Absolute()
        self.ctrl.Commands.Motion.Linear(_names(names), Array[Double]([float(targets[n]) for n in names]),
                                         float(speed))

    def wait_done(self, axes, timeout_s=60.0):
        ok = self.ctrl.Commands.Motion.WaitForMotionDone(WaitOption.InPosition, _names(axes), int(timeout_s * 1000))
        if ok is False:
            raise TimeoutError("motion did not finish within %.0f s" % timeout_s)

    def abort(self, axes=None):
        self.ctrl.Commands.Motion.Abort(_names(axes or self.axes))

    # -- hardware joystick, the same AeroBasic commands as LabVIEW Joystick.vi (EXPERIMENTAL)
    JOYSTICK_SETUP = ("JOYSTICK 2D RESET", "JOYSTICK 2D AXISGROUP 0, X, Y", "JOYSTICK 2D AXISGROUP 1, NONE, Z")

    def joystick_on(self):
        import threading
        for cmd in self.JOYSTICK_SETUP:
            self.ctrl.Commands.Execute(cmd)
        # "JOYSTICK 2D ON" runs until joystick mode is ended, so it gets its own thread
        self._joy = threading.Thread(target=self._joystick_run, daemon=True)
        self._joy.start()

    def _joystick_run(self):
        try:
            self.ctrl.Commands.Execute("JOYSTICK 2D ON")
        except Exception:
            pass                                        # ended by abort, as in LabVIEW

    def joystick_off(self):
        self.ctrl.Commands.Motion.Abort(_names([a for a in ("X", "Y", "Z") if a in self.axes]))

    def close(self):
        if getattr(self, "ctrl", None) is not None:
            Controller.Disconnect()
            self.ctrl = None
