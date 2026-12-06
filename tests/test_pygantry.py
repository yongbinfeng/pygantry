import math
import os

import numpy as np
import pytest

from pygantry import config
from pygantry.camera import apply_screen
from pygantry.dispenser import (ACK, DispenserError, SimUltimusTransport, Ultimus, checksum, decode,
                                encode)
from pygantry.gantry import Gantry
from pygantry.safety import SafetyError

# ------------------------------------------------------------------ config


def test_config_reads_ttu_files(cfg):
    assert cfg.sensors.module == "cDAQ1Mod5"
    assert len(cfg.sensors.used()) == 15
    assert len({n for n, _ in cfg.sensors.used()}) == 15          # duplicate names kept apart
    assert cfg.sensors.channel("Compression Sensor") == 30
    assert cfg.valves.module == "cDAQ1Mod1"
    assert cfg.valves.channel("Tool Primary Valve") == 21
    assert len(cfg.valves.used()) == 14
    assert cfg.dispenser_port == "COM3"
    assert (cfg.screen_rotation, cfg.screen_mirror) == (180.0, "None")
    assert cfg.axes["y"].name == "Y" and cfg.axes["z"].max_speed <= 30


def test_limits_vs_controller_limits(cfg):
    # The controller's soft limits are UCSB's. At TTU, X runs positive from home (left end)
    # to the right (operator, 2026-11-11; TTU fiducials sit at X 123-440 mm), so pygantry's
    # X range is the controller's mirrored. Z is the same at TTU: it homes at the top and
    # runs positive (down) to 90 mm (operator: safe over all parts of the table).
    controller = {"Y": (-0.1, 1250.1)}
    for k, a in cfg.axes.items():
        if a.name in controller:
            lo, hi = controller[a.name]
            assert lo <= a.low < a.high <= hi
    assert (cfg.axes["x"].low, cfg.axes["x"].high) == (0.0, 1250.0)
    assert (cfg.axes["z"].low, cfg.axes["z"].high) == (0.0, 90.0)


# ------------------------------------------------------------------ dispenser protocol


def test_frame_matches_labview_driver_example():
    # Format Str.vi example: "EJ  " -> STX "04EJ  CD" ETX ; success reply STX "02A02D" ETX
    assert encode("EJ  ") == b"\x0204EJ  CD\x03"
    assert decode(b"\x0202A02D\x03") == "A0"
    assert decode(b"\x0202A22B\x03") == "A2"
    assert checksum(b"04EJ  ") == "CD"


def test_bad_checksum_rejected():
    with pytest.raises(DispenserError):
        decode(b"\x0202A02E\x03")


def test_client_against_simulated_unit():
    t = SimUltimusTransport()
    u = Ultimus(t)
    assert u.ping()
    u.set_pressure_raw(250)
    assert t.pressure_raw == 250 and t.commands[-1] == "PS  0250"
    u.toggle_dispense()
    assert t.dispensing
    u.toggle_dispense()
    assert not t.dispensing
    assert "0250" in u.read_dispense_parameters()


# ------------------------------------------------------------------ safety: dry-run and arming


def test_hardware_style_default_is_dry_run(cfg):
    cfg.travel_z = None                        # no travel lift: max_step applies at any height
    g = Gantry.simulated(cfg, dry_run=True)
    g.move(x=40, y=10)                        # checked, planned, not sent
    assert g.plan[-1][0] == "move"
    assert not any(c[0] == "move_abs" for c in g.motion.history)
    assert g.positions()["x"] == 40           # planned position is tracked for the next check
    with pytest.raises(SafetyError, match="max_step"):
        g.move(x=100)                          # 60 mm from the planned position
    g.valve("Tool Primary Valve", True)
    assert g.io.valve_state["Tool Primary Valve"] is False


def test_dry_run_still_applies_limits(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    with pytest.raises(SafetyError):
        g.move(x=-50)                          # X low limit is 0
    with pytest.raises(KeyError):
        g.valve("No Such Valve", True)


def test_not_armed_refuses_everything(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    for action in (lambda: g.enable(), lambda: g.home(), lambda: g.move(x=1),
                   lambda: g.valve("Tool Primary Valve", True), lambda: g.toggle_dispense()):
        with pytest.raises(SafetyError):
            action()
    assert g.motion.history == [] and g.io.history == []


def test_move_needs_enabled_and_homed(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm()
    with pytest.raises(SafetyError, match="not enabled"):
        g.move(x=1)
    g.enable()
    with pytest.raises(SafetyError, match="not homed"):
        g.move(x=1)


def test_compression_sensor_is_inverted(sim):
    # TTU: ON at rest, OFF when pressed
    sim.io.sensor_state["Compression Sensor"] = True
    assert not sim.compression_pressed()
    sim.io.sensor_state["Compression Sensor"] = False
    assert sim.compression_pressed()


def test_home_runs_ttu_procedure_in_order(sim):
    # G90 / G54 X0 Y0 Z0 U0 / HOME Z / G1 U2 / HOME X U Y / G1 U90
    seq = [c for c in sim.motion.history if c[0] in ("execute", "home", "move_abs")]
    assert seq[0] == ("execute", "G90")
    assert seq[1] == ("execute", "G54 X0 Y0 Z0 U0")
    assert seq[2] == ("home", ("Z",))
    assert seq[3] == ("move_abs", {"U": 2.0}, 30.0)               # 30 deg/s (was 5 for the first live runs)
    assert seq[4] == ("home", ("X", "U", "Y"))                  # together, in one command
    assert seq[5] == ("move_abs", {"U": 90.0}, 30.0)
    assert sim.positions()["u"] == 90.0
    assert [c for c in sim.motion.history if c[0] == "home_speed"] == []   # controller's own HomeSpeed


def test_home_speed_restored_after_failure(cfg):
    cfg.home_speeds = {"u": 5.0}                              # a temporary HomeSpeed, as used before
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable()
    real_home = g.motion.home

    def failing_home(names):
        if "X" in names:
            raise RuntimeError("drive fault during HOME X U Y")
        real_home(names)
    g.motion.home = failing_home
    with pytest.raises(RuntimeError):
        g.home()
    assert g.motion.get_home_speed("U") == 45.0                # back to the controller value


def test_home_dry_run_only_plans(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    g.home()
    assert [p[0] for p in g.plan] == ["execute", "execute", "home", "move", "home", "move"]
    assert g.plan[3] == ("move", {"u": 2.0}, 30.0)
    assert g.motion.history == []


def test_home_needs_enabled_axes(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm()
    with pytest.raises(SafetyError, match="not enabled"):
        g.home()
    assert g.motion.history == []


def test_home_stops_on_estop(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable()
    g.motion.estop = True
    with pytest.raises(SafetyError, match="e-stop"):
        g.home()
    assert not any(c[0] in ("home", "execute") for c in g.motion.history)


# ------------------------------------------------------------------ safety: limits


def test_allowed_move_reaches_target(sim):
    sim.move(x=10, y=20, speed=50)
    p = sim.positions()
    assert (p["x"], p["y"]) == (10, 20)


def test_soft_limits(sim):
    with pytest.raises(SafetyError, match="below limit"):
        sim.move(x=-1.0)
    with pytest.raises(SafetyError, match="above limit"):
        sim.move(x=1251.0)
    with pytest.raises(SafetyError, match="below limit"):
        sim.move(z=-200)


def test_speed_cap(sim):
    with pytest.raises(SafetyError, match="speed"):
        sim.move(z=1, speed=35)               # Z capped at 30 mm/s (the controller's Z clamp)
    with pytest.raises(SafetyError, match="speed"):
        sim.move(x=1, speed=0)


def test_max_step(sim):
    sim.cfg.travel_z = None                   # max_step guards XY at working height (no travel lift)
    with pytest.raises(SafetyError, match="max_step"):
        sim.move(x=60, y=0)                   # 60 mm > 50 mm
    sim.move(x=40, y=0)
    sim.move(x=80, y=0)                       # two shorter moves are fine


def test_long_xy_at_travel_height_is_one_move(sim):
    """XY travel is stable (operator 2026-11-12): with the head up at the travel height, a long
    XY move goes in one move at the normal speed."""
    n = len(sim.motion.history)
    sim.move(x=370.0, y=60.0)                 # Z is 0 = travel height
    moves = [c[1] for c in sim.motion.history[n:] if c[0] == "move_abs"]
    assert moves == [{"X": 370.0, "Y": 60.0}]


def test_long_xy_from_travel_height_down_to_a_fiducial_is_a_travel(sim):
    """2026-11-21: from the travel height, Go to a fiducial's X, Y and focus Z was one coordinated
    move (a long diagonal descent). Now: XY at the travel height first, then Z straight down."""
    assert sim.plan_move({"x": 370.0, "y": 60.0, "z": 30.0}) == [{"x": 370.0, "y": 60.0}, {"z": 30.0}]
    n = len(sim.motion.history)
    sim.move(x=370.0, y=60.0, z=30.0)
    moves = [c[1] for c in sim.motion.history[n:] if c[0] == "move_abs"]
    assert moves == [{"X": 370.0, "Y": 60.0}, {"Z": 30.0}]
    # short moves stay one coordinated move (fine positioning at working height)
    assert sim.plan_move({"x": 370.5, "y": 60.0, "z": 30.2}) == [{"x": 370.5, "y": 60.0, "z": 30.2}]


def test_nan_target_refused(sim):
    with pytest.raises(SafetyError, match="not a number"):
        sim.move(x=float("nan"))


def test_z_safe_interlock_ttu_z_down(cfg):
    assert cfg.z_up_sign == -1                 # TTU: Z+ is down
    cfg.z_safe = 5.0
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    g.move(x=1)                                # Z = 0 is the top: above the safe height
    g.move(z=10)                               # Z alone may go below the safe height
    with pytest.raises(SafetyError, match="safe height"):
        g.move(x=2)
    with pytest.raises(SafetyError, match="safe height"):
        g.move(x=2, z=6)                       # ending below it is refused too
    g.move(z=5)
    g.move(x=2)


def test_z_safe_interlock_z_up(cfg):
    cfg.z_up_sign = 1                          # UCSB convention: Z+ is up
    cfg.z_safe = 5.0
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm(); g.enable(); g.home()
    with pytest.raises(SafetyError, match="safe height"):
        g.move(x=1)                            # Z = 0 is below 5 when Z+ is up
    g.move(z=10)
    g.move(x=1)


def test_estop_blocks_arm_and_moves(sim):
    sim.motion.estop = True
    with pytest.raises(SafetyError, match="e-stop"):
        sim.move(x=1)
    sim.disarm()
    with pytest.raises(SafetyError, match="e-stop"):
        sim.arm()


def test_light_curtain(cfg):
    cfg.light_curtain_sensor = "Region Sensors [0]"
    g = Gantry.simulated(cfg, dry_run=False)
    with pytest.raises(SafetyError, match="light curtain"):
        g.arm()
    g.io.sensor_state["Region Sensors [0]"] = True
    g.arm()


def test_abort_disarms(sim):
    sim.abort()
    assert not sim.armed
    assert sim.motion.history[-1][0] == "abort"
    with pytest.raises(SafetyError):
        sim.move(x=1)


def test_abort_ends_the_job_even_after_arm(sim):
    """2026-12-06 live: ABORT while a run computed (no motion), Arm pressed, and the run went on.
    A job that saw an ABORT is refused for good; another thread, and the next job, are not."""
    import threading
    sim.begin_job()
    sim.move(x=1)
    sim.abort()
    sim.arm()                                      # armed again before the job's next command
    assert sim.job_aborted and not sim.armed       # as the job sees it
    with pytest.raises(SafetyError, match="ABORT was pressed"):
        sim.move(x=2)
    with pytest.raises(SafetyError, match="ABORT was pressed"):
        sim.valve("Tool Primary Valve", True)
    seen = []
    t = threading.Thread(target=lambda: seen.append((sim.armed, sim.job_aborted)))
    t.start(); t.join()
    assert seen == [(True, False)]                 # the GUI's own thread: armed
    sim.end_job()
    sim.begin_job()                                # the next step moves
    sim.move(x=2)
    sim.end_job()
    assert sim.positions()["x"] == pytest.approx(2)


# ------------------------------------------------------------------ camera + fiducial_vision in simulation


def test_apply_screen_rotation():
    a = np.arange(6, dtype=np.uint8).reshape(2, 3)
    assert (apply_screen(a, 180, "None") == a[::-1, ::-1]).all()
    assert (apply_screen(a, 0, "Vertical") == a[::-1, :]).all()


def test_sim_camera_and_fiducial_vision_find_the_tray_dot(cfg):
    """Full loop in simulation: real new-camera tray image, gantry moves, fiducial_vision locates."""
    import cv2
    from fiducial_vision import config as fv_config
    from fiducial_vision.calibration import Calibration
    from fiducial_vision.detect import detect
    from fiducial_vision.measure import locate

    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    A = 0.0034 * np.array([[-1.0, 0.0], [0.0, 1.0]])          # 3.4 um/px, X mirrored like the 180 deg view
    cfg.max_step = None                                       # long approach moves in this test
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=A, scene_origin=(500.0, 500.0))
    g.arm(); g.enable(); g.home()
    g.move(x=501.0, y=500.5)                                 # near the dot, ~1.1 mm off
    feat = fv_config.get_feature("Assembly Tray Circle")
    d0 = detect(scene, feat)
    truth = np.array([500.0, 500.0]) + A.dot([d0.x - 1296.0, d0.y - 972.0])
    cal = Calibration(A, [1296.0, 972.0], [2592, 1944], rms_um=0.1, n_points=9)
    p = g.positions()
    r = locate(g.grab(), "Assembly Tray Circle", p["x"], p["y"], cal=cal)
    assert r["found"], r["message"]
    assert 1000 * np.hypot(r["fid_x"] - truth[0], r["fid_y"] - truth[1]) < 3.0
    g.move(x=r["fid_x"], y=r["fid_y"])                        # go there; dot now under crosshair
    d = detect(g.grab(), feat)
    assert abs(d.x - 1296.0) < 1.0 and abs(d.y - 972.0) < 1.0


# ------------------------------------------------------------------ real hardware, READ-ONLY


@pytest.mark.hardware
def test_hardware_read_only():
    with Gantry.hardware(dry_run=True) as g:
        pos = g.positions()
        assert set(pos) == {"x", "y", "z", "u"}
        st = g.status()
        assert all(hasattr(s, "homed") for s in st.values())
        assert isinstance(g.estop_active(), bool)
        assert len(g.sensors()) == 15
        assert g.compression_pressed() is False        # nothing touching the tool at rest
        assert g.motion.get_home_speed("U") > 0          # read-only parameter access works
        img = g.grab()
        assert img.shape == (1944, 2592)
        assert g.dispenser.ping()
        g.move(x=pos["x"] + 1.0)                       # dry-run: checked and planned only
        assert g.plan[-1][0] == "move"


# ------------------------------------------------------------------ A3200 driver dispatch (no hardware)


class _FakeMotionCmds:
    def __init__(self):
        self.calls = []
        self.Setup = type("S", (), {"Absolute": lambda s: self.calls.append(("Absolute",))})()

    def MoveAbs(self, axis, pos, speed):
        self.calls.append(("MoveAbs", str(axis), float(pos), float(speed)))

    def Linear(self, axes, pos, speed):
        self.calls.append(("Linear", [str(a) for a in axes], [float(p) for p in pos], float(speed)))


def _fake_a3200():
    from pygantry.drivers import a3200
    a3200._load()                                    # loads the .NET types only; does not connect
    m = object.__new__(a3200.A3200Motion)
    m.axes = ("X", "Y", "Z", "U")
    cmds = _FakeMotionCmds()
    m.ctrl = type("C", (), {"Commands": type("K", (), {"Motion": cmds})()})()
    return m, cmds


def test_single_axis_moves_use_moveabs_with_speed():
    # live finding: rotary-only Linear ignored the speed (U ran at its 45 deg/s default)
    m, cmds = _fake_a3200()
    m.move_abs({"U": 90.0}, 5.0)
    m.move_abs({"Z": -1.0}, 10.0)
    assert cmds.calls == [("MoveAbs", "U", 90.0, 5.0), ("MoveAbs", "Z", -1.0, 10.0)]


def test_multi_axis_moves_use_linear_and_refuse_rotary():
    m, cmds = _fake_a3200()
    m.move_abs({"X": -1.0, "Y": 2.0}, 50.0)
    assert cmds.calls[-1] == ("Linear", ["X", "Y"], [-1.0, 2.0], 50.0)
    with pytest.raises(ValueError, match="rotary"):
        m.move_abs({"X": -1.0, "U": 10.0}, 5.0)


def test_guard_refuses_mixed_rotary_move(sim):
    with pytest.raises(SafetyError, match="rotary"):
        sim.move(x=1, u=10, speed=5)


def test_failed_move_is_logged(sim, monkeypatch):
    def boom(targets, speed):
        raise RuntimeError("drive fault")
    monkeypatch.setattr(sim.motion, "move_abs", boom)
    with pytest.raises(RuntimeError):
        sim.move(x=1)
    from pygantry import gantry
    path = gantry.LOG_DIR                      # a temporary folder in tests (conftest)
    newest = max((os.path.join(path, f) for f in os.listdir(path)), key=os.path.getmtime)
    assert "move FAILED" in open(newest, encoding="utf-8").read().splitlines()[-1]


def test_jog_labels_match_ttu_directions():
    from pygantry.apps.jogcam import jog_label
    assert jog_label("x", 1).startswith("X+ right") and jog_label("x", -1).startswith("X− left")
    assert jog_label("y", 1).startswith("Y+ toward you") and jog_label("y", -1).startswith("Y− back")
    assert jog_label("z", 1).startswith("Z+ down") and jog_label("z", -1).startswith("Z− up")


# ------------------------------------------------------------------ travel order and confirmation

def _moves(g):
    return [c[1] for c in g.motion.history if c[0] == "move_abs"]


def test_long_xy_move_goes_z_up_then_xy_then_z_back(sim):
    sim.move(z=50.0)
    n = len(_moves(sim))
    sim.move(x=20.0, y=10.0)                   # 22 mm with the head down at Z 50
    assert _moves(sim)[n:] == [{"Z": 0.0}, {"X": 20.0, "Y": 10.0}, {"Z": 50.0}]


def test_fine_xy_move_stays_at_height(sim):
    sim.move(z=50.0)
    n = len(_moves(sim))
    sim.move(x=0.5)                            # 0.5 mm: a fine move, no lift
    assert _moves(sim)[n:] == [{"X": 0.5}]


def test_plan_and_describe_show_every_step(sim):
    sim.move(z=40.0)
    steps = sim.plan_move({"x": 120.0, "y": 5.0, "z": 30.0}, travel=True, chunk=True)
    assert steps == [{"z": 0.0}, {"x": 120.0, "y": 5.0}, {"z": 30.0}]      # Z up, XY in one move, Z down
    text = sim.describe(steps)
    assert "now " in text and "Z up" in text and "Z down" in text and "XY 120.104 mm" in text
    rows = text.splitlines()[1:]
    assert len(rows) == 4 and all(r.count(",") >= 3 for r in rows)          # one (x, y, z, u) per waypoint


def test_cancel_sends_nothing(sim):
    from pygantry.safety import Cancelled
    sim.confirm_fn = lambda title, text: False
    n = len(_moves(sim))
    with pytest.raises(Cancelled):
        sim.confirm("Go to", "test")
    assert len(_moves(sim)) == n


def test_dry_run_does_not_ask(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    g.confirm_fn = lambda title, text: (_ for _ in ()).throw(AssertionError("asked in dry-run"))
    g.confirm("Go to", "test")                 # nothing moves in dry-run: no question


def test_no_dispenser_refuses_dispense_commands(sim):
    from pygantry.safety import SafetyError
    sim.dispenser = None                       # e.g. COM3 held by LabVIEW at start
    with pytest.raises(SafetyError, match="dispenser not connected"):
        sim.toggle_dispense()
    with pytest.raises(SafetyError, match="dispenser not connected"):
        sim.set_pressure_raw(100)


# ------------------------------------------------------------------ vacuum and camera settings

def test_all_valves_off_works_without_arm_and_reads_back(cfg):
    g = Gantry.simulated(cfg, dry_run=False)
    g.io.valve_state["Tool Primary Valve"] = True       # e.g. left on by another program
    g.all_valves_off()                                   # not armed: still allowed (the safe direction)
    assert not any(g.valves().values())
    with pytest.raises(SafetyError, match="not armed"):
        g.valve("Tool Primary Valve", True)              # turning one ON needs Arm
    g.arm()
    g.valve("Tool Primary Valve", True)
    assert g.valves()["Tool Primary Valve"] is True


def test_all_valves_off_in_dry_run_only_plans(cfg):
    g = Gantry.simulated(cfg, dry_run=True)
    g.all_valves_off()
    assert g.plan[-1] == ("all_valves_off",) and g.io.history == []


def test_camera_settings_per_feature(cfg):
    import numpy as np
    g = Gantry.simulated(cfg, dry_run=False, scene=np.zeros((1944, 2592), np.uint8),
                         mm_per_px=0.00044246 * np.eye(2))
    assert g.apply_camera_for("Hexaboard FD")["exposure_us"] == 50000      # like LabVIEW 'HB circ'
    assert g.apply_camera_for("Assembly Tray Circle")["exposure_us"] == 15000           # tray: 15 ms
    assert g.apply_camera_for("LD Sensor Fiducial")["exposure_us"] == 5000              # silicon: 5 ms (operator, 12-03)
    assert g.apply_camera_for("Hexaboard FD")["exposure_us"] == 50000                   # hexaboard: 50 ms
    assert g.set_camera(exposure_us=30000, gain=2.0) == {"exposure_us": 30000.0, "gain": 2.0}
    assert g.cam_settings["gain"] == 2.0


def test_every_valve_has_its_vacuum_sensor(cfg):
    from pygantry.apps.jogcam import vacuum_sensor_for
    sensors = [n for n, _ in cfg.sensors.used()]
    pairs = {v: vacuum_sensor_for(v, sensors) for v, _ in cfg.valves.used()}
    assert all(pairs.values()), pairs
    assert pairs["Tool Primary Valve"] == "Tool Primary Sensor"
    # two trays side by side: pos 3 / pos 4 are the second tray's pos 1 / pos 2
    assert pairs["Region 2 pos 3 Si/PCB vac"] == "Region 2 pos 1 Si/PCB sensor [line 17]"
    assert pairs["Region 2 pos 4 Si/PCB vac"] == "Region 2 pos 2 Si/PCB sensor [line 20]"


def test_travel_speeds_as_labview(sim):
    """Routine travels (Go to TF/BF, component fiducials): LabVIEW's ClearXYZTheta Go at 300 mm/s
    for XY, Z up 30 (Clear.vi, controller clamp), Z down 15."""
    assert sim.cfg.travel_xy_speed == 300.0
    sim._move_now({"z": 60.0})
    n0 = len(sim.motion.history)
    sim.travel_to(400.0, 700.0, 80.0)
    moves = [(tuple(sorted(e[1])), e[2]) for e in sim.motion.history[n0:] if e[0] == "move_abs"]
    assert moves == [(("Z",), 30.0), (("X", "Y"), 300.0), (("Z",), 15.0)]
    n0 = len(sim.motion.history)
    sim.jog("x", 1.0)                                          # jogs keep the default speed
    assert [e[2] for e in sim.motion.history[n0:] if e[0] == "move_abs"] == [50.0]


def test_long_travel_with_z_encoder_noise(sim):
    """Live 2026-11-14: right after homing, Z read a hair below 0 (encoder noise) and a long
    travel (Go to FD1, 1355 mm) was refused as longer than max_step_mm. A few um below the
    travel height still counts as at the travel height."""
    sim.motion._pos["Z"] = 0.00002                        # Z+ is down at TTU: 20 nm below the top
    sim.travel_to(1065.27, 837.81, 63.75)
    assert sim.positions()["x"] == pytest.approx(1065.27) and sim.positions()["z"] == pytest.approx(63.75)
    sim.motion._pos["Z"] = 0.5                            # clearly below the top: Z goes up first
    steps = sim.travel_steps(100.0, 100.0, 60.0)
    assert steps[0] == {"z": 0.0}


def test_exposure_series_saves_images_and_restores_the_camera(cfg, tmp_path):
    """No motion: one image per (exposure, gain), each through the detector; the camera's own
    settings come back afterwards."""
    import cv2
    from pygantry import fiducials
    scene = cv2.imread(os.path.join(fiducials.config_mod.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_hexfd.png"),
                       cv2.IMREAD_GRAYSCALE)
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=np.diag([0.00044, 0.00044]),
                         scene_origin=(0.0, 0.0))
    g.set_camera(exposure_us=50000, gain=2.0)
    n0 = len(g.motion.history)
    folder, rows = fiducials.exposure_series(g, "Hexaboard FD", out_dir=str(tmp_path))
    assert len(rows) == len(fiducials.SERIES)
    assert sorted(os.listdir(folder)) == sorted([r["file"] for r in rows] + ["summary.csv", "info.txt"])
    assert {(r["exposure_ms"], r["gain"]) for r in rows} == set(fiducials.SERIES)
    assert g.camera_settings() == {"exposure_us": 50000.0, "gain": 2.0}
    assert len(g.motion.history) == n0                       # nothing moved


def test_detect_tries_the_fallback_camera_settings(cfg, monkeypatch):
    """Hexaboards are lit from below through the tray, so a hole's brightness depends on where
    it sits: not found with 50 ms / gain 2, the fallbacks are tried and the one that finds it
    is kept for that fiducial's Center/Record; nothing found -> back to the feature's own."""
    from pygantry import fiducials
    from fiducial_vision.detect import Detection
    g = Gantry.simulated(cfg, dry_run=False, scene=np.zeros((1944, 2592), np.uint8),
                         mm_per_px=0.00044246 * np.eye(2))
    seen = []

    def fake(img, feat, want=(100000.0, 2.0)):
        st = g.camera_settings()
        seen.append((st["exposure_us"], st["gain"]))
        return Detection((st["exposure_us"], st["gain"]) == want, 10.0, 20.0, 0.9, message="dim")

    monkeypatch.setattr(fiducials, "fv_detect", fake)
    det, _ = fiducials.detect(g, "Hexaboard FD")
    assert det.found and det.extra["camera"] == {"exposure_us": 100000, "gain": 2.0}
    assert seen == [(50000.0, 2.0), (50000.0, 1.0), (100000.0, 2.0)]      # own, then the fallbacks in order
    assert g.camera_choice == ("Hexaboard FD", {"exposure_us": 100000, "gain": 2.0})
    assert g.apply_camera_for("Hexaboard FD") == {"exposure_us": 100000.0, "gain": 2.0}   # kept for Center
    assert g.apply_camera_for("Assembly Tray Circle")["exposure_us"] == 15000             # other features: own
    # nothing found with any: the feature's own setting again
    monkeypatch.setattr(fiducials, "fv_detect", lambda img, feat: Detection(False, message="rough"))
    det, _ = fiducials.detect(g, "Hexaboard FD")
    assert not det.found and g.camera_choice is None
    # back to where a new fiducial starts: the last setting that found this feature (2026-11-25:
    # not the feature's own 15 ms every time)
    assert g.camera_settings() == {"exposure_us": 100000.0, "gain": 2.0}
    g.good_camera = None
    assert g.apply_camera_for("Hexaboard FD") == {"exposure_us": 50000.0, "gain": 2.0}   # none: its own
    g.good_camera = {"Hexaboard FD": {"exposure_us": 100000, "gain": 2.0}}
    # a new fiducial: today's setting that found this feature is tried first (2026-11-25: after a
    # restart CH1 was found at the feature's own 15 ms at the picture's edge, then lost at the centre)
    monkeypatch.setattr(fiducials, "fv_detect", fake)
    seen.clear()
    det, _ = fiducials.detect(g, "Hexaboard FD")
    assert det.found and seen == [(100000.0, 2.0)]
    assert g.camera_choice == ("Hexaboard FD", {"exposure_us": 100000, "gain": 2.0})
    # settings set by hand: only those
    g.set_camera(exposure_us=20000, gain=3.0)
    g.camera_manual = True
    seen.clear()
    monkeypatch.setattr(fiducials, "fv_detect", fake)
    det, _ = fiducials.detect(g, "Hexaboard FD")
    assert not det.found and seen == [(20000.0, 3.0)]


def test_center_finds_the_fiducial_again_with_another_exposure(cfg, monkeypatch):
    """2026-11-25: CH1 found at 15 ms near the picture's edge; after the centring move it was
    overexposed at the centre ("not centered after 1 moves (nan um off)"). Lost after a move,
    Center now tries the other exposures once and goes on."""
    from pygantry import fiducials
    from fiducial_vision.detect import Detection
    g = Gantry.simulated(cfg, dry_run=False, scene=np.zeros((1944, 2592), np.uint8),
                         mm_per_px=0.00044246 * np.eye(2))
    seen = lambda: (g.camera_settings()["exposure_us"], g.camera_settings()["gain"])
    g.arm(); g.enable(); g.home()
    g.move(z=0.0); g.move(x=50.0, y=50.0)
    good = (100000.0, 2.0)
    p0 = g.positions()
    target = (p0["x"] + 0.25, p0["y"] + 0.1)

    class M:
        @staticmethod
        def locate(img, feature, x, y, cal=None):            # seen at the edge with any setting
            return {"found": True, "fid_x": target[0], "fid_y": target[1]}

        @staticmethod
        def confirm(img, feature, x, y, tol_um=None, cal=None):
            if seen() != good:
                return {"found": False, "ok": False}
            return {"found": True, "ok": True, "offset_um": 1000 * math.hypot(x - target[0], y - target[1])}

    monkeypatch.setattr(fiducials, "measure", M)
    monkeypatch.setattr(fiducials, "fv_detect", lambda img, feat: Detection(seen() == good, 1.0, 2.0, 0.8, message="x"))
    r = fiducials.center(g, "Hexaboard FD", cal=object())
    assert r["ok"] and r["iterations"] == 1 and r["offset_um"] < 1
    assert g.camera_choice == ("Hexaboard FD", {"exposure_us": 100000, "gain": 2.0})


def test_view_draws_the_expected_fiducial_size_at_the_crosshair():
    """A guide for centering by eye: the fiducial's expected radius around the crosshair."""
    from pygantry.view import render
    img = np.zeros((1944, 2592), np.uint8)
    plain = render(img, (1296.0, 972.0), width=960)
    out = render(img, (1296.0, 972.0), width=960, guide_r_px=470)
    s = 960 / 2592.0
    d = 470 * s / 2 ** 0.5                                   # at 45 deg: off the crosshair lines
    x, y = int(round(1296 * s + d)), int(round(972 * s + d))
    assert out[y - 1:y + 2, x - 1:x + 2].max() > 0 and plain[y - 1:y + 2, x - 1:x + 2].max() == 0


def test_virtual_axes_block_arm(cfg):
    """Live 2026-11-14: the A3200 came up without its drives (all axes Virtual); moves and homes
    'completed' at once while the gantry stood still. Arm refuses then; the simulator is exempt."""
    g = Gantry.simulated(cfg, dry_run=False)
    g.motion.virtual_axes = lambda: ["X", "Z"]
    g.arm()                                            # the simulator: no drives expected
    g.disarm()
    g.is_simulated = False                             # as on the gantry
    with pytest.raises(SafetyError, match="X, Z as VIRTUAL"):
        g.arm()
    assert not g.armed
    g.motion.virtual_axes = lambda: (_ for _ in ()).throw(RuntimeError("no controller"))
    with pytest.raises(SafetyError, match="could not read"):
        g.arm()
    g.motion.virtual_axes = lambda: []                 # drives found
    g.arm()
    assert g.armed


def _stuck(sim):
    """The controller call never returns (live 2026-11-14: E-stop during a Z move)."""
    import threading
    release = threading.Event()
    sim.motion.wait_done = lambda axes, timeout_s=60.0: release.wait(30)
    return release


@pytest.mark.parametrize("cause", ["estop", "abort", "fault"])
def test_stuck_move_is_given_up(sim, cause):
    import threading
    import time
    release = _stuck(sim)
    try:
        def trigger():
            if cause == "estop":
                sim.motion.estop = True
            elif cause == "abort":
                sim.abort()
            else:
                sim.motion._fault["Z"] = 2048
        threading.Timer(0.3, trigger).start()
        t0 = time.monotonic()
        with pytest.raises(SafetyError, match={"estop": "E-stop", "abort": "ABORT",
                                               "fault": "axis fault Z 2048"}[cause]):
            sim.move(z=5)
        assert time.monotonic() - t0 < 2.0                  # not the 120 s timeout, not forever
        assert not sim.armed                                # Arm again consciously
        if cause != "abort":
            assert any(c[0] == "abort" for c in sim.motion.history)  # the axes were stopped too
    finally:
        release.set()


def test_stuck_move_times_out(sim):
    import time
    release = _stuck(sim)
    try:
        t0 = time.monotonic()
        with pytest.raises(SafetyError, match="not done within 0 s"):
            sim._move_now({"z": 5.0}, timeout_s=0.2)
        assert time.monotonic() - t0 < 3.0 and not sim.armed
    finally:
        release.set()


def test_normal_moves_are_not_delayed_by_the_watch(sim):
    import time
    t0 = time.monotonic()
    for i in range(20):
        sim.move(z=float(i % 3))
    assert time.monotonic() - t0 < 1.0 and sim.armed


def test_focus_uses_every_image_near_the_sharpest():
    """Gary_the_gantry 2026-11-25, hexaboard comp1 pos2 FD1 (a flat curve): the 0.05 mm steps read
    23.8 / 23.8 / 23.3, the tie went to the lowest Z and the focus stayed at 63.5256, below the
    peak the 0.1 mm steps showed. One parabola through all the images near the sharpest."""
    from pygantry import fiducials
    flat = [(63.5089, 22.7), (63.6089, 24.4), (63.7089, 16.1), (63.8089, 13.2), (63.9089, 12.3),
            (63.5256, 23.8), (63.5756, 23.8), (63.6256, 23.3)]
    assert 63.56 < fiducials._focus_fit(flat, 0.15) < 63.59
    clear = [(63.4205, 47.6), (63.5205, 62.5), (63.6205, 38.5), (63.7205, 19.6), (63.8205, 15.5),
             (63.9205, 13.2), (63.4587, 55.6), (63.5087, 62.5), (63.5587, 55.6)]
    assert abs(fiducials._focus_fit(clear, 0.15) - 63.5087) < 0.005      # a clear peak: the same
    assert fiducials._focus_fit([(1.0, 5.0), (1.05, 6.0), (1.1, 7.0)], 0.15) is None   # still rising: no peak
