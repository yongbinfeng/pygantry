# pygantry

A Python version of the gantry control software, under development. It's its own
repository, separate from the LabVIEW gantry repo (`gantry-main`). That repo stays the
working system and the fallback until pygantry has matched it on real runs.

## Self-contained (2026-11-12)

pygantry doesn't read from or write to the LabVIEW folders. It has its own copies:

```
pygantry/
  assembly_data/     Controllers, Coordinate Data, Glue Pattern Data, Database Config
                     (copied from TTU's LabVIEW, Desktop/GantryDB_newCam_v2, on 2026-11-12,
                     with that day's tray and component fiducial records; no images, no logs,
                     no conn.txt; trimmed 2026-12-04 to the files pygantry reads plus the
                     format notes: Read Me, Legend and CAD Template)
  fiducial_vision/   detection code, settings, TTU camera calibration, tests
```

These copies are what pygantry uses from now on. TTU's own center scripts are in
`assembly_data/Coordinate Data/...` (`Calculate Baseplate Center.py`, `Calculate Component
Center.py`) and are called unchanged. Note: TTU's `Calculate Baseplate Center.py` differs
from the upstream one in gantry-main. TTU's sets pos1/pos2/syringe Z to TF's Z plus the
syringe's OGP Z. `PYGANTRY_ASSEMBLY_DATA` points pygantry at another copy if ever needed.
The files nothing in pygantry reads (second copies such as `TrayN/`, `Original/`, `mod/`,
`CMU_Original/` and old python code, the baseplate and other sensor glue patterns,
`Syringe Coordinates.txt`, `type_at_institutions`) were removed on 2026-12-04. They are
still in git history and in LabVIEW's own copy
(`gantry-main/UCSB-Gantry-HEP-main/Assembly Data`).
The database connection file (`assembly_data/Database Config/conn.txt`) is git-ignored and
isn't copied.

## Environment

This repo has its own virtual environment, `.venv/` (git-ignored). It's 32-bit Python 3.9,
which matches the 32-bit Aerotech, NI-DAQmx and NI-IMAQdx drivers on this PC. Run every
command below from this folder.

```
py -3.9 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
.venv\Scripts\python.exe -m pytest
```

**Close LabVIEW before running anything here.** The DAQ card, the dispenser's serial port
and the camera can only be open in one program at a time.

## Phase 0: hardware reachability (read-only), 2026-11-11

Each script only reads. None of them enables an axis, writes an output, sends a dispense
command or changes a camera setting.

| Script | Hardware | How | Result |
|---|---|---|---|
| `scripts/phase0_a3200.py` | Aerotech A3200 | `Aerotech.A3200.dll` 6.3.3.4 (.NET) through pythonnet: `Connect` → `RetrieveDiagnostics` → `Disconnect` | ✅ axes X, Y, YY (gantry partner), Z, U (°), A (°): positions read; all disabled and not homed, no faults, no e-stop |
| `scripts/phase0_daq.py` | NI cDAQ-9178 | `nidaqmx`: digital inputs only, on the lines listed in `Sensors.txt` (cDAQ1Mod5, NI 9403) | ✅ all 15 sensor lines read. `Compression Sensor` reads ON when idle |
| `scripts/phase0_dispenser.py` | Nordson EFD Ultimus V | `pyserial` on COM3, 115200 8N1: sends ENQ only | ✅ ACK |
| `scripts/phase0_camera.py` | IDS USB3 Vision camera (`cam7` in NI MAX) | `niimaqdx.dll` through ctypes, the NI driver LabVIEW uses, so no driver change | ✅ 2592×1944 Mono8 frame. ⚠ Python crashes on exit inside the driver; fix in the real driver |
| `scripts/a3200_explore_api.py` | none | lists the Aerotech .NET API | tool |

DAQ modules: Mod1 is an NI 9476 (valve outputs). Mod5 is an NI 9403 (sensors). Mod7 is an
NI 9215 (analog in). Mod8 is an NI 9403 whose use is unknown, so it's left alone.

Known camera driver issue: `IMAQdxEnumerateCameras` with the struct layout in the script
corrupts the heap, because this IMAQdx version's struct is larger. The script opens the
camera by name instead.

## Phase 1: drivers, simulators and the safety layer, 2026-11-11

```
pygantry/
  config/paths.json        where the LabVIEW gantry repo is (default ../gantry-main)
  config/machine.json      pygantry's limits, speeds and interlocks (inside the controller's own)
  pygantry/config.py       reads Assembly Data (Sensors, Valves, Dispenser, Screen) + machine.json
  pygantry/gantry.py       Gantry: the ONLY way to reach the hardware (dry-run, arm, guard, logging)
  pygantry/safety.py       Guard: limits, speed caps, max step, safe-Z, e-stop, light curtain, enabled/homed
  pygantry/motion.py       Motion interface + SimMotion
  pygantry/io.py           DigitalIO interface + SimIO
  pygantry/dispenser.py    Ultimus V protocol + client + simulated unit
  pygantry/camera.py       Camera interface + SimCamera (moves the view with the simulated gantry)
  pygantry/drivers/        real drivers: a3200.py (.NET), nidaq.py, imaqdx.py (ctypes)
  tests/                   simulator tests + one read-only hardware test
```

How it's made safe:
- **Dry-run is the default.** `Gantry.hardware()` connects and reads. Moves, valves and
  dispensing are checked and logged as a plan, and nothing is sent.
- **Arming.** With `dry_run=False`, nothing moves or actuates until `arm()` is called.
  `abort()` always works, and it disarms.
- **Checks on every move:** e-stop, light curtain (if configured), soft limits, speed caps,
  `max_step_mm` (50 mm for now), safe-Z for XY moves (once `z_safe_mm` is measured), and
  axes enabled and homed. Safe-Z means "at or above that height"; `z_up_sign` in
  `machine.json` says which way is up (−1 at TTU, where Z+ is down, so XY moves need
  Z ≤ `z_safe_mm`).
- **Drives must be real (2026-11-14).** Arm refuses when the A3200 runs an axis as
  *Virtual* (no drive found), and Go live warns about it. That afternoon the controller had
  come up without its drives: every move and home "completed" at once (enabled, homed, in
  position, no fault) while the gantry stood still. Fix: power the drives, check the
  FireWire cable, reset the A3200 controller. The simulator is exempt.
- **A move can't hang the GUI (2026-11-14).** Every controller call that may block
  (send a move, wait for it, home) runs in a helper thread. While it runs, pygantry checks
  every 50 ms for E-stop, an axis fault, ABORT and the timeout. On any of them it stops
  waiting, aborts the axes, disarms and reports why, so the GUI is free again. That
  afternoon an E-stop during a Z move left the A3200 call blocked through ABORT and past
  its 120 s timeout, and the GUI stayed busy until it was restarted. After an E-stop:
  check the gantry, **Ack faults**, **Arm**, **Enable**, and **Home** if anything moved by hand.
- **Homing** runs TTU's default procedure from `machine.json` → `home`:
  `G90`, `G54 X0 Y0 Z0 U0` (sent as written), `HOME Z`, U to 2°, `HOME X U Y` (together),
  U to 90°. The U moves get the limit and interlock checks.
- **Rotation speeds.** The first live runs used slow rotation (5 °/s) to check the
  direction. Since 2026-11-12 (operator: rotation is fine), homing is faster:
  - The U moves in the procedure run at **30 °/s** (TTU's `F2000`, about 33 °/s), so the
    90° turn takes about 3 s.
  - U homes at the controller's own `HomeSpeed` (45 °/s). `home.home_speeds` can still
    set a temporary one, which is restored afterwards, even if homing fails.
  - U jogs and go-tos still default to 5 °/s (`axes.u.default_speed`).
  - X/Y/Z homing uses the controller's speeds: XY 50 mm/s, Z 25 mm/s.

  All of these are in `config/machine.json` (`home.home_speeds`, the step `speed`s and
  `axes.u.default_speed`).
- **Travel order (operator, 2026-11-11; limits 2026-11-16).** Any XY move longer than
  `travel_min_mm` (**5 mm**; 1 mm until 2026-11-16) while the head is below `travel_z_mm`
  (0, the top) goes **Z up to 0, then XY, then Z down** to its target, or back to where it
  was. So does one that starts at Z 0 and ends below it (XY at Z 0, then Z straight down;
  2026-11-21: until then Go from Z 0 to a fiducial's X, Y, Z was one diagonal move). Shorter moves stay at the working height: jogs up to 5 mm, Center and Calibrate
  corrections. On the components, Go to, the edge search, the center check and the ID scan
  go up to **10 mm** without the Z travel (`ComponentSession.LOCAL_MM`); on the assembly tray
  5 mm (`TraySession.LOCAL_MM`: BF has obstacles near it). Such a local move changes Z by at
  most 1 mm: Z first if it goes up, else XY first. Homing also does Z first, alone.
  The XY part is **one move** at the normal XY speed (operator, 2026-11-12: XY motion is
  stable). `max_step_mm` (50 mm) now applies only to XY moves at working height. With the
  head up at the travel height, XY isn't limited.
- **Vacuum (2026-11-12).** The **Vacuum** tab has one row per valve line, with two lights
  read every 0.5 s:
  - **valve**: the output, read back from the NI 9476.
  - **vacuum**: that line's sensor (does it actually hold vacuum?).

  Each row has **On** (needs Arm) and **Off**. Valves pair with sensors by name (`Valve` →
  `Sensor`, `vac` → `sensor`). Two trays are used side by side, so Si/PCB **pos 3 and 4**
  are the second tray's pos 1 and 2. TTU's `Sensors.txt` names those sensors "pos 1"/"pos 2"
  again, and they pair with the second entries (channels 17 and 20). One background reader
  does all the DAQ reads, including the compression state in the status panel.
  **All valves OFF** works without Arm, like ABORT, because off is the safe direction, but
  it asks first, since it releases anything held by vacuum. On 2026-11-12 all 14 valves
  were read back OFF and set OFF once on the operator's request. All vacuum sensors read
  off too. Single-valve **On** hasn't been run on the gantry yet.
- **Camera exposure (2026-11-12).** Tray and silicon (sensor) fiducials use **15 ms**,
  hexaboard holes **50 ms** (operator). Align sets the part's exposure before Focus, and so
  does the Focus button for the selected feature. Before Detect, Center, Align and Calibrate, pygantry
  sets the camera's exposure and gain for that feature, like LabVIEW's
  `Camera_Settings.txt`. They come from `machine.json` → `camera`: default 15015 µs, gain
  1, which is how LabVIEW left the camera; Hexaboard FD uses 50000 µs, LabVIEW's
  `HB circ`. The camera group in the image's bottom-left corner shows the current values,
  sets them by hand (**exposure ms / gain / Set**) and holds **Save image**. The camera is an IDS U3-368xXCP-M: exposure 148 µs to
  2 s, gain 1 to 15.
- **Shown, then confirmed.** In the GUI, every button that moves the gantry first shows a
  dialog: the current position, then each step with its start and end values, including
  the Z up / XY / Z down of a travel. It moves only after **Yes**; **No** stops it with
  nothing sent. This applies to Go, Go U, Home, Focus, Calibrate, every Center move, each
  leg of Measure tray, and jogs over 1 mm or 5°. Fine jogs (1 mm or less, 5° or less, and
  the arrow keys) go straight through. `Gantry.confirm` is the single place that asks, so
  scripts get the same questions when a `confirm_fn` is set. Nothing is asked in dry-run,
  because nothing moves.
- **Safe mode** (top right, ticked at every start). Ticked, each motion is shown and waits
  for Move, as above. Unticked (it turns orange), motions go without the dialog, once the
  steps have been validated: the same waypoints are written to the messages and the log
  instead. The operator's other steps still ask: Remove Paper (hexaboards), Check o-ring (silicons, 2026-12-04), Secure syringe OK, Remove syringe OK,
  the silicon center check and the sensor ID when not automatic, Record by eye and Assembly
  done. The assembly checklist asks only in safe mode (operator 2026-11-17).
  Home goes without its dialog too (2026-11-14). Only the tick box changes it,
  not a remote job. ABORT and the E-stop stay in reach.
- **Logging.** Everything is logged to `logs/<date>.log`, refusals included, plus every
  question asked and its answer.

```python
from pygantry.gantry import Gantry
with Gantry.hardware() as g:                 # dry-run, read-only
    print(g.positions(), g.sensors(), g.estop_active())
    img = g.grab()                           # 2592x1944, rotated like the operator view
    g.move(x=10, y=20)                       # checked and planned only (dry-run)
```

Tests (`.venv\Scripts\python.exe -m pytest tests`): 22 simulator tests
pass. They cover the config readers, the dispenser frames (checked against the LabVIEW
driver's own example), every safety rule, and the full simulated loop: gantry moves, the
simulated camera grabs, `fiducial_vision` locates the tray dot, and the move lands within
3 µm. The read-only hardware test (`set PYGANTRY_HW=1`, LabVIEW closed) passes on the
gantry. Positions and enable state were unchanged afterwards.

Status:
- Verified on hardware: read-only paths only (positions, status, e-stop, sensors, camera,
  dispenser handshake).
- Not yet run on hardware: enable, home, move, abort, valve writes, and dispenser
  commands. They follow the vendor APIs and the LabVIEW driver, and are covered only in
  simulation.
- Unverified: the `PS` pressure scale (probably 0.1 psi). Check it on the unit's display
  before relying on it.
- TTU `Sensors.txt` names "Region 2 pos 1/2 Si/PCB sensor" twice (channels 11/4 and
  17/20). The second pair is the second tray's pos 1/2, which is pos 3/4 (operator,
  2026-11-12). pygantry keeps them apart as `… [line N]`.
- `Compression Sensor` is inverted: ON at rest, OFF when pressed (confirmed by the
  operator). It's set in `machine.json`. Use `Gantry.compression_pressed()`, never the raw
  line.
- To fill in on the gantry: `z_safe_mm`, the safe travel height.

## Phase 2: jog, camera and fiducial tool, 2026-11-11

`pygantry/apps/jogcam.py` is the Python stand-in for `Joystick and Camera.vi`, and
`pygantry/fiducials.py` holds the operations behind it.

```
.venv\Scripts\python.exe -m pygantry.apps.jogcam --sim     simulator: safe anywhere, try everything
.venv\Scripts\python.exe -m pygantry.apps.jogcam           real gantry, DRY-RUN only (nothing moves)
.venv\Scripts\python.exe -m pygantry.apps.jogcam --live    real gantry, may leave dry-run
```

(Run these from this folder.)

- **Layout (2026-11-12):**
  - **Left:** the camera view, which grows with the window, with the message log
    underneath.
  - **Right, always visible:** mode, **ABORT**, position/status, **Move** (machine, jog,
    go to, rotation U) and **Fiducials** (manual Detect/Center/Focus/Calibrate, Record,
    Save image).
  - **Right, below them:** one of three tabs: **Assembly tray**, **Component** or **Vacuum**
    (its own page, to grow with pick & place).
  - **Camera corner:** exposure, gain, **Set** and **Save image** are grouped in the camera
    view's bottom-left corner.
  - **Fiducial rows:** each row shows `last X Y Z` (where it was last time), then
    `next X Y Z` once predicted from the fiducials already recorded, then `rec X Y Z`
    once recorded.
- **Live view:** the camera image is rotated like the operator view, with the crosshair
  from `calibration.json` and the detection overlay.
- **Jog:** buttons or keys, steps from 1 µm to 10 mm. There's also Go-to X/Y/Z. The
  buttons are labelled and laid out the way the operator sees the table: **X+ right, X−
  left, Y+ toward you, Y− back, Z+ down, Z− up**. The keys follow the same directions:
  Left/Right for X, Up for back (Y−), Down for toward you (Y+), PageUp for up (Z−) and
  PageDown for down (Z+). U has its own column in the same grid (since 2026-12-04): U− and U+
  with the step (0.01° to 90°) between them, buttons only, at 5 °/s; Go U is on the go-to row
  next to X/Y/Z. Every move goes through the safety layer.
- **Machine:** Go live, Arm/Disarm, Enable, Home (the TTU procedure; it shows the steps and asks first), Ack faults, and the
  Aerotech joystick ON/OFF (same AeroBasic commands as LabVIEW; **experimental**).
- **Fiducials:**
  - **Detect:** image only.
  - **Center:** locate, then move and confirm; refuses corrections over 0.8 mm (the
    field of view is only about 1.15 × 0.86 mm).
  - **Focus:** a ±0.3 mm Z sweep that moves to the sharpest Z.
  - **Calibrate:** a 3×3 grid of 0.1 mm steps. It writes `fiducial_vision/config/calibration.json`
    when RMS ≤ 5 µm, never in `--sim`. That replaces TTU's calibration (below), so the
    dialog warns first.
  - **Record:** appends to `out/recorded_positions.csv`.
  - **Save image.**
- **ABORT:** the big red button or Esc. It always works and disarms.

Tests:
- 35 simulator tests pass, including the GUI on the simulator: jog, detect, then center
  lands within 3 µm. Calibration recovers the simulated camera, focus finds the simulated
  focus plane, and moves too big or outside the limits are refused.
- The read-only hardware tests pass. The GUI runs on the real gantry in dry-run with the
  live camera, and the jog was planned only. Positions were unchanged, and the axes stayed
  disabled.

### First live session, 2026-11-11

- **What ran:** Go live → Arm → Enable → Home ran on the real gantry. Afterwards X, Y and
  Z were at 0 and U at 90°, all axes enabled and homed, no faults. The operator reported
  everything looked fine.
- **Found from the log timings:** the final "U to 90°" step took 2.6 s, not about 18 s.
  A rotary-only coordinated `Linear` move ignores its speed argument and runs at the
  axis's `DefaultSpeed` (U: 45 °/s). The same would have applied to U jogs. U's own
  homing was correctly slow (`HOME X U Y` took about 19 s).
- **Fix:** single-axis moves now use `MoveAbs(axis, position, speed)`, and the guard
  refuses moves that mix U with other axes. Covered by a driver test with a fake
  controller. **Re-checked live:** Home again, U to 90° took 18.2 s (fixed). The GUI had
  no U jog yet; it now has a U row (step in degrees, U−/U+, Go U, buttons only, at
  5 °/s). U jogs of 1° and 5° ran on the gantry. The Home after them took U from 108° to
  2° in 21.4 s (106° at 5 °/s predicts 21.2 s), so single-axis U moves follow their
  speed. Every completed move now logs `move done in N s`, and a failed move logs
  `move FAILED` with the error.
- **X runs positive at TTU.** pygantry had copied the controller's soft limits, X −1250…0,
  which are UCSB's. At TTU, X homes at the left end and runs positive to the right: the
  operator confirmed it, and TTU's fiducial files put the trays at X 123–440 mm. So
  every X+ jog from home was refused, and a 1 mm X− jog went toward the left boundary and
  never finished. pygantry's X range is now 0…1250 mm. The far right end isn't measured
  yet; the controller's end-of-travel switches still protect it.
- **Z runs positive (down) at TTU too.** Z homes at the top (0), and Z+ goes down. TTU's
  fiducial files put the trays at Z ≈ 64–87 mm. pygantry's Z range is now 0…90 mm
  (the operator: 90 mm is safe over every part of the table; raise it if needed).
- **Jog check with the TTU directions (22:07–22:10):** X right 7.5 → 38.4 mm and back,
  Y toward you 13 → 63 mm and back, Z down 4 → 9 mm and back, U ±1° steps (0.4 s each).
  All 53 moves completed, none refused or failed, and the operator confirmed every
  direction matched its button label. Home afterwards: U 89° → 2° in 17.6 s and U → 90°
  in 18.2 s. Checklist steps 1–5 are done.
- **The controller's soft limits are UCSB's and aren't enforced here.** X sat at +7.52 mm
  (moved with the controller's own software) while its limit read +0.1 mm. pygantry's
  limits in `machine.json` are the ones that apply.

### Camera calibration: TTU's own, 2026-11-11

pygantry uses TTU's LabVIEW calibration for the new camera, unchanged (the operator: trust
everything in TTU's new-camera setup). TTU's LabVIEW keeps it as an NI Vision **Point Distance
Calibration** inside `Acquire Image.vi` (UCSB setup slides, "Camera - Initial Calibration"):
two points clicked on a fiducial image plus their real distance, origin at the image center,
angle 0. The numbers were read from the calibration data NI Vision saves in the image
(`Desktop\cal3_newcamsettings.png`, Jul 21):

| | |
|---|---|
| scale | 452.0 px for 0.2 mm = **0.4425 µm/px** (the Jul 9 calibration agrees to 0.06%) |
| crosshair (origin) | (1295.5, 971.5) |
| rotation | 0° (the 180° view rotation is `Screen.txt`, applied to every frame) |
| field of view | about 1.15 × 0.86 mm |

It's written to `gantry-main/fiducial_vision/config/calibration.json` as
`A = 0.00044246 · identity`. The sign follows LabVIEW: the camera offset follows the gantry
axes (setup slide 11). The GUI's simulator uses the same scale.

**Checked live (22:42):** two Detects on a tray fiducial at Z 80.83, with a gantry move of
X −0.700, Y +0.100 mm between them. The dot moved +1597.8, −223.6 px, which is the
direction the calibration predicts. That gives 0.4383 µm/px (TTU: 0.4425, a 1% difference)
and a rotation under 0.2°. With TTU's calibration, the two Detects place the fiducial within
7 µm in X and 1 µm in Y of each other (fiducial at X 428.59, Y 715.45). Good enough for
Center, which re-measures until on target. Run **Calibrate** if better than 1% is needed.
Detect now logs its pixel result and the gantry position.

**Center, live (22:45):** one move of +0.298, +0.248 mm to X 428.5971, Y 715.4483 (within
1 µm of the position the two Detects gave), done in 0.34 s. The confirming image was
already within the 10 µm tolerance, so no second move was needed.

### First live motion: checklist for the operator

Do this with someone at the e-stop. LabVIEW must be closed.

1. Turn on the ring light. During testing the frame was black (light off).
2. Start with `--live`. Check that the status panel shows the axes, e-stop ok and
   compression "free".
3. **Go live**, then **Arm**, then **Enable**. Confirm the drives enable and no fault
   appears.
4. **Home**: the TTU procedure (`HOME Z`, U to 2°, `HOME X U Y`, U to 90°). X and Y may
   travel the full table, so clear it first. Watch it, and press **ABORT** if anything
   looks wrong. Afterwards U should read 90°.
5. Jog **0.1 mm** in each direction, one axis at a time. Check that the direction on
   screen matches the motion, and note what "X+" and "Y+" look like in the image.
6. ~~Safe Z height.~~ Set to 90 mm for now (the operator, 2026-11-11). Since Z's range is
   0…90 mm, it doesn't block anything yet; lower it once a real safe height is known.
7. **Check TTU's calibration** (0.442 µm/px, see below). Put a tray fiducial in view at
   working height, then **Focus**, then **Detect**. Jog **X+ 0.1 mm** and **Detect**
   again: the dot should move about **226 px**, in the direction the calibration
   predicts. Then **Center**, and compare with LabVIEW's crosshair. Only use
   **Calibrate** if this check fails.
8. Try the Aerotech joystick last. **Joystick OFF** and ABORT both stop it.

Send Claude the log (`logs/<date>.log`) after each session.

## Phase 3, step 1: assembly tray fiducials and baseplate centers

`pygantry/tray.py` and the **Assembly tray** panel in the GUI. It replaces measuring the
two tray fiducials by hand in LabVIEW's Assembly Tray `Find Center.vi`. The tray is
reseated for every assembly, so TF and BF are **found again every time**. The last
recorded position is only where to start looking.

```
Assembly tray   tray [3]                         [Measure all (auto)]
  TF  X 428.441  Y 715.365  Z 80.837   (... mm away)     <- where it will go
  BF  X 425.290  Y 1086.975 Z 80.652   (... mm away)
  TF  [Go to] [Align] [Record]   X 428.5971 Y 715.4483 Z 80.8318
  BF  [Go to] [Align] [Record]   not recorded
  [Finish & save]
```

For **TF**, then **BF**:
1. **Go to:** travel to where the fiducial should be: Z up to 0, then XY in checked
   steps of at most 50 mm, then Z down. The target is predicted, like LabVIEW's update
   after CH1:
   - With nothing recorded yet, it's the last record in `Fiducials.txt`.
   - Once one fiducial is recorded, the target is the last record shifted by how far
     that fiducial moved, in X, Y and Z.
   - With two or more recorded, it's a best-fit shift and rotation (Kabsch) from last
     records to measurements.

   So after TF, Go to BF lands on BF even if the tray moved more than the field of view.
   The dialog and the panel (`next: X … Y …`) show the target.
2. **Align:**
   - **Focus:** a Z sweep of ±0.3 mm around that height.
   - **Detect:** find the fiducial in the image.
   - **Center:** move it under the crosshair.

   If the fiducial isn't in view (the tray moved more than about 0.5 mm), Align stops
   and says so. Jog onto it and press Align again, or center it by hand and press
   Record.
3. **Record:** a fresh Detect must show the fiducial within 10 µm of the crosshair, or
   Record is refused. The position is kept, logged (`RECORD TF at ...`) and shown next to
   the buttons.

Then **Finish & save**:
- It checks the TF–BF distance against the OGP distance. It stops if they differ by more
  than 0.2 mm, which means the wrong tray or wrong data.
- It computes **pos1, pos2 and syringe** (X, Y, Z, U) with TTU's own `Calculate_Centers`
  from `Calculate Baseplate Center.py`, called unchanged. On TTU's own example in that
  file it gives the same numbers.
- It saves `out/trays/tray<id>_<time>.json`, real gantry only. The file includes the
  `Fiducials.txt` line. LabVIEW's own `Fiducials.txt` isn't written yet.

**Measure all (auto)** does the same steps in order. Every motion still asks first. If a
step stops, the buttons continue from there. Changing the tray starts over.

**The confirmation dialog** is the same for every motion: a title, then one line per
waypoint, in full coordinates:
```
Tray 3: go to TF
                X           Y           Z           U
now   (    0.0000,     0.0000,    40.0000,    90.0000)
->    (    0.0000,     0.0000,     0.0000,    90.0000)   Z up
->    (  428.4405,   715.3655,     0.0000,    90.0000)   XY 833.852 mm, 17 steps
->    (  428.4405,   715.3655,    80.8367,    90.0000)   Z down
                                                [ Move ]  [ Cancel (Esc) ]
```
Nothing moves until you click **Move**. Cancel, Esc or closing the dialog sends nothing.
Cancel has the keyboard focus, so Enter can't start a move.

Simulator tests:
- Tray 3 reseated by up to 0.36 mm and turned slightly: Focus finds the sharp Z, both
  fiducials are found within 3 µm, and the centers match TTU's function on the true
  positions.
- Record is refused before Center.
- Align stops with instructions when the fiducial is out of view, and works after a jog.
- The questions come in order, with the right targets, and Cancel sends nothing.
- A wrong TF–BF distance stops the routine.
- ABORT stops it.
- The step buttons and Measure all run end to end in the GUI.

**First live run, tray 3 (2026-11-11, 23:37–23:39):** Go to, Detect/Center and Record
for TF and BF, then Compute.
- **TF:** found 177 µm from the last record, recorded 1.9 µm off the crosshair.
- **BF:** found 64 µm from the last record, recorded 0.6 µm off the crosshair.
- **TF–BF:** 371.5901 mm vs OGP 371.6145 mm (−24 µm).
- **pos1:** X 570.5775, Y 808.7792, U −0.0066°.
- **pos2:** X 519.8712, Y 999.2659, U 0.0002°.
- **Saved** to `out/trays/tray3_20261111_233947.json`.
- **Z of pos1/pos2 (94.18):** this run used gantry-main's (upstream) script, which adds
  each point's OGP height. Since 2026-11-12 pygantry uses TTU's own script, as LabVIEW does,
  which gives TF's Z plus the syringe's OGP Z (75.72 for this tray). LabVIEW adds the
  pedestal height later (`Find Workspace.vi`). Don't move to these Z values until pick &
  place reproduces LabVIEW's handling.

**Live run (tray 3, operator at the e-stop):**
1. Start the GUI with `--live`, then Go live, Arm and Enable. Home first if the axes
   aren't homed.
2. Choose tray **3** and check the TF and BF targets shown under the picker.
3. TF: press **Go to**, then **Align**, then **Record**. Check each dialog's coordinates
   before clicking Move.
4. BF: the same.
5. Press **Finish & save**. Send Claude the message-pane lines and the log. Compare
   pos1 and pos2 with LabVIEW's result for the same tray if you have it.

## Phase 3, step 1b: component fiducials (LD Full sensor and hexaboard)

`pygantry/components.py` and the **Component** tab in the GUI, next to the Assembly tray
tab. It replaces LabVIEW's Component Tray `Find Average Center.vi` in its 4-fiducial
mode. Choose the part type, the component tray (**1 or 2**) and the slot (pos 1 or
pos 2). The tab shows the 4 fiducials and where each was last recorded.

Component tray **1 is the folder `0`** under `Component Tray/` and **tray 2 is folder
`1`**. The operator numbers the trays 1 and 2, and the sensor measured live on tray 1
(2026-11-12) matched folder 0's last record. Folder `2` has no LD Full files. The result
JSON records both the tray number and the folder.

**First live run, LD Full sensor on tray 1 pos 1 (2026-11-12):** all 4 fiducials found
and recorded within 0.1 µm of the crosshair, 0.45–1.26 mm from the last record. The
spacing was within 29.5 µm of nominal. The center came out at X 245.937, Y 804.221,
U −0.347°, then Go to center, CH1 and ID were run as checks.

| Part | TTU file (per component tray) | Fiducials, in file order | Nominal spacing |
|---|---|---|---|
| LD Full sensor (`LD Sensor Fiducial`) | `FiducialsLDFullSensor.txt` | CH1, CH191, CH8, CH197 | 165.98 × 76.00 mm |
| LD Full hexaboard (`Hexaboard FD`) | `FiducialsLDFullHB.txt` | FD1, FD5, FD2, FD4 | 160 × 70 mm |

The order matches LabVIEW's Record buttons (CH1/FD1, CH191/FD5, CH8/FD2, CH197/FD4) and
TTU's `fiducial_prediction.py`. The nominal spacings are the ones that file uses. TTU's
recorded positions match them to within 55 µm.

- **For each fiducial:** Go to, Align (Focus, Detect, Center), Record. These are the
  same steps as the tray, from `fidsession.py`, and every motion is shown and
  confirmed.
- **Finish & save:**
  - It checks the 4 side lengths **and the 2 diagonals** against the nominal spacing. It
    stops if any differs by more than 0.2 mm (a wrong fiducial, a wrong part, or a
    fiducial recorded out of order). The diagonals (2026-11-14) catch the silicon's
    look-alike fiducials, about 3 mm from CH1 and CH191: measuring both look-alikes moves
    the sides by only 0.06 mm but the diagonals by about 2.7 mm.
  - It runs TTU's `calculate_center` from `Calculate Component Center.py`, unchanged. The
    center is the mean of the 4, and the rotation is the mean of the two side angles,
    folded to ±15°. It also returns the CH1 and ID positions.
  - It saves `out/components/comp<tray>_<slot>_<part>_<time>.json` (real gantry only).
- **Sensor fiducial detector:** `LD Sensor Fiducial` (in `fiducial_vision`), added
  2026-11-12 from a live image of CH1. The mark is a gray square pad with a bright round
  opening (radius about 282 px) and a small ring at its center. It fits the opening,
  and the center agrees with the ring to 0.5 µm. (The CMU `Sensor Cross` template, for
  the triangle crossing at the sensor center, was removed: TTU doesn't use it.)
  It's only checked on CH1 so far; CH191, CH8 and CH197 should be the same mark.
- **Record by eye:** if Record can't detect the mark at all, it asks
  **"Record CH1 by eye?"**, showing the current position. Only if you centered it by
  hand, click **Record**. The JSON and the log mark it as by eye.
- **Record and Clear (2026-11-12):**
  - **Record** always records under the row pressed.
  - **Warning:** if the position looks like another fiducial's (nearest expected position:
    recorded, or predicted), it gives a **WARNING** in the message pane and the log, and
    marks the row "(check)". This happened live: FD5 was pressed while on FD2, which sent
    the next Go to 172 mm off.
  - **Clear** on a row forgets that measurement. The predictions of the others stop using
    it, and a computed center is dropped.
  - **Any order:** you can start with any fiducial; the predictions use whichever ones are
    recorded.
- **Go to warning:** Go to shows **!! WARNING** when its target is more than **10 mm in X
  or 10 mm in Y** from that fiducial's last record.
- **Prediction:** the same as the tray. After one fiducial (any of them), the other three are shifted like it;
  after two, they're also turned. In simulation, a sensor turned 0.3° is predicted
  within 1 µm.
- **Check the result** (after Finish & save):
  - **Go to center** checks the triangle crossing at the sensor center (or the
    hexaboard center).
  - **Go to CH1** checks orientation: a part loaded rotated, or fiducials recorded out
    of order, put CH1 in the wrong place.
  - **Go to ID** checks the sensor ID.

  Each moves the camera there at the fiducial height (Z up, XY, Z down, confirmed), so
  you can check by eye.
- **Silicon: Center check (2026-11-14).** It's a separate step after **Finish & save** (which
  only computes and saves). The camera goes to the computed center, and the sensor's triangle
  must close at the crosshair. Measuring a look-alike fiducial (about 3 mm from CH1 or
  CH191) moves the center about 1.5 mm.
  - **Automatic first:** at the center, three dark lines 120° apart meet in a "Y". pygantry
    finds the point where they meet (`components.find_center_mark`: dark-line pixels around
    the crosshair, the three directions with the most of them, a straight line fitted to
    each, and the point closest to the three). It passes without a question when the three
    lines meet cleanly (within 10 px of one point, arms 120 ± 15° apart) and within 100 µm
    of the crosshair (`components.CENTER_FIND`). On the live image of 2026-11-14 they meet
    2 µm from the crosshair.
  - **By eye otherwise:** no clean junction near the crosshair (a look-alike fiducial puts
    it about 1.5 mm off), or more than 100 µm away. A dialog asks you and shows the
    automatic result. It sits on the right, with the live view running.
  - **Marked complete:** a status line under the silicon buttons shows **center check:
    COMPLETE (automatic, 2 um off, 19:20)**, **(by eye)**, or **FAILED**. A failed check drops the
    measurement: pick and place refuses it until you measure again.
  - **Where the record is kept:** in the measurement (`center_check`, and every attempt in
    `center_checks`) and in its saved file. Each image goes to `out/images/center/`, with
    `_ok` or `_fail` added to the name.
  - **Also runs:** before the silicon is picked up (Pick & place tab), and at the start of a
    protomodule assembly, before any glue. Usually it passes automatically there. Hexaboards
    are skipped, because their center is a big hole.
- **After the 4 fiducials of a sensor (2026-11-16):** Measure all goes on to the silicon
  center check and then Read ID; when the boxes read cleanly the ID is kept without a question
  and put into the DB record tab (`<ID>_0`, TTU's database names). The assembly then skips its
  own center check when this one passed. A protomodule's pick-up has no "Remove paper" (that
  is for hexaboards, modules).
- **After the 4 FDs of a hexaboard (2026-11-24): its ID from the label** (`hbcode.py`). The
  label is a white sticker with a Data Matrix code (e.g. `320XLF4CQH00281`, "00281" printed).
  - Its place on the board is fixed: 58.2 mm along FD1->FD5 and 30.5 mm toward FD2 from the
    board's center (`hbcode.LABEL`). It follows the board in either position.
  - After the webcam reference, the head goes over the label (X clipped to X max on component
    tray 2), then Z down to 40. The focus is swept (45-70; Gary's sweep: best 55, at 35 it
    does not read) and up to 4 pictures are decoded near where the label should be (pylibdmtx).
  - An ID counts only in the hexaboard format and when 2 reads agree. At Z 0 the label read in
    3 of 8 pictures, one of them wrong in 3 characters; at Z 40 it read 3 of 3.
  - Then Z back to 0 and the focus back. The ID is kept with the measurement and in
    `out/components/hexaboard_ids.csv`, and goes into the DB record of the position that takes
    the board. The picture is saved in `out/images/hexaboard_labels/`.
  - Not read: the measurement stands. Jobs `read_hexaboard_id` (again) and `set_hexaboard_id`
    (typed from the picture).
  - Needs `pylibdmtx` in `.venv` (installed 2026-11-24, the win32 wheel with its own DLL).
- **Focus (2026-11-16, fixed 2026-11-17): step until worse** (`fiducials.focus_auto`). An
  image here, one step each way, then on in the better direction while it gets sharper: the
  first fiducial of a part in 0.1 mm steps then 0.05 mm, the others 0.05 mm from the predicted
  Z (typically 3 images). When that does not settle (still sharper after 4 steps, or the images
  differ by less than 15%), the careful sweep (13 images over ±0.3 mm) **around the predicted
  Z**. Gloria's first run had the sweep start where the stepping had wandered, 0.1-0.13 mm off.
  Every image's Z and sharpness is in the log. The Focus button and the ID scan use the same.
  2026-11-21: a clear peak (the sharpest image between two each ≥5% less sharp,
  `PEAK_MIN_DROP`) counts as settled even under the 15% spread. Live, silicon CH1 had
  797 / 879 / 790 called flat, and the 19-image sweep ended 5 µm from it. A part the webcam
  located gets the fine steps for its first fiducial too, since its Z is the last part's at that
  position (operator: "19 positions sounds a bit too much").
  **Hexaboards (2026-11-21):** the whole-image sharpness fails on hexaboard FDs: another surface
  (scratches) comes into focus 0.6 mm above the FD, and the sharpness rose toward it. Live,
  the record's Z was 0.6 mm off (63.75 vs 64.35), beyond the ±0.3 mm sweep, so three FDs were
  recorded at the wrong height. The "Hexaboard FD" feature now focuses on **the sharpness of the
  backlit hole's edge** (`fiducials.ring_sharpness`: 1000 / the bright-to-dark edge width; FD1 44 in
  focus, 5 at 0.6 mm off), the operator's own check ("look at the edge ring"). Up to 8 coarse
  steps for the first FD, the careful sweep ±0.9 mm when needed, and no "flat" rule: the ring's
  score is flat only within ~0.05 mm of focus (`FOCUS_BY_FEATURE`). The later FDs get the coarse
  steps too: one board's FDs differ by up to 0.4 mm in Z (64.07-64.48 live), beyond the fine steps'
  0.2 mm, and they had fallen back to 24-25-image sweeps. In tests from 0.6 mm off an FD takes
  11 images, from near focus 6 or fewer. The Focus button uses it too.
- **Not in view where predicted (2026-11-17):** Align first redoes the careful sweep (when the
  focus came from stepping), then looks at the 8 images around (0.8 x the view apart, about
  ±1 mm, no Z travel) before giving up. This covers a tray put back slightly turned, which
  put BF 0.5 mm off in Gloria's run.
  - When the webcam placed the part (2026-11-24), its first fiducial gets 2 rings: 24 images,
    about ±2.4 × 1.8 mm. The C922 lands within about 1 mm: on the tray fiducials TF was off
    0.1–0.6 mm and BF about 1 mm, repeatable to under 0.1 mm. Each ring is walked around, so
    every move goes to a neighboring image. The nearest ring with a match wins.
- **Read ID (manual button; read automatically since 2026-11-16):** it scans along Y, joins
  the images, and reads the 6-digit ID from the sensor's 24 boxes (`components.decode_id`).
  The boxes form 6 groups of 4 (labels 0, 4, 8, 12, 16, 20), and a burn mark is a 1. Each
  group is one digit with its first box as the lowest bit, read from the last group to the
  first. Confirmed by the operator on sensor 100296.
  - The dialog shows the strip with the boxes drawn (green = 1) and the number filled in. You
    check it and press OK, or correct it.
  - If the boxes can't be read, the field is empty, with the reason, and you type the number.
  - The record keeps how it was read: "read from the boxes, checked by the operator", or
    "typed by the operator".
  - Only LD Full sensors are expected (first digit 1 or 2). A strip that reads validly both
    ways round is flagged for you to choose.
  - Test: the live scan of 100296 (`tests/data/sensor_id_100296_20261114.jpg`), as scanned
    and turned 180°.
  - Not part of any run yet.
- **Dark hexaboard holes (2026-11-12):**
  - **What happened:** on component tray 2, FD1 and FD5 detected normally, but FD2 failed
    ("edge too rough"). That hole gets little light, so at 15 ms it's a dim gray disc with
    a jagged rim and uneven glow. Center estimates scattered by up to 22 µm, so there was
    no reliable fix in software alone.
  - **First fix:** like LabVIEW, Hexaboard FD now uses 50 ms exposure. At 50 and 100 ms
    the edge fit gives the same center to 0.3 px, but the jagged rim still fits at about
    14 px.
  - **Second fix:** `Hexaboard FD` now accepts an edge rms up to 3.5% of the radius (was
    2%). The bright holes are unaffected, at about 2 px.
  - **Test:** the 50 ms FD2 image is a test (`newcam_hexfd_dim.png`): found, and
    repeatable to 0.5 px under shifts.
  - **Still to check live:** run Align on FD2 with the new settings.
- **Not done yet:** the 2-fiducial hexaboard mode (FD3 and FD6), and the partial layouts
  (Left, Right, Top), which use TTU's other `calculate_center_*` variants.

Simulator tests: a sensor and a hexaboard placed 0.22 mm from the last record are both
found within 3 µm at all 4 fiducials, and the center matches TTU's function on the true
positions. A fiducial 0.3 mm off stops Compute. Record by eye works. The GUI tab runs
Measure all end to end.

## Finding a part placed far away: by its edges (2026-11-15, removed 2026-12-03)

The edge search (`edgefind.py`: Teach edge, Find part, Forget edges on the Component tab) was
put on hold when it failed on real parts, and the webcam on the head replaced it. It was removed
on 2026-12-03 (its last version is in git before that day's cleanup; a taught file may remain in
`out/edges/`, unused). When the webcam has no guess and a fiducial is not found, the operator
takes control.

## The webcam on the head (2026-11-20)

A Logitech Brio 100 is mounted on the gantry head, next to the microscope camera, for a wide view.
The aim is to find parts and fiducials roughly with it, so the microscope (1.15 x 0.86 mm view) can
start right on them. This replaces the edge search, which wasn't reliable on real parts
(operator: "we need to get webcam in"). `pygantry/webcam.py`, the **Webcam** tab:

- **Live picture** while the tab is open, about two frames a second. The camera is released when
  the tab is closed, so another program, such as the Windows Camera app, can use it. Only one
  program at a time can.
- **Pictures are taken at the travel height** (Z = travel_z_mm), where XY moves need no Z travel
  and the view is widest.
- **Turned 180°** (`webcam.orient`, `DEFAULT["rotate_180"]`): as mounted, the raw picture had X and
  Y both reversed (operator 2026-11-21). Every frame is turned as it is grabbed, so the live view,
  snapshots, detection and calibration all use the turned picture.
- **The tray fiducial** (operator 2026-11-21): the small dark square at a corner of the tray's clear
  plate; the microscope measures the point where its two thin black lines cross. Not the round gold
  dot seen on 2026-11-20. `webcam.detect_mark` finds it by template matching
  (`config/webcam_tray_fiducial.png`, cut from tray 1 BF at Z 0, also tried turned by 90/180/270°)
  and returns the crossing (`MARK["ref_px"]`). Match 1.0 on its own picture, 0.97 on a later one;
  the best elsewhere 0.67, the threshold 0.80. The template holds near the Z it was cut at
  (tested to ±5% scale); a different webcam Z needs a new template.
- **The webcam is far from the microscope:** with the microscope on tray 1 BF, the webcam looks
  about 120 mm to -X and 30 mm to +Y of it (to see BF the head was at X 543.5, Y 1061.1).
- **Mount (2026-11-21):** the webcam must not tilt. The first calibration (tray 1 BF: 0.081 mm/px,
  offset (-117.5, +18.7) mm, rms 0.066 mm) missed tray 1 TF by 2.2 mm and tray 2 TF by -1.9 mm in
  Y: the camera's view changed with the head position. Moving only its USB cable, with the head
  still, shifted the picture by 62 px (~5 mm). Screw it to the head with a rigid bracket and tie
  the cable along the head, then calibrate again and check on a second fiducial.
- **Focus:** the Brio 100 is fixed focus and the tray is closer than its focus range, so pictures
  are soft. The crossing is located to about ±3 px (~0.2 mm). If the calibration's fit rms is too
  large for coarse finding, a webcam with manual focus is the fix.
- **Calibration** (`config/webcam_calibration.json`): with the head at (hx, hy), a point at webcam
  pixel p is at gantry `(hx, hy) + offset + A @ (p - center)`. **Calibrate** finds the assembly
  tray fiducial that the microscope has measured. It takes pictures with the head where the webcam
  sees it, at ±20 mm in X and Y and at the 4 diagonals (9 positions at the travel height; 5 at
  ±12 mm until 2026-11-21; at least 5 must see the mark), then fits A (scale,
  rotation, mirror) and the offset from the microscope.
- **Jobs:**
  - `webcam_snapshot`: saves the picture and returns it with the head position and the
    calibration.
  - `webcam_calibrate tray= fiducial=TF|BF`.
- **Tested:** the fiducial detector on real pictures (`tests/data/webcam_tray1_bf_20261121.jpg`:
  found, also blurred, shifted, 5% scaled; not found in `webcam_no_fiducial_20261121.jpg` or the
  gold-dot frame), and the calibration on the simulator (recovers the scale to 1% and the offset to
  0.15 mm). Not yet calibrated on the gantry.
- **Finding components: picture comparison (2026-11-21).** The calibration's absolute offset is off
  by mm (the tilt), but pictures from the *same* head position repeat to ~0.01 mm, so a new
  part is found by comparing it with the last part measured at that tray position
  (`webcam.locate_part`):
  - **Reference** (`out/webcam_refs/<kind>_tray<t>_pos<p>/`): after every Measure all of a
    component, webcam pictures from fixed head positions (one per fiducial, at the travel height),
    kept with the measured fiducials. The head positions are chosen once per tray position
    (`reference_heads`: the webcam looking at each fiducial; for one on the part's -X side, the
    head 60 mm further +X, so the head's reflection in silicon, which stays put in the picture, is
    off the part there) and reused; delete the folder to choose them again.
  - **Locate**: before Measure all, pictures from the same positions. Measure all always takes them
    fresh, part by part, right before that part's microscope step (operator 2026-12-04: hexaboards as
    silicons, one at a time); a guess from an earlier Locate or `webcam_locate` job is not reused (a
    15:13 guess, taken while a silicon sat there, sent the 15:57 hexaboard's FD1 3.4 mm off). A
    fiducial recorded by hand before Measure all: no pictures, the prediction starts from it. They are compared in
    160 px patches (`patch_shifts`); patches that do not move (the tray, reflections) are dropped,
    and one shift + turn of the part is fitted to the patches that agree (`fit_motion`, RANSAC).
    The fiducials moved by it become the start positions (`FiducialSession.guess`, "webcam").
    Without a reference or calibration, or when nothing moved, it starts from the last record as
    before; a webcam problem never stops the measurement.
  - **Tested on real silicon** (`tests/data/webcam_silicon_20261121`: moved 1.5-3.6 mm, turned
    0.67°): predicted within 0.06-0.26 mm of the microscope, inside its view. ~8 s for 4 pictures.
  - **The webcam itself moving** (2026-11-21, dry-run assembly: bumped ~5 px between the reference
    and the next part, so the locate followed the camera and missed by 1.3 mm). Its shift is now
    measured on the tray around the part (patches ≥8 mm outside the reference's fiducials) and taken
    off before fitting the part; a picture with too little bare tray uses the others' shift, and
    shifts under 1 px count as noise. A shift over 2 px is reported ("the webcam itself moved since
    the reference"). Replayed: 0.07-0.12 mm (`tests/data/webcam_silicon_camera_moved_20261121`).
  - **Room light off** for webcam work (operator 2026-11-21): the ceiling's reflection in silicon
    is a static grid of pale circles much like the silicon's own dots; without it the silicon's
    dots and cell outlines show. References and later pictures need the same lighting.
  - **Reach:** the webcam looks ~117 mm to -X of the microscope and the head stops at X 1250, so
    on component tray 2 only the left fiducials can be photographed (shift and turn still come
    from them).
  - **Jobs:** `webcam_reference {kind, tray, position}`, `webcam_locate {kind, tray, position}`;
    the webcam corner (top right): Reference / Locate for the part chosen on the Component tab.
  - **Not yet:** tried live on the gantry, hexaboards, the exposure lock
    (`DEFAULT["exposure"]`, to be set on the gantry).

## Start positions: the last measurement (2026-11-13)

Like LabVIEW, each measurement starts from the previous one. After a successful Compute on the
real gantry, pygantry overwrites one file:

- assembly tray: `out/trays/tray<id>.json` (TF and BF);
- component: `out/components/comp<tray>_pos<N>_<part>.json`, one per part type, so a silicon
  (protomodule, fiducial Z ≈ 75) and a hexaboard (module, Z ≈ 64) on the same tray position
  never share a start.

The LabVIEW-format files (`Fiducials.txt`, `FiducialsLDFullSensor.txt`, `FiducialsLDFullHB.txt`)
are used only until a tray or part is first measured with pygantry. Dry runs, simulator runs and
failed Computes never replace a start. The PUT fixture positions are fixed (`Region 3.txt`).

## Phase 3, step 2: dispensing (Module and Protomodule LD Full), 2026-11-12/13

`pygantry/dispense.py` and the **Dispense** tab: exactly LabVIEW's Sensor Dispense (its
settings are proven; operator 2026-11-13: keep them identical).

| | Module LD Full | Protomodule LD Full |
|---|---|---|
| pattern | `LD_Full_Module` (26 lines) | `LD_Full_ProtoModule` (12 lines) |
| timing file | `15.300.30.txt` | `20.300.30.txt` |
| pressure (psi) | 19.5 (operator 2026-12-04; 23 from 2026-11-24, 19.5 before; LabVIEW constant 18.5) | 12.5 (operator 2026-12-04; 14.5 from 2026-11-24, 12 before; LabVIEW constant 11.5) |
| glue speed | 15 mm/s | 20 mm/s |
| corrections | `Corrections_Module_LD_Full.txt` | `Corrections_Protomodule_LD_Full.txt` |

Both: tip 0.35 mm above the part, Z height 30 at 14 mm/s (the wait height is exactly 30 above the
glue height, as LabVIEW: 53.609 / 83.609 live, 2026-11-16), 300 mm/s between lines. Per line, as
Go.vi: Z down to the glue height; glue on (measured "time to go down" − 450 ms) after the
Z-down starts; the XY line starts when Z has arrived; glue off (measured "time to dispense" −
450 ms) after the line starts, in parallel with the move; Z up. **Differs from Go.vi:** Go.vi
starts the line at glue-on, while Z still finishes ~5 mm of its descent (its Z Go returns
immediately). Tried 2026-11-14; the bead start looked wrong, so pygantry waits for Z again until
the experts check (operator).

> **Glue-off lead (2026-11-14):** the diagram's constants are "End Dispense Delay" 450 and
> "Start Dispense Delay" 740; which feeds the glue-off wait is not certain (two wires overlap in
> the exported diagram). With 740 the operator found the glue stopped too early at the line
> ends; set to 450 for now (`dispense.SETTINGS` `off_lead_ms`; `on_lead_ms` 450). **Module (hexaboard)
> since 2026-11-17: `off_lead_ms` 0, no early glue stop** (operator: "I really don't like it"); glue OFF at
> the line's measured end, which the real motion reaches about 50 ms later. **Protomodule since
> 2026-11-24: `off_lead_ms` 100** (operator; 450 stopped the glue about 470-500 ms before the
> real line end). To be checked in LabVIEW 2021 (click the subtraction input wires in `Projects\Go.vi`).
The first move is ClearXYZTheta Go: Z up, XY at 300, U to the part's angle, Z down at 15.

- **Glue Z** = TF Z + syringe row − thickness − pedestal row + tip offset − 0.35
  (Carrier Tray Find Workspace.vi: Z + (−Thickness) + (Syringe ? 0 : −pedestal)).
- **Thickness** = LabVIEW's "Proposed thickness for assembly dispense" (from the parts
  database). It depends on the parts, so it is entered on the tab; there is no default.
  Enter the base plate (about 1.6 mm).
- **Silicon um** (module only, operator 2026-11-24): the silicon is on the base plate by then
  and the glue goes on the silicon, so its thickness is subtracted too (the tip goes up by it).
  120 / 200 / 300 um, default 300; Dispense and Assembly share the field (and it sets the DB
  record's sensor thickness when that has the value). A protomodule's glue is on the bare base
  plate: no silicon. The place lowers until contact, so it keeps the thickness alone.
- **Secure syringe is the first step of every GLUE run (2026-11-14)**, on the Dispense tab and
  in the assembly. The separate buttons are gone. The tip goes to the tray's syringe spot at
  the pedestal height. You put the real syringe in its holder, press it onto the pedestal,
  tighten it and press **OK** ("secured"). The head goes back up and the glue run starts.
  **Cancel** stops there with nothing dispensed.
- **Remove syringe is the last step of every GLUE run (2026-11-24)**, on the Dispense tab too
  (before, the tab's run ended with the head at travel height over the last glue line). The
  head goes back to the syringe spot, the tip 5 mm above the pedestal; take the syringe off and
  press **OK**, and Z goes up. In the assembly it comes after the glue, before pick and place.
- **The glue timer (2026-12-03):** from the syringe secured (OK) to the last dispense line
  done (the glue on the last base plate / silicon). The Dispense tab shows it
  running (min:s), then frozen at "dispense done" or "stopped" (the Assembly tab too until
  2026-12-04; the operator: no other step's status is shown there either). The message log says it at the
  end of each position but the last ("... done M:SS after the syringe was secured"), and
  at the end ("glue timer: M:SS (N s) from the syringe secured to the last dispense line
  done"); the same lines go to the log file.
- **Secure syringe does not use the thickness (2026-11-16):** the tip goes to the syringe
  pedestal at TF Z + syringe row + tip offset (tray 3: 65.62; LabVIEW about 65.5), whatever the
  parts. The tip is set against the fixed pedestal, and the thickness is used only for the glue
  height. Until 2026-11-16 pygantry also subtracted it here, which cancelled it out of the glue
  height (about 1.25 mm too low over a 1.6 mm base plate; those runs used 10-20 mm clearance).
- **Timing measured on every run (2026-11-16):** the position is sampled every ~10 ms during
  each descent and line. The run reports when the tip really moves and arrives, against glue ON
  and OFF; the table goes to `out/dispense_timing/`. Live dry run and dummy GLUE run, protomodule
  tray 3: lines take LabVIEW's file times within ~50 ms; OFF 496 ms before the real end (design
  450); ON 543 ms before the tip moves. (The log's "move done" times, 0.3-1.1 s later, are when
  pygantry noticed, not the motion.)
- **Button:** "Dispense GLUE". Extra clearance defaults to 0 (= LabVIEW).
- **No dry run (removed 2026-12-03, operator):** every run is the same sequence (Secure
  syringe, the lines with the glue on and off, Remove syringe). To test without glue, run it
  with an empty syringe; the code makes no difference. The `dispense` job needs `glue=true`.
- **Dispenser by hand (testing)**, at the bottom of the Dispense tab (its own Dispenser tab until
  2026-12-03): status, read-only check, set pressure, glue on/off, timed shot, raw toggle.

## Phase 3, step 3: pick and place (module), 2026-11-12

`pygantry/pickplace.py` and the **Pick & place** tab: LabVIEW's Pick and Place Execute.vi as
run by "Pick and place sequence" 1 (a normal module), read from TTU's block diagrams.

1. **Pick up PUT** (Primary Pick Up): to the PUT fixture position (Pick Up Tool
   Fixture/Region 3.txt) + tool offset, lower until the compression sensor trips, Tool
   Primary Valve on (wait for its sensor), Z up, U to 0.
2. **Pick up part** (Secondary Pick Up): first the component tray's vacuum line ON and sealed
   (below), then to the measured component's center + tool offset, U to the part's angle,
   lower until contact, Tool Secondary Valve on (wait), the component tray's vacuum line off
   (wait; a hexaboard's line: no wait either way, below), slow lift, Z up, LabVIEW's "Remove Paper" prompt
   (hexaboards) or "Check o-ring" (silicons, operator 2026-12-04: the part hanging on the head, confirm
   the o-ring is placed correctly before it goes down). The order of the hand-off is
   LabVIEW's (Execute.vi, Secondary Pick Up: Tool Secondary ON and its sensor, then the tray
   line OFF and its sensor), so the part is always held by one side or the other.
3. **Place** (Put Down All): to the assembly tray position's center (− pedestal row −
   thickness, + corrections) + tool offset, U to its angle, lower until contact, the tray
   position's o-ring vacuum on (wait), Tool Primary and Secondary off (wait), Z up, U to 0.
   The PUT stays on the assembly, held by the o-ring vacuum while the glue cures.
   **The o-ring is checked until it seals** (operator 2026-12-04): on the first full protomodule
   run, tray 3 pos 1's o-ring did not seal within the 15 s every vacuum wait had, and the run
   stopped with the head down on the glue; it sealed later, by hand. Now the place keeps checking
   (as LabVIEW), tells the operator every `vacuum_timeout_s` (check the hose, the PUT flat) while
   the head keeps holding the PUT and the part, and carries on once sealed. ABORT stops the wait
   with nothing released.
   **Every vacuum ON wait keeps checking (operator 2026-12-04, later):** the 15 s limit stopped two
   more runs that day with the seal coming a little later: the head's part vacuum (Tool Secondary)
   on silicon 101276 at 15:45, and Tool Primary on a module's PUT 1 at 16:27 with the glue out on
   all four positions (earlier both had sealed in 0.4-0.9 s). "Change the sensor check time to
   inf; as soon as the sensor reads ON, carry on." So the head's Tool Primary (PUT pick-up) and
   Tool Secondary (part pick-up), the o-ring, the tray hold-downs and a silicon's component line
   all keep checking, tell the operator every `vacuum_timeout_s` (15 s) what to check, and carry on
   once sealed (`pickplace._wait_on`). ABORT stops the wait; nothing is released, the head stays
   down. The waits for a vacuum to read off (the releases) still give up after 15 s.

- **The silicon center check never runs with a PUT on the head (2026-12-04).** The pick-up step
  used to run it whenever it was not turned off (only the assembly turned it off). The check takes
  the camera to the fiducials' height (Z ~75.8) at 15 mm/s with no contact sensing; with the PUT
  on, the PUT meets the silicon at Z ~66. The Pick & place tab's Run 1-2-3 on comp tray 1 pos 2
  re-checked silicon 101276 (passed at 00:59 already) with PUT 2 on, and pressed it ~10 mm into the
  part until the Z axis faulted. Now:
  - `pick_up_component` never checks;
  - `components.check_center` refuses while a PUT is on the head (`pickplace.put_on_head`: Tool
    Primary valve or sensor ON);
  - the tab: a silicon not checked yet is checked by Run 1-2-3 before the PUT pick-up; "2 Pick up
    part" refuses it.
- **The Pick & place tab uses the Run panel's type for the tray corrections** (it used the
  module's on a protomodule: 20 um in X on tray 3 pos 2).

- **Component vacuum (2026-11-14):** the component must not move between its measurement and
  the pick-up. **Component vacuum ON** (Pick & place and Assembly tabs) turns on the chosen
  slot and position's Si/PCB line and waits for its sensor to read ON (sealed). Press it
  right after placing the part. The part pick-up and the assembly do the same before
  anything moves. If the line does not seal, they keep checking (since 2026-12-04; before, they
  stopped after 15 s), telling the operator every 15 s (part not flat, or the line not connected);
  ABORT stops it, with the valve left ON. The base plate's vacuum stays manual:
  nothing in the process releases it.
  **Hexaboards: no seal check (operator 2026-12-04).** Hexaboards don't seal well on the component
  tray, so for them the line is turned ON and the work goes on, and at the pick-up it is turned OFF
  and the work goes on: its sensor is not read either way (`pickplace.hold_component(kind=...)`).
  Silicons seal properly and are checked as before. Which part it is: the measured record's
  `kind` at the pick-up and in the assembly. The buttons and the `vacuum_hold` job use the Run panel's
  type (Module: hexaboards; Protomodule or none chosen: checked). Unchanged for every part: the
  bellows head's Tool Primary / Secondary (checked), the tray hold-downs, the assembly tray o-ring.
- **Tray hold-down vacuum (2026-11-14; mapping confirmed on the gantry 2026-11-16):** both trays of the
  table slot in use (the assembly tray and the component tray) are held down ON and sealed
  before anything moves (Pick up PUT, Pick up part, Place and the assembly), and pygantry never
  turns them off (only **All valves OFF** does). The lines come from LabVIEW's
  Workspace/Secure-Release Region.vi: Region Valves/Sensors [0] assembly tray slot 1, [1]
  component tray slot 1, [2] assembly tray slot 2, [3] component tray slot 2 (the PUT fixture
  has none). **Vacuum ON (trays + part)** on the Pick & place and Assembly tabs holds the slot's
  two trays and the part's line, each waiting for its seal. The operator checked all four lines
  on the gantry (2026-11-16): each holds the tray its label says.
- **Tool offset** (Add Tool Offset.vi) = bellows offset (29.984, 117.424, −12.5) + PUT −42
  + (−0.5) in Z: (29.984, 117.424, −55.0). U = the angle in degrees, absolute (Straighten.vi).
- **Table slot and position** (operator, 2026-11-13): chosen first on the tab, once for all
  three. The PUT holder, the component tray and the assembly tray used together are always in
  the same slot and at the same position (PUT position 1 → component position 1 → assembly
  position 1). Slot 1: PUT fixture rows 1/2, component lines 1/2, o-ring lines 1/2; slot 2:
  rows 3/4, lines 3/4. Only parts measured at that position are offered; a part at the other
  position is refused. Trays 1, 3, 5… usually sit in slot 1 and 2, 4, 6… in slot 2: a tray
  number that doesn't match the slot gets a warning.
- **Vacuum lines** (LabVIEW's pin map): component line N = Region 2 pos N Si/PCB vac,
  assembly o-ring line N = Region 1 pos N o ring vac.
- **Speeds:** XY 300 without a part, 100 with one (LabVIEW's case labels were cut off;
  this is the cautious reading), Z approach 15, lowering 2 mm/s, retract 15, U 25°/s.
- **LabVIEW's values are a baseline here, not tuned** (operator, 2026-11-13; unlike
  dispensing). LabVIEW's single Z tool offset (−55: bellows −12.5, PUT −42, −0.5) put every start
  12–46 mm above the real contact. pygantry uses Z offsets measured on the gantry (2026-11-14,
  where the compression sensor came on): **expected contact = reference Z + offset**, with
  PUT: fixture row Z −10.266 (PUT 3), part: fiducial focus Z −8.704 (hexaboard, component tray 2
  pos 1), place: tray surface −43.079 (tray 4 pos 1, thickness 0.3). The slow lowering starts
  10 mm above the expected contact; each step's **start lowering at Z** can be typed on the tab;
  the log reports every contact against the expected Z, to refine the offsets (one run each so
  far). The X/Y tool offset is LabVIEW's. Dispensing is not affected.
- **Added by pygantry** (LabVIEW has none): the approach is LabVIEW's (clearance 0, set
  2026-11-13); lowering stops with an error after 50 mm without contact (or at the Z limit); the approach stops
  if the tool is pressed early (e.g. a stack thicker than the entered thickness); vacuum ON waits keep checking until sealed (ABORT stops them; 2026-12-04), the releases time out after 15 s; on any error nothing is
  released. The contact Z is logged next to the expected Z, to check the part heights.
- **Not done:** LabVIEW's 20-minute cure timer and release of the o-ring vacuum (use the
  Vacuum tab), the camera check after placing (Pickup_Test_Number 4/5), the pick-up test
  sequences 2/3.
- **Run live 2026-11-14** (PUT 3, hexaboard on component tray 2 pos 1, tray 4 pos 1): the
  contact heights of that run set the Z offsets above. Simulator tests: the whole sequence, no
  contact, contact during the approach, a vacuum sensor that never confirms, the order checks,
  dry-run, and the GUI tab.

## Several positions in one run (2026-11-24)

The operator: "we should be able to dispense and assemble on multiple positions in one run".
The **Dispense** and **Assembly** tabs choose **table slot 1/2 × position 1/2** (no more tray
position 1-4): per slot its assembly tray (Assembly: and its component tray), per position a
tick, its thickness (a typed thickness fills the blank ones of the ticked positions) and its
silicon. The two tabs describe the same run: a change in one is copied to the other.

- **Dispense run:** measure the trays of the ticked positions (TF, BF; when "measure the trays
  first" is ticked, the default) → Secure syringe once (at the first position's tray) → the
  glue on each position in turn (slot, then position) → Remove syringe once.
- **Assembly run:** vacuum ON (both trays of every slot, every part) → measure the assembly
  trays → measure the parts (webcam guess, 4 fiducials, a sensor's center check and ID; when
  "measure the trays and parts first" is ticked, the default) → the checklist (safe mode) →
  Secure syringe → the glue on every position → Remove syringe → PUT, part, place on every
  position, in the same order as the glue → Z up and home. Untick "measure first" to use this
  session's measurements.
- **One assembly type per run**; each position once (`assembly.check_many`).
- **A pick and place that fails after the glue:** with nothing on the head (tool vacuum off),
  the operator chooses **Retry** (that position again), then **Skip** (its glue stays on; on
  to the next) or **Stop**. With the PUT or the part still on the head it stops: finish by
  hand on the Pick & place tab.
- **Glue to place time** is logged per position ("placed N s after its glue"); with 4
  positions the first is placed roughly 6-8 min after its glue.
- **DB records: one per position (2026-11-24).** N positions mean N parts, N baseplates and N
  (proto)modules. The DB record tab keeps a record per table slot / position: picking a slot
  and position on the tab shows that position's record. The IDs, the name, the PUT, the trays
  and the comment stay with their position; type, batches, operator and times are shared.
  - **Fill from assembly** fills every placed position (`asm_last_all`), or every ticked one
    before a run. A part's ID read on the gantry becomes the top layer of the position that
    takes that part (its slot's component tray, the same position).
  - Check, Save and Push work on the record shown: push each position's record in turn.
  - A line under the buttons lists each position's record (base, top, name).
- Code: `dispense.check_targets`, `dispense.run_many`, `assembly.run_many` (`assembly.run` is
  `run_many` with one plan); GUI `_targets_frame`, `_measure_tray_work`, `_measure_comp_work`.
- **Not run on the gantry yet.** Simulator tests: two positions (glue both, then pick and
  place both, one Secure / Remove syringe), Skip and Retry, measure-first order (tray, part,
  glue), the tabs and the jobs.

## Phase 3, step 4: one assembly, glue then pick and place (2026-11-14)

`pygantry/assembly.py` and the **Assembly** tab (third tab, after the two measurement tabs):
LabVIEW's Assembly Run.vi (Classes/Assembly/Run.vi), which runs the glue routines and then
the pick and place routines on fixtures measured once.

- **Operator's order:** components on their tray, base plate (module: the protomodule) on the
  assembly tray; measure the assembly tray (Assembly tray tab) and the component (Component
  tab); then **Assemble (GLUE)**, which starts with Secure syringe. The tray is measured **once**: the glue path
  and the place target come from the same tray result (operator: the tray does not move in
  between).
- **Assembly type** decides the path and pressure (as the Dispense tab) and the component:
  Module LD Full → LD Full hexaboard; Protomodule LD Full → LD Full sensor. A component of the
  other kind is refused.
- **Table slot and position** as on the Pick & place tab (all positions match). One
  **thickness** for both steps: LabVIEW's Thickness from the parts database, what sits on the
  pedestal; for a module the **silicon um** (default 300) is added to the glue height.
- **Sequence:** a checklist dialog, in safe mode only since 2026-11-17 (LabVIEW's "BP vacuum on",
  "BP paper removed", "Sensors inspected", plus epoxy loaded) → component vacuum ON and sealed → silicon center check
  (protomodule) → Secure syringe → the
  glue (Dispense tab's run, with its own confirmation) → **Remove syringe** (operator 2026-11-21:
  the head goes back to the syringe spot, the tip `dispense.REMOVE_ABOVE_MM` = 5 mm above the
  pedestal, and the operator takes the syringe off before pick and place; Cancel stops there with
  the glue on) → Pick up PUT → Pick up part ("Remove Paper" / silicons: "Check o-ring") → Place → Z up to the travel height, then **Home**
  straight from the place (operator 2026-11-21; LabVIEW's Run.vi parks at X 625 Y 300 instead, and
  the operator homed after every assembly anyway) → "Transfer the PUT vacuum to the external pump if
  needed". The log gives the time from the end of the glue to the placing.
- **Everything is computed before anything moves** (glue path, PUT, part, place targets):
  a wrong input stops before the glue goes on. **Stop after step** stops before the next step
  or glue line; a stop after the glue says the glue is on the base plate.
- **Defaults between tabs** (operator 2026-11-14): what Assembly, Dispense or Pick & place
  selects (type, table slot, position, assembly tray) becomes the default of the other two and
  of the measurement tabs: Assembly tray gets the tray; Component gets the part of the type
  (hexaboard for a module, silicon sensor for a protomodule), the position, and a component
  tray of the table slot (odd for slot 1, even for slot 2). The Fiducials dropdown (Detect,
  Center, Focus, Record) follows the tab: the tray circle on Assembly tray, the part's own
  fiducial on Component. Only defaults: every field can still be changed by hand.
- **Dispense clearance mm** (default 0 = LabVIEW): raises the glue tip for a test run (glue and
  waiting heights together; same descent, timing and path; pick and place unchanged). Shown in
  Show plan and the checklist as TEST.
- **Dummy run:** the same run with an empty syringe (operator 2026-11-14), so the dispenser's
  on/off is tested too; there is no run without the dispenser.
- **Start Z** of the slow lowering: the Pick & place tab's fields (blank = 10 mm above the
  expected contact).
- **Differences from LabVIEW:** no fiducial finding inside the run (the measurement tabs do
  it); nothing is released at the end (the o-ring keeps holding the PUT); home instead of the
  park at X 625 Y 300.
- **Open:** the place offset (−43.079) was measured with a hexaboard. A silicon sensor is
  thinner, so on a protomodule the contact should come about 1.3 mm lower; the 10 mm start
  clearance covers this, and the log will show it.
- Placing here uses the assembly type's tray corrections (Corrections_Protomodule_LD_Full.txt
  for a protomodule); the Pick & place tab still uses the module's.
- **Not run on the gantry yet.** Simulator tests: input checks, one tray result for both steps,
  the whole run (glue before the PUT, Remove syringe, home at the end), the checklist refused, stop after the glue,
  dry-run, the GUI tab.

## Hexaboard holes: detection and centering by eye (2026-11-14)

- **Slanted holes:** the backlit disc is clipped by the rim (a lens shape), so the edge fit is
  rough at every exposure (series in `out/images/series_20261114_110513`). The edge limit
  (`max_fit_rms_rel`) is 0.06 (was 0.035): such a hole at 50 ms / gain 2 is accepted (rms 24.5 px,
  center stable to 1 px), at gain 1 still refused (its center moves). Accepted as a systematic
  (operator); keep the same camera settings for all hexaboard holes.
- **Camera fallbacks** (`machine.json` camera.features.<feature>.fallback): hexaboards are lit
  from below through the tray, so brightness depends on where they sit. Not found at 50 ms /
  gain 1: 50 ms / gain 2, 100 ms / gain 2, 25 ms / gain 1 are tried; the first that finds the
  hole is kept for its Center and Record (`Gantry.camera_choice`); each Align starts from the
  default again. Settings set by hand (Set) are used alone.
- **Guide circle:** the camera view draws the expected fiducial size around the crosshair
  (features.json `display_radius_px`: hexaboard 470, tray circle 108, sensor 282 px), to center
  by eye and Record when detection fails. On a slanted hole align the thin outer rim.
- **Exposure series** (button in the camera corner, or `scripts/exposure_series.py` with the GUI
  closed, camera only): 8 images at 5-50 ms / gain 1-2, each through the detector, saved in
  `out/images/series_<time>/`; the camera settings are restored.

## Room temperature and humidity from the database (2026-11-14)

`pygantry/db.py`, read-only: the newest row of `temp_humidity` for the location in
`assembly_data/Controllers/Temperature_humidity_log_location.txt` (LabVIEW's
Get_temperature_humidity_from_DB.vi, same query without its "today only" condition; an old
reading is marked OLD). TTU's locations are Lobby, Wirebonding Room, Chase Area and **Gantry
Room** (pygantry's); LabVIEW's file still says UCSB's `main_clean_room`, which has no rows here.

- Shown on the third status line above the camera view, refreshed every minute.
- Read and logged at the start of every Assembly, Dispense and Pick & place run.
- Connection: `assembly_data/Database Config/conn.txt` (LabVIEW's file, copied; git-ignored,
  never committed). Driver: `pg8000` (pure Python; the gantry PC's Python is 32-bit).
- Writing assembly records: see the DB record tab below.

## The assembly record for the parts database: DB record tab (2026-11-15)

`pygantry/dbrecord.py`: what LabVIEW writes after each assembly (Stack.lvclass's Data entry
form, Get stack name and Check valid stack ID; postgres_tools.py's `assembly_data_as_list`).
Optional and on its own for now (later part of the assembly chain): nothing on the tab moves
the gantry, and nothing is written unless the operator presses **Push to DB** and confirms the
rows.

- **Fields:** type (proto/module), resolution, geometry, sensor thickness, baseplate material,
  ROC version; baseplate + sensor IDs (protomodule) or protomodule + hexaboard IDs (module);
  the protomodule/module name; table slot and position (1/2 each, as on the other tabs; the
  database's position 1-4 and the PUT position, which LabVIEW sets to the same, are made from
  them: slot 1 = 1/2, slot 2 = 3/4); assembly tray, component tray and PUT IDs; operator
  (Operators.txt), glue and tape batch, adhesive (Hybrid), sensor grade; date, start and end
  time, temperature and humidity (**Read T/RH**); comment. Institution: Institution.txt (TTU).
  Base plates: CuW and Ti only (what TTU has, 2026-11-16).
- **Shared with the other tabs (2026-11-16):** the type, slot, position and assembly tray
  chosen here become the defaults of Assembly, Dispense, Pick & place and the measurement tabs,
  and theirs of this tab. For example, protomodule sets Dispense and Assembly to Protomodule LD
  Full and the Component tab to the silicon sensor.
- **Date, start, end: automatic (2026-11-16):** the date is today's. Dispense GLUE (or
  Assemble) sets the date, the start and the room's T/RH. Place (or the end of Assemble) sets
  the end, and the end of Assemble fills the record. All of them can still be edited.
- **Fill from assembly:** the last assembly run of this session (type, position, trays,
  start and end time), or the Assembly tab's current choice. The IDs, name and batches are
  typed (or scanned). Operator, batches, tray and PUT IDs and the type are remembered for the
  next record (`out/db_records/last_form.json`).
- **Name:** `320` + P/M + resolution + geometry + thickness + baseplate + ROC + institution +
  4-digit serial, e.g. protomodule `320PLF3WDTT0154`, its module `320MLF3WDTT0154` (the same
  serial, as in TTU's database). **Next number** reads the largest serial in the database + 1
  (read-only); a module takes its protomodule's name with P -> M.
- **Check:** missing fields (errors), then LabVIEW's checks, word for word (Stack's Check
  valid stack ID.vi; Database Entry's Check valid sensor and Check parts acceptable):
  - the name's characters 5-8 = resolution + geometry + thickness + baseplate material;
  - protomodule: the baseplate ID starts `320BA` + geometry + resolution + material
    (`320BAFLW` for LD Full CuW); the sensor ID's first digits give its thickness and
    resolution (`kind_of_part/sensor_thickness_resolution_type.csv`: 1 = 300 um LD, 2 = 200 LD,
    25 = 200 HD, 3 = 120 HD), which must be the type's;
  - module: the hexaboard ID starts `320X` + resolution + geometry (`320XLF`); the
    protomodule's ROC letter (9th character) = the hexaboard's (8th), e.g. D = HGCROCV3d;
  - not used: LabVIEW's tray and PUT ID first-digit rule (assembly tray 1, component tray 2/3,
    PUT 4/5: UCSB's numbering). TTU's IDs are 1, 2, 3, so it asked on every run; the operator
    (2026-11-15): what matters is that sensor, hexaboard, module type and specs match;
  - the database (read-only): parts absent, already used up (or obsolete), the name already
    assembled.
  As in LabVIEW, each is a question, not a stop: the push dialog shows them and defaults to
  Cancel ("Rectify parts"); OK = "Continue with current parts". Checked on TTU's last six
  assemblies (2026-11-13): no questions come up.
- **Push to DB:** runs the database check, then shows the questions and every row. Protomodule: proto_assembly, then the baseplate and
  sensor rows get the proto_no (added if unknown; the sensor also gets the grade and the
  assembly's date/time as inspected). Module: module_info, module_assembly, the protomodule
  and hexaboard rows get the module_no. One transaction; a name already in the database is
  refused. Every SQL statement was checked against TTU's schema with EXPLAIN (never run) on
  2026-11-15; no record has been pushed by pygantry yet.
- **Saved locally always:** `out/db_records/<name>_<date>_<time>.json`, with the rows and the
  push result. No base or top layer ID = a dummy run: saved, never sent (as LabVIEW). The
  simulator never reads or writes the database.
- Not done: LabVIEW's post-assembly update (end time and comment added later), the
  multi-module form, cure times, reading thicknesses from the database.

## Operator feedback after the 4-board measuring (2026-11-24)

Built the same night, for the next gantry test. Simulator tests only so far.

- **Taking over from the program** (next to ABORT: Take control, Hand back, Stop run).
  - Take control makes a running Measure all (a tray's, a part's, or the ones inside an
    assembly's "measure first") wait at its next fiducial.
  - A fiducial the program can't find hands control to the operator by itself, instead of
    stopping the run.
  - While the run waits, the operator's own actions (jog, Go to, Align, Record...) run in the
    waiting run, and the tab shows that part.
  - Hand back goes on. A fiducial the operator recorded is kept, not measured again. Stop run
    ends the run there.
  - Remote jobs (agents) are refused while the operator has control (except read_gui).
    GET /status shows `operator_control` {on, waiting, reason}.
  - It doesn't pause the glue or a pick and place; use ABORT there.
- **Status line (operator 2026-12-04: "a status bar saying the current step ... so that we can know
  where it is and why it gets stuck"; "we should log them").** One line above the camera view:
  - running: time on this step (and in the job), the job, its latest message, e.g. "0:35 on this
    step (6:10 in all) | assembly slot 2 pos 2 | pick&place: the part on the PUT (Tool Secondary
    Sensor) not sealed after 30 s: ..." (blue; amber after 45 s on one step);
  - an open question: "WAITING FOR THE OPERATOR 1:32: Secure syringe ..." (orange); the operator
    holding control: "WAITING ...: the operator has control";
  - idle, with the last job's outcome and time ("... FAILED at 16:27:33 after 15:20").
  Each job's start, every message while it runs and every wait for the operator go to the log
  ("step [job]: ..."). Agents get the same in GET /status and `read_gui` ("step": state, text, job,
  seconds_on_step, seconds_in_job).
- **A step that stops on an error is in the log too (2026-12-04).** "... FAILED: ..." / "REFUSED"
  were only on the screen: the 15 s vacuum stops at 15:45 and 16:27 left nothing in the log after
  the valve ON.
- **Vacuum on close: a reminder, never automatic** (operator's rule). With any valve ON,
  closing asks: Yes = all valves off, then close; No = leave them ON and close; Cancel = stay
  open.
- **Layout:** a divider between the left (view, log) and the right (controls) that the
  operator drags. The left starts at 62% of the width. The place is kept in
  `out/gui_layout.json`.
- **Tray fiducials: webcam first** (`webcam.locate_marks`). Before Measure all of a tray, the
  webcam looks at TF and BF (head at Z 0). Where it finds the chips, the microscope starts and
  searches 2 rings (about ±2.4 x 1.8 mm).
  - A chip more than 10 mm from its last place isn't taken (another chip).
  - Nothing found: the last record, as before. Off with `webcam.TRACK["tray_before_measure"]`.
  - **Each mark's usual error is learned (2026-12-04).** Operator: tray 2 BF "always fails ... the
    same wrong position". Record minus the webcam's guess, 5 runs 12-04 00:52-16:04 (webcam at Z 0):

    | mark | dX (mm) | dY (mm) |
    |---|---|---|
    | tray 2 BF | -0.10..+0.11 | **-0.41..-0.49** |
    | tray 2 TF | -0.09..-0.04 | -0.19..-0.30 |
    | tray 3 BF | -0.15..-0.06 | -0.19..-0.32 |
    | tray 3 TF | -0.11..0.00 | -0.54..-0.30, once +0.01 |

    The microscope sees +/-0.35 mm in Y, so tray 2 BF was never in its first picture: every time a
    look-around, and its match sometimes under the threshold (0.800-0.819 against 0.828). Now every
    mark keeps its samples (`out/webcam_tray_bias.json`, machine state; seeded from those 5 runs) and
    the next guess adds the median of the newest 8 (`webcam.tray_bias`; none below 3 samples, a
    sample over 1.5 mm off is a wrong match and not kept). Replayed on the 5 runs: tray 2 BF within
    0.06 mm in Y and 0.21 mm in X (in-sample). A webcam calibration (new mount) sets them aside.
- **Components: one outline model per part type** (`partmodel.py`), not a reference per
  position.
  - The part's outline (a regular hexagon centred on the 4 fiducials, flat-to-flat W) is
    found in webcam pictures from the usual heads. On component tray 2 only the left ones are
    used, and the part may be seen in part.
  - The search scores the edges along the outline, darker inside and brighter outside, so the
    tray's own pocket outline doesn't fit. It goes coarse to fine: +/- 12 mm, +/- 4 deg, then
    0.06 mm / 0.04 deg. A fit that isn't clear is refused.
  - The fiducials follow the part frame. Their 2-ring search finds them from there.
  - **The webcam's bias.** At a part's height the webcam is off by about 0.7-2 mm, and the bias
    changes across the table (component tray 2's Y about 0.8 mm from tray 1's). It is learned
    automatically: after every Measure all, the webcam pictures taken for the reference give one
    sample (outline fit minus the microscope's fiducials). The model keeps the newest 24; a part
    uses them weighted by nearness.
  - Taught from the 2026-11-24 references: hexaboard W 165.0 mm, 4 bias samples, in
    `config/part_models.json` (machine state, not committed). Leave one out (3 positions'
    bias, a prior 5 mm and 1.5 deg off): the worst fiducial within 0.3-0.8 mm, once 1.8 mm.
  - Measure all tries the model first, then the position's own reference (still taken), then
    the last record. Job `teach_part_model` {kind, tray, position} teaches a type from a
    measured part (the silicon: not taught yet).
- **The webcam as a real camera (later the same night).** The FD dots showed the webcam's error
  depends on where a point lands in the picture: about 0.6 mm near the centre, up to 2.2 mm in
  the bottom-left corner, the same on every board and tray. The cause was the lens distortion and
  the ~3 deg tilt, which the affine calibration didn't model.
  - `webcam.Camera`: a pinhole camera fixed to the head (position, turn, focal length, radial and
    tangential distortion), stored in `config/webcam_calibration.json` under "camera".
    `to_gantry`, `head_for` and `project` use it, at any height and head Z; without it, the old
    affine model stays.
  - Fitted on 33 points at 2 heights: tray 2 / tray 1 TF (Z ~80.5) and the 4 hexaboards' FD dots
    (Z ~63.6). Result: 1.5 px rms (~0.17 mm). With one board left out, its FDs within 2.9 px
    (0.32 mm). The camera sits 165 mm above the tray at Z 0, tilted 3.2 and 0.9 deg.
  - It keeps learning by itself: after each Measure all, the hexaboard's FD dots (and a tray's TF
    from its webcam-first picture) go to `out/webcam_obs.json`. Job `webcam_refit` (no motion)
    refits and keeps the result when the fit is good. A Calibrate on a tray mark drops the camera
    model, since a moved camera needs a refit.
  - With it, the outline fit's bias on the 4 boards is under 0.2 mm, so the bias was the camera,
    not the board or its placement. The hexaboard is 166.4 mm across.
- **Hexaboard FDs from their dots** (operator's suggestion). After the outline, each FD's backlit
  dot is looked for within 14 px of where the outline puts it. The board's FD layout is fitted to
  the dots that agree (within 0.5 mm), which also places the FDs out of view (component tray 2's
  right side). Leave one out on the 4 boards: the worst FD within 0.15-0.20 mm, once 0.63 mm
  (only 2 FDs visible).
- **Centring the webcam on two FDs** (operator: the picture is tilted, so centre it; robust to a
  remount). After the outline and dots, the head moves until an FD's dot is at the picture's
  centre (within 3 px, 1-2 moves, `partmodel.center_on`). There the lens and the tilt don't
  matter: the FD is the head + the centre offset at the part's height.
  - The two FDs on the board's left side (`pick_pair`; operator: the same on every tray and
    position, always in reach: FD1 and FD2 on position 1, FD5 and FD4 on position 2), and the
    board's layout give all four
    (`center_fds`). Two FDs that are not as far apart as the layout says (a neighbouring hole)
    are not taken.
  - The centre offset at the part's height comes from the camera model, or from the affine
    calibration with the height model. A correction is learned from every measured board
    (microscope minus the centred reading: the part model's `center_corr`). After a remount only
    the tray Calibrate is needed; the first measured hexaboard teaches the rest.
  - Simulator test: with the camera model's lens left out, off-centre readings are wrong, centred
    ones within 0.05 mm. About 5 more pictures per board (~10-15 s). Off with
    `partmodel.CENTER["on"]`.

## Silicons: the width, the corners (2026-11-25)

Four silicons measured on both component trays and both positions (Gary_the_gantry). The
webcam's first guess missed by 1.5-3.5 mm and the operator found three CH1s by hand.

- **What was wrong:** the silicon's width, taught that afternoon, came out at 169.0 mm. It had
  locked onto the tray pocket's orange tape and white strip, ~1.5 mm outside the silicon. A wrong
  width shows up as an offset that changes with the tray position. With **W 166.0** the four
  silicons' offsets agree to +/-0.15 mm. The width is now fixed (`partmodel.KNOWN_W`) and teaching
  no longer picks it. The offset is kept in table coordinates (`bias_at`): a part-frame offset
  that turned with the part was tried and was wrong at position 2 (turned 180 deg).
- **The corners** (operator: find something the webcam recognises next to the fiducials, as the
  hexaboard's FDs). Each CH mark sits at one of the silicon's cut corners. The reference point is
  the hexagon's corner without its cut: the crossing of the two flats next to it, each a straight
  edge fitted 12-40 mm from the corner (`partmodel.find_corner`). The pocket's tape makes a
  parallel edge further out, so the innermost straight edge is taken.
  - The four silicons' corners make a hexagon of 165.74 mm (`CORNER["W"]`), centred on the CH
    marks to 0.01 mm, each corner within ~0.05 mm. The layout is geometry, not learned. Only the
    webcam's offset on the corners is learned: `corner_corr` (+/-0.07 mm across the four), and
    `corner_corr_centred` for centred readings. Every measured silicon adds samples.
  - Only the corners next to the CH marks are used (0, 2, 3, 5). The top and bottom points read
    up to 0.9 mm off.
  - Measure all: the outline fit, then the corners in the same pictures (`corners_locate`). On
    the four silicons, from the record before that day and leaving each one out: the CH marks to
    0.13-0.19 mm, inside the microscope's view. Then the webcam centres on the two corners on the
    -X side (`center_corners`, as the hexaboard's left FDs), and the CH marks follow from those two.
  - Off with `partmodel.CORNER["on"]`. The pictures are taken at Z 0. The operator says the head
    may go 30-40 mm lower for a closer look; that's not needed so far (the edges are sharp).
- **Also:**
  - A look-around that sees only part of a fiducial at a picture's edge (a score of 0.5 or more,
    under the need) moves onto it and looks again with all exposures.
  - The exposure that worked is kept for the day across GUI restarts (`out/good_camera.json`).
  - A part's ID goes into the DB record shown only when its position matches.
  - The sensor ID reader failed on 3 of the 4 silicons. Two rows were cut where the strip's
    pictures join: the boxes shift sideways there, now allowed up to 0.3 pitch (`line_tol`). One
    box had a scratch across it that read as a burn mark: a mark must now cover 0.09 of the box
    (`mark_area`; burn marks are 0.15-0.35). All of the day's strips now read, and the 14 older
    strips read the same as before.
- **The evening run (4 re-placed silicons, moved 0.4-3.5 mm):** every CH mark was in the first
  microscope picture (CH1 26-258 um from the crosshair, the others within 36 um). Fixed after it:
  - Every fiducial's first picture uses the day's exposure that worked (`out/good_camera.json`),
    not only the look-around's. After a GUI restart, CH1 was found at the feature's own 15 ms near
    the picture's edge, then lost, overexposed, at the centre. Centre now also tries the other
    exposures once when the mark is lost after a move.
  - The ID reader's next box is the best match less how far its gap is from a box's (1 pitch) or
    a group's (1.39): a scratch between two boxes matched better than the next box and cut the
    row at 20 boxes (101375). All 22 saved strips read as before, that one now too.
- **The second run (moved a bit again):** fully automatic, every ID read, every first detect at
  5 ms. Then:
  - **The CH1 check** (as LabVIEW's "sensor CH1 check"), after the centre check and before the ID:
    - The camera goes to the computed CH1 point (TTU's `get_CH_1`) at the CH1 fiducial's height.
    - There it sees CH1's pad, with a step cut into one corner and slanted pads next to it. The
      picture's dark/bright pattern is matched with a reference picture of a checked CH1
      (`out/ch1_check/`, turned 180 deg for the other position), within 0.15 mm of the point.
    - Live pictures: CH1 0.95-0.98; the point turned 180 deg about the centre 0.04; a pos-2 CH1 not
      turned 0.00. Pass at 0.75; below it, the day's and the other exposures; then the operator
      decides. A failed check drops the result, as the centre check does.
    - Component tab: **CH1 check**, and **CH1 reference** (after Go to CH1: keep the picture in view
      as the reference). No reference: skipped. Assembly checks it before any glue, when not done.
  - **The exposure a fiducial starts at:** the last one that found its feature, from
    `out/good_camera.json`, whatever the day (it went to 15 ms first for every fiducial). A
    changed microscope light: the detect's fallbacks find the new one.
  - **T/RH** is read and logged at the start of every Measure all too (trays and parts), and fills
    the DB record's T/RH when it is empty (GLUE and Assemble still set it at their start).
  - **Focus:** the sharpest Z is one parabola through every image near the sharpest, from all the
    stepping stages, not the last three. Hexaboard comp1 pos2 FD1 (a flat curve): the 0.05 mm
    steps read 23.8 / 23.8 / 23.3, the tie went to the lowest Z, and the focus stayed 0.05 mm
    below the peak the 0.1 mm steps showed. A clear peak comes out the same as before.

## One Run panel, records per position, the webcam in the corner (2026-11-25)

Operator: Assembly, Dispense, Pick & place and the DB record were each asking for the same positions,
the DB form showed one position at a time, and the webcam was a tab among the steps.

- **The Run panel** (above the tabs; Hide folds it to one line). It is the only place to choose:
  - the type (Module / Protomodule LD Full);
  - each table slot's assembly tray and component tray;
  - the positions used, each with its thickness and silicon;
  - the one **now working on** (slot, position).

  Dispense and Assembly glue or assemble every ticked position (Assembly also needs each slot's
  component tray; Dispense does not). Pick & place works on the position now worked on, with its
  slot's tray and its thickness. The Assembly tray and Component tabs take that position as their
  default (the slot's assembly tray; the part type, position and component tray) but stay free to
  change, for measuring outside a run. The run is kept in `out/run.json` for the next start.
- **DB record:** the run's own fields on top (type, baseplate, ROC, operator, batches, date and
  times, T/RH). Below them a button per position with a record: the Run panel's ticked positions,
  and any with something typed in. A check mark means its IDs and name are in. Under the buttons,
  the position's own fields: IDs, name, grade, sensor thickness, trays, PUT, comment. The Run
  panel fills each ticked position's trays and sensor thickness.
  - **Check all, Save all, Push all:** every position's record. A record with an error stops the
    Push: nothing is sent, and the record is named. Records with no IDs are dummies: saved
    locally, not sent. The rest go out after one confirmation, each record its own transaction.
- **The webcam** sits in the window's top-right corner, no longer a tab:
  - its picture, about 7 a second (one frame each; the window redraws every 150 ms), while Live
    is ticked, during runs too (the run's own pictures and these take turns at the webcam);
  - Snapshot, Calibrate on a tray fiducial, and Reference / Locate for the Component tab's part.
- **Pages per position (later the same day):**
  - The Component tab has a button per assembly position (slot 1 pos 1 ... slot 2 pos 2). It
    shows that position's part: the run's part type, on the slot's component tray, at the
    position, with a check mark once measured. The type / tray / position boxes stay, for a part
    outside the run.
  - The Assembly tray tab has a button per table slot, with the slot's tray from the Run panel.
  - Positions (slots) not ticked on the Run panel are grey on the Component, Assembly tray and DB
    record tabs, and can still be opened. The DB tab now always shows all four record buttons.
  - An automatic run puts the fiducial it measures in the Fiducials box, so the microscope view's
    guide circle is the tray's, the silicon's or the hexaboard's.
  - Shorter texts at the top right (mode, Remote jobs, Safe mode); the webcam picture is 480 px
    wide (was 330).
- **Jobs and the old names** keep working: `asm_type` / `disp_type`, `tg_asm` / `tg_disp`, `pp_slot` /
  `pp_position`, `pp_tray` / `pp_thick` are the Run panel's fields.

## The webcam remounted (2026-12-03)

The webcam was remounted; the microscope camera was only reconnected (not moved), so the tool
offsets and contact Z relative to it are unchanged.

- **Connections:** the microscope is still IMAQdx `cam7` (the name is tied to its serial, not the
  USB port) and the webcam is still DirectShow index 0. No change was needed.
- **Microscope:** tray 1 TF/BF were found in the first picture, ~0.24 mm from the old record. The
  scale check (X +0.1 mm) gave 0.4371 µm/px against the stored 0.4425 (−1.2%), with a 0.3° turn.
  The stored calibration is kept. Tray marks and silicon now need ~5 ms (microscope light):
  silicon's default is 5 ms (15 ms its fallback; operator), and 5 ms is the trays' last fallback.
- **The tray mark's point** (operator, said again): on TF and BF alike, it is the small crossing of
  the **thin** L lines just outside the chip's thick black L, not the thick L's corner. The new TF
  template's point was first put on the thick corner, 7.5 px (0.82 mm) off. That error went into
  the calibration's offset. The calibration was then refit from the same 9 pictures with the right
  point: 0.1096 mm/px, turned 0.6°, offset (−104.44, +38.21) mm, rms 0.076 mm. That puts tray 1 BF
  and tray 2 TF/BF on their thin crossings within 1–2 px. The earlier fit is kept as
  `config/webcam_calibration_20261203_thick_corner.json`.
- **Two separate things** (operator):
  - **The calibration** needs the exact point, once per mount. It is made at Z 0, the height of
    every component picture.
  - **The run's guess** for the microscope only needs to be rough.
  - Lowering the head for a clearer picture is allowed (Z-only over the trays to 65–70; focus
    best 50 at Z 40, 60 at Z 60; pictures of all 4 marks at both heights are in
    `out/images/webcam/20261203_12*`), but a lowered height would need its own calibration (the
    marks move off-centre). Not needed so far.
- **Every tray's chip is the same, turned otherwise** (tray 2's ~45° from tray 1's). The new
  templates (tray 1 TF and BF, cut 12-03) are tried as cut, then at any angle (`detect_chip`):
  the chip alone (a mask over its outline), blurred, every 6° then 1°, and the point turned with it.
  - Offline: tray 2's chips at 0.74–0.76, within 2 px; elsewhere ≤ 0.63; threshold 0.62.
  - Live (tray 2): TF found at 0.77 (240 µm off), BF at 0.74 (41 µm off).
  - Templates from 11-24 (the old mount) are kept as `*_c922_1124.png`.
- **A tray mark keeps its own webcam guess:** each mark is found in its own picture, so TF's error
  is no longer applied to BF. On tray 2, BF was 41 µm from the webcam but 271 µm after TF's shift,
  and then not detected.
- **What the webcam had learned on the old mount is set aside** (`partmodel.MOUNT_LEARNED`, kept
  under `mount_set_aside`). A webcam calibration does this from now on.
  - Set aside: the hexaboard's centre offset (−0.21, +0.28 mm), the silicon's corner offsets
    (−0.07, +0.47 / centred −0.13, +0.71 mm) and the outline biases.
  - Part of their +Y was probably the old calibration's own thick-corner error.
  - Live: the first silicon's CH1 was ~0.7 mm off and needed one look-around. After that one
    sample, the second silicon's guesses were 21–36 µm.
- **The webcam's tilt (height model) refit:** `TRACK`'s `foe_px` / `camera_height_mm` were still
  the 11-24 mount's (975, 405) / 159 mm. A part above the tray plane (the hexaboard, ~17 mm) is
  shifted toward that point, so the old one put the hexaboard's first guess 2.0 mm off in Y and
  the silicon's 0.6 mm (the corner offset it then learned). Refit as on 11-24 (SIFT, the same head
  XY at Z 0, 40 and 60 over 3 tray marks; scale 1.345 at Z 40, 1.62 at Z 60, no turn):
  **(983, 568) / 156.4 mm**, the same point on all six pairs. The samples learned today with the
  old tilt are set aside before the GUI is restarted with it.
- **Silicon: the second corner from the first** (comp 1 pos 1): the outline's estimate was ~2.5 mm
  off; corner 3 was centred (0.09 mm from where the CH marks put it), but corner 2 was looked for at
  the estimate, past the 2 mm search, and both were dropped. Now the second corner is looked for
  from where the first one is, and with one corner only the estimate is moved onto it.
  Later (13:37, comp 1 pos 2) the first corner was itself 2.75 mm off the estimate, and the second
  was never tried: now every corner is tried, and a missed one again from where a found one puts
  the part.
- **No corners, no guess** (operator 2026-12-03): silicon 100296 was 2.5 mm off in pos 1 and,
  swapped, 3.6 mm off in pos 2; both times its corners neither fitted the hexagon in the pictures
  nor were centred, and the outline alone guided the microscope. Now that case stops in operator
  control before the microscope moves: find the first CH mark, Record, Hand back.
- **Measure all refuses instead of warning** (comp 2 pos 2 hexaboard, aborted by the operator):
  - after a hand-back without a record, FD2 was recorded where the operator had left the head
    (on FD5). Now a record that is clearly another fiducial's is refused, and after a hand-back
    the fiducial is looked for where the head is (the operator may have centred it), going to
    its prediction first only when the head is clearly on another fiducial.
  - the wrong FD2 then fitted FD4 62 / 71 mm off its webcam guess, and the head went there. Now
    a target past 10 mm from where the webcam located the part is refused, not moved to. The
    Go to / Record buttons still only warn.
- **A weak first match gets a second look** (comp 2 pos 1 hexaboard FD1): ~0.3 mm off the
  centre, the 0.43 mm disc scored 0.49 (min 0.60), and the look-around's images (0.9 x 0.7 mm
  apart) never showed it whole; centred, it is found at once. A match of 0.40 or more within
  0.8 mm in the first picture is now moved onto and detected again before looking around.

## Closer webcam pictures, and the GUI's order and colours (2026-12-03, afternoon)

The 4-silicon measure-only run (101375, 101445, 101251, 101276) missed corners, an ID and once
tray 2's BF. The operator's direction: instead of fine-tuning each miss, add a step. Each part is
located three times, each from the one before:

1. the webcam at Z 0 (as before): a rough estimate;
2. **the webcam with the head lowered** over that estimate: a closer, larger, sharper picture;
3. the microscope from the lowered picture's estimate.

- **Heights** (`webcam.TRACK["refine_head_z"]`): trays Z 60, silicon Z 60, hexaboards Z 40 (they
  stand ~12 mm higher; Z 60 later, once checked). The head goes up, over in XY, then down in Z only,
  and back up after the pictures (`take_pictures(head_z=...)`). The simulator's webcam draws every
  picture as at Z 0, so the GUI uses 0 there.
- **Mapping:** the 12-03 tilt refit (`foe_px` (983, 568), 156.4 mm) maps pictures at any head Z:
  1.345x larger at Z 40, 1.62x at Z 60 (`webcam.zoom`). Checked offline on the noon pictures of the
  4 tray marks: at Z 60 with the templates scaled to the picture, 0.054 / 0.083 / 0.231 / 0.025 mm
  from the microscope (tray 1 TF, BF, tray 2 TF, BF). At Z 0 they were 0.003-0.23 mm, so no better
  at noon, but the lowered picture is the larger, clearer one when Z 0's is hard to read.
- **Tray marks** (`locate_marks(head_z=60)`): the templates and the any-angle chips are scaled by the
  zoom (`detect_mark` / `detect_chip(zoom=...)`). Each lowered picture is kept in
  `out/images/webcam/` (`<time>_<TF|BF>_X.._Y.._Z60.0.jpg`).
- **Silicon corners and hexaboard FDs** are centred lowered (`center_corners` / `center_fds`,
  `head_z`). The centring tolerances scale with the zoom. Every centring picture is kept
  (`corner<k>_move<n>`, `dot_move<n>`, and `missed_<what>`).
- **Corner search ±3 mm** (`CORNER["center_search_mm"]`, was ±2): the estimates were 1.2-2.75 mm
  off. On silicon 100296's picture all 8 directions at 2.75 mm are found within 0.35 mm.
- **Learned corrections per height:** `center_samples` and centred `corner_bias_samples` carry the
  head Z they were learned at. A height with none uses no correction (not Z 0's).
- **Not done (operator: not systematic, not worth the code):** the ID box under a scratch (101251)
  or scoring 0.344 against 0.36 (101276); tray 2 BF scoring 0.71-0.83 against the look-around's
  0.87.

GUI, the same afternoon (operator):

- **Tab order:** Assembly, DB record, Assembly tray, Component, Dispense, then Pick & place and
  Vacuum. The GUI opens on Assembly.
- **One Dispense tab:** the Dispenser tab is now the "Dispenser by hand (testing)" box at the
  bottom of Dispense.
- **Measure all for every position:** "Measure all trays (Run panel)" on the Assembly tray tab and
  "Measure all positions (Run panel)" on the Component tab. They measure what the assembly run
  measures first, for the Run panel's ticked positions: the slots' trays (and the parts) held
  down, then each tray / part in turn. One that fails is reported and the next one measured. ABORT
  (the gantry disarmed) stops them all. No glue.
- **Colours of the position buttons** (Component tab: slot/pos; Assembly tray tab: slot/tray):
  - green with a check mark: measured;
  - flashing green: being measured;
  - blue: in the run, still to measure;
  - grey: not in the run.
- **The glue row** under the glue timer (Dispense tab; the Assembly tab too until 2026-12-04), one box per position:
  - green with a check mark: dispensed;
  - flashing green: being dispensed;
  - blue: to dispense;
  - orange "!": stopped while dispensing;
  - grey: not in the run.

  `dispense.run_many` keeps each position's state in `g.glue_positions`; a new run starts it again.

GUI tidy-up (operator, 2026-12-04):

- **One look for the position boxes:** the Assembly tray, Component and DB record tabs' page buttons
  and the Dispense tab's glue row are the same coloured boxes (`_chip` / `_paint_chip`, the glue
  row's colours: green done, flashing green busy, blue to do, orange stopped, grey not in the run).
  The page shown is sunken and in bold. Before, the page buttons had coloured text and the glue row
  coloured boxes.
- **Measure buttons by what they measure:** "Measure all positions (Run panel)" / "Measure all trays
  (Run panel)" on the row of position / slot buttons; "Measure all (auto)" (every step of one part
  or tray) next to the part's type, tray and position (the tray). Under the fiducial rows they
  read like measuring a fiducial.
- **The part's ID on the Component tab** (silicon: its boxes; hexaboard: its label): the one
  measured in this session, or the last record's with that record's time (a new part may be there).
- **Move panel:** U−/U+ in the jog grid, X/Y/Z and U go-to on one row: the panel is 33 px lower,
  the tabs get that much more room (1920 x 1017 window: 377 -> 410 px). Button widths are minimums,
  so no text is cut off ("Vacuum ON (trays + part)" was).

### The first Z 60 run, and what came of it (2026-12-03, 22:49-23:09)

Gary's measure-only run of 4 silicons on trays 3 and 2 (no stop but one ID question):

- **Blurred:** the webcam's focus is fixed at 35, Z 0's (~156 mm away). At Z 60 (~96 mm) nothing
  refocused it.
- **Silicon:** the silicon is a mirror. Close up, the webcam sees itself and the microscope in it,
  and that hid one corner of every part: corner 3 on the pos 1 parts, corner 0 on the pos 2 ones.
  Where one corner was centred, the CH1 estimate halved against Z 0's:

  | silicon | Z 0 estimate | after the Z 60 corner |
  |---|---|---|
  | 1/1 | 0.77 mm | 0.43 mm |
  | 2/1 | 1.32 mm | 0.67 mm |
  | 2/2 | 2.98 mm | 1.57 mm |
  | 1/2 | 1.02 mm | none centred |

- **Trays:** tray 2 at Z 60 was 0.26 / 0.34 mm, as at Z 0. On tray 3, TF matched at the wrong spot
  (0.63) and BF was not found; the tray had not moved.

So the settings are compared on the gantry, not argued:

- **`webcam_locate` job: the estimate only** (no microscope), for a part, or with kind
  "assembly tray" for a tray's TF and BF. It returns each fiducial's distance from its last record
  (`vs_last_mm`): with the parts left where the microscope measured them, that is the estimate's
  error.
- **Optional `head_z` and `focus` for that job only:**
  - `head_z`: 0..70 for trays and silicon, 0..60 for hexaboards (40 until the operator's
    2026-12-04 OK for 60);
  - `focus`: 0..250, or "sweep": the sharpest of `TRACK["refine_focus_sweep"]` at the first lowered
    picture, then kept for the job.

  The focus goes back to Z 0's after the lowered pictures. Configured for every run:
  `TRACK["refine_focus"]` (None: unchanged; 65 since 2026-12-04, for the hexaboards at Z 40).
- **The tray's any-angle search remembers each mark's turn** (`out/webcam_chip_hints.json`). A tray
  measurement waited 17 s (Z 0) to 46 s (Z 60) between the webcam pictures and the microscope. Trays
  2 and 3's chips are turned, so the template never matched, and every mark went through 2 chips x 60
  turns. Each tray's chips are always turned the same way, so a mark is now looked for first at its
  last turn (+/- 12 deg) with its last chip:

  | tray 2 TF picture | every chip and turn | with the last turn |
  |---|---|---|
  | Z 0 | 8.6 s | 0.4 s |
  | Z 60 | 23.9 s | 1.1 s |

  Same spot and score. A mark not found at its last turn gets the full search. A turn is kept only
  from a clear match (score >= 0.68).

- **Centring stays down** (operator 2026-12-04): each centring move (0.5-1 mm) went Z 60 -> 0 -> 60.
  Now a centring picture at most `TRACK["lowered_step_mm"]` (5 mm, the assembly tray's no-Z-travel
  limit) from the last is taken straight there at the lowered height, its focus kept
  (`take_pictures(stay_low=True)`). The head goes up once the corner or dot is centred, or on any error
  (`webcam.back_up`, with Z 0's focus back). Farther moves (the next corner, ~95 mm) go up, over and down
  as before.

### The height experiment, and Z 0 again (2026-12-03 23:43 - 12-04 00:25)

Gary located 4 silicons (comp trays 1 and 2, pos 1 and 2) and assembly trays 2 and 3 with the webcam
only, at Z 0, Z 60 and Z 70 (the focus swept once per height, then fixed: trays 60 / 70, silicon 65 / 70),
twice each, then measured them all with the microscope as the truth.

- **Silicon, every reading recomputed offline from the kept pictures, raw (no learned correction):**

  | head Z | CH1 offset (X, Y) | spread | first picture only | hexagon fitted to the edges |
  |---|---|---|---|---|
  | 0 | (-0.02, +0.32) mm | 0.03 | 0.44, spread 0.12 | 0.40, spread 0.03 |
  | 60 | (+0.02, +0.25) mm | 0.03 | 0.25, spread 0.02 | 0.31, spread 0.03 |
  | 70 | (+0.02, +0.23) mm | 0.02 | 0.23, spread 0.02 | 0.28, spread 0.03 |

  Every height repeats to 0.02-0.03 mm; the error is an offset that the learned per-height correction
  takes off. With its correction (learned from 6 earlier parts), Z 0 put CH1 within 0.05-0.12 mm in all
  8 runs. Z 60's correction came from the blurred 22:49 run (+0.3 mm in X) and made it 0.27-0.31; Z 70
  had none yet. Centring matters at Z 0 (the first picture alone: 0.44 +/- 0.12), not lowered. Fitting
  the hexagon to the four edge stretches at once is no better than the two corners. Every corner was
  found at every height.
- **Trays:** tray 2 slightly better lowered (Z 70: TF 0.21, BF 0.33 mm; Z 0: 0.30, 0.42-0.53). Tray 3's
  TF matched the wrong spot (2.21 mm off, Z 60) or was not found (Z 70) every time; Z 0: 0.40 / 0.28.
- **So, operator 2026-12-04: everything at Z 0 for now** (`TRACK["refine_head_z"]` all 0). The lowered
  pictures stay in the code; the `webcam_locate` job's `head_z` / `focus` try them on given parts.
  Hexaboards at Z 40 were never run and have no focus value: a check (Z 0 vs Z 40 with a sweep, against
  the microscope) decides them. The three Z 60 corner samples from 22:49 are bad (blurred, one corner).
- **Hexaboard check, 2026-12-04 02:03-02:23** (Gary: 4 boards, Z 0 and Z 40 twice each, then the
  microscope). The centred FD dots read without a correction:

  | head Z | offset (X, Y) | spread around it | pictures |
  |---|---|---|---|
  | 0 | (-0.07, +0.29) mm | 0.03 mm | 12 |
  | 40 | (-0.04, +0.24) mm | 0.03 mm | 16 |

  The first picture was already as good as the centred one. Gary's end-to-end worst FD was 0.34-0.46 mm
  at Z 0 and 0.24-0.33 mm at Z 40. Part of that gap is the Z 0 correction: 2 samples from 12-03 13:25,
  +0.07 mm in Y, the same direction as today's offset, so it added error. Z 40 had none then. Z 0
  missed c1p2's FD4 dot both times (beside a saturated band of backlight at the board edge); Z 40
  found it. Time per board: Z 0 18-26 s, Z 40 30-32 s at a fixed focus (103-105 s with a sweep). The
  sweeps gave 60 / 60 / 70 / 65. Spacing worst 52-123 um, every side longer than nominal: the same
  range as every hexaboard measured since 11-14 (41-134 um).
- **So, operator 2026-12-04: hexaboards at Z 40** (`TRACK["refine_head_z"]["LD Full hexaboard"]`), the
  lowered pictures at focus 65 (`TRACK["refine_focus"]`: the highest summed sweep score of the four;
  one value for all lowered pictures, and only the hexaboards are lowered). Z 40's learned correction:
  the 8 samples from the check's microscope measurements, mean (+0.04, -0.24) mm. Trays and silicon stay
  at Z 0.

## Jobs from other programs: the GUI's local job interface (2026-11-14)

`pygantry/jobs.py`: the GUI listens on **127.0.0.1:8765** (this PC only; `--job-port`, 0 = off)
so an agent or a script can ask it for whole jobs. The GUI stays the only program that owns the
gantry, camera, valves and dispenser, and runs each job exactly as its own button would, in its
one worker queue.

- **Off by default:** tick **Remote jobs** (top right, under the mode) each session; it turns
  orange. Untick to refuse further jobs.
- **In safe mode every move is still confirmed in the GUI by the operator** (with safe mode
  off, a job's motions go without asking, as the GUI's own buttons would); Arm and Safe mode
  stay GUI controls; ABORT and the E-stop stay with the person at the gantry. A job is refused
  while the GUI is busy. `GET /status` reports `safe_mode`.
- **Jobs:** `measure_tray` (tray), `measure_component` (kind, tray, position),
  `plan_assembly` (type, positions `1:1,1:2,2:1` as slot:position or slot + position for one,
  trays `1:3,2:4` as slot:assembly tray or tray for all, comp_trays the same, thickness and
  silicon one value for all or `1:1=1.6,2:1=1.7`, clearance, measure (default true: measure
  the trays and parts at the start): no motion), `run_assembly` (the same), `dispense` (the
  Dispense tab's GLUE run, the same positions / trays / thickness / silicon / measure;
  `glue=true` required: no dry run since 2026-12-03), `home`,
  `vacuum_hold` (slot, position), `valve` (name, on), `all_valves_off`. Plus `GET /status` (with
  every valve and vacuum sensor) and `POST /abort`. Nothing else: no settings,
  no deletes, no database writes.
- **Every button, and the questions (2026-11-16):** `press` {button, its arguments, field:
  value...} sets the fields and presses the button, as the operator does: every button of the
  tabs except Go live, Arm, Enable, the Safe mode and Remote jobs boxes, DB Push (writes the
  shared database) and Calibrate. A button that starts work is followed like any job; one that
  answers at once (Show plan, Fill, Check...) returns the messages and the tabs' info lines.
  `read_gui` returns every field, info line and the button names. `align` and `record` also
  take `kind="assembly tray"` (TF, BF), and `align focus=false` skips focusing; `jog_z` moves
  Z only (≤ 0.5 mm); `jog` and `jog_z` take `from_x/from_y/from_z` and are refused when the
  head has moved since (an operator jog in between, Gloria 2026-11-17); GUI jogs appear in the
  messages; `home` reports the axes homed and the time. The questions a run asks
  (checklist, Secure syringe, center check by eye, Remove paper, Assembly done, the sensor ID)
  are listed in `GET /status` ("questions") and answered with `answer` {id, answer}. While the
  GUI is busy, only `answer`, `read_gui` and the stop buttons are accepted.
- **Small steps for an agent (2026-11-16):** these let an agent find an out-of-view fiducial,
  or read a sensor ID, the way the operator does it by eye:
  - `snapshot` (feature optional; no motion) saves the camera image. It returns the path, the
    position and the calibration: the move that puts pixel (u, v) on the crosshair is
    `mm_per_px @ (u - crosshair_x, v - crosshair_y)`. With a feature, it also returns a
    detection.
  - `jog` (dx, dy in mm) moves X/Y from the current position. It's capped at 1 mm per job
    (and at `travel_min_mm`), so Z never moves, like the GUI's fine jog. In safe mode you
    confirm each jog.
  - `align` and `record` (kind, tray, position, fiducial) run the Component tab's Align and
    Record where the camera is now. After that, `measure_component` keeps what was recorded
    and predicts the others.
  - `read_id` (kind, tray, position) scans and decodes the ID boxes of a computed sensor. It
    returns the ID and an image of the boxes, and keeps nothing.
  - `set_sensor_id` (…, id) keeps a 6-digit ID, marked as "remote job (agent)".
- **Client:** `scripts/gantry_job.py`, e.g.

      .venv\Scripts\python.exe scripts\gantry_job.py status
      .venv\Scripts\python.exe scripts\gantry_job.py measure_tray tray=3
      .venv\Scripts\python.exe scripts\gantry_job.py run_assembly type="Module LD Full" slot=1 position=1 tray=3 thickness=0.3

  It waits for the job, printing the GUI's messages, and exits 0 only when the job is done.

## Plan

1. ~~Drivers with simulators, plus a safety layer.~~ Done (phase 1).
2. ~~A joystick, camera and fiducial tool to replace `Joystick and Camera.vi`.~~ Done
   (phase 2): jog, home, Detect and Center checked live on 2026-11-11.
3. Routines, one at a time, each in simulation first, then in the air, then with dummies:
   - **Tray fiducials and baseplate centers:** done, and checked live on tray 3.
   - **Component fiducials (LD Full sensor and hexaboard, 4 each):** written and tested
     in simulation. The first live run is next. A part placed far away is found by its edges (2026-11-15,
     simulation only; teaching on the gantry is next).
   - **Dispense (Module and Protomodule LD Full):** as LabVIEW; live runs 2026-11-12/13
     with glue off (pattern right); first glue run next.
   - **Pick & place (module):** run live 2026-11-14.
   - **One assembly (glue then pick and place):** written and tested in simulation.
4. The database: room T/RH read (2026-11-14); the assembly record (DB record tab, optional,
   2026-11-15); not yet part of the assembly run.

Code that moves the gantry is written here, but a person runs it.
