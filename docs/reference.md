# pygantry technical reference

How pygantry works and why. This is for whoever changes the code or needs the numbers behind a
setting. For running the gantry, see the [user manual](user-manual.md). The numbers here are
TTU's; for another gantry, see [porting.md](porting.md).

## Repository

```
pygantry/
  pygantry/            the package
    gantry.py            Gantry: the only way to the hardware (dry-run, arm, checks, log)
    safety.py            limits, speed caps, travel order, e-stop, drives enabled and homed
    motion.py io.py camera.py dispenser.py   interfaces and simulators
    drivers/             A3200 (.NET), NI-DAQmx, IMAQdx
    config.py            reads assembly_data and config/machine.json
    fiducials.py fidsession.py   Detect, Center, Focus, Record; the measuring session
    tray.py              assembly trays: TF, BF, baseplate centres
    components.py        parts: 4 fiducials, centre and CH1 checks, sensor ID
    hbcode.py            hexaboard ID from its label
    webcam.py partmodel.py   the webcam: calibration, pictures, locating parts and marks
    dispense.py          glue dispensing
    pickplace.py         PUT, part, place
    assembly.py          the whole run over several positions
    db.py dbrecord.py    room T/RH; the assembly record for the parts database
    jobs.py              the GUI's local job interface
    apps/jogcam.py       the GUI (view.py draws its microscope view)
  fiducial_vision/     fiducial detection (pygantry's own copy) and the microscope calibration
  assembly_data/       TTU's Assembly Data files that pygantry reads, plus their format notes
  config/              machine.json (limits, speeds, homing, camera) and the webcam's tray templates
  docs/                the user manual, this reference, porting.md, the screenshots
  scripts/             gantry_job.py (job client), read-only hardware checks, exposure series
  tests/               simulator tests, plus one read-only hardware test
```

Not in git:
- `.venv/`, `logs/` and `out/` (records, pictures and learned state);
- the learned `config/part_models*.json` and `config/webcam_calibration*.json`;
- `assembly_data/Database Config/conn.txt` (the database password).

## Safety, in detail

- **One way to the hardware.** Everything goes through `Gantry`. It starts in dry-run, and
  nothing moves or switches until it is armed.
- **ABORT** (the red button or Esc) always works and disarms. It is a full give up:
  - The running step or run ends at its next gantry command. It may finish a picture first.
  - This holds even if Arm is pressed again meanwhile.
  - A run that is paused or waiting for the operator ends too.

  To go on, Arm again and start the run again. Pause is different: the run waits, and Resume
  goes on.
- **Arm refuses** when the A3200 runs an axis as Virtual (drives off). Power the drives, check
  the FireWire cable and reset the controller.
- **Every move is checked:**
  - the e-stop;
  - the limits in `config/machine.json`: X 0–1250 and Z 0–90 mm. At TTU Z+ is down and Z 0 is
    the top;
  - the speed caps;
  - that the axes are enabled and homed;
  - at most 50 mm per XY move at working height.

  A move that hangs (an E-stop mid-move) is aborted, and the GUI stays free.
- **Travel order.** An XY move over 5 mm goes Z up to 0, then XY, then Z down. Short local
  moves stay low: up to 5 mm on the assembly tray, 10 mm on the parts.
- **Safe mode** (off at start since operator 2026-12-12, `JogCamApp.SAFE_MODE_AT_START`; the tests
  start it on). Every motion is shown step by step and waits for
  **Move**; Cancel sends nothing. Unticked, motions go without the dialog.
  - The operator's own steps always ask: Secure syringe, Remove syringe, Check o-ring (every
    part), a centre check or sensor ID that needs an eye, Record by eye, and the hexaboard
    warnings.
  - The assembly checklist asks in safe mode only.
- **Pause** makes a running job wait at its next safe step, never in the middle of a move, a
  glue line or a seal wait. The safe steps are:
  - in a measurement, before its next fiducial;
  - in an assembly, glue or pick and place run, between glue positions and before each PUT,
    part and place.

  Meanwhile the operator can jog, switch valves, align and record. Resume goes on, or Stop run
  ends it. If the head was moved below the travel height, Z goes up first, and the joystick is
  turned off.

  A fiducial the program can't find pauses by itself. Then an agent may help too (see the job
  interface below), until the operator does anything. Pause takes over from an agent. The glue
  keeps curing while paused.
- **Vacuum is never turned off automatically.** Closing the GUI with a valve ON asks: all off,
  leave them ON, or stay open. At the end of an assembly (operator 2026-12-10):
  - after the home, "Assembly done" asks to turn the component trays' hold-down OFF (OK) or
    leave it (Cancel). The assembly trays stay ON.
  - an o-ring clock starts at the home, in its own window ("4:30 until release o-ring") and on
    the status line: protomodule 5 min, module 20 min (`assembly.ORING_HOLD_MIN`). Closing the
    window means the operator times it; the vacuum is not touched. Then "Release the o-ring(s)?" asks; only Release turns
    the placed positions' o-ring lines off. The clock is part of the assembly: ABORT, or the next
    run or pick and place step, stops it, and stopping it never touches the vacuum.
- **Logging.** Every move, valve, question, answer and error goes to `logs/<date>.log`.

## Measuring

**Assembly trays** (Assembly tray tab, `tray.py`):
- TF and BF are found again in every run, since the tray is reseated.
- The webcam finds each mark's chip first: the point is the crossing of the thin L lines beside
  the chip's thick L. Each mark's usual webcam error is learned from the microscope
  (`out/webcam_tray_bias.json`): the median of its newest 8 runs, from its 3rd run on. Before
  that, a tray takes the other trays' median for the same mark (2026-12-10: tray 1, new to the
  webcam, missed TF and BF in its first 3 runs, 0.77 mm off in Y).
  - The microscope picture is 1.15 x 0.86 mm (2592 x 1944 px at 0.44 µm/px). A tray circle
    (~0.1 mm) is found in the first picture if the guess is within about ±0.52 mm in X and
    ±0.38 mm in Y.
  - 2026-12-10: the webcam's error has drifted since its 12-03 calibration, about -0.3 mm more
    in Y on the tray marks and the hexaboard dots alike. The learned corrections absorb it; a
    webcam recalibration would remove it at the source.
- The microscope then aligns (Focus, Detect, Center) and looks around in rings when the mark
  isn't in view. Record needs the mark within 10 µm of the crosshair.
- **Finish & save** checks TF-BF against the OGP distance (0.2 mm). It then runs TTU's
  `Calculate Baseplate Center.py` unchanged for pos1, pos2 and the syringe spot.

**Parts** (Component tab, `components.py`):

| Part | Fiducials | Spacing | TTU file |
|---|---|---|---|
| LD Full sensor (silicon) | CH1, CH191, CH8, CH197 | 165.98 × 76.00 mm | `FiducialsLDFullSensor.txt` |
| LD Full hexaboard | FD1, FD5, FD2, FD4 | 160 × 70 mm | `FiducialsLDFullHB.txt` |

Component tray 1 is TTU's folder `0`, tray 2 is folder `1`.

- **Webcam first** (`partmodel.py`), with fresh pictures of each part right before its
  microscope step.
  - It fits the part's hexagon outline, then the silicon's cut corners or the hexaboard's FD
    dots, and centres the head on two of them.
  - Trays are pictured at Z 0. The centring pictures are taken with the head lowered:
    hexaboards at Z 40 and silicon corners at Z 60, both at webcam focus 65.
  - Silicon went back to Z 60 on 2026-12-06. At Z 0, a corner on component tray 1 was sometimes
    read 0.5–0.9 mm outward, onto a shiny band just outside the edge.
  - Two centred corners must be the layout's distance apart within 0.5 mm (silicon 95.69 mm).
  - Corrections are learned from every measured part, per height.
  - Every part's outline pictures are kept in `out/images/webcam/<time>_outline_<part>/`
    (operator 2026-12-12; only to look at, the fit is unchanged; on the list of
    debugging aids to remove once stable, below). There are 4 pictures on
    component tray 1, and 3 on tray 2: its two −X fiducials and one between them, the head's
    reach. On 12-11 comp tray 1 pos 2's hexaboard was fitted turned the wrong way (−1.0° instead of
    +1.1°). FD5 was then 2.1 mm from the guess, outside the dot search (25 px at Z 40), and FD1
    6.5 mm. The outline pictures weren't kept, so the cause is still open.
- **Microscope:**
  - The next fiducial is predicted from those recorded (shift, then shift and turn).
  - Focus steps until sharper is worse; hexaboard holes focus on the backlit edge.
  - If that doesn't settle, a careful sweep runs around the predicted Z: ±0.3 mm, or ±0.9 mm for
    hexaboards. If the sweep is sharpest at one end, nothing is in view and the predicted Z is
    kept. The exception is when the last images clearly get sharper towards that end: then the
    sweep goes on that way until the sharpness peaks. This happened on 2026-12-06: a hexaboard
    FD was 1.1 mm from its predicted Z.
  - Each fiducial starts at the exposure that last found it (`out/good_camera.json`), then the
    fallbacks in `machine.json`: silicon 5 ms, trays 15 ms, hexaboard 50 ms at gain 2.
  - Trays try 15, 30, 8 and 5 ms. 50 and 100 ms at gain 2 were dropped on 2026-12-10: in
    every log since 11-12 they never found a tray circle (46 tries each), while 15 and 30 ms did.
- **Checks:** the 4 sides and 2 diagonals must be within 0.2 mm of nominal, then TTU's
  `Calculate Component Center.py` runs unchanged. A silicon then gets:
  - the centre check, the triangle's "Y" at the crosshair (automatic, or by eye);
  - the CH1 check against a reference picture (`out/ch1_check/`);
  - its ID read from the 24 boxes (`<ID>_0` in the DB record).

  A failed check drops the measurement. A hexaboard's ID is read from its label's Data Matrix
  at Z 40. If no code is found or read, the run warns and asks: the board may be turned (CH1 in
  the wrong place).
- **Record by eye:** when nothing is detected, centre by hand and Record; it is marked as by
  eye.
- **Starting points:** the last measurement (`out/trays/tray<id>.json`,
  `out/components/comp<tray>_pos<N>_<part>.json`). TTU's fiducial files are used only until a
  tray or part is first measured.

**Webcam calibration** (webcam corner, **Calibrate**):
- It takes 9 pictures at Z 0 on a tray mark the microscope has measured.
- It is needed once per webcam mount.
- It sets the learned corrections aside, so the next runs learn them again.
- The camera model (lens, tilt) is refit from what the runs observe (`webcam_refit` job).

**Microscope calibration:** TTU's, 0.4425 µm/px, crosshair (1295.5, 971.5), in
`fiducial_vision/config/calibration.json`. **Calibrate** in the Fiducials box replaces it, so
it warns first.

## Dispensing

The Dispense tab and the run use `dispense.py`: LabVIEW's Sensor Dispense with its proven
settings.

| | Module LD Full | Protomodule LD Full |
|---|---|---|
| pattern | `LD_Full_Module` (26 lines) | `LD_Full_ProtoModule` (12 lines) |
| timing file | `15.300.30.txt` (made for 15 mm/s) | `20.300.30.txt` |
| pressure | 19.5 psi | 12.5 psi |
| glue speed | 20 mm/s (LabVIEW: 15) | 20 mm/s |
| glue off before the line's end | 0 ms | 100 ms |
| corrections | `Corrections_Module_LD_Full.txt` | `Corrections_Protomodule_LD_Full.txt` |

- **Module glue speed** (operator 2026-12-09): 20 mm/s, like the protomodule. LabVIEW's is 15, and
  its timing file was made for 15.
  - `dispense.rescale_timing` redraws each line's time to dispense at 20 mm/s and keeps the file's
    small extra per line: t = t_file − L/15 + L/20.
  - The glue OFF then stays where it was relative to the line's end. In the recorded runs, the
    file's times were the line length at its speed plus 37 ms (15 mm/s) or 42 ms (20 mm/s).
  - At the same pressure, the module gets about a quarter less glue per mm than at 15 mm/s.

- The tip is 0.35 mm above the part for a module (LabVIEW's), and 0.15 mm for a protomodule
  (operator 2026-12-09: 0.2 mm lower than LabVIEW; `tip_adjust_mm`). It waits 30 mm above the
  glue height and moves at 300 mm/s between lines.
- The glue goes ON 450 ms before the tip is down. Unlike LabVIEW, the line starts once Z has
  arrived.
- **Glue Z** = TF Z + syringe row − thickness − pedestal row + tip offset − 0.35 (protomodule:
  − 0.15).
  - **Thickness** (Run panel, no default) is what sits on the pedestal.
  - A module also subtracts the **silicon** (120/200/300 µm, default 300) plus its **80 µm
    tape** (`dispense.TAPE_UM`).
  - A protomodule subtracts neither.
- **Secure syringe** starts every glue run, with the tip on the pedestal. The thickness and the
  silicon aren't used there, so its height is the same for every part.
- **Remove syringe** ends it: over the same XY at the travel height, with no lowering.
- **Glue pictures:** after Remove syringe, the webcam takes 3 pictures of each glued position:
  its centre and 50 mm to each side (the webcam sees about 210 × 118 mm). They are saved in
  `data/glue_pictures/<date>/<protomodule|module>/<name>/` with an info file. A failed picture
  never stops the run. The name is the first of these that exists:
  1. the DB record's name;
  2. for a module, its protomodule's name with P → M;
  3. the part's ID read when measuring;
  4. slot/pos.
- **No dry run.** To test without glue, run with an empty syringe.
- When the tip really moves and arrives, against glue ON/OFF, is measured on every run
  (`out/dispense_timing/`).

## Pick and place

The Pick & place tab and the run use `pickplace.py`. The PUT holder, component position and
assembly position always match:
- slot 1 uses PUT rows 1/2, component lines 1/2 and o-ring lines 1/2;
- slot 2 uses 3/4.

The component and o-ring lines are found by DAQ channel number, from LabVIEW's pin map
(`pickplace.REGION_VALVES`, `REGION_SENSORS`), not by their names.

The steps:
1. **Pick up PUT:** lower onto it until the compression sensor trips, then Tool Primary vacuum.
2. **Pick up part:** lower onto the part, then Tool Secondary vacuum.
   - The component tray's line turns off, so the part is always held by one side.
   - The head lifts slowly, then asks **Check o-ring** (a silicon and a hexaboard alike).
3. **Place:** lower onto the assembly position (tray corrections of the run's type), then the
   o-ring vacuum. The head lets go of the PUT and the part, and Z goes up.

Details:
- **Contact:** the slow lowering (2 mm/s) starts 10 mm above the expected contact.
  - The expected contact is a reference Z plus an offset measured on the gantry: PUT −10.266,
    part −8.704, place −43.079.
  - 50 mm without contact is an error.
  - Every contact is logged against its expected Z.
- **Vacuum waits.**
  - A wait for a seal has no time limit. It checks every second, says what to check every 15 s,
    and carries on once sealed. This covers the PUT, the part, the o-ring, the tray hold-downs
    and a silicon's line.
  - A wait for a release (the sensor reading off) stops after 15 s.
  - On any error nothing is released, and ABORT stops a wait without releasing anything.
- **One vacuum supply for every line.** A line that is ON but not sealed leaks, for example a
  hexaboard that doesn't sit flat on its tray line, and that weakens the vacuum of every other
  line.
  - In the 2026-12-06 test, with the head down on PUT 1: with no leaking line, it sealed in
    about 1 s. With one leaking board, it sealed slowly or not within 20 s. With two, it never
    sealed.
  - That is why some module runs stopped at the first PUT pick-up.
  - Once the head has sealed, it stays sealed when the leaks reopen. The switches probably need
    more vacuum to turn ON than to stay ON.
  - So a "not sealed" message lists first the lines that are ON but not sealed.
  - A hexaboard's component-tray line is switched without its sensor. Before any glue, the run
    gives the hexaboards up to 3 s to seal, then warns about each line still not sealed.
- **Tray hold-downs** are LabVIEW's Region Valves 0–3: assembly tray slot 1, component tray
  slot 1, assembly tray slot 2, component tray slot 2. They are turned on before anything moves
  and never off, except by **All valves OFF**.
- The silicon centre check never runs with a PUT on the head.
- **QR labels** (`labels.py`, operator 2026-12-12): the optional "check the tray and PUT labels
  first" runs before the measurements and the glue.
  - **Names:** component trays `CT<tray>-<Hex|Si>`, which change with the part only; PUTs
    `P<row>-PT-<Ti|W>-<Hex|Si>`, which change with the part and with the baseplate thickness.
  - **Pictures:** webcam at the travel height through `webcam.take_pictures`. From Z 0 the
    webcam sees about 187 × 108 mm, so the label can be anywhere in the picture.
  - **Head positions:** `labels.TRAY_HEAD` (one per slot) and `labels.PUT_HEAD` (one per row),
    measured 2026-12-12. Labels on rows 2 and 4 sit turned about 30° on another nose.
  - **Reading:** both OpenCV QR readers, because each missed some pictures the other read. Up to
    3 pictures per place: the stored position, then −20 mm X, then +20 mm Y.
    `P1-PT-W-Hex` read only from the shifted picture, with the room light on or off; it may be
    remade.
  - **Baseplate:** taken from the DB record's `bp_material`.
  - A slot 2 PUT's centre is out of the webcam's reach (head X > 1250), so its label must sit on
    the −X side.
  - Every mismatch or unread label goes into one question (`_ask_from_worker`), which always
    asks. OK goes on and changes nothing. Cancel raises `AssemblyError` before anything is held,
    glued or picked up. The simulator skips the check.
- Speeds: XY 300 mm/s without a part, 100 with one; Z 15 mm/s; U 25 °/s.

## Parts database

- **Room T/RH:** read-only. It is the newest `temp_humidity` row for "Gantry Room", shown on the
  status lines and logged at the start of every run and of Measure all.
- **DB record tab** (`dbrecord.py`): LabVIEW's assembly record, one per position. Every record
  is saved locally in `out/db_records/`. A record without IDs is a dummy: saved, never sent.
- **Check all** runs LabVIEW's checks, as questions:
  - the name against the type;
  - the base plate and the sensor (thickness, resolution), or the hexaboard, against the type;
  - a module's hexaboard ROC against its protomodule's;
  - a part used twice;
  - in the database: the name already used, and each part known, unused or obsolete.
- **Wrong kind of name is an error**, not a question (`dbrecord.name_kind_errors`, operator
  2026-12-11). A protomodule needs a 320P… name. A module needs a 320M… name, on a 320P…
  protomodule ID, and the module is the protomodule's name with P → M. On 12-11 the module form
  kept the protomodule run's names (the P name, the baseplate ID). Save still saves but shows the
  error; Push sends nothing.
- **Push protomodules before their modules:** a module's push links to its protomodule's row
  and doesn't create it.
- **Push all** writes only when the operator confirms the rows; agents can't push. The question
  window scrolls, with Push and Cancel always in view.
- Connection: `assembly_data/Database Config/conn.txt` (LabVIEW's file, not in git).

## Job interface (agents)

The GUI listens on `127.0.0.1:8765` (this PC only; `--job-port`, 0 = off) when **Remote jobs**
is ticked.
- The GUI stays the only program that touches the hardware, and runs a job exactly as its
  button would.
- Safe mode still applies. Arm, Safe mode and ABORT stay with the person at the gantry.
- Jobs are refused while the GUI is busy or the operator has control.

The jobs:
- **Runs:** `run_assembly`, `plan_assembly` (no motion), `dispense` (needs `glue=true`),
  `measure_tray`, `measure_component`, `home`.
- **Vacuum:** `vacuum_hold`, `valve`, `all_valves_off`.
- **Small steps:** `snapshot`, `jog` (≤ 1 mm), `jog_z` (≤ 0.5 mm), `align`, `record`, `read_id`,
  `set_sensor_id`, `read_hexaboard_id`, `set_hexaboard_id`.
- **Webcam:** `webcam_snapshot`, `webcam_focus`, `webcam_locate`, `webcam_reference`,
  `webcam_calibrate`, `webcam_refit`, `teach_part_model`.
- **The GUI itself:** `press` (any button except Go live, Arm, Enable, Safe mode, Remote jobs,
  DB Push and Calibrate), `read_gui`, `answer` (the questions listed in `GET /status`).
- `GET /status` (positions, valves, sensors, questions, the status line), `GET /jobs` (every
  job's parameters), `POST /abort`.

**Helping a run:** when a run can't find a fiducial, it waits. Then `GET /status`
`operator_control` shows `agent_may_help: true` and the reason (part and fiducial).
- An agent may then help as a person would: `snapshot` (picture, pixel→mm), `jog` / `jog_z`
  towards the fiducial, `align`, `record` (only what the camera detects, never by eye), then
  `hand_back`. Or it can `stop_run`.
- If the agent can't find the fiducial, it leaves it for the operator.
- Once the operator does anything, the agent's jobs are refused.

```
.venv\Scripts\python.exe scripts\gantry_job.py status
.venv\Scripts\python.exe scripts\gantry_job.py measure_tray tray=3
.venv\Scripts\python.exe scripts\gantry_job.py measure_component kind="LD Full hexaboard" tray=1 position=1
.venv\Scripts\python.exe scripts\gantry_job.py run_assembly type="Module LD Full" slot=1 position=1 tray=3 thickness=0.3
```

The client prints the GUI's messages and exits 0 only when the job is done.

## Files

| Where | What |
|---|---|
| `config/machine.json` | limits, speeds, homing, travel, camera exposures and fallbacks |
| `assembly_data/` | TTU's trays (OGP data, corrections), component tray records, tool offsets, glue patterns, Controllers (valves, sensors, dispenser port, operators). Copied from TTU's LabVIEW on 2026-11-12. `PYGANTRY_ASSEMBLY_DATA` points elsewhere if needed |
| `config/part_models.json`, `config/webcam_calibration.json` | learned: the parts' webcam models, the webcam calibration (dated backups beside them) |
| `out/webcam_*.json`, `out/good_camera.json`, `out/ch1_check/`, `out/webcam_refs/` | learned: webcam observations and corrections, exposures that worked, CH1 references, per-position webcam pictures |
| `out/trays/`, `out/components/` | every measurement, and the last one per tray and part (the next start) |
| `out/images/`, `out/dispense_timing/`, `out/db_records/`, `logs/` | the record: pictures, glue timing, DB records, logs |
| `data/glue_pictures/` | the webcam's pictures of each glued position, by date, type and name |
| `out/run.json`, `out/gui_layout.json` | the Run panel and the window layout, for the next start |

## Hardware

| | | |
|---|---|---|
| Aerotech A3200 | `Aerotech.A3200.dll` through pythonnet | axes X, Y (YY its partner), Z, U |
| NI cDAQ-9178 | nidaqmx | Mod1 NI 9476 valves, Mod5 NI 9403 sensors |
| Nordson EFD Ultimus V | pyserial, COM3, 115200 8N1 | pressure `PS` in 0.1 psi |
| IDS U3-368xXCP-M microscope camera | IMAQdx, `cam7` (its NI MAX name, which MAX ties to the camera's serial) | 2592 × 1944, field about 1.15 × 0.86 mm |
| Logitech C922 webcam on the head | DirectShow index 0 | turned 180°; manual focus |

`scripts/phase0_*.py` check each device read-only (nothing moves or switches).

## Tests

```
.venv\Scripts\python.exe -m pytest -q
```

- There are about 280 simulator tests, and the full suite takes about 20 minutes.
- Run one pytest at a time: the PC has 3 cores, and the real-time simulator tests get flaky
  under load. A dispense timing test can miss by a few tens of ms when the PC is busy; rerun it
  alone.
- The read-only hardware test runs with `PYGANTRY_HW=1` and LabVIEW closed.
- Tests send their logs and results to temporary folders (`tests/conftest.py`), never to
  `logs/` or `out/`.

## Debugging aids to remove once stable

These steps only record more for investigating the fiducial detection; none changes what is
detected or where the gantry goes. Operator 2026-12-12: keep them while the detection is still
being tuned, and remove them once it is stable. Add to this list whenever something like this is
added.

- **One switch:** `webcam.KEEP_DEBUG_PICTURES` (True now). False stops all the pictures below,
  e.g. once a few full runs in a row need no help with a fiducial. Turn it on again after a
  webcam remount or recalibration, or when misses come back.
- The code itself can stay; only the switch changes.

| Since | What it keeps | Where (code) | Output |
|---|---|---|---|
| 2026-12-12 | the webcam's outline pictures of every part (4 on comp tray 1, 3 on tray 2) | `partmodel.keep_outline_pictures`, called in `jogcam._partmodel_guess` | `out/images/webcam/<time>_outline_<part>/` |
| 2026-12-03 | every webcam centring picture on a hexaboard FD dot, not only a miss | `partmodel._center_on` (`dot_move<k>`) | `out/images/webcam/` |
| 2026-12-03 | every webcam centring picture on a silicon corner, not only a miss | `partmodel` corner centring (`corner<k>_move<m>`) | `out/images/webcam/` |
| 2026-12-03 | the tray marks' lowered webcam pictures | `webcam._keep_tray_picture` | `out/images/webcam/` |

Worth keeping even when stable: the pictures of a miss (`missed_*`, only written when something
isn't found).

## History

The dated development log (what was tried, the measurements behind each setting, the
operator's decisions) is the README of commit `041eca4`: `git show 041eca4:README.md`. The
76 commits before the 2026-12-04 squash are kept on the gantry PC in the local tag
`pre-squash-20261204`.
