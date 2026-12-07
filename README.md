# pygantry

Python control software for TTU's HGCAL module assembly gantry. It measures the trays and
parts, dispenses the glue and does the pick and place, in place of the LabVIEW program. The
LabVIEW repo (`gantry-main`) stays as the fallback. pygantry reads nothing from it and
writes nothing to it.

Dispensing does exactly what LabVIEW does, with LabVIEW's tuned settings. Pick and place
started from LabVIEW's sequence and has been adjusted on the gantry (contact heights,
vacuum checks). Measuring is pygantry's own: the webcam on the head finds each part, then
the microscope measures its fiducials.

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
  scripts/             gantry_job.py (job client), read-only hardware checks, exposure series
  tests/               simulator tests, plus one read-only hardware test
```

Not in git: `.venv/`, `logs/`, `out/` (records, pictures and learned state), the learned
`config/part_models*.json` and `config/webcam_calibration*.json`, and
`assembly_data/Database Config/conn.txt` (the database password).

## Setup

pygantry has its own virtual environment, 32-bit Python 3.9, to match the 32-bit Aerotech,
NI-DAQmx and NI-IMAQdx drivers. Run every command from this folder.

```
py -3.9 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

**Close LabVIEW first.** The DAQ, the dispenser's serial port and the cameras can each be
open in only one program.

## Starting the GUI

```
.venv\Scripts\python.exe -m pygantry.apps.jogcam --sim     simulator: try anything
.venv\Scripts\python.exe -m pygantry.apps.jogcam           real gantry, dry-run only
.venv\Scripts\python.exe -m pygantry.apps.jogcam --live    real gantry, may move
```

Then **Go live**, **Arm** and **Home** (Z first, then X, U and Y together, U to 90°). Arm
also clears the axes' faults and enables the motors. After an E-stop: check the gantry, then
**Arm**, and **Home** if anything was moved by hand. The **Joystick** box next to the jog
buttons turns the hardware joystick on while ticked; pygantry's own moves are refused
meanwhile, and ABORT turns it off.

## Safety

- **One way to the hardware.** Everything goes through `Gantry`. It starts in dry-run, and
  nothing moves or switches until it is armed. **ABORT** (the red button or Esc) always
  works and disarms, and it is a full give up: the running step or run ends at its next gantry
  command (it may finish a picture first), even if Arm is pressed again meanwhile; a run that
  is paused or waits for the operator ends too. Arm again, then start it again. (Pause is
  different: the run waits, and Resume goes on.) Arm refuses when the A3200 runs an axis as Virtual (drives off): power
  the drives, check the FireWire cable, reset the controller.
- **Every move is checked:** e-stop, limits from `config/machine.json` (X 0-1250, Z 0-90 mm;
  at TTU Z+ is down and Z 0 is the top), speed caps, axes enabled and homed, at most 50 mm
  per XY move at working height. A move that hangs (an E-stop mid-move) is aborted, and the
  GUI stays free.
- **Travel order.** An XY move over 5 mm goes Z up to 0, then XY, then Z down. Short local
  moves stay low: up to 5 mm on the assembly tray, 10 mm on the parts.
- **Safe mode** (ticked at every start). Every motion is shown step by step and waits for
  **Move**; Cancel sends nothing. Unticked, motions go without the dialog. The operator's own
  steps always ask: Secure syringe, Remove syringe, Check o-ring (every part), a centre check or sensor ID that needs an eye, Record by eye. The assembly
  checklist asks in safe mode only.
- **Pause / Resume.** **Pause** makes a running job wait at its next safe step: a
  measurement's next fiducial, or, in an assembly, glue or pick and place run, before its next
  step (between glue positions, before each PUT, part and place), never in the middle of a
  move, a glue line or a seal wait. Meanwhile the operator can jog, switch valves, align and
  record; **Resume** goes on, or **Stop run** ends it. If the head was moved below the travel
  height, Z goes up first, and the joystick is turned off. A fiducial the program can't find
  pauses by itself, and then an agent may help too (see Job interface) until the operator does
  anything; Pause takes over from an agent. The glue keeps curing while paused.
- **Vacuum is never turned off automatically.** Closing the GUI with a valve ON asks: all off,
  leave them ON, or stay open.
- **Logging.** Every move, valve, question, answer and error goes to `logs/<date>.log`.

## The GUI

- **Left:** X, Y, Z, U in boxes at the top (tinted orange when an axis isn't enabled or homed),
  the status line, the microscope view (crosshair, detection, the fiducial's guide circle),
  the messages below.
- **Status line:** what the running job does now and for how long. Light green while it works,
  amber after 45 s on one step, orange while it waits for the operator, grey when idle (with the
  last job's outcome); the e-stop line turns red when the e-stop is active. The same goes to the log and to agents (`GET /status`, `"step"`).
- **Right:** mode, ABORT, the Move panel (jog, go to, U), the Fiducials box
  (Detect, Center, Focus, Calibrate, Record), and the webcam's picture in the top-right corner.
- **The Run panel** chooses the run: the type (Module or Protomodule LD Full), each table
  slot's assembly tray and component tray, the positions used with their thickness and
  silicon, and the position now worked on. It is kept in `out/run.json`. The type also sets the
  Component tab's part (module: hexaboard, protomodule: silicon).
- **Tabs:** the runs first (Assembly, DB record, Dispense, Pick & place), then the detailed
  pages (Assembly tray, Component, Vacuum).
- **Boxes, one style everywhere:** positions, slots, the glue row, each fiducial (TF, BF, FD…,
  CH…) and the part's ID. Dark green with a check mark done, flashing light green busy, blue still to do,
  orange with "!" stopped (a fiducial: the run waits for help with it), grey not in the run.
  All text is at least 4.5:1 against its background, and done, busy and stopped differ in more
  than hue (lightness, the marks, the blinking).

## A full assembly run

Before: parts on the component trays, base plates (module: protomodules) on the assembly
trays, glue in the syringe, PUTs in their fixture, the microscope light on (its own
controller). Room light off for the webcam. Then **Assemble** on the Assembly tab:

1. **Vacuum ON:** both trays of each slot held down, and each part's component-tray line.
   Silicons are checked until sealed; a hexaboard's line is switched without waiting for its
   sensor (hexaboards don't seal well). Before any glue, the run gives the hexaboards up to 3 s
   to seal. If any line is still not sealed, a "!! Hexaboard vacuum not sealed" dialog names
   the tray and position of each one: OK goes ahead, Cancel stops (nothing glued or moved yet).
   With two or more not sealed, it warns that the PUT pickup will probably fail (see "One
   vacuum supply for every line" under Pick and place).
2. **Measure** (default; untick "measure first" to reuse this session's measurements): each
   assembly tray (slot 1's first), then each part, one at a time: webcam, then microscope.
   The tabs follow the run by themselves (the tray or part being measured, then Dispense and
   Pick & place); you can look at others meanwhile. A silicon also gets
   its centre check, CH1 check and ID; a hexaboard its label ID.
3. **Checklist** (safe mode only), then **Secure syringe**: set the syringe on the pedestal,
   tighten it, OK.
4. **Glue** on every position. The Dispense tab's glue timer runs from the syringe secured to
   the last line.
5. **Remove syringe**: the head goes over the syringe spot at the travel height; take it off, OK.
   Then the webcam takes 3 pictures of each glued position (its centre and 50 mm to each side;
   the webcam sees about 210 × 118 mm), saved in
   `data/glue_pictures/<date>/<protomodule|module>/<name>/` with an info file. The name is the
   DB record's, else (a module) its protomodule's with P → M, else the part's ID read when
   measuring, else slot/pos. A failed picture never stops the run.
6. **Pick and place** on every position, in the glue's order: pick up the PUT, pick up the part
   (then Check o-ring), place it. The o-ring vacuum keeps holding the PUT while
   the glue cures.
7. **Z up and home.** Transfer the PUT vacuum to the external pump if needed.

All positions are one type. Everything is computed before the glue goes on, so a wrong input
stops early. If a pick and place fails with nothing on the head, the operator chooses
**Retry**, **Skip** (its glue stays) or **Stop**. With the PUT or the part still on the head
it stops: finish on the Pick & place tab. **Stop after step** stops before the next step. Not
done (unlike LabVIEW): the 20-minute cure timer and releasing the o-ring vacuum; use the
Vacuum tab.

## Measuring

**Assembly trays** (Assembly tray tab, `tray.py`). TF and BF are found again in every run,
since the tray is reseated. The webcam finds each mark's chip first: the point is the
crossing of the thin L lines beside the chip's thick L. Each mark's usual webcam error is
learned from the microscope (`out/webcam_tray_bias.json`). The microscope then aligns
(Focus, Detect, Center) and looks around in rings when the mark isn't in view. Record needs
the mark within 10 µm of the crosshair. **Finish & save** checks TF-BF against the OGP
distance (0.2 mm) and runs TTU's `Calculate Baseplate Center.py` unchanged for pos1, pos2 and
the syringe spot.

**Parts** (Component tab, `components.py`):

| Part | Fiducials | Spacing | TTU file |
|---|---|---|---|
| LD Full sensor (silicon) | CH1, CH191, CH8, CH197 | 165.98 × 76.00 mm | `FiducialsLDFullSensor.txt` |
| LD Full hexaboard | FD1, FD5, FD2, FD4 | 160 × 70 mm | `FiducialsLDFullHB.txt` |

Component tray 1 is TTU's folder `0`, tray 2 is folder `1`.

- **Webcam first** (`partmodel.py`), with fresh pictures of each part right before its
  microscope step. It fits the part's hexagon outline, then the silicon's cut corners or the
  hexaboard's FD dots, and centres the head on two of them. Trays are pictured at Z 0. The
  centring pictures are lowered: hexaboards at Z 40, silicon corners at Z 60, both at webcam
  focus 65. Silicon went back to Z 60 on 2026-12-06: at Z 0 a corner on component tray 1 was
  sometimes read 0.5–0.9 mm outward, onto a shiny band just outside the edge. Corrections are
  learned from every measured part, per height.
- **Microscope:** the next fiducial is predicted from those recorded (shift, then shift and
  turn). Focus steps until sharper is worse; hexaboard holes focus on the backlit edge. If that
  doesn't settle, a careful sweep runs around the predicted Z: ±0.3 mm, or ±0.9 mm for
  hexaboards. If the sweep is sharpest at one end, nothing is in view and the predicted Z is
  kept. The exception is when the last images clearly get sharper towards that end: then the
  sweep goes on that way until the sharpness peaks. This happened 2026-12-06: a hexaboard FD
  was 1.1 mm from its predicted Z. Each
  fiducial starts at the exposure that last found it (`out/good_camera.json`), then the
  fallbacks in `machine.json`.
- **Checks:** the 4 sides and 2 diagonals within 0.2 mm of nominal, then TTU's
  `Calculate Component Center.py` unchanged. A silicon then gets:
  - the centre check, the triangle's "Y" at the crosshair (automatic, or by eye);
  - the CH1 check against a reference picture (`out/ch1_check/`);
  - its ID read from the 24 boxes (`<ID>_0` in the DB record).

  A failed check drops the measurement. A hexaboard's ID is read from its label's Data Matrix
  at Z 40.
- **Record by eye:** when nothing is detected, centre by hand and Record; it is marked as by
  eye.
- **Starting points:** the last measurement (`out/trays/tray<id>.json`,
  `out/components/comp<tray>_pos<N>_<part>.json`). TTU's fiducial files are used only until a
  tray or part is first measured.

**Webcam calibration** (webcam corner, **Calibrate**): on a tray mark the microscope has
measured, 9 pictures at Z 0. Needed once per webcam mount. It sets the learned corrections
aside, so the next runs learn them again. The camera model (lens, tilt) is refit from what the
runs observe (`webcam_refit` job).

**Microscope calibration:** TTU's, 0.4425 µm/px, crosshair (1295.5, 971.5), in
`fiducial_vision/config/calibration.json`. **Calibrate** in the Fiducials box replaces it, so
it warns first.

## Dispensing

Dispense tab and the run, `dispense.py`: LabVIEW's Sensor Dispense with its proven settings.

| | Module LD Full | Protomodule LD Full |
|---|---|---|
| pattern | `LD_Full_Module` (26 lines) | `LD_Full_ProtoModule` (12 lines) |
| timing file | `15.300.30.txt` | `20.300.30.txt` |
| pressure | 19.5 psi | 12.5 psi |
| glue speed | 15 mm/s | 20 mm/s |
| glue off before the line's end | 0 ms | 100 ms |
| corrections | `Corrections_Module_LD_Full.txt` | `Corrections_Protomodule_LD_Full.txt` |

- Tip 0.35 mm above the part; it waits 30 mm above the glue height; 300 mm/s between lines.
  Glue ON 450 ms before the tip is down. Unlike LabVIEW, the line starts once Z has arrived.
- **Glue Z** = TF Z + syringe row − thickness − pedestal row + tip offset − 0.35.
  **Thickness** (Run panel, no default) is what sits on the pedestal; a module also subtracts
  the **silicon** (120/200/300 µm, default 300) plus its **80 µm tape**. A protomodule
  subtracts neither.
- **Secure syringe** starts every glue run (the tip on the pedestal; the thickness and the
  silicon aren't used there, so its height is the same for every part) and **Remove syringe** ends it (over the same XY at the travel height, no lowering).
- **Dispense GLUE** covers every ticked position: measure their trays (when ticked), Secure
  syringe, the glue on each, Remove syringe, then the webcam's pictures of the glue (as in
  the assembly).
- **No dry run.** To test without glue, run with an empty syringe.
- When the tip really moves and arrives, against glue ON/OFF, is measured on every run
  (`out/dispense_timing/`).
- **Dispenser by hand** (bottom of the tab, testing): status, pressure, glue on/off, timed shot.

## Pick and place

Pick & place tab and the run, `pickplace.py`. The PUT holder, component position and
assembly position always match: slot 1 uses PUT rows 1/2, component lines 1/2 and o-ring lines
1/2; slot 2 uses 3/4.

**Pick & place all** (top of the tab) does every ticked position: vacuum ON, measure the trays
and the parts (when ticked), then PUT, part and place on each, then home. It is the assembly run
without the syringe and the glue. Below it, one position step by step (1, 2, 3, Run 1-2-3).

1. **Pick up PUT:** lower onto it until the compression sensor trips, then Tool Primary vacuum.
2. **Pick up part:** lower onto the part, then Tool Secondary vacuum. The component tray's line
   turns off, so the part is always held by one side. Then lift slowly, and it asks **Check o-ring**
   (a silicon and a hexaboard alike).
3. **Place:** lower onto the assembly position (tray corrections of the run's type), then the
   o-ring vacuum. The head lets go of the PUT and the part, and Z goes up.

- **Contact:** the slow lowering (2 mm/s) starts 10 mm above the expected contact. That is a
  reference Z plus an offset measured on the gantry: PUT −10.266, part −8.704, place −43.079.
  50 mm without contact is an error. Every contact is logged against its expected Z.
- **Vacuum waits.** A wait for a seal has no time limit. It checks every second, says what to
  check every 15 s, and carries on once sealed. This covers the PUT, the part, the o-ring, the
  tray hold-downs and a silicon's line. A wait for a release (the sensor reading off) stops
  after 15 s. On any error nothing is released, and ABORT stops a wait without releasing
  anything.
- **One vacuum supply for every line.** A line that is ON but not sealed leaks, for example a
  hexaboard that doesn't sit flat on its tray line, and that weakens the vacuum of every other
  line. In the 2026-12-06 test, with the head down on PUT 1: no leaking line, it sealed in about
  1 s; one leaking board, slowly or not within 20 s; two, never. That is why some module runs
  stopped at the first PUT pick-up. Once the head has sealed, it stays sealed when the leaks
  reopen (the switches probably need more vacuum to turn ON than to stay ON). So a "not sealed"
  message lists first the lines that are ON but not sealed. On the Vacuum tab, an ON line whose
  sensor light is off is leaking.
- **Tray hold-downs** (LabVIEW's Region Valves 0-3: assembly tray slot 1, component tray slot
  1, assembly tray slot 2, component tray slot 2) are turned on before anything moves and
  never off, except by **All valves OFF**.
- The silicon centre check never runs with a PUT on the head.
- Speeds: XY 300 mm/s without a part, 100 with one; Z 15; U 25 °/s.

**Vacuum tab:** one row per line, with the valve read back and its sensor. **On** needs Arm.
**All valves OFF** works without Arm, but asks first. Si/PCB pos 3 and 4 are the second tray's
pos 1 and 2. The Compression Sensor is inverted (ON at rest).

## Parts database

- **Room T/RH:** read-only, the newest `temp_humidity` row for "Gantry Room", on the status
  lines and logged at the start of every run and Measure all.
- **DB record tab** (`dbrecord.py`): LabVIEW's assembly record, one per position. The IDs read
  on the gantry fill in by themselves; the name is scanned from the QR label. **Check all**
  runs LabVIEW's checks, as questions: the name against the type, the base plate and the
  sensor (thickness, resolution) or the hexaboard against the type, a module's hexaboard ROC against
  its protomodule's, a part used twice; and the database: the name already used, each part
  known, unused or obsolete. **Push all** writes only when the operator confirms the
  rows; agents can't push. Every record is saved locally in `out/db_records/`. A record
  without IDs is a dummy: saved, never sent.
- Connection: `assembly_data/Database Config/conn.txt` (LabVIEW's file, not in git).

## Job interface (agents)

The GUI listens on `127.0.0.1:8765` (this PC only; `--job-port`, 0 = off) when **Remote jobs**
is ticked. The GUI stays the only program that touches the hardware, and runs a job exactly
as its button would. Safe mode still applies. Arm, Safe mode and ABORT stay with the person at
the gantry. Jobs are refused while the GUI is busy or the operator has control.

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
- **Helping a run:** when a run can't find a fiducial it waits, and `GET /status`
  `operator_control` shows `agent_may_help: true` and the reason (part and fiducial). An agent
  may then help as a person would: `snapshot` (picture, pixel→mm), `jog` / `jog_z` towards the
  fiducial, `align`, `record` (only what the camera detects, never by eye), then `hand_back`;
  or `stop_run`. If it can't find the fiducial, it leaves it for the operator. Once the operator
  does anything, the agent's jobs are refused.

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
| `out/run.json`, `out/gui_layout.json` | the Run panel and the window layout, for the next start |

## Hardware

| | | |
|---|---|---|
| Aerotech A3200 | `Aerotech.A3200.dll` through pythonnet | axes X, Y (YY its partner), Z, U |
| NI cDAQ-9178 | nidaqmx | Mod1 NI 9476 valves, Mod5 NI 9403 sensors |
| Nordson EFD Ultimus V | pyserial, COM3, 115200 8N1 | pressure `PS` in 0.1 psi |
| IDS U3-368xXCP-M microscope camera | IMAQdx, `cam7` (bound to its serial) | 2592 × 1944, field about 1.15 × 0.86 mm |
| Logitech C922 webcam on the head | DirectShow index 0 | turned 180°; manual focus |

`scripts/phase0_*.py` check each device read-only (nothing moves or switches).

## Tests

```
.venv\Scripts\python.exe -m pytest -q
```

About 300 simulator tests, about 20 minutes. A dispense timing test can miss by a few tens
of ms when the PC is busy; rerun it alone. The read-only hardware test runs with
`PYGANTRY_HW=1` and LabVIEW closed.

## History

This README describes pygantry as it is now. The dated development log (what was tried, the
measurements behind each setting, the operator's decisions) is the README of commit
`041eca4`: `git show 041eca4:README.md`. The 76 commits before the 2026-12-04 squash are kept
on the gantry PC in the local tag `pre-squash-20261204`.
