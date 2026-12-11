# Adapting pygantry to another gantry

pygantry was written for TTU's gantry and has only ever run there. This page is for a site, or
an agent working for one, that wants to run it on another gantry. It says what is specific to
TTU, where each setting lives, and in which order to bring a new gantry up.

- The hard rules in [CLAUDE.md](../CLAUDE.md) apply at any site. "The user" and "the operator"
  are then yours.
- CLAUDE.md's "Machine facts" and most numbers in the [reference](reference.md) are TTU's.
- The measurements behind TTU's values are in the old development log:
  `git show 041eca4:README.md`.

## What carries over

- The safety layer: `Gantry`, dry-run, Arm, the limits and speed caps, ABORT, Pause and safe
  mode.
- The GUI, the run's sequence and the job interface.
- Fiducial detection (`fiducial_vision`) and the measuring session.
- The readers for LabVIEW's Assembly Data files, so a site with the same LabVIEW program can
  use its own files as they are.
- The DB record's naming and checks (the HGCAL rules LabVIEW uses).

Everything below has TTU's values and must be checked or changed.

## Software needed

- **Python:** 32-bit Python 3.9 (`py -3.9-32 -m venv .venv`), to match the 32-bit drivers. A
  64-bit venv can't load them.
- **Drivers:**
  - Aerotech A3200 software, with `Aerotech.A3200.dll` in `drivers/a3200.A3200_BIN`;
  - NI-DAQmx;
  - NI-IMAQdx, with the microscope camera named in NI MAX (TTU: `cam7`).
- **Python packages:** `requirements.txt`, including `pythonnet` and `pylibdmtx`.

## Settings in files

Edit these first. `PYGANTRY_ASSEMBLY_DATA` points pygantry at another Assembly Data folder, so
your own copy can live outside the repo. `config/machine.json` has no such switch: edit it.

| Setting | Where |
|---|---|
| Axis names, limits, speeds | `machine.json` `axes` |
| Travel height and speeds, longest step | `machine.json` `travel_z_mm`, `travel_min_mm`, `travel_z_speeds`, `travel_xy_speed`, `max_step_mm`, `z_safe_mm` |
| Z direction | `machine.json` `z_up_sign`: −1 when Z+ is down (TTU). See [Z direction](#z-direction) |
| Homing | `machine.json` `home`. The `preamble` lines are A3200 commands, sent as written |
| Compression sensor, light curtain | `machine.json` `compression_sensor` (TTU's reads ON at rest), `light_curtain_sensor` |
| Microscope camera and exposures | `machine.json` `camera_name`, `camera` (per fiducial kind) |
| DAQ modules, valve and sensor lines | `Controllers/Valves.txt`, `Sensors.txt` |
| Dispenser port | `Controllers/Dispenser.txt` |
| Microscope picture turn and mirror | `Controllers/Screen.txt` |
| Institution, operators, T/RH location | `Controllers/Institution.txt`, `Operators.txt`, `Temperature_humidity_log_location.txt` |
| Assembly trays | `Coordinate Data/Assembly Tray/<n>/`: one folder per tray, found automatically |
| Component trays | `Coordinate Data/Component Tray/<n>/` |
| PUT fixture, tool offsets | `Coordinate Data/Pick Up Tool Fixture/Region 3.txt`, `Tool Offsets/` |
| Glue patterns and timing | `Glue Pattern Data/Sensor Dispense/` |
| Database connection | `Database Config/conn.txt`. Never commit it |
| Microscope scale and crosshair | `fiducial_vision/config/calibration.json` |
| Fiducial detection (sizes in px) | `fiducial_vision/config/features.json`, `templates/` |
| Webcam calibration, tray-mark templates | `config/webcam_calibration.json` (learned), `config/webcam_tray_fiducial*.png` |

The files under `Controllers/` and `Coordinate Data/` are under `assembly_data/`.

## Settings in the code

These are module constants. Measure them on your gantry, then edit them.

| Setting | Where | TTU |
|---|---|---|
| Contact Z offsets | `pickplace.SETTINGS["contact_z_offset_mm"]` | PUT −10.266, part −8.704, place −43.079 |
| Pick and place speeds and waits | `pickplace.SETTINGS` | LabVIEW's |
| O-ring clock before the release question | `assembly.ORING_HOLD_MIN` | protomodule 5 min, module 20 min |
| Tray exposure retries | `config/machine.json` `camera.features` | trays 15, 30, 8, 5 ms |
| Glue pressures, speeds, glue-off lead | `dispense.SETTINGS` | 19.5 / 12.5 psi, 20 mm/s both (module file made for 15: `rescale_timing`) |
| Glue pattern and corrections per type | `dispense.PATTERNS`, `dispense.CORRECTIONS` | LD Full |
| Silicon thicknesses, module tape | `dispense.SILICON_UM`, `SILICON_DEFAULT_UM`, `TAPE_UM` | 120/200/300 µm, 80 µm |
| Part kinds: fiducials, size, Z window | `components.TYPES` (`z_range` is in TTU's absolute Z) | LD Full sensor, hexaboard |
| Sensor ID boxes | `components.ID_BOXES`, `SENSOR_FIRST_DIGITS` | |
| Hexaboard label place and height | `hbcode.LABEL`, `hbcode.SETTINGS` | Z 40 |
| Webcam index, turn, focus | `webcam.DEFAULT` | index 0, turned 180°, focus 35 |
| Webcam centring heights and focus | `webcam.TRACK["refine_head_z"]`, `["refine_focus"]` | silicon Z 60, hexaboard Z 40, focus 65 |
| Webcam's lowest Z over a hexaboard | `jogcam.JogCamApp.EXP_MAX_HEAD_Z` | Z 60 |
| Part outlines for the webcam | `partmodel.FRAME`, `SEARCH`, `KNOWN_W`, `CENTER`, `CORNER` | |
| Tray file rows | `tray.OGP_ROWS` | TF, BF, CP1, OF1, CP2, OF2, syringe |
| Dispenser serial settings | `dispenser.serial_transport` | 115200 8N1 |
| DAQ port | `drivers/nidaq.py` | `port0` |
| Database tables, record defaults | `db.QUERY_TH`; `dbrecord.INSTITUTION` (6 sites), `dbrecord.new`, `BP_IN_USE` | TTU's choices |

## Built into the logic

These follow TTU's table and wiring. Read the code before you change them.

- **Two table slots, two positions each.**
  - Slot 1 uses PUT rows 1/2 and vacuum lines 1/2; slot 2 uses rows 3/4 and lines 3/4
    (`pickplace.put_row`, `line`, `selection`).
  - A tray number that doesn't match its slot (odd for 1, even for 2) only warns
    (`tray_slot_warning`).
- **Component tray n is folder n−1** (`components.folder`).
- **The tray hold-downs** are `Region Valves [0]` to `[3]` (`pickplace.TRAY_HOLD`).
- **The vacuum line names** the code expects:
  - `Tool Primary Valve` / `Sensor` (head ↔ PUT);
  - `Tool Secondary Valve` / `Sensor` (PUT ↔ part);
  - `Region Valves [i]` / `Region Sensors [i]`;
  - `Compression Sensor`.

  `jogcam.vacuum_sensor_for` pairs each valve with its sensor by name. It works around TTU's
  `Sensors.txt`, which names the pos 3/4 Si/PCB sensors "pos 1/2" a second time.
- **Part and assembly types by name.** Some code checks for "sensor" or "hexaboard" in the
  part's name. The assembly types are "Module LD Full" and "Protomodule LD Full".

### Warning: the o-ring and component lines go by channel number

`pickplace.REGION_VALVES` and `REGION_SENSORS` hold LabVIEW's pin map as DAQ channel numbers.
`pickplace.region_lines` then looks up whichever line has that channel in `Valves.txt` /
`Sensors.txt`.

If your wiring puts a different line on one of those channels, the o-ring or component step
switches that line instead, possibly the head's vacuum. Before the first Arm:
- check each channel against your files;
- better, change the two tables to line names.

## Z direction

`z_up_sign` in `machine.json` is −1 at TTU, where Z+ is down, and that is the only direction
ever run. The code isn't consistent about it:
- the config's default is +1;
- many functions (`dispense`, `assembly`, `partmodel`, `hbcode`, `webcam`) default to −1;
- some calls don't pass the config's value. For example, `partmodel` calls
  `webcam`'s `project` without it.

A gantry with Z+ up must pass `z_up_sign` through every such call first. Until then, the glue
height and the webcam heights would be wrong.

The heights in this documentation, the webcam heights and `components.TYPES` `z_range` are also
in TTU's absolute Z: Z 0 at the top, and 90 the lowest.

## The hardware drivers

`Gantry.hardware()` in `gantry.py` builds the A3200, NI-DAQmx, Ultimus and IMAQdx drivers
directly; nothing selects them. For other hardware, write a driver for the interface and change
`Gantry.hardware()`.

- **Motion** (`motion.Motion`):
  - `positions`, `status` (enabled, homed, fault), `estop_active`;
  - `enable`, `disable`, `home`, `acknowledge_faults`;
  - `move_abs`, a coordinated straight line;
  - `wait_done` and `abort`.

  Optional: `virtual_axes` (Arm refuses those), `execute` (the homing preamble), the joystick,
  and the home speeds.
  - The A3200 returns from an XY move only when it's done. The glue's on and off run on timers
    started with the move, so they don't depend on that.
  - Every glue run measures the real timing (`out/dispense_timing/`). Check it on your gantry.
  - A move that hangs (the e-stop mid-move) is aborted by `Gantry`.
- **I/O** (`io.DigitalIO`): `read_sensors`, `set_valve`, `all_valves_off`, `read_valves`, all by
  line name from the pin maps.
- **Microscope camera** (`camera.Camera`): `grab` (a numpy picture), `get_settings`,
  `set_settings(exposure_us, gain)`. `Screen.txt`'s turn is applied to every picture.
- **Dispenser:** the Nordson Ultimus V serial protocol, in `dispenser.py`.
- **Webcam:** OpenCV DirectShow, set up for a Logitech C922 (MJPG, manual focus).

## Bring-up order

Do each step with the user's OK, someone at the e-stop, and LabVIEW closed. This is the order
TTU used (`git show 041eca4:README.md`, "Phase 0" to "Phase 3").

1. **Set up the software.**
   - Set up the venv, point `PYGANTRY_ASSEMBLY_DATA` at your Assembly Data, and edit
     `machine.json`.
   - Run `--sim`. The simulator uses your config.
2. **Run the tests.**
   - Many assert TTU's values (COM3, X 1250, the valve names, the tray files). Run them once with
     TTU's data, to check the install, then with yours.
   - Decide test by test.
3. **Read-only checks:** `scripts/phase0_*.py` (controller, DAQ, dispenser, camera). Nothing
   moves or switches.
4. **Start `--live`.** The status lines should show the axes, the e-stop OK and the compression
   sensor free. Then Go live and Arm.
5. **Home,** watching it, with ABORT ready.
6. **Jog 0.1 mm** on each axis. Check each direction on screen, and Z's against `z_up_sign`.
7. **Check the microscope scale.**
   - Put a tray fiducial in view, then Focus and Detect.
   - Jog X+ 0.1 mm and Detect again. The dot should move 0.1 mm divided by the scale: 226 px at
     TTU's 0.4425 µm/px.
   - Calibrate only if it's off by more than about 1%.
8. **Assembly trays.** Measure TF and BF. Finish & save checks their distance against the OGP
   data (0.2 mm).
9. **Webcam.**
   - Mount it rigidly: TTU's first mount tilted when its cable moved.
   - Cut a tray-mark template at Z 0 (`config/webcam_tray_fiducial.png`, `webcam.MARK`).
   - Calibrate on a tray mark the microscope has measured, then check it on a second mark.
10. **Parts.**
    - Measure one of each kind with the microscope, then teach its webcam model (the
      `teach_part_model` job).
    - Check the webcam's heights and focus with the `webcam_focus` job.
11. **Vacuum.** Switch each line on its own on the Vacuum tab and watch its sensor. Check the
    channel tables above.
12. **Contact offsets.**
    - Start with offsets that put the expected contact clearly higher than the real one. The
      slow lowering starts 10 mm above it and goes on for up to 50 mm.
    - Run Pick up PUT, Pick up part and Place in safe mode. Each contact is logged against its
      expected Z.
    - Set `contact_z_offset_mm` from the log.
13. **Glue.** Run with an empty syringe first, then a test glue. Check `out/dispense_timing/`.
14. **One full position** in safe mode, then more.

## Adding a part type

HD or partial modules need new entries in about 15 places. Start with:
- `components.TYPES`, plus the fiducial files in each component tray folder;
- a detector in `fiducial_vision/config/features.json`, and its exposure in `machine.json`
  `camera`;
- `partmodel` (the outline), `hbcode.LABEL`, `components.ID_BOXES`;
- `dispense.PATTERNS`, `SETTINGS` and `CORRECTIONS`, with their glue pattern and tray
  correction files;
- `dbrecord`'s types.

Then search for `LD Full` to find the rest, and check the code that tests for "sensor" or
"hexaboard" in a name.

## Keep the site's changes apart

Keep your site's values on your own branch or fork. TTU's values stay as they are, and the
history explains each one.
