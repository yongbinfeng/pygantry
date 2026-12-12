# pygantry user manual

How to run the TTU module assembly gantry with pygantry. The screenshots come from the
simulator (`--sim`), so the camera pictures are not real ones. The numbers behind each setting
are in the [technical reference](reference.md).

## Before you start

- **Close LabVIEW.** The DAQ, the dispenser and the cameras can each be open in only one
  program.
- **On the table:**
  - the base plates (module: the protomodules) on the assembly trays;
  - the parts on the component trays (protomodule: silicons; module: hexaboards);
  - glue in the syringe;
  - the PUTs in their fixture.
- **Lights:** the microscope light on (it has its own controller), and the room light off for
  the webcam.

## Start the GUI

From the `pygantry` folder:

```powershell
.venv\Scripts\python.exe -m pygantry.apps.jogcam --live
```

| Start | What it does |
|---|---|
| `--live` | the real gantry. It may move once you press Go live and Arm |
| (nothing) | the real gantry in dry-run: nothing moves or switches |
| `--sim` | the simulator: try anything, anywhere |

Then press **Go live**, **Arm** and **Home**. Home moves Z first, then X, U and Y together, and
ends with U at 90°.

## The window

![The pygantry window during an assembly run](images/gui-overview.png)

1. **Axes:** X, Y, Z and U. A box turns orange when its axis isn't enabled or homed.
2. **Status line:** what the run is doing now, and for how long:
   - light green: working;
   - amber: more than 45 s on one step (check that it isn't stuck);
   - orange: waiting for you (a question, or you have control);
   - grey: idle, with the last run's outcome.

   Under it: the e-stop (red when active), the joystick, the compression sensor and the room
   T/RH.
3. **Microscope view:** the crosshair, the detection and the fiducial's guide circle. The
   camera box in its corner sets the exposure and gain by hand. **Auto** goes back to each
   part's own setting.
4. **Messages:** everything the run says. The full record is in `logs/<date>.log`.
5. **Mode, ABORT, Pause:**
   - **ABORT** (or Esc) stops everything. See [Stopping](#pause-stop-and-abort).
   - **Safe mode** is off at start (since 2026-12-12): motions go without asking and are listed in
     the messages. Tick it to have each motion shown and wait for **Move**.
   - **Remote jobs** lets an agent on this PC send jobs.
6. **Move:** Go live, Arm (it also clears axis faults and enables the motors), Home; jog
   buttons with their step; go to X Y Z, and go to U. While **Joystick** is ticked, the
   hardware joystick is ON and pygantry's own moves are refused. ABORT turns it off.
7. **Fiducials:** the hand tools: Detect, Center, Focus, and Record with a label.
8. **Webcam:** its picture (tick **Live**), Snapshot, and its calibration.
9. **Run panel:** what this run is. See below.
10. **Tabs:** the runs (Assembly, DB record, Dispense, Pick & place), then the detail pages
    (Assembly tray, Component, Vacuum). During a run, the tabs follow it by themselves.

**The coloured boxes** (positions, slots, fiducials, IDs) mean the same everywhere:

| Box | Means |
|---|---|
| dark green with ✓ | done |
| flashing light green | working on it now |
| blue | still to do |
| orange with ! | stopped (a fiducial: the run waits for your help) |
| grey | not in this run |

## The Run panel

Set this once per run. Every tab uses it.

- **type:** Module LD Full or Protomodule LD Full. There is no default, because it sets the
  glue pattern and the pressure.
- **Each slot:** its assembly tray and its component tray.
- **Each position:** tick it to use it, then fill in:
  - its **thickness** in mm (what sits on the pedestal, from the parts database);
  - for a module, its **silicon** in µm (120, 200 or 300; the default is 300).
- **now working on:** the slot and position that the single-step buttons use.

## A full assembly run

On the **Assembly** tab, keep "measure the trays and parts first" ticked and press
**Assemble**. Untick it only to reuse this session's measurements. All positions in a run are
one type. Everything is computed before the glue goes on, so a wrong input stops the run early.

**Check the tray and PUT labels first** (optional, also on the Pick & place tab) reads the QR
labels before anything else, with the webcam at Z 0. Nothing is lowered and no valve changes.
- It checks the component tray label of each slot and the PUT label of each position.
- **Component tray** (`CT1-Hex`, `CT2-Si`...): its number and the part, Hex for a module run
  or Si for a protomodule run.
- **PUT** (`P3-PT-W-Hex`...): its fixture row, the part, and the baseplate.
  - Ti is titanium, W is CuW.
  - The baseplate is taken from the DB record tab's baseplate material, so set it before the
    run.
- A wrong label, or one it can't read after 3 pictures, is shown in one question that lists
  each mismatch. It asks even with safe mode off.
  - **OK:** they are right, or you have just put the right ones in place. The run goes on.
  - **Cancel:** the run stops. Nothing has been glued or picked up yet.
  - Nothing is changed for you: fix the DB record or the Run panel yourself if needed.

The run then goes through these steps. You only act where it asks.

1. **Vacuum ON.** The trays are held down, and each part's line is switched on.
   - Silicons are checked until they seal.
   - Hexaboards often don't seal well. If one still isn't sealed before the glue, a
     **"!! Hexaboard vacuum not sealed"** dialog names the tray and position. Press the board
     flat or reseat it, then **OK**. **Cancel** stops; nothing is glued or moved yet.
   - With two or more boards not sealed, the PUT pick-up will probably fail, because every line
     shares one vacuum supply.
2. **Measure.** The assembly trays come first, then each part: the webcam finds it, then the
   microscope measures its fiducials.
   - A silicon also gets its centre check, CH1 check and ID. If its ID can't be read, type it
     from the picture strip when asked.
   - A hexaboard's ID is read from its label. If the code isn't found or read, a
     **"!! Hexaboard ID not read: check the rotation"** dialog asks. The board may be turned
     (for example by 180°, with CH1 in the wrong place). Check it, then press **OK** to go on,
     or **Cancel** to stop.
   - If a fiducial can't be found, the run waits and the status line turns orange. Jog the
     microscope to the named fiducial, then Focus, Detect, Center and **Record**, and press
     **Resume**. If nothing is detected, centre it by eye and Record: it is marked "by eye".
3. **Checklist** (in safe mode only), then **Secure syringe:** set the syringe on the pedestal,
   tighten it, then **OK**.
4. **Glue** on every position. The Dispense tab shows each position's progress and the glue
   timer.
5. **Remove syringe:** the head goes over the syringe spot. Take the syringe off, then **OK**.
   The webcam then takes pictures of each glued position.
6. **Pick and place** on every position, in the glue's order: pick up the PUT, pick up the part,
   **Check o-ring** (asked for every part), then place it. The o-ring vacuum keeps holding the
   PUT while the glue cures.
7. **Z up and home**, then "Assembly done": **OK** turns the component trays' vacuum off,
   **Cancel** leaves it on. The assembly trays stay ON.

After the run:
- The o-ring vacuum keeps holding the PUTs. A clock window counts down from the home
  ("4:30 until release o-ring"): 5 min for a protomodule, 20 min for a module. Close it to
  time it yourself; the vacuum stays as it is. Then "Release the o-ring(s)?" asks:
  **Release** turns it off, **Cancel** leaves it on. Nothing is turned off without your OK.
- **ABORT**, or starting the next run or pick and place step, stops the clock. The vacuum stays
  as it is: turn it off yourself on the Vacuum tab when you want.

If a pick and place fails with nothing on the head, choose **Retry**, **Skip** (its glue stays)
or **Stop**. If the PUT or the part is still on the head, the run stops: finish that position on
the Pick & place tab.

## Glue only, or pick and place only

**Dispense tab**

![Dispense tab](images/tab-dispense.png)

1. **The glue row:** each position's progress.
2. **Dispense GLUE:** measures the trays (when ticked), then Secure syringe, the glue on every
   ticked position, Remove syringe and the glue pictures.

There is no dry run: to test without glue, run with an empty syringe. **Dispenser by hand**, at
the bottom, is for testing: check the dispenser, set the pressure, glue on/off, timed shot.

**Pick & place tab**

![Pick & place tab](images/tab-pick-place.png)

1. **Pick & place all:** the assembly run without the syringe and the glue. **Stop after
   step** stops it before its next step.
2. **The pick & place row:** each position's progress.
3. **One position, step by step** (the Run panel's "now working on"): **1 Pick up PUT**,
   **2 Pick up part**, **3 Place**, or **Run 1-2-3**. Use these to finish a position after a
   stop.

## Pause, stop and ABORT

- **Pause:** the run waits at its next safe step, never in the middle of a move, a glue line or
  a seal wait. You can then jog, switch valves, align and record. **Resume** goes on, and
  **Stop run** ends the run. The glue keeps curing while paused.
- **Stop after step** (Assembly and Pick & place tabs): stops before the next step.
- **ABORT** (or Esc): stops everything and disarms. The run is over for good: Arm, then start
  the run again.
- **After an E-stop:** check the gantry, then **Arm**. Also **Home** if anything was moved by
  hand.
- **Safe mode:** off at start. While ticked, every motion waits for **Move**, and the assembly
  checklist before the glue asks. Your own steps still always ask: Secure syringe, Remove syringe, Check o-ring,
  Record by eye and the hexaboard warnings.

## Vacuum

The **Vacuum** tab shows each line's valve and its sensor.
- **On** needs Arm.
- **All valves OFF** works without Arm, but asks first.
- A line that is ON with its sensor light off is leaking, and it weakens every other line.

When you close the GUI with a valve still ON, it asks you: turn all off, leave them ON, or stay
open. It never turns vacuum off by itself.

## DB record

The **DB record** tab keeps one record per position.
- The IDs read on the gantry fill in by themselves. Scan the name from the QR label.
- **Check all** runs LabVIEW's checks, as questions.
- **For a module, retype the names:**
  - the name is the module's (320M…);
  - the protomodule ID is the protomodule's name (320P…).

  The names from the protomodule run stay in the form, and a module record with them is refused.
- **Push all** writes to the parts database only after you confirm the rows. Push the
  protomodules before their modules.

Every record is also saved in `out/db_records/`.

## When something goes wrong

| You see | Do |
|---|---|
| **!! Hexaboard vacuum not sealed** | Press the board flat or reseat it, then OK. Cancel stops before any glue |
| **!! Hexaboard ID not read: check the rotation** | Check that the board isn't turned (CH1's place), then OK. Cancel stops |
| Orange status: "the operator has control" (a fiducial or the webcam) | Jog to the named fiducial, then Focus, Detect, Center, Record, Resume |
| A sensor ID box asks you to type the ID | Read it from the picture strip, in `out/images/ids/<time>_compN_posM` |
| The head waits for a seal at the PUT | Look for lines that are ON but not sealed (the message lists them first) and fix them. It goes on by itself once sealed |
| Arm refuses: an axis is Virtual | Power the drives, check the FireWire cable, reset the controller |
| Status line amber for a long time | One step has taken over 45 s: check that nothing is stuck. Pause or ABORT if needed |

## Where things are saved

| Where | What |
|---|---|
| `logs/<date>.log` | every move, valve, question, answer and error |
| `data/glue_pictures/<date>/<type>/<name>/` | the webcam's pictures of each glued position |
| `out/images/ids/` | the sensor ID picture strips |
| `out/db_records/` | the DB records |
| `out/dispense_timing/` | the glue timing of every run |
