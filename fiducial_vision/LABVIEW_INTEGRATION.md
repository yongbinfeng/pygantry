# Connecting fiducial_vision to the LabVIEW program

A step-by-step guide for the person making the LabVIEW edits on the gantry PC.
Plan for about half a day, including testing. The work happens in this order, and
each part is tested before the next:

| Part | What you build | Moves the gantry? |
|---|---|---|
| A | `Python Vision Test.vi`: calls Python on a saved image | no |
| B | Check the crosshair | only by joystick, as today |
| C | `Python Calibrate Camera.vi`: 9 small moves around one fiducial | yes, ±0.5 mm |
| D | `Python Align Fiducial.vi`: the reusable align step | yes, within a few mm |
| E | Add it to `Find Center.vi` (assembly tray) | yes |
| F | Add it to `Find Average Center.vi` (sensor / hexaboard) | yes |
| G | First production runs, with the operator checking | yes |

Nothing changes for operators until you switch on the new **Python vision**
checkbox added in parts E and F. With it off, the program behaves exactly as before.

Names below (VIs, buttons, event cases) are taken from this repo's VIs. Where this
guide says "look for", the exact wiring could not be read from outside LabVIEW, so
check it in the block diagram.

---

## 0. Before you start

1. **Make a git branch** so you can always go back:
   ```
   git checkout -b python-vision
   ```
   Commit after each part that works.
2. **Install the Python packages** into the Python that LabVIEW uses. The version
   is in `UCSB-Gantry-HEP-main/Assembly Data/Controllers/Python.txt`, and its
   bitness must match LabVIEW's. **TTU gantry PC:** 32-bit Python 3.9 with 32-bit
   LabVIEW 2021 (`Program Files (x86)`). Its numpy 2.0.2,
   opencv-python-headless 5.0.0.93 and pytest are already installed, and all
   28 tests passed on 2026-11-11.
   ```
   py -3.9 -m pip install numpy opencv-python-headless pytest
   cd <repo>\fiducial_vision
   py -3.9 -m pytest tests
   ```
   All tests must pass. Then check that `py -3.9 -c "import cv2, numpy"` runs
   without errors. (On a Python 3.6 install use
   `"numpy<=1.19.5" "opencv-python-headless<=4.6.0.66"`.)
3. **Find the paths you will need:**
   - Module path: `<repo>\fiducial_vision\fiducial_vision\labview_api.py`
   - Test image: `<repo>\fiducial_vision\tests\data\FD1.png`

   `Base File Path.vi` (in `SubVIs/File`) is what the existing VIs use to build
   paths to their Python scripts. Probe its output once to see which folder it
   returns, then build the module path from it with **Build Path**. That keeps the
   program working if the repo moves. A path constant also works to start with.

### How the Python Node is used (the same in every part)

`Find Center.vi` already calls Python this way, so you can copy the pattern from it:

```
Get Python Version.vi ─► Open Python Session ─► Python Node ─► … ─► Close Python Session
```

- Everything is on the **Connectivity » Python** palette.
- **Python Node** inputs:
  - session in
  - module path: the `labview_api.py` path
  - function name: a string constant such as `lv_detect`
  - return type: see below
  - arguments: drag the node taller to add argument terminals, and wire them in
    the order listed for each function
- **Return type:**
  - The `lv_…` measuring functions return a **1D array of DBL**: wire an *empty
    1D DBL array constant* to the return type terminal.
  - `lv_message` returns a **string**: wire an *empty string constant*.
- **Pass image paths as strings.** Use Path To String if you start from a path.
- Element 0 of every returned array is the status: **1** = OK, **0** = ran fine
  but not found or not on target, **−1** = error.
  - Right after any call, in the **same session**, call `lv_message` to get the
    reason as text.
- **Always close the session**, including on the error path. Wire the error
  cluster through so Close Python Session runs regardless.

Functions used in this guide:

| Function | Arguments | Returns `[0] [1] [2] …` |
|---|---|---|
| `lv_detect` | image path, feature | status, x_px, y_px, score, width_px, height_px |
| `lv_locate` | image path, feature, gantry X, gantry Y | status, fid_x, fid_y, move_dx, move_dy, offset_um, score |
| `lv_confirm` | image path, feature, gantry X, gantry Y, tol_um (0 = use features.json) | same as `lv_locate` |
| `lv_calibration_reset` | none | status |
| `lv_calibration_add` | image path, feature, gantry X, gantry Y | status, x_px, y_px, score, n_points |
| `lv_calibration_finish` | save (1), max_rms_um (5) | status, um_per_px, rotation_deg, mirrored, rms_um, n_points |
| `lv_message` | none | string |

Feature names (in `fiducial_vision/config/features.json`): `Hexaboard FD`,
`Assembly Tray Circle`, `LD Sensor Fiducial`. They must be spelled exactly.

---

## A. `Python Vision Test.vi`: test the plumbing (no motion)

Create a new VI, e.g. `Classes/Workspace/Python Vision Test.vi`.

**Front panel:**
- Image path (path control), default = `…\fiducial_vision\tests\data\FD1.png`
- Feature (string control), default = `Hexaboard FD`
- Result (1D DBL array indicator)
- Message (string indicator)

**Block diagram:**
1. Get Python Version.vi → Open Python Session.
2. Python Node: `lv_detect`, arguments (Image path as a string, Feature), return
   type empty DBL array → **Result**.
3. Python Node: `lv_message`, return type empty string → **Message**.
4. Close Python Session.

**Run it. Expected Result for FD1.png:**
```
[1, 1295.07, 970.70, 0.92, 2560, 1920]      Message: ok
```
Small differences in the last digits are fine.

- Then set Feature = `Assembly Tray Circle` and the image to `tests\data\tray113.png`.
  Expected: about `[1, 1287.6, 943.8, 0.80, 2560, 1920]`.
- TTU new camera: `Assembly Tray Circle` on `tests\data\newcam_tray.png` gives about
  `[1, 1303.3, 1036.6, 0.93, 2592, 1944]`. `Hexaboard FD` on
  `tests\data\newcam_hexfd.png` gives about `[1, 1352.4, 971.6, 0.81, 2592, 1944]`.
- Then set Feature = `No Such Feature`. Expected: status −1, with a message
  listing the known features.

If the Python Node itself errors, it's the Python setup, not this package: the
version string, a 32/64-bit mismatch, or numpy/cv2 not installed for that Python.
Fix that before continuing.

**Commit.**

---

## B. Check the crosshair (once, and whenever the camera or display code changes)

The package assumes the crosshair LabVIEW draws is at pixel `crosshair_px` in
`fiducial_vision/config/calibration.json`. The default is the image center:
(1296, 972) for the TTU new camera at 2592×1944, or (1280, 960) for the old
2560×1920 camera. If that is wrong, every measured position is shifted by a
constant amount.

TTU hint: in the saved images `Desktop/calib_newcam.png` and `fiducial_newcam.png`
the tray circle is at (1275.2, 973.1). If those were taken with the circle centered
on the crosshair, LabVIEW's crosshair x is about 1275, not 1296. Measure it as
described below.

**1. Add an image save to `Python Vision Test.vi`.** You will reuse this in parts C and D.
- In `Find Center.vi`, look for the IMAQ image wire that goes into the **Image**
  display (it comes from `Camera.vi`).
- Your test VI needs the same image. The simplest way is to run the test while
  `Find Center.vi` is open, and in `Find Center.vi` temporarily add a button that
  writes the image (step 2).
- Alternatively, copy the image acquisition the program already uses:
  `Find Average Center.vi` grabs with **IMAQdx Snap2** and saves with
  **IMAQ Write File 2** for the sensor-ID OCR.

**2. Save the image correctly.** Use **IMAQ Write File 2** with file type **PNG**.
Do **not** use "PNG with Vision Info", and do not save a screenshot. The saved
image must:
- be after LabVIEW's rotation/mirroring (`Screen.txt`), exactly what the operator sees
- have no crosshair, circle or text burned in. NI Vision overlays are not saved
  in a plain PNG.

Open one saved PNG in an image viewer to confirm both.

**3. Measure the crosshair.**
- Put a tray (or a hexaboard) on the gantry.
- Center one fiducial on LabVIEW's crosshair with the joystick, exactly as an
  operator would when recording.
- Save the image and run `lv_detect` on it with the matching feature:
  `Assembly Tray Circle` for tray fiducials, `Hexaboard FD` for hexaboard holes.
- x_px, y_px should be the crosshair.

Repeat 3 times and average.
- **If the average is within 2–3 px of `crosshair_px`:** nothing to do.
- **Otherwise:** edit `crosshair_px` in `config/calibration.json` to the measured
  value and commit it.
- **If width/height are not 2592×1944:** set `image_size` and `crosshair_px` to
  match your camera. Calibration (part C) also sets `image_size` itself.

---

## C. `Python Calibrate Camera.vi`: camera calibration (small moves)

This teaches the package how many mm a pixel is, and the camera's rotation and
mirroring.

**Front panel:**
- Feature (default `Hexaboard FD`)
- Step mm (default 0.5)
- Settle ms (default 500)
- Results: um/px, rotation, mirrored, rms
- Message
- An **A3200 object** in/out. It is the same class wire `XY Go.vi` and
  `Get Current Position.vi` take. Look at how `Find Center.vi` gets it and do the
  same, or make this a method of the same class.

**Block diagram:**
1. Get Current Position.vi → remember X0, Y0. Before running, the operator centers
   one sharp fiducial with the joystick and focuses.
2. Open Python Session; Python Node `lv_calibration_reset`.
3. For loop over the 9 offsets
   `(−s,−s) (0,−s) (s,−s) (−s,0) (0,0) (s,0) (−s,s) (0,s) (s,s)` with s = Step mm.
   In each iteration:
   - `XY Go.vi` to (X0+dx, Y0+dy), with the same speed input `Find Center.vi` uses.
   - Wait for motion to finish (as the existing VIs do after `XY Go.vi`), then
     wait Settle ms so the camera delivers a fresh, still frame.
   - Save the image (part B) to `<Temporary Directory>\fv_cal_<i>.png`. Use a
     different file per point; the calibration remembers the file names.
   - Get Current Position.vi → X, Y (the measured position, not the commanded one).
   - Python Node `lv_calibration_add(path, Feature, X, Y)`. If status ≠ 1, stop
     the loop and show `lv_message`.
4. Python Node `lv_calibration_finish(1, 5.0)` → display the results and `lv_message`.
5. `XY Go.vi` back to (X0, Y0). Close Python Session.

**Run it with the operator's hand near the e-stop.** Every move is within
±Step mm of where the operator put the gantry.

**Check the result:**
- Status 1, rms ≤ 5 µm (typically ≤ 2).
- um/px matches the known optics: image width × um/px = the field of view you see.
- Rotation is small (a few degrees). Mirrored is consistent with `Screen.txt`.

The fit writes `config/calibration.json` only if rms is good. **Commit that file.**
Redo this after anything touches the camera, lens, or `Screen.txt`.

---

## D. `Python Align Fiducial.vi`: the reusable step

This is the subVI that replaces "use the joystick to center the fiducial".

**Inputs:**
- A3200 object in
- Feature (string)
- Predicted X, Predicted Y (DBL, mm)
- Speed (DBL, as used by `XY Go.vi`)
- Max tries (I32, default 3)
- Max distance mm (DBL, default 2.0)
- Settle ms (default 500)
- error in

**Outputs:**
- A3200 object out
- OK (bool)
- Fiducial X, Fiducial Y (DBL)
- Message (string)
- error out

Its icon and connector pane should make it easy to drop into an event case.

**Block diagram:**
1. Image path = `<Temporary Directory>\fv_align.png`, as a string.
2. Open Python Session.
3. **Locate.** The gantry is already at the predicted position (the caller moved
   it there):
   - wait Settle ms → save image → Get Current Position.vi → X, Y
   - Python Node `lv_locate(path, Feature, X, Y)` → r
   - If r[0] ≠ 1: OK = false, Message = `lv_message`, go to step 6.
4. **Safety check before every move:** the target (r[1], r[2]) must be within
   Max distance mm of (Predicted X, Predicted Y). Compute the distance with
   `sqrt(dx² + dy²)`. If it is farther, **do not move**: OK = false, Message =
   "target too far from prediction", go to step 6.
5. **Move and confirm.** While loop, at most Max tries iterations:
   - `XY Go.vi` to (r[1], r[2]), at Speed. Wait for motion to finish, then Settle ms.
   - Save image → Get Current Position.vi → X, Y
   - Python Node `lv_confirm(path, Feature, X, Y, 0)` → r
   - Then:
     - **r[0] = 1:** OK = true, Fiducial X/Y = r[1], r[2]. Stop.
     - **r[0] = 0 and r[1] is a number** (Not A Number? is false): not close enough
       yet. Do the safety check (step 4) on the new r[1], r[2], then loop again.
     - **otherwise** (−1, or NaN = not found): OK = false. Stop.
   - If the loop ran out of tries: OK = false, Message = "not confirmed after N tries".
6. Python Node `lv_message` → Message (when not already set). Close Python Session.

After OK = true, the crosshair is on the fiducial within `confirm_tol_um`
(10 µm by default, set per feature in `features.json`). The gantry is left
there, so **the existing Record buttons record the right position.**

**Test it** before wiring it in:
1. Make a small test VI that calls it with a fiducial on the tray. Use a predicted
   X/Y about 0.3 mm off the true position (jog there and read the position).
2. Expected: OK, 1–3 moves, and the fiducial centered on the crosshair on screen.
3. Then try a predicted position with no fiducial in view. Expected: OK = false
   with a "not found" message, and no motion.

---

## E. Add it to `Find Center.vi` (assembly tray)

`Classes/Workspace/Carrier Tray/Find Center.vi`, the class `Assembly Tray.lvclass`.

1. **Front panel:** add a checkbox **Python vision** (default False). Mark its
   default value as default.
2. **Find the event case** `[3] "Go to Top Left Fiducial", "Go to Top Right Fiducial": Value Change`.
   - It moves the gantry (`XY Go.vi`) to the predicted fiducial, may run the
     focus/scan steps (`Focus BP.vi`, `Scan.txt`, "Autofiducial (Beta)"), and then
     tells the operator: "Use the joystick to match the pattern recognition until a
     stable red circle appears … Click Record Top Left/Right."
3. **Insert, after the move and focus, and before the joystick is enabled for the
   operator:** a Case structure on **Python vision**.
   - **True:**
     - Call `Python Align Fiducial.vi` with feature `Assembly Tray Circle`
       (matches the "Assembly Tray Circle" Machine Vision setting). Use the same
       predicted X/Y and Speed that went into `XY Go.vi`.
     - If OK: set **Instructions** to "Python vision: fiducial centered. Check the
       screen, then click Record Top Left/Right."
     - If not OK: set it to "Python vision failed: <Message>. Use the joystick as usual."
   - **False:** wire straight through (unchanged behavior).
   - The gantry must not be under joystick control while the subVI moves it. If
     the case enables the joystick earlier, put the call before that point.
4. Leave **Autofiducial (Beta)** off when Python vision is on. They do the same job.
5. Leave **Record Top Left / Record Top Right**, the distance check
   ("Distance between fiducials does not match expected") and `Calculate` unchanged.

---

## F. Add it to `Find Average Center.vi` (sensor / hexaboard)

`Classes/Workspace/Component/Find Average Center.vi`, the class `Component Tray.lvclass`.

1. Add the same **Python vision** checkbox.
2. Find the event case(s) for **Go to CH1/FD1**, **Go to CH8/FD2**,
   **Go to CH197/FD4**, **Go to CH191/FD5** (the predicted positions come from
   `Predict Fiducials.vi`). Insert the same Case structure after the move and
   focus (`Best Focus.vi`), before the joystick or the `Autolocate Fiducials.vi`
   dialog.
3. **Feature:**
   - **Module (hexaboard on top):** `Hexaboard FD`.
   - **Protomodule (sensor on top):** `LD Sensor Fiducial`.
   - Use the existing protomodule/module information in this VI (Assembly Type /
     "Protomodule?").
4. Leave **Record CH1/FD1 …** and **Go to Sensor ID** (the OCR) unchanged.

---

## G. First production runs

- Run with Python vision on and the operator still clicking Record after looking
  at the screen, for at least a few trays and modules.
- For the first few fiducials, also have the operator re-center with the joystick
  and note the difference. It should be within the operator's own repeatability
  (roughly 10–20 µm).
- After each day, on any computer with the repo and the `logs` folder:
  ```
  python -m fiducial_vision review
  ```
  It shows the success rate, typical offsets, and the latest failures with links
  to their annotated images. Misses are fixed in `config/features.json` (see the
  README, "Tuning"), not in LabVIEW.
- Only once it's reliable, consider pressing Record automatically when OK = true.
  That is a separate, deliberate change.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Python Node error before any result | wrong Python version string, 32/64-bit mismatch, or numpy/cv2 not installed for that Python |
| status −1, "not calibrated" | part C not done, or `calibration.json` not on this PC |
| status −1, "image is WxH but calibration is for …" | camera resolution changed; recalibrate |
| status 0, "refused: implied move … (check calibration)" | calibration wrong (recalibrate), or the wrong feature name |
| found on screen but status 0 | settings in `features.json` (radius, thresholds); check the annotated image in `fiducial_vision/logs/` |
| centers well but recorded positions are offset by a constant | `crosshair_px` wrong (part B) |
| alignment keeps moving back and forth | image saved before motion settled; increase Settle ms |
