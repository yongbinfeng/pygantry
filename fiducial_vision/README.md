# fiducial_vision

> **pygantry's own copy** (2026-11-12), copied from `gantry-main/fiducial_vision` so that
> pygantry runs by itself. pygantry uses only this copy: its settings (`config/features.json`),
> the TTU camera calibration (`config/calibration.json`) and its logs (`logs/`, git-ignored).
> Changes made here are not copied back to the LabVIEW repo, and the reverse.


Automatic fiducial measurement for the HGCal assembly gantry: **detect** the
fiducial in the camera image, **align** the crosshair onto it, **confirm** it is
within tolerance, and hand back the gantry coordinates.

The gantry keeps doing all motion (LabVIEW today; a Python driver later). This
package only looks at images, so it cannot move anything on its own.

```
 gantry (LabVIEW)                         fiducial_vision (Python)
 ----------------                         ------------------------
 move to approximate fiducial XY
 grab image, save PNG, read gantry XY ──► lv_locate(png, feature, x, y)
                                      ◄── fiducial XY (mm), score
 move to fiducial XY
 grab image, save PNG, read gantry XY ──► lv_confirm(png, feature, x, y)
                                      ◄── status 1: on target (record XY)
                                          status 0: move to returned XY, confirm again
```

Every call writes an annotated image and a JSON line to `logs/<date>/`, so
each decision can be reviewed later.

## Layout

| Path | What |
|---|---|
| `fiducial_vision/detect.py` | Image → pixel position. `circle` detector (blob + sub-pixel edge fit) and `template` detector (normalized correlation, small rotation range, sub-pixel peak). |
| `fiducial_vision/calibration.py` | Pixel → gantry mm model, fitted from views of one fiducial. |
| `fiducial_vision/measure.py` | `locate`, `confirm`, `check_distance`, and `align` (the full loop, for a Python gantry or the simulator). Logging. |
| `fiducial_vision/labview_api.py` | Flat functions for LabVIEW's Python Node: `lv_detect`, `lv_locate`, `lv_confirm`, `lv_check_distance`, `lv_focus_score`, `lv_best_focus`, `lv_calibration_*`, `lv_message`, `lv_last_json`. |
| `fiducial_vision/sim.py` | Simulated gantry + camera built from a real image (for tests and offline tuning). |
| `fiducial_vision/cli.py` | `python -m fiducial_vision features / detect / calibrate / review`. |
| `config/features.json` | One entry per fiducial type: detector, sizes, thresholds, tolerances. **All tuning happens here.** |
| `config/calibration.json` | Camera calibration. At TTU it holds TTU's own LabVIEW calibration (NI Vision Point Distance: 0.4425 µm/px, origin (1295.5, 971.5), angle 0). If `"calibrated": false`, every call refuses to give mm. The tests use their own placeholder. |

## Install (gantry PC)

Use the Python that LabVIEW uses (`Assembly Data/Controllers/Python.txt`). At TTU
that is 32-bit Python 3.9 (`py -3.9`), with 32-bit LabVIEW 2021:

```
py -3.9 -m pip install -r requirements.txt
```

(For Python 3.6, use `"numpy<=1.19.5" "opencv-python-headless<=4.6.0.66"`.) Test it:

```
cd fiducial_vision
py -3.9 -m pytest tests         # 28 tests; uses real camera images in tests/data
```

## Model and coordinates

If a fiducial appears at pixel `p` while the gantry is at `S`, the gantry
position that puts it under the crosshair is `F = S + A·(p − c)`.

* `c` is the crosshair pixel (`crosshair_px`, default image center). **It must be
  the same crosshair LabVIEW draws and that the tool offsets were measured against**,
  or every recorded position is shifted by a constant amount. Check this once.
* `A` (2×2, mm/pixel) includes pixel size, camera rotation, and any rotation or
  mirroring LabVIEW applies from `Screen.txt`. Always save the image **after**
  LabVIEW's rotation/mirroring and **without** the crosshair overlay burned in,
  exactly as it was during calibration.
* The recorded fiducial position is the gantry XY at which the fiducial sits
  under the crosshair, which is what LabVIEW records now. Downstream code
  (`Fiducials.txt`, `Calculate ... Center.py`, tool offsets) is unchanged.

## Calibrate the camera (once, and after touching the camera or lens)

1. Put any sharp fiducial in view (a hexaboard FD hole works well) and focus.
2. In LabVIEW, call `lv_calibration_reset()`, then visit a 3×3 grid of small
   moves (0.5 mm steps keep the fiducial in view). At each point grab and save an
   image, then call `lv_calibration_add(png, "Hexaboard FD", x, y)` with the
   gantry position.
3. Call `lv_calibration_finish(1, 5.0)`. It prints µm/pixel, rotation, mirroring
   and fit RMS, and writes `config/calibration.json` only if RMS ≤ 5 µm.

Alternatively, save the images and a `points.csv` (`image,stage_x,stage_y`) and run
`python -m fiducial_vision calibrate "Hexaboard FD" points.csv --save`.

Sanity check: µm/pixel should match the known field of view (image width × µm/px),
and the rotation should be small.

## LabVIEW integration (one-time edit)

**Step-by-step guide: [LABVIEW_INTEGRATION.md](LABVIEW_INTEGRATION.md)** (test VI, crosshair check,
calibration VI, align subVI, and where to wire it in). Summary:

LabVIEW already calls Python this way in `Assembly Tray.lvclass:Find Center.vi`
(Open Python Session → Python Node → Close Python Session); copy that setup.

Make one new subVI, e.g. `Classes/Workspace/Python Align Fiducial.vi`:

* **Inputs:** feature name (string, e.g. `Hexaboard FD`), approximate X/Y, max tries (3).
* **Outputs:** fiducial X/Y, OK (bool), message (string).
* **Diagram:**
  1. `XY Go.vi` to the approximate X/Y, then wait for motion to stop.
  2. Acquire an image (`Camera.lvclass` Acquire Image, after the rotation/mirroring step
     in `Camera.vi`), then `IMAQ Write File 2` to e.g. `C:\gantry_tmp\fid.png`.
  3. `Get Current Position.vi`, which gives X and Y.
  4. Python Node: module = `...\fiducial_vision\fiducial_vision\labview_api.py`,
     function = `lv_locate`, inputs (path string, feature, X, Y), return type =
     **1D array of DBL** (wire an empty DBL array constant to the return type).
     Result: `[status, fid_x, fid_y, move_dx, move_dy, offset_um, score]`.
  5. If status ≠ 1: stop and show `lv_message` (call it with a String return type).
  6. Loop up to max tries: `XY Go.vi` to fid_x/fid_y → acquire → save → position →
     Python Node `lv_confirm(path, feature, X, Y, 0)`. Status 1 means done: output
     fid_x/fid_y. Status 0 means use the new fid_x/fid_y and repeat. Status −1 is an error.

Where to call it: in `Assembly Tray.lvclass:Find Center.vi` and
`Component Tray.lvclass:Find Average Center.vi`, in the "Go to …" event cases,
right after the gantry moves to the predicted fiducial. That replaces the
"use the joystick to match the pattern" step. After a confirm, the crosshair is
within `confirm_tol_um` of the fiducial, so **the existing "Record …" buttons
work unchanged**. For the first runs, keep the operator clicking Record after
looking at the screen as the human check. Auto-record once you trust it.

Optional:
* `lv_check_distance` for the existing "distance between fiducials as expected" check.
* `lv_focus_score` / `lv_best_focus` for a Z sweep, if you want to replace `Best Focus.vi` later.

## Python-driven gantry

`measure.align(gantry, camera, feature, start_xy, search_offsets_mm=...)` runs the
whole loop. `gantry` needs `move_xy(x, y)` and `position()`, and `camera` needs
`grab()`. `sim.SimWorld` implements both, for offline testing.

## Tuning (for people or a tuning agent)

Everything tunable is in `config/features.json`. A safe workflow, without moving the gantry:

1. Collect images: every LabVIEW call already saves the raw image and an annotated copy in `logs/`.
2. `python -m fiducial_vision detect "<feature>" logs/*/*_raw.png --annotate out/`
   and look at the misses.
3. Adjust the feature's settings (`radius_px`, `polarity`, `min_score`, `template_roi`,
   `angles_deg`, `method: hough`), re-run, and run `pytest`.
4. `python -m fiducial_vision review` shows success rate, median score and offset,
   and the latest failures with links to their images.

Keys per feature:

| key | meaning |
|---|---|
| `detector` | `circle` or `template` |
| `polarity` | circle: `bright` (lighter than surroundings) or `dark` |
| `radius_px` | circle: [min, max] radius in full-resolution pixels |
| `method` | circle: `blob` (default) or `hough` (low contrast); `hough_param1/2` |
| `min_circularity`, `max_fit_rms_px`, `max_fit_rms_rel` | circle shape and edge-roughness limits |
| `template`, `template_roi`, `anchor_px` | template image (relative to `config/templates/`), crop [x, y, w, h], point of interest |
| `angles_deg` | template: [start, stop, step] rotation search |
| `min_uniqueness` | template: required gap to the second-best match (repeated patterns) |
| `search_roi` | only look in [x, y, w, h] of the image |
| `min_score` | detection threshold, 0..1 |
| `confirm_tol_um` | how close the crosshair must be to accept |
| `max_move_mm` | refuse any result implying a longer move (default 6 mm, about the field of view); catches a wrong calibration |

## Status and limits

* TTU new camera (2592×1944, tested 2026-11-11 on the gantry PC, Python 3.9 32-bit):
  * `Assembly Tray Circle` was found in all 7 tray images saved on the Desktop, with
    edge-fit error of 0.5–0.8 px. It needed `method: hough` and `edge_blur_px: 3`
    because the disc is speckled.
  * `Hexaboard FD` was found in both hole images.
  * `LD Sensor Fiducial` (LD Full sensor CH1 mark) was added from a live image.
  * In a simulated LabVIEW calibration plus locate/confirm run, the result came
    within 0.7 µm of the true position after one correction move.
* Tested on the old CMU camera images (2560×1920) and in simulation:
  * Sub-pixel accuracy is under 0.2 px on known image shifts.
  * Calibration recovers the camera model.
  * The locate→confirm loop converges to within 3 µm of truth with 0.5 µm gantry
    positioning noise, using ≤ 3 moves.
* **Not yet run on the gantry.** Calibration and the radii/thresholds in
  `features.json` must be checked on the real camera.
* Included features: `Hexaboard FD` (bright hole), `Assembly Tray Circle` (bright
  dot), `LD Sensor Fiducial` (sensor pad opening). The CMU `Sensor Cross` template was
  removed (2026-11-12): TTU doesn't use the sensor cross. The template detector is still
  available for new `features.json` entries (CH1 "1" check, gold pads, partial
  hexaboard edges).
* Low-contrast marks (e.g. `Hexaboard 10.png` in cmu-hgc-mac/Gantry) were not found
  reliably. Use a template, or adjust exposure in `Camera_Settings.txt`.
* Z/focus stays in LabVIEW for now.

## Safety

This package never commands motion. The gantry side should still:

* Only move to returned coordinates within a few mm of the predicted position
  (reject anything else).
* Keep the e-stop and light-curtain checks active.
* Keep A3200 soft limits configured in the controller.
