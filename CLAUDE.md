# CLAUDE.md

Context for an AI agent picking up work on pygantry. Read this first, then
[docs/reference.md](docs/reference.md) (how everything works) and, for the operator's view,
[docs/user-manual.md](docs/user-manual.md).

**Adapting pygantry to another gantry?** Read [docs/porting.md](docs/porting.md) first.
- The hard rules below apply at any site.
- The machine facts and most numbers in the docs are TTU's.
- Before the first Arm on other wiring: the o-ring and component vacuum lines are looked up by
  DAQ channel number (`pickplace.REGION_VALVES`), so a different wiring switches the wrong
  line.

## What this is

pygantry controls TTU's HGCAL module assembly gantry. The hardware is an Aerotech A3200, an NI
DAQ (valves and vacuum sensors), a Nordson dispenser, an IDS microscope camera and a C922
webcam on the head. pygantry replaces TTU's LabVIEW program (`gantry-main`), which stays as the
fallback.

This repository lives on the gantry PC itself: Windows 10, 8 GB RAM, HDD, 3 cores. Real
assembly runs happen on this machine, so be careful with anything that can reach the hardware.

- The user decides what changes. Operators run the gantry from the GUI.
- An operator agent may also run it through the GUI's job interface (`scripts/gantry_job.py`).
  That is separate from development.
- The dated development log, with the measurements behind each setting and the operator's
  decisions, is `git show 041eca4:README.md`.

## Hard rules

1. **No hardware unless asked.** Don't move the gantry, switch valves or use the dispenser
   unless the user asks for it. Tests and `--sim` are always fine. The read-only device checks
   (`scripts/phase0_*.py`) need LabVIEW closed and the user's OK.
2. **Vacuum is never turned off automatically.** The operator decides; closing the GUI only
   reminds. At the end of a run, the component trays and (after the o-ring clock) the o-rings
   are turned off only on the operator's OK. Don't toggle the hexaboard tray lines during a run.
3. **Dispensing matches LabVIEW exactly:** paths, speeds, Z heights and timings. Read the
   LabVIEW block diagrams before changing a dispensing number. The few agreed exceptions are
   listed in docs/reference.md:
   - pressures 19.5 / 12.5 psi;
   - module glue speed 20 mm/s, like the protomodule (LabVIEW: 15; its timing file is rescaled);
   - the protomodule's tip 0.15 mm above the part (LabVIEW: 0.35);
   - no early glue stop for modules;
   - a module's silicon plus 80 µm tape.

   Pick and place uses LabVIEW as a baseline. Improve it only with measurements from the
   gantry.
4. **The parts database.** Never push DB records: Push stays with the operator, after they
   confirm. Never commit or print `assembly_data/Database Config/conn.txt` (the password).
5. **Git.** Commit and push only when the user asks.
   - Never push tags (`--tags`, `--follow-tags`). The local backup tags must stay local.
   - Never commit `out/`, `logs/`, `data/`, or the learned `config/part_models*.json` and
     `config/webcam_calibration*.json`.
6. **Don't edit LabVIEW `.vi` files.**
7. **Keep the stop semantics.** ABORT is a full give up: the run ends for good. Pause is always
   resumable.
8. **Confirmations.** Motions go through `_confirm_motion`, which asks only in safe mode. The
   operator's own physical or by-eye steps use `_ask_ok`, which always asks. A new check of that
   kind uses `_ask_ok`.
9. **The setup is near stable.** Prefer small, generic changes that keep behaviour the same.
   Avoid broad refactors.

## Working on the code

- **Python:** use `.venv\Scripts\python.exe` (32-bit 3.9). The system Python lacks `clr` and
  `pylibdmtx`.
- **Tests:**
  - While working, run one file: `.venv\Scripts\python.exe -m pytest -q tests\test_x.py`.
  - Before a commit, run the full suite (about 20 minutes).
  - Run one pytest at a time: the real-time simulator tests get flaky under load. A dispense
    timing test can miss by tens of ms when the PC is busy; rerun it alone.
- **The simulator:** tests use `Gantry.simulated` or `jogcam.make_sim_gantry`.
  `tests/conftest.py` sends logs and results to temporary folders. GUI tests open a `Toplevel`
  of the session's `tk_root` fixture.
- **Editing:** use the Edit tool, or Python with utf-8. Never read and write sources with
  PowerShell `Get-Content` / `Set-Content` / `WriteAllText`: it garbles non-ASCII characters
  (arrows, µ, °).
- **Comments** record the operator's decision and its date, e.g. "operator 2026-12-04: …".
  Keep that habit. Text the operator sees is plain English.
- **Evidence first:**
  - After a gantry run, read `logs/<date>.log` before changing behaviour. It has every move,
    valve, contact, question and answer.
  - A motion path outside a run (a single button) needs the same care as a run: read its code
    before proposing it. One such path once drove a held PUT into a silicon.
  - When the user repeats a suggestion, test it and bring evidence rather than defend the
    status quo.

## Machine facts that are easy to get wrong

All of these are for TTU's gantry.

- **Z:** Z+ is down. Z 0 is the top and the travel height, and Z 0 is free to move in XY.
  Limits are X 0–1250 and Z 0–90 mm.
- **Lowering the webcam:** fine to Z 65–70 over trays and silicon, and to Z 60 over hexaboards.
  Never lower it with a PUT on the head.
- **U** turns only the bellows head about its own axis. The syringe and the cameras don't turn.
- **The silicon** sits on about 5 mm of Kapton, so its top is higher than the trays. Its webcam
  focus differs.
- **Lights:** the microscope light has its own manual controller and may change between
  sessions.
- **Webcam centring:** trays at Z 0; silicon corners at Z 60 and hexaboards at Z 40, both at
  focus 65.
- **Microscope exposures:** silicon 5 ms, trays 15 ms, hexaboard 50 ms at gain 2. The webcam
  runs on auto exposure.
- **One vacuum supply:** a leaking line (often a hexaboard not lying flat) weakens every other
  line, including the head's.

## Where things are

| What | Where |
|---|---|
| GUI (large; search it) | `pygantry/apps/jogcam.py` |
| Runs | `assembly.py` (whole run), `dispense.py`, `pickplace.py` |
| Measuring | `tray.py`, `components.py`, `fidsession.py`, `fiducials.py`, `webcam.py`, `partmodel.py`, `hbcode.py` |
| Hardware and safety | `gantry.py`, `safety.py`, `drivers/` |
| Job interface | `jobs.py`, `scripts/gantry_job.py` |
| Settings | `config/machine.json`, `assembly_data/` (TTU's files, read-only), and module constants such as `dispense.SETTINGS`, `pickplace.SETTINGS`, `webcam.TRACK` (list in docs/porting.md) |
| Learned state | `out/` (`good_camera.json`, `webcam_*.json`, last measurements), `config/part_models.json` |
| Run record | `logs/<date>.log`, `out/images/`, `data/glue_pictures/`, `out/db_records/` |
