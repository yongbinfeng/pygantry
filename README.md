# pygantry

Python control software for TTU's HGCAL module assembly gantry. It measures the trays and
parts, dispenses the glue and does the pick and place, in place of the LabVIEW program. The
LabVIEW repo (`gantry-main`) stays as the fallback; pygantry reads nothing from it and writes
nothing to it.

- **Dispensing** does exactly what LabVIEW does, with LabVIEW's tuned settings.
- **Pick and place** started from LabVIEW's sequence and has been adjusted on the gantry.
- **Measuring** is pygantry's own: the webcam on the head finds each part, then the microscope
  measures its fiducials.

![The pygantry window](docs/images/gui-overview.png)

## Documentation

- **[User manual](docs/user-manual.md):** running the gantry, with screenshots.
- **[Technical reference](docs/reference.md):** how it works, the numbers behind each
  setting, the job interface, files and hardware.
- **[CLAUDE.md](CLAUDE.md):** for an AI agent picking up the work: the rules and how to test.
- **[Adapting to another gantry](docs/porting.md):** what is TTU's, where each setting lives,
  and the bring-up order.

## Setup

pygantry has its own virtual environment, 32-bit Python 3.9, to match the 32-bit Aerotech,
NI-DAQmx and NI-IMAQdx drivers. Run every command from this folder.

```
py -3.9-32 -m venv .venv
.venv\Scripts\python.exe -m pip install -r requirements.txt
```

## Start

Close LabVIEW first: the DAQ, the dispenser and the cameras can each be open in only one
program.

```
.venv\Scripts\python.exe -m pygantry.apps.jogcam --sim     simulator: try anything
.venv\Scripts\python.exe -m pygantry.apps.jogcam           real gantry, dry-run only
.venv\Scripts\python.exe -m pygantry.apps.jogcam --live    real gantry, may move
```

Then **Go live**, **Arm** and **Home**.

## Safety in short

- Everything goes through `Gantry`, which starts in dry-run. Nothing moves until it is armed,
  and every move is checked against limits, speeds and homing.
- **ABORT** (or Esc) always works, disarms, and ends the run for good. **Pause** waits at the
  next safe step, and **Resume** goes on.
- **Safe mode** (on at every start) shows each motion and waits for **Move**.
- Vacuum is never turned off automatically.
- Everything is logged to `logs/<date>.log`.

## Tests

```
.venv\Scripts\python.exe -m pytest -q
```

About 280 simulator tests, about 20 minutes. Run one pytest at a time. Details are in the
[reference](docs/reference.md#tests).
