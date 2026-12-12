"""Jobs for the GUI from other programs (an agent, a script): a local HTTP interface.

The GUI stays the only program that owns the gantry, camera, valves and dispenser. Other
programs ask it to do whole, named jobs; the GUI runs each one exactly as its own buttons do,
in its one worker queue, so in safe mode every move is still shown and confirmed in the GUI.

    GET  /status          positions, mode, armed, busy, room T/RH, measured trays/parts
    POST /jobs            {"job": "<name>", ...parameters}  -> {"id", "state"}
    GET  /jobs/<id>       the job: state, result or error, the GUI's messages while it ran
    GET  /jobs            all jobs of this GUI session
    POST /abort           ABORT (stops motion and glue, disarms), like the GUI's button

Jobs (JOBS below): measure_tray, measure_component, plan_assembly, run_assembly, and the small
steps an agent needs to find a fiducial or read an ID the way the operator does (2026-11-16):
snapshot (an image, no motion), jog (X/Y only, at most 1 mm, Z unchanged), align, record,
read_id (scan + decode, nothing kept) and set_sensor_id; dispense (the Dispense tab's GLUE run;
no dry run since 2026-12-03); vacuum_hold, valve and all_valves_off, with every valve and vacuum sensor in GET /status
(operator 2026-11-16: the agent reads and controls everything an assembly needs).

Safety (operator, 2026-11-14):
  - the server listens on 127.0.0.1 only (this PC);
  - remote jobs are OFF until the operator ticks "Remote jobs" in the GUI, every session;
  - a job only starts when the GUI is idle (else it is refused: "busy");
  - in safe mode every move is still confirmed in the GUI (with safe mode off, motions go
    without asking, as for the GUI's own buttons); arming and safe mode stay GUI controls;
    ABORT and the E-stop stay in reach of the person at the gantry;
  - only the jobs below: nothing changes settings, deletes results or writes the database;
  - jog moves X and Y only, at most AGENT_JOG_MAX_MM (and travel_min_mm) per job, at the
    current Z, like the GUI's fine jog; in safe mode each one is confirmed in the GUI;
  - press (operator 2026-11-16: everything the GUI does, except going live, arming, enabling):
    any button but Go live, Arm, Enable, the Safe mode and Remote jobs boxes, DB Push (it writes
    the shared database) and Calibrate (changes the camera calibration); the questions a run asks
    are listed in GET /status and answered with the answer job.
"""
import itertools
import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

DEFAULT_PORT = 8765
AGENT_JOG_MAX_MM = 1.0        # one remote jog: X/Y at most this far (and never a Z travel)
AGENT_JOG_Z_MAX_MM = 0.5      # one remote Z jog
FROM_TOL_MM = 0.005           # jog's from_x/from_y/from_z: the head must be within this of it

JOBS = {
    "measure_tray": "Measure all on the Assembly tray tab: {tray, webcam (default true: TF and BF located "
                    "with the webcam first; false: the microscope from the last record only)}",
    "measure_component": "Measure all on the Component tab: {kind}, {tray}, {position} (1/2)",
    "plan_assembly": "Show plan on the Assembly tab (no motion): {type, positions (slot:position list, e.g. "
                     "1:1,1:2,2:1; or slot and position for one), trays (slot:assembly tray, e.g. 1:3,2:4; or tray "
                     "for all), comp_trays (slot:component tray), thickness and silicon (one value for all, or "
                     "1:1=1.6,2:1=1.7; silicon um under a module's glue: 120/200/300, default 300), clearance (0), "
                     "measure (true: measure the trays and parts first), labels (true: read the component tray "
                     "and PUT QR labels first and stop on a mismatch; blank keeps the GUI's tick)}",
    "run_assembly": "Assemble on the Assembly tab, every position: the same parameters as plan_assembly; "
                    "vacuum ON, measure (when measure=true), Secure syringe, glue on each, Remove syringe, pick and "
                    "place on each, home",
    "dispense": "Dispense tab: Dispense GLUE (Secure syringe first, Remove syringe last; no dry run: a test "
                "without glue is the same run with an empty syringe): {type, positions / trays / thickness / "
                "silicon as plan_assembly, clearance (0 = LabVIEW), measure (true: measure the trays first), "
                "glue (must be true)}",
    "press": "Press a GUI button, after setting the fields given (names: GET /jobs 'buttons' and read_gui): "
             "{button, its arguments (e.g. step, fiducial), field: value, ...}. Not: Go live, Arm, Enable, Safe "
             "mode, Remote jobs, DB Push, Calibrate (the operator's).",
    "read_gui": "No motion: every field's value and every info line of the GUI's tabs",
    "answer": "Answer a question the GUI is asking (GET /status 'questions'): {id, answer (true/false; for the "
              "sensor ID: the digits, or empty to cancel)}",
    "home": "Home, as the button (Z first, alone; then X, U, Y); the gantry must be armed in the GUI",
    "vacuum_hold": "Vacuum ON (trays + part), as the button: both trays of the table slot held down and the "
                   "component line of the position, each waiting for its seal (a hexaboard's line, by the Run "
                   "panel's type: ON without the seal check): {slot, position}",
    "valve": "One vacuum valve ON or off, by its Valves.txt name (GET /status lists them, with each sensor): "
             "{name, on (true/false)}",
    "all_valves_off": "Every valve OFF (releases everything held by vacuum)",
    "webcam_snapshot": "No motion: save the webcam's picture; returns its path, the head position and the webcam "
                       "calibration (pixel -> gantry: head + offset + A @ (pixel - center)); {focus (optional, "
                       "0..250: set first)}",
    "webcam_focus": "No motion: sweep the webcam's focus {lo (0), hi (120), step (5)} and leave it at the sharpest; "
                    "returns the scores",
    "webcam_calibrate": "Calibrate the webcam on an assembly tray fiducial (the small dark square) the microscope measured; "
                        "the head must be where the webcam sees it, at the travel height: {tray, fiducial (TF/BF)}",
    "webcam_reference": "Webcam reference for a component tray position: pictures (head at the travel height) of the "
                        "part just measured, kept with its fiducials; done after every Measure all: {kind, tray, "
                        "position}",
    "webcam_locate": "Locate a component with the webcam (pictures from its reference's head positions, at the "
                     "travel height): returns the shift, turn and predicted fiducials, which become Measure all's "
                     "start positions; done before every Measure all: {kind, tray, position}. Kind \"assembly "
                     "tray\" {tray}: its TF and BF. Optional head_z (the closer pictures' height: trays and silicon "
                     "0..70, hexaboards 0..60) and focus (0..250, or sweep: the sharpest at that height) for this "
                     "job only; returns the estimate and its distance from the last record (vs_last_mm)",
    "snapshot": "No motion: save the camera image; returns its path, the position and the pixel -> mm "
                "calibration: {feature (optional: its camera setting and a detection)}",
    "jog": "Move X/Y by {dx, dy} mm from here (Z unchanged), at most %g mm; confirmed in safe mode. Optional "
           "{from_x, from_y}: where the head should be now (refused if it moved, e.g. the operator jogged)"
           % AGENT_JOG_MAX_MM,
    "jog_z": "Move Z only by {dz} mm (at most %g; + is down at TTU), e.g. to refocus by hand; optional {from_z}"
             % AGENT_JOG_Z_MAX_MM,
    "align": "Align where the camera is now (Focus, Detect, Center; when not in view, it looks around): "
             "{kind, tray, position, fiducial, focus (true)}; kind \"assembly tray\" with {tray, fiducial TF/BF}",
    "record": "Record (the fiducial must be on the crosshair, as after align): {kind, tray, position, fiducial}; "
              "kind \"assembly tray\" with {tray, fiducial TF/BF}",
    "read_id": "Scan the sensor ID and read the boxes (a computed sensor); returns the ID read and the strip "
               "image; nothing is kept: {kind, tray, position}",
    "set_sensor_id": "Keep a sensor ID with the computed sensor: {kind, tray, position, id (6 digits)}",
    "read_hexaboard_id": "Read a computed hexaboard's ID from its label's Data Matrix (also done at the end of its "
                         "Measure all): the head goes over the label, Z down to 40 (Z alone after the XY), focus "
                         "sweep, pictures, Z back to 0; keeps the ID and puts it in the DB record when read: "
                         "{kind, tray, position}",
    "webcam_refit": "No motion: refit the webcam's camera model (pinhole, tilt, lens distortion) from the "
                    "observations kept after each tray / hexaboard Measure all; kept when the fit is good",
    "teach_part_model": "Teach a part type's outline model (one for every tray position) from a measured part: "
                        "webcam pictures from the usual heads, the hexagon fitted to its 4 fiducials; Measure all "
                        "then finds parts of that type from their outline first: {kind, tray, position}",
    "set_hexaboard_id":"Keep a hexaboard ID (as read by eye from the label picture, e.g. 320XLF4CQH00281) with "
                        "the computed hexaboard: {kind, tray, position, id}",
    # helping a run that waits for help (GET /status operator_control.agent_may_help): snapshot, jog, jog_z,
    # align and record then run inside it, on the part it waits on ({fiducial} defaults to the one asked;
    # record only what is detected), until hand_back; refused once the operator acts
    "hand_back": "Helping a run: Resume (the run goes on) once the fiducial is recorded",
    "stop_run": "Helping a run: Stop run (it ends there)",
}


class Job:
    _ids = itertools.count(1)

    def __init__(self, kind, params):
        self.id = next(self._ids)
        self.kind, self.params = kind, dict(params)
        self.state = "queued"          # queued -> running -> done | failed; or refused
        self.result = None
        self.error = None
        self.messages = []
        self.created = time.strftime("%H:%M:%S")
        self.started = self.finished = None

    def to_dict(self):
        return {"id": self.id, "job": self.kind, "params": self.params, "state": self.state,
                "result": self.result, "error": self.error, "messages": list(self.messages),
                "created": self.created, "started": self.started, "finished": self.finished}

    def start(self):
        self.state, self.started = "running", time.strftime("%H:%M:%S")

    def done(self, result=None):
        self.state, self.result, self.finished = "done", result, time.strftime("%H:%M:%S")

    def fail(self, error, state="failed"):
        self.state, self.error, self.finished = state, str(error), time.strftime("%H:%M:%S")


class JobBoard:
    """Jobs submitted from outside, picked up by the GUI's UI thread (pending queue)."""

    def __init__(self):
        self.enabled = False                  # the GUI's "Remote jobs" tick box
        self.jobs = {}
        self.pending = queue.Queue()
        self.lock = threading.Lock()
        self.status_fn = lambda: {}
        self.abort_fn = None

    def submit(self, kind, params):
        """(http code, Job or message)."""
        if not self.enabled:
            return 403, "remote jobs are OFF: tick 'Remote jobs' in the GUI"
        if kind not in JOBS:
            return 400, "unknown job %r (known: %s)" % (kind, ", ".join(sorted(JOBS)))
        job = Job(kind, params)
        with self.lock:
            self.jobs[job.id] = job
        self.pending.put(job)
        return 202, job

    def get(self, job_id):
        with self.lock:
            return self.jobs.get(int(job_id))

    def all(self):
        with self.lock:
            return [j.to_dict() for j in self.jobs.values()]


class _Handler(BaseHTTPRequestHandler):
    board = None          # set per server

    def log_message(self, fmt, *args):     # quiet (the GUI log has what matters)
        pass

    def _send(self, code, obj):
        body = json.dumps(obj, default=str).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if not n:
            return {}
        return json.loads(self.rfile.read(n).decode() or "{}")

    def do_GET(self):
        b = self.board
        if self.path == "/status":
            return self._send(200, dict(b.status_fn(), remote_jobs=b.enabled))
        if self.path == "/jobs":
            return self._send(200, {"jobs": b.all(), "known": JOBS})
        if self.path.startswith("/jobs/"):
            try:
                job = b.get(self.path.split("/")[2])
            except (ValueError, IndexError):
                job = None
            return self._send(200, job.to_dict()) if job else self._send(404, {"error": "no such job"})
        return self._send(404, {"error": "unknown path"})

    def do_POST(self):
        b = self.board
        if self.path == "/abort":
            if not b.enabled:
                return self._send(403, {"error": "remote jobs are OFF"})
            if b.abort_fn:
                b.abort_fn()
            return self._send(200, {"aborted": True})
        if self.path != "/jobs":
            return self._send(404, {"error": "unknown path"})
        try:
            params = self._body()
        except ValueError as e:
            return self._send(400, {"error": "bad JSON: %s" % e})
        kind = params.pop("job", None)
        code, out = b.submit(kind, params)
        if code != 202:
            return self._send(code, {"error": out})
        return self._send(202, {"id": out.id, "state": out.state})


def serve(board, port=DEFAULT_PORT):
    """Start the server on 127.0.0.1:port in a daemon thread. Returns the server (shutdown())."""
    handler = type("Handler", (_Handler,), {"board": board})
    srv = ThreadingHTTPServer(("127.0.0.1", int(port)), handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True, name="jobs-http").start()
    return srv
