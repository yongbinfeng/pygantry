"""Submit jobs to the running pygantry GUI (its local job interface) and follow them.

The GUI must be running and its "Remote jobs" box ticked; every move is still confirmed in the
GUI by the operator while the GUI is in safe mode. Examples:

    .venv\\Scripts\\python.exe scripts\\gantry_job.py status
    .venv\\Scripts\\python.exe scripts\\gantry_job.py measure_tray tray=3
    .venv\\Scripts\\python.exe scripts\\gantry_job.py measure_component kind="LD Full hexaboard" tray=1 position=1
    .venv\\Scripts\\python.exe scripts\\gantry_job.py plan_assembly type="Module LD Full" slot=1 position=1 tray=3 thickness=0.3
    .venv\\Scripts\\python.exe scripts\\gantry_job.py run_assembly type="Module LD Full" slot=1 position=1 tray=3 thickness=0.3
    .venv\\Scripts\\python.exe scripts\\gantry_job.py dispense type="Protomodule LD Full" tray=3 position=1 thickness=1.6 clearance=10 glue=true
    .venv\\Scripts\\python.exe scripts\\gantry_job.py abort

dispense is the Dispense tab's GLUE run (glue=true required; no dry run since 2026-12-03: a test
without glue is the same run with an empty syringe); it reports the measured timing.

Small steps, to find a fiducial or read an ID as the operator does (look, jog, Align, Record):

    .venv\\Scripts\\python.exe scripts\\gantry_job.py snapshot feature="LD Sensor Fiducial"
    .venv\\Scripts\\python.exe scripts\\gantry_job.py jog dx=0.5 dy=-0.3          (mm, at most 1 mm, Z unchanged)
    .venv\\Scripts\\python.exe scripts\\gantry_job.py align kind="LD Full sensor" tray=1 position=1 fiducial=CH1
    .venv\\Scripts\\python.exe scripts\\gantry_job.py record kind="LD Full sensor" tray=1 position=1 fiducial=CH1
    .venv\\Scripts\\python.exe scripts\\gantry_job.py read_id kind="LD Full sensor" tray=1 position=1
    .venv\\Scripts\\python.exe scripts\\gantry_job.py set_sensor_id kind="LD Full sensor" tray=1 position=1 id=100296

snapshot returns the saved image's path and the calibration: the gantry move that puts pixel
(u, v) on the crosshair is mm_per_px @ (u - crosshair_x, v - crosshair_y). After record, the
rest of the part: measure_component (it keeps what was recorded and predicts the others).

A job command waits until the job is done (or failed / refused), printing the GUI's messages as
they come, and exits 0 only if the job is done. --no-wait returns the job id at once.
"""
import argparse
import json
import sys
import time
import urllib.error
import urllib.request

DEFAULT_URL = "http://127.0.0.1:8765"


def call(url, method="GET", body=None, timeout=10):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, method=method, headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read().decode() or "{}")
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read().decode() or "{}")


def follow(base, job_id, poll_s=1.0, out=print):
    shown = 0
    while True:
        code, j = call("%s/jobs/%d" % (base, job_id))
        if code != 200:
            out("job %d: %s" % (job_id, j.get("error")))
            return None
        for line in j.get("messages", [])[shown:]:
            out(line)
        shown = len(j.get("messages", []))
        if j["state"] in ("done", "failed", "refused"):
            out("job %d %s: %s" % (job_id, j["state"].upper(), j.get("result") if j["state"] == "done" else j.get("error")))
            return j
        time.sleep(poll_s)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", help="status | jobs | abort | <job name>")
    ap.add_argument("params", nargs="*", help="key=value parameters of the job")
    ap.add_argument("--url", default=DEFAULT_URL)
    ap.add_argument("--no-wait", action="store_true")
    a = ap.parse_args(argv)
    base = a.url.rstrip("/")
    try:
        if a.command in ("status", "jobs"):
            code, out = call("%s/%s" % (base, a.command))
            print(json.dumps(out, indent=2, default=str))
            return 0 if code == 200 else 1
        if a.command == "abort":
            code, out = call(base + "/abort", "POST", {})
            print(json.dumps(out))
            return 0 if code == 200 else 1
        params = {"job": a.command}
        for kv in a.params:
            k, _, v = kv.partition("=")
            params[k] = v
        code, out = call(base + "/jobs", "POST", params)
        if code != 202:
            print("refused (%d): %s" % (code, out.get("error")))
            return 1
        print("job %d submitted" % out["id"])
        if a.no_wait:
            return 0
        j = follow(base, out["id"])
        return 0 if j and j["state"] == "done" else 1
    except urllib.error.URLError as e:
        print("no GUI job interface at %s (%s): is the GUI running?" % (base, e.reason))
        return 2


if __name__ == "__main__":
    sys.exit(main())
