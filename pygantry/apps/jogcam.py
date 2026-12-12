"""Jog + camera + fiducial tool: the Python stand-in for LabVIEW's Joystick and Camera.vi.

    pygantry\\.venv\\Scripts\\python.exe -m pygantry.apps.jogcam --sim        simulator (safe anywhere)
    pygantry\\.venv\\Scripts\\python.exe -m pygantry.apps.jogcam              real gantry, DRY-RUN only
    pygantry\\.venv\\Scripts\\python.exe -m pygantry.apps.jogcam --live       real gantry, may go live

On the real gantry the tool starts in DRY-RUN: positions, camera and detection work, but moves
are only checked and logged. With --live, "Go live" leaves dry-run; "Arm" is still needed before
anything moves. ABORT (button or Esc) always works. Close LabVIEW first.

Directions (TTU, from the operator position): X+ right, X- left, Y+ toward you, Y- back,
Z+ down, Z- up. Keys follow them: Left/Right = X-/X+, Up = Y- (back), Down = Y+ (toward you),
PageUp = Z- (up), PageDown = Z+ (down), Esc = ABORT. U (rotary) has buttons only.
"""
import argparse
import collections
import datetime
import itertools
import json
import math
import os
import queue
import textwrap
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

import numpy as np

from .. import assembly, components, config, db, dbrecord, dispense, fiducials, hbcode, jobs, labels, partmodel, pickplace, \
    tray, webcam
from ..gantry import Gantry, format_waypoints
from ..fidsession import StepError
from ..safety import Cancelled, SafetyError
from ..view import render, to_ppm

STEPS_MM = ["0.001", "0.005", "0.01", "0.05", "0.1", "0.5", "1", "5", "10"]
STEPS_DEG = ["0.01", "0.1", "0.5", "1", "5", "10", "45", "90"]

# Physical directions on the TTU gantry, seen from the operator position (confirmed by the
# operator 2026-11-11)
DIRECTIONS = {("x", 1): "right", ("x", -1): "left", ("y", 1): "toward you", ("y", -1): "back",
              ("z", 1): "down", ("z", -1): "up"}
ARROWS = {("x", 1): "→", ("x", -1): "←", ("y", 1): "↓", ("y", -1): "↑",
          ("z", 1): "↓", ("z", -1): "↑"}


def _place_right(parent, top):
    """Put a dialog over the right side of the window, off the camera view (left)."""
    try:
        top.update_idletasks()
        x = parent.winfo_rootx() + max(0, parent.winfo_width() - top.winfo_reqwidth() - 20)
        top.geometry("+%d+%d" % (x, parent.winfo_rooty() + 60))
    except tk.TclError:
        pass


def ask_move(parent, title, text, ok_text="Move", on_done=None, opened=None):
    """Confirmation before motion: a large dialog with the title, then the coordinate list
    (one waypoint per line), and Move / Cancel. Returns True only when Move is clicked.
    Cancel has the keyboard focus, so Enter/Space never start a move by accident.

    on_done(answer): do not wait; return None at once and call on_done when answered (the
    worker's questions: the UI loop and the live view keep running behind the dialog).
    opened(window): called with the dialog's window (a remote answer closes it)."""
    top = tk.Toplevel(parent)
    top.title(title)
    top.transient(parent)
    if opened is not None:
        opened(top)
    ttk.Label(top, text=title, font=("Segoe UI", 13, "bold")).pack(anchor="w", padx=14, pady=(12, 6))
    lines = text.splitlines() or [""]
    widest, tall = max(len(s) for s in lines) + 2, len(lines)
    # the buttons are packed before the text, so they stay on screen however long the text is;
    # a long text scrolls (operator 2026-12-11: the DB push question ran off the screen)
    row = ttk.Frame(top)
    row.pack(side="bottom", fill="x", padx=14, pady=12)
    box = ttk.Frame(top)
    box.pack(fill="both", expand=True, padx=14)
    t = tk.Text(box, font=("Consolas", 12), wrap="none", relief="flat", borderwidth=0,
                width=min(widest, 130), height=min(tall, 30))
    t.insert("1.0", text)
    t.configure(state="disabled")
    t.grid(row=0, column=0, sticky="nsew")
    box.rowconfigure(0, weight=1)
    box.columnconfigure(0, weight=1)
    if tall > 30:
        sy = ttk.Scrollbar(box, orient="vertical", command=t.yview)
        sy.grid(row=0, column=1, sticky="ns")
        t.configure(yscrollcommand=sy.set)
    if widest > 130:
        sx = ttk.Scrollbar(box, orient="horizontal", command=t.xview)
        sx.grid(row=1, column=0, sticky="ew")
        t.configure(xscrollcommand=sx.set)
    answer = {"move": False}

    def done(move):
        answer["move"] = move
        top.destroy()
        if on_done is not None:
            on_done(move)
    cancel = ttk.Button(row, text="Cancel  (Esc)", command=lambda: done(False))
    cancel.pack(side="right")
    ttk.Button(row, text=ok_text, command=lambda: done(True)).pack(side="right", padx=10)
    top.bind("<Escape>", lambda e: done(False))
    top.protocol("WM_DELETE_WINDOW", lambda: done(False))
    top.grab_set()
    cancel.focus_set()
    if on_done is not None:
        _place_right(parent, top)
        return None
    parent.wait_window(top)
    return answer["move"]


def ask_id(parent, title, text, image, on_done, value="", opened=None):
    """The sensor ID: the joined images (BGR array) and an entry for the 6 digits, filled in with
    `value` (what was read from the boxes) for the operator to check. Does not wait: on_done(text
    or None) when answered. Returns None (a test stand-in returns the text)."""
    top = tk.Toplevel(parent)
    top.title(title)
    top.transient(parent)
    if opened is not None:
        opened(top)
    ttk.Label(top, text=title, font=("Segoe UI", 13, "bold")).pack(anchor="w", padx=14, pady=(12, 4))
    ttk.Label(top, text=text, justify="left").pack(anchor="w", padx=14)
    if image is not None:
        import cv2
        if image.shape[0] > image.shape[1]:            # scanned along Y: turn it to read along
            image = cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE)
        h, w = image.shape[:2]
        k = min(1.0, 1400.0 / w, 500.0 / h)
        shown = {"img": cv2.resize(image, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1 else image}
        lbl = tk.Label(top)
        lbl.pack(padx=14, pady=6)

        def show():
            lbl.image = tk.PhotoImage(data=to_ppm(shown["img"]))
            lbl.configure(image=lbl.image)

        def turn():
            shown["img"] = cv2.rotate(shown["img"], cv2.ROTATE_180)
            show()
        show()
        ttk.Button(top, text="Turn 180°", command=turn).pack(anchor="w", padx=14)
    row = ttk.Frame(top)
    row.pack(fill="x", padx=14, pady=(4, 0))
    ttk.Label(row, text="sensor ID", font=("Segoe UI", 12)).pack(side="left")
    var = tk.StringVar(value=value or "")
    entry = ttk.Entry(row, textvariable=var, width=14, font=("Consolas", 16))
    entry.pack(side="left", padx=8)
    note = ttk.Label(row, foreground="#c00000")
    note.pack(side="left")
    state = {"warned": None}

    def done(value):
        top.destroy()
        on_done(value)

    def ok():
        t = var.get().strip()
        why = components.valid_id(t)
        if why == "digits only":
            note.configure(text="digits only")
            return
        if why and state["warned"] != t:              # 6 digits expected: OK again keeps it
            state["warned"] = t
            note.configure(text=why + ": press OK again to keep it")
            return
        done(t)
    bt = ttk.Frame(top)
    bt.pack(fill="x", padx=14, pady=12)
    ttk.Button(bt, text="Cancel  (Esc)", command=lambda: done(None)).pack(side="right")
    ttk.Button(bt, text="OK", command=ok).pack(side="right", padx=10)
    entry.bind("<Return>", lambda e: ok())
    top.bind("<Escape>", lambda e: done(None))
    top.protocol("WM_DELETE_WINDOW", lambda: done(None))
    top.grab_set()
    entry.focus_set()
    return None


# remote jobs handled by JogCamApp._job_<name> (the small steps for an agent)
AGENT_JOBS = ("webcam_snapshot", "webcam_focus", "webcam_calibrate", "webcam_reference", "webcam_locate", "press", "read_gui", "answer", "home", "dispense", "vacuum_hold", "valve", "all_valves_off", "snapshot", "jog", "jog_z", "align", "record",
              "read_id", "set_sensor_id", "read_hexaboard_id", "set_hexaboard_id", "teach_part_model",
              "webcam_refit", "hand_back", "stop_run")
# an agent's help when the run asks for it (a fiducial not found), as a person's clicks (2026-12-04)
HELP_JOBS = ("snapshot", "jog", "jog_z", "align", "record", "hand_back", "stop_run")

# colours (colour review 2026-12-04: text >= 4.5:1 on its background; a light's on and off clearly apart)
LIGHT, GREEN, GRAY = chr(0x25CF), "#1e8e3e", "#e6e6e6"     # an off light: hollow (its grey outline)
ORANGE = "#d35400"
TX_OK, TX_WARN, TX_ERR, TX_DIM = "#1b6e20", "#a33a00", "#c00000", "#555555"   # text on the window's grey
WARN_BG = "#f0a020"            # buttons and boxes that warn: DRY-RUN, safe mode off, Glue OFF, All valves OFF


class Light(tk.Canvas):
    """A round indicator light, 14 px. configure(fg=GREEN/GRAY) like a label; cget("fg")."""

    def __init__(self, parent, size=14):
        tk.Canvas.__init__(self, parent, width=size, height=size, highlightthickness=0, bd=0)
        self._fg = GRAY
        self._dot = self.create_oval(1, 1, size - 1, size - 1, fill=GRAY, outline="#808080")

    def configure(self, cnf=None, **kw):
        if "fg" in kw:
            self._fg = kw.pop("fg")
            self.itemconfigure(self._dot, fill=self._fg)
        if kw or cnf:
            return tk.Canvas.configure(self, cnf, **kw)

    config = configure

    def cget(self, key):
        return self._fg if key == "fg" else tk.Canvas.cget(self, key)


def vacuum_sensor_for(valve, sensor_names):
    """The vacuum sensor of a valve line, by TTU's naming: "Tool Primary Valve" -> "Tool Primary
    Sensor", "Region Valves [0]" -> "Region Sensors [0]", "... o ring vac" -> "... o ring sensor".

    Two trays are used side by side: pos 3 and pos 4 are the second tray's pos 1 and pos 2, and
    TTU's Sensors.txt names those Si/PCB sensors "pos 1"/"pos 2" a second time (pygantry keeps
    them apart as "... [line 17]" and "... [line 20]"; operator, 2026-11-12). So pos 3/4 fall
    back to that second entry. None when nothing matches."""
    cand = valve.replace("Valves", "Sensors").replace("Valve", "Sensor")
    if cand.endswith(" vac"):
        cand = cand[:-4] + " sensor"
    if cand in sensor_names:
        return cand
    for k, alt in ((" pos 3 ", " pos 1 "), (" pos 4 ", " pos 2 ")):
        if k in cand:
            second = [n for n in sensor_names if n.startswith(cand.replace(k, alt) + " [line ")]
            if len(second) == 1:
                return second[0]
    return None


VACUUM_GROUPS = (
    ("tool", "Tool (gantry head)"),
    ("component", "Component tray (holds the part in its slot)"),
    ("assembly", "Assembly tray (o-ring: holds PUT + part after placing)"),
    ("hold", "Tray hold-down (stays ON through pick & place and assembly)"),
    ("other", "Other"),
)


def vacuum_role(valve):
    """(group, label) of a valve line, in words (operator 2026-11-13: the raw names are
    confusing). Positions 3/4 are positions 1/2 of the second tray (assembly: table slot 2)."""
    import re
    if valve == "Tool Primary Valve":
        return "tool", "Primary: holds the PUT on the head"
    if valve == "Tool Secondary Valve":
        return "tool", "Secondary: holds the part under the PUT"
    m = re.match(r"Region 2 pos (\d) ", valve)
    if m:
        k = int(m.group(1))
        return "component", "line %d: table slot %d, pos %d" % (k, 1 if k <= 2 else 2, 2 - k % 2)
    m = re.match(r"Region 1 pos (\d) ", valve)
    if m:
        k = int(m.group(1))
        return "assembly", "line %d: table slot %d, pos %d" % (k, 1 if k <= 2 else 2, 2 - k % 2)
    m = re.match(r"Region Valves \[(\d)\]", valve)
    if m:
        k = int(m.group(1))      # LabVIEW Secure-Release Region.vi: [0]/[2] assembly, [1]/[3] component
        return "hold", "%s tray, table slot %d" % ("assembly" if k % 2 == 0 else "component", 1 + k // 2)
    return "other", valve


def jog_label(axis, sign):
    """Button text, e.g. "X+ right ->"."""
    key = (axis, sign)
    return "%s%s %s %s" % (axis.upper(), "+" if sign > 0 else "−", DIRECTIONS[key], ARROWS[key])
VIEW_WIDTH = 960
U_FINE_DEG = 5.0          # U jogs up to this go without a question (5 deg takes 1 s at 5 deg/s)
NL = chr(10)


def _orings(t):
    """"o-ring" or "o-rings": as many as the clock's lines (operator 2026-12-10)."""
    return "o-rings" if len(t.get("valves") or ()) > 1 else "o-ring"


def _mmss(seconds):
    """m:ss (h:mm:ss from an hour) for the status line."""
    t = int(max(0.0, seconds))
    return "%d:%02d:%02d" % (t // 3600, t // 60 % 60, t % 60) if t >= 3600 else "%d:%02d" % (t // 60, t % 60)


class JogCamApp:
    SAFE_MODE_AT_START = False     # operator 2026-12-12: safe mode OFF at start (it was ON)

    def __init__(self, root, gantry, allow_live=False, start_threads=True, job_port=None):
        self.root, self.g, self.allow_live = root, gantry, allow_live
        # jobs from other programs (pygantry.jobs): off until the operator ticks "Remote jobs"
        self.jobboard = jobs.JobBoard()
        self.jobboard.status_fn = lambda: dict(self._status_cache)
        self.jobboard.abort_fn = self.abort
        self._status_cache = {}
        self._job_ctx = None                   # the remote job whose handler is being called
        self.msg_hist = collections.deque(maxlen=3000)    # (seq, line): job messages
        self.msg_seq = itertools.count(1)
        self.msg_lock = threading.Lock()
        self.job_server = None
        self.frame = None
        self.det = None
        self.det_time = 0.0
        self.busy = False
        self.abort_pending = False     # ABORT pressed while a step ran: it ends at its next command
        self.measuring = None          # the tray / part session being measured now (its page button flashes)
        self._blink_on = self._blink_was = False
        self.jobs = queue.Queue()
        # the operator's control (2026-11-24; Pause / Resume since 2026-12-06, were Take control /
        # Hand back): Pause stops a run at its next safe step (a measurement's next fiducial; between
        # the steps of an assembly, glue or pick and place run), and a fiducial not found hands it
        # over by itself; the operator's own actions then run in the waiting worker; Resume goes on.
        # Remote jobs are refused meanwhile, except an
        # agent's help (HELP_JOBS) while the program asks and the person has not taken it over.
        self.op_control = threading.Event()
        self.op_reason = ""
        self.op_waiting = False                # a worker waits at a checkpoint (_op_wait)
        self.help_ctx = None                   # the program asks for help: {"session", "fiducial"}
        self.help_by = None                    # who helps: None (open), "operator" or "agent"
        self.op_stop = False                   # Stop run pressed while it waited
        self.op_jobs = queue.Queue()
        self.messages = queue.Queue()          # worker/camera threads -> UI thread
        self.asks = queue.Queue()              # worker thread -> UI thread: "confirm this motion?"
        self.ui_calls = queue.Queue()          # background threads -> UI thread: widget updates
        self.asm_last = None                   # the last assembly run (the DB record tab fills from it)
        self.asm_last_all = []                 # every position placed in the last run (asm_last: the first)
        self.webcam = None                     # opened at the first picture (webcam.py)
        self.wc_frame, self.wc_visible, self.wc_shown = None, False, None
        self.wc_cal = webcam.load_calibration()
        self.questions = {}                    # id -> the worker's open question (GET /status, answer job)
        self.oring_timers = []                 # the o-ring clocks after an assembly (_oring_start, 2026-12-10)
        # the status line (operator 2026-12-04: "a status bar saying the current step ... so that we can
        # know where it is and why it gets stuck"; "we should log them"): the running job, its latest
        # message, since when; set by the worker (_run_step, say), shown by _show_step
        self.step_state = {"job": None, "text": "", "t": time.time(), "job_t": time.time(), "last": "", "q_seen": {},
                     "shown": None, "state": "idle", "status": None}
        self._qids = itertools.count(1)
        self.env_last = None                   # the room's last T/RH reading (dict), for the DB record
        self.db_busy = False
        # Safe mode: each motion is shown and waits for Move. OFF: motions go without the dialog
        # (shown in the messages); the operator's other steps (Done, Record by eye, Home, the o-ring
        # and vacuum questions) still ask. Only the GUI's tick box changes it. OFF at start since
        # operator 2026-12-12 (the setup is stable; SAFE_MODE_AT_START, the tests keep it ON).
        self.safe_mode = bool(self.SAFE_MODE_AT_START)
        gantry.confirm_fn = self._confirm_motion
        self.stop = threading.Event()
        self.env_text = "T/RH: reading the database..."        # filled by _poll_env
        try:
            self.cal = fiducials.load_calibration()
            self.crosshair = list(self.cal.crosshair_px)
        except Exception:
            self.cal, self.crosshair = None, [1296.0, 972.0]
        root.title("pygantry - jog / camera / fiducials")
        self._build()
        try:
            self.camera_defaults()                # the fields show the selected fiducial's settings
        except Exception:
            pass
        self.show_tray()
        self.show_comp()
        if start_threads:                         # read valves and camera settings once, in the worker
            def first_read():
                try:
                    self.g.camera_settings()
                except Exception:
                    pass
                return self._read_valves()
            threading.Thread(target=first_read, daemon=True).start()    # not a job: buttons stay free
        if self.g.dispenser is None and not self.g.is_simulated:
            self.say("dispenser not connected (COM port busy at start, e.g. LabVIEW open): dispensing is off")
        self._threads = []
        if start_threads:
            self._threads = [threading.Thread(target=self._camera_loop, daemon=True),
                             threading.Thread(target=self._worker, daemon=True),
                             threading.Thread(target=self._poll_io, daemon=True),
                             threading.Thread(target=self._poll_env, daemon=True),
                             threading.Thread(target=self._webcam_loop, daemon=True)]
            for t in self._threads:
                t.start()
            if job_port:
                try:
                    self.job_server = jobs.serve(self.jobboard, job_port)
                    self.say("job interface on 127.0.0.1:%d (remote jobs OFF until ticked)" % int(job_port))
                except OSError as e:
                    self.say("job interface NOT started (port %s: %s)" % (job_port, e))
            self.root.after(200, self._tick)

    # ------------------------------------------------------------------ layout
    def _build(self):
        """Layout: camera view (grows with the window) with the message log under it on the left.
        On the right, always visible: mode, ABORT, positions, Move and Fiducials; below them
        one of two tabs: Assembly tray or Component."""
        r = self.root
        style = ttk.Style(r)
        style.configure("TButton", padding=(4, 3))
        style.configure("TNotebook.Tab", padding=(14, 4))
        style.configure("Small.TButton", padding=(2, 0), font=("Segoe UI", 8))
        style.configure("TLabelframe.Label", font=("Segoe UI", 10, "bold"))
        style.configure("Help.TLabel", font=("Segoe UI", 8), foreground=TX_DIM)    # explanations: recede
        # the page buttons of positions / slots and the glue row: coloured boxes (_chip, _paint_chip)
        r.columnconfigure(0, weight=1)
        r.rowconfigure(0, weight=1)
        r.minsize(1100, 700)
        # left (view + log) and right (controls) side by side with a divider the operator drags
        # (2026-11-24: the left was too small, the right too wide); kept in out/gui_layout.json
        self.split = ttk.PanedWindow(r, orient="horizontal")
        self.split.grid(row=0, column=0, sticky="nsew")

        # ---- left: position/status strip, camera view, message log (the status lives here so
        # the right side has room for the controls; operator 2026-11-13)
        leftc = ttk.Frame(self.split)
        self.split.add(leftc, weight=3)
        leftc.columnconfigure(0, weight=1)
        leftc.rowconfigure(1, weight=1)
        stf = ttk.Frame(leftc, padding=(6, 2, 0, 2))
        stf.grid(row=0, column=0, sticky="ew")
        # the 4 axes in boxes at the top left (operator 2026-12-04: more visible; soft colours, not
        # too big); under each value: enabled / homed (orange when not)
        axf = tk.Frame(stf)
        axf.pack(anchor="w", pady=(0, 3))
        self.axis_box = {}
        bg = self.AXIS_BG
        for k in ("x", "y", "z", "u"):
            b = tk.Frame(axf, bg=bg, padx=6, pady=1, highlightthickness=1, highlightbackground="#b8c7d8")
            b.pack(side="left", padx=(0, 5))
            tk.Label(b, text=k.upper(), bg=bg, fg="#3a6ea5", font=("Segoe UI", 10, "bold")).grid(
                row=0, column=0, rowspan=2, padx=(0, 4))
            v = tk.Label(b, text="-", bg=bg, fg="#1a1a1a", font=("Consolas", 12, "bold"), width=10, anchor="e")
            v.grid(row=0, column=1, sticky="e")
            s = tk.Label(b, text="", bg=bg, fg="#5f5f5f", font=("Segoe UI", 8))
            s.grid(row=1, column=1, sticky="e")
            self.axis_box[k] = (v, s)
        self.step_lbl = tk.Label(stf, text="Idle", font=("Segoe UI", 13, "bold"), anchor="w", justify="left",
                                 padx=6, pady=2, bg=self.STEP_COLOURS["idle"][0], fg=self.STEP_COLOURS["idle"][1])
        self.step_lbl.pack(anchor="w", fill="x", pady=(0, 2))     # the current step (_show_step)
        self.step_lbl.bind("<Configure>", lambda e: self.step_lbl.configure(wraplength=max(200, e.width - 14)))
        self.pos_lbl = ttk.Label(stf, font=("Consolas", 10), justify="left")
        self.pos_lbl.pack(anchor="w")
        left = ttk.Frame(leftc, width=VIEW_WIDTH, height=int(VIEW_WIDTH * 3 / 4))
        left.grid(row=1, column=0, sticky="nsew")
        left.pack_propagate(False)                 # the image follows the frame, not the reverse
        self.left = left
        self.canvas = tk.Label(left, bg="black")
        self.canvas.pack(fill="both", expand=True)
        self.photo = None
        # camera settings and Save image, grouped in the bottom-left corner of the view (the
        # detection text is drawn top-left). Detect/Align set each feature's own exposure, unless
        # the operator pressed Set (manual: kept for detection until Auto).
        dark, fg = "#202020", "#e8e8e8"
        camf = tk.Frame(left, bg=dark, padx=8, pady=5, highlightthickness=1, highlightbackground="#555555")
        camf.place(relx=0.0, rely=1.0, x=8, y=-8, anchor="sw")
        self.cam_lbl = tk.Label(camf, text="camera", bg=dark, fg=fg, font=("Consolas", 10, "bold"))
        self.cam_lbl.grid(row=0, column=0, columnspan=8, sticky="w")
        tk.Label(camf, text="exposure ms", bg=dark, fg=fg).grid(row=1, column=0, sticky="w")
        self.exp_entry = tk.Entry(camf, width=8)
        self.exp_entry.grid(row=1, column=1, padx=(4, 8))
        tk.Label(camf, text="gain", bg=dark, fg=fg).grid(row=1, column=2)
        self.gain_entry = tk.Entry(camf, width=5)
        self.gain_entry.grid(row=1, column=3, padx=(4, 8))
        ttk.Button(camf, text="Set", width=5, command=self.set_camera).grid(row=1, column=4, padx=(0, 4))
        ttk.Button(camf, text="Auto", width=5, command=self.camera_auto).grid(row=1, column=5, padx=(0, 4))
        ttk.Button(camf, text="Save image", width=11, command=self.save_image).grid(row=1, column=6)
        ttk.Button(camf, text="Exposure series", width=15, command=self.exposure_series).grid(row=1, column=7,
                                                                                             padx=(4, 0))
        logf = ttk.Frame(leftc, padding=(6, 4, 0, 6))
        logf.grid(row=2, column=0, sticky="ew")
        logf.columnconfigure(0, weight=1)
        self.msg = tk.Text(logf, height=8, font=("Consolas", 10), wrap="none")
        self.msg.grid(row=0, column=0, sticky="ew")
        sb = ttk.Scrollbar(logf, orient="vertical", command=self.msg.yview)
        sb.grid(row=0, column=1, sticky="ns")
        self.msg.configure(yscrollcommand=sb.set)

        # ---- right
        right = ttk.Frame(self.split, padding=(10, 6))
        self.split.add(right, weight=1)
        self.split.bind("<ButtonRelease-1>", lambda e: self._layout_save(), add="+")
        r.after(400, self._layout_restore)
        right.columnconfigure(0, weight=1)
        right.rowconfigure(4, weight=1)
        self.right = right
        top = ttk.Frame(right)
        top.grid(row=0, column=0, sticky="ew")
        top.columnconfigure(0, weight=1)
        self.mode = tk.Label(top, font=("Segoe UI", 13, "bold"), width=15, pady=4)
        self.mode.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        tk.Button(top, text="ABORT  (Esc)", bg="#d00", fg="white", font=("Segoe UI", 13, "bold"),
                  padx=12, pady=2, command=self.abort).grid(row=0, column=1, sticky="nsew")
        opf = tk.Frame(top)
        opf.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(2, 0))
        self.op_take_btn = tk.Button(opf, text="Pause", width=12, font=("Segoe UI", 9, "bold"),
                                     command=self.take_control)
        self.op_take_btn.pack(side="left")
        self.op_back_btn = tk.Button(opf, text="Resume", width=10, state="disabled", command=self.hand_back)
        self.op_back_btn.pack(side="left", padx=(4, 0))
        self.op_stop_btn = tk.Button(opf, text="Stop run", width=9, state="disabled", command=self.op_stop_run)
        self.op_stop_btn.pack(side="left", padx=(4, 0))
        self.op_lbl = tk.Label(opf, text="", anchor="w", justify="left", font=("Segoe UI", 9, "bold"), fg=TX_WARN,
                               wraplength=420)
        self.op_lbl.pack(side="left", padx=(8, 0), fill="x", expand=True)
        self.remote_var = tk.BooleanVar(value=False)
        self.remote_chk = tk.Checkbutton(top, text="Remote jobs (agents on this PC)",
                                         variable=self.remote_var, command=self.toggle_remote, anchor="w")
        self.remote_chk.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(2, 0))
        self.safe_var = tk.BooleanVar(value=self.safe_mode)
        self.safe_chk = tk.Checkbutton(top, text="Safe mode: each motion waits for Move",
                                       variable=self.safe_var, command=self.toggle_safe, anchor="w")
        self.safe_chk.grid(row=2, column=0, columnspan=2, sticky="ew")
        if not self.safe_mode:
            self.toggle_safe()                     # the OFF colour and the message at start

        # ---- Move (always visible): machine, jog, go to, rotation U
        mv = ttk.LabelFrame(right, text="Move", padding=(8, 4))
        mv.grid(row=1, column=0, sticky="ew", pady=(6, 4))
        mrow = ttk.Frame(mv); mrow.pack(fill="x")
        self.live_btn = ttk.Button(mrow, text="Go live", width=12, command=self.go_live,
                                   state="normal" if self.allow_live and self.g.dry_run else "disabled")
        # operator 2026-12-06: only Go live, Arm and Home. Arm also clears axis faults and enables the
        # motors (were Ack faults and Enable); ABORT disarms (was Disarm too); the joystick is a tick box
        # next to the jog buttons
        buttons = [self.live_btn]
        for txt, cmd in (("Arm", self.arm), ("Home", self.home)):
            buttons.append(ttk.Button(mrow, text=txt, width=12, command=cmd))
        for i, w in enumerate(buttons):
            w.grid(row=0, column=i, padx=2, pady=2, sticky="ew")
        for i in range(len(buttons)):              # the buttons fill the frame: level with the jog grid
            mrow.columnconfigure(i, weight=1, uniform="mv")
        ttk.Separator(mv).pack(fill="x", pady=4)
        jrow = ttk.Frame(mv); jrow.pack(fill="x")
        # jog grid, laid out as the operator sees the table: back at the top, toward you at the bottom;
        # Z and U (rotary) in columns of their own, each with its step between its two buttons
        # (operator 2026-12-04: U in the same panel, the go-to in one row: room for the tabs below).
        # Widths < 0: at least that many characters, wider when the text needs it (never cut off).
        grid = ttk.Frame(jrow); grid.pack(side="left")
        for (ax, sgn, rr, cc) in (("y", -1, 0, 1), ("x", -1, 1, 0), ("x", 1, 1, 2), ("y", 1, 2, 1),
                                  ("z", -1, 0, 4), ("z", 1, 2, 4)):
            ttk.Button(grid, text=jog_label(ax, sgn), width=-9,
                       command=lambda a=ax, s=sgn: self.jog(a, s)).grid(row=rr, column=cc, padx=2, pady=2, sticky="ew")
        ttk.Label(grid, text=" ").grid(row=1, column=3)
        srow = ttk.Frame(grid); srow.grid(row=1, column=4)
        self.step = ttk.Combobox(srow, values=STEPS_MM, width=5, state="readonly")
        self.step.set("0.1")
        self.step.pack(side="left")
        ttk.Label(srow, text="mm").pack(side="left", padx=(2, 0))
        # U (rotary) on its own: moved alone (the guard refuses U mixed with X/Y/Z), at its
        # default speed (machine.json axes.u.default_speed), and with no keyboard shortcut
        ttk.Label(grid, text=" ").grid(row=1, column=5)
        ttk.Button(grid, text="U " + chr(0x2212), width=-6, command=lambda: self.jog_u(-1)).grid(
            row=0, column=6, padx=2, pady=2, sticky="ew")
        urow = ttk.Frame(grid); urow.grid(row=1, column=6)
        self.step_u = ttk.Combobox(urow, values=STEPS_DEG, width=4, state="readonly")
        self.step_u.set("1")
        self.step_u.pack(side="left")
        ttk.Label(urow, text="deg").pack(side="left", padx=(2, 0))
        ttk.Button(grid, text="U +", width=-6, command=lambda: self.jog_u(1)).grid(
            row=2, column=6, padx=2, pady=2, sticky="ew")
        # the hardware joystick (operator 2026-12-06): ticked = ON, else OFF; pygantry's own moves are
        # refused while it is ON; ABORT turns it off (the box follows, _update_status)
        self.joy_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(jrow, text="Joystick", variable=self.joy_var, command=self.joystick_toggle).pack(
            side="left", padx=(14, 0), anchor="n")
        ttk.Separator(mv).pack(fill="x", pady=4)
        gf = ttk.Frame(mv); gf.pack(fill="x")
        self.goto = {}
        for i, k in enumerate(("x", "y", "z")):
            ttk.Label(gf, text=k.upper()).grid(row=0, column=2 * i, padx=(0 if i == 0 else 6, 2))
            e = ttk.Entry(gf, width=9)
            e.grid(row=0, column=2 * i + 1)
            self.goto[k] = e
        ttk.Button(gf, text="Go", width=-4, command=self.go_to).grid(row=0, column=6, padx=(4, 0))
        ttk.Label(gf, text="U").grid(row=0, column=7, padx=(12, 2))
        self.goto_u = ttk.Entry(gf, width=7)
        self.goto_u.grid(row=0, column=8)
        ttk.Button(gf, text="Go U", width=-5, command=self.go_to_u).grid(row=0, column=9, padx=(4, 0))

        # ---- Fiducials (always visible): manual tools
        fv = ttk.LabelFrame(right, text="Fiducials", padding=(8, 4))
        fv.grid(row=2, column=0, sticky="ew", pady=(0, 4))
        frow = ttk.Frame(fv); frow.pack(fill="x")
        self.feature = ttk.Combobox(frow, values=fiducials.features(), width=20, state="readonly")
        self.feature.set("Assembly Tray Circle")
        self.feature.pack(side="left", padx=(0, 6))
        self.feature.bind("<<ComboboxSelected>>", lambda e: self.camera_defaults())
        for txt, cmd in (("Detect", self.detect), ("Center", self.center),
                         ("Focus", self.focus), ("Calibrate", self.calibrate)):
            ttk.Button(frow, text=txt, width=9, command=cmd).pack(side="left", padx=1)
        frow = ttk.Frame(fv); frow.pack(fill="x", pady=(4, 0))
        ttk.Label(frow, text="label").pack(side="left")
        self.label = ttk.Entry(frow, width=16)
        self.label.pack(side="left", padx=4)
        ttk.Button(frow, text="Record", width=9, command=self.record).pack(side="left", padx=1)


        # ---- one of two: Assembly tray or Component
        self.tabs = ttk.Notebook(right)
        self.tabs.grid(row=4, column=0, columnspan=2, sticky="nsew")
        info_font = ("Consolas", 10)

        def step_rows(parent, names, cmd, width=6):
            """One row per fiducial: name, Go to, Record, Clear, then last / next / recorded X Y Z. No
            Align button (operator 2026-12-05: by hand it is Focus, Detect, Center in the camera corner;
            Measure all and the align job still align, looking around when the mark is not in view)."""
            tbl = ttk.Frame(parent)
            tbl.pack(fill="x", pady=(4, 4))
            rows = []
            for i, n in enumerate(names):
                # the fiducial's box: the positions' colours (operator 2026-12-04: one style for
                # fiducials, IDs and positions; _fid_state)
                nl = self._chip(tbl, n)
                nl.configure(width=width + 2, font=("Segoe UI", 9, "bold"))
                self._paint_chip(nl, "off", n)
                nl.grid(row=i, column=0, sticky="w", pady=1, padx=(0, 3))
                for j, (txt, stp) in enumerate((("Go to", "go_to"), ("Record", "record"), ("Clear", "clear"))):
                    ttk.Button(tbl, text=txt, width=7,
                               command=lambda k=i, s=stp: cmd(s, k)).grid(row=i, column=1 + j, padx=1, pady=1)
                rec = ttk.Label(tbl, text="", font=info_font)
                rec.grid(row=i, column=4, sticky="w", padx=(8, 0))
                rows.append((nl, rec))
            return rows

        # Assembly tray (TF, BF -> centers)
        tf_ = self._scroll_tab("Assembly tray")      # every page scrolls (operator 2026-12-12: pages taller than the window)
        # a page per table slot (operator 2026-11-25: as the DB record's per position): the slot's
        # assembly tray from the Run panel; grey when the run uses none of the slot's positions
        # the buttons for every slot on the slots' row, the one tray's next to the tray (operator
        # 2026-12-04: below the fiducial rows they read like measuring a fiducial)
        row = ttk.Frame(tf_); row.pack(fill="x", pady=(0, 4))
        ttk.Label(row, text="table slot", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 4))
        self.tray_page = tk.StringVar(value="")
        self.tray_page_btns = {sl: self._chip(row, "slot %d" % sl, self.tray_page, str(sl),
                                              lambda k=sl: self._tray_pick(k)) for sl in (1, 2)}
        for b in self.tray_page_btns.values():
            b.configure(width=16)                          # "slot 2: tray 12" and a check mark
            b.pack(side="left", padx=(0, 3))
        ttk.Button(row, text="Measure all trays (Run panel)", width=-27,
                   command=self.measure_all_trays).pack(side="right")
        row = ttk.Frame(tf_); row.pack(fill="x")
        ttk.Label(row, text="tray").pack(side="left")
        try:
            trays = tray.tray_ids()
        except Exception:
            trays = []
        self.tray = ttk.Combobox(row, values=trays, width=6, state="readonly")
        if "3" in trays:
            self.tray.set("3")
        elif trays:
            self.tray.set(trays[0])
        self.tray.pack(side="left", padx=6)
        ttk.Button(row, text="Measure all (auto)", width=-18, command=self.measure_tray).pack(side="right")
        self.tray_info = ttk.Label(row, font=info_font)
        self.tray_info.pack(side="left", padx=(8, 0))
        tnames = tray.TraySession.NAMES
        rows = step_rows(tf_, tnames, lambda stp, k: self.tray_step(stp, tnames[k]), width=4)
        self.tray_rec = {n: rec for n, (_, rec) in zip(tnames, rows)}
        self.tray_chips = {n: nl for n, (nl, _) in zip(tnames, rows)}
        row = ttk.Frame(tf_); row.pack(fill="x", pady=(2, 0))
        self.tray_finish = ttk.Button(row, text="Finish & save", width=16,
                                      command=lambda: self.tray_step("compute", None))
        self.tray_finish.pack(side="left")              # enabled once every fiducial is recorded
        self.tray.bind("<<ComboboxSelected>>", lambda e: self.show_tray())
        self.session = None
        self.tray_sessions = {}        # tray id -> TraySession: two trays are used side by side

        # Component (LD Full sensor or hexaboard, 4 fiducials -> center, CH1, ID)
        cf = self._scroll_tab("Component")
        # a page per assembly position (operator 2026-11-25: as the DB record's): the run's part
        # (its type), on the slot's component tray, at the position; grey when not in the run.
        # The type / tray / position below stay free for a part outside the run.
        # Measure all positions (every ticked position) on the positions' row, Measure all (this
        # part: every step) next to the part (operator 2026-12-04: below the fiducial rows they read
        # like measuring a fiducial)
        row = ttk.Frame(cf); row.pack(fill="x", pady=(0, 4))
        ttk.Label(row, text="part of", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 4))
        self.comp_page = tk.StringVar(value="")
        self.comp_page_btns = {k: self._chip(row, "slot %d pos %d" % k, self.comp_page, "%d:%d" % k,
                                             lambda key=k: self._comp_pick(key)) for k in self.TARGETS}
        for b in self.comp_page_btns.values():
            b.pack(side="left", padx=(0, 3))
        ttk.Button(row, text="Measure all positions (Run panel)", width=-31,
                   command=self.measure_all_parts).pack(side="right")
        row = ttk.Frame(cf); row.pack(fill="x")
        ttk.Label(row, text="component type").grid(row=0, column=0, sticky="w")
        self.comp_kind = ttk.Combobox(row, values=list(components.TYPES), width=18, state="readonly")
        self.comp_kind.set("LD Full sensor")
        self.comp_kind.grid(row=0, column=1, padx=(4, 12))
        ttk.Label(row, text="tray").grid(row=0, column=2)
        self.comp_tray = ttk.Combobox(row, width=4, state="readonly")
        self.comp_tray.grid(row=0, column=3, padx=(4, 12))
        ttk.Label(row, text="position").grid(row=0, column=4)    # the part's position on its tray
        self.comp_slot = ttk.Combobox(row, values=["1", "2"], width=3, state="readonly")
        self.comp_slot.set("1")
        self.comp_slot.grid(row=0, column=5, padx=(4, 0))
        row.columnconfigure(6, weight=1)
        ttk.Button(row, text="Measure all (auto)", width=-18, command=self.measure_comp).grid(row=0, column=7,
                                                                                         sticky="e")
        self.comp_info = ttk.Label(cf, font=info_font)
        self.comp_info.pack(anchor="w", pady=(2, 0))
        self.comp_rows = step_rows(cf, [""] * 4, self.comp_step)
        # the part's ID (silicon: its boxes; hexaboard: its label), as on the DB record tab: a row
        # under the fiducials, in their style
        tbl = self.comp_rows[0][0].master
        self.comp_id_chip = self._chip(tbl, "ID")
        self.comp_id_chip.configure(width=8, font=("Segoe UI", 9, "bold"))
        self._paint_chip(self.comp_id_chip, "off", "ID")
        self.comp_id_chip.grid(row=4, column=0, sticky="w", pady=1, padx=(0, 3))
        ttk.Button(tbl, text="Go to", width=7, command=lambda: self.comp_point("ID")).grid(row=4, column=1, padx=1,
                                                                                         pady=1)
        self.comp_id_lbl = ttk.Label(tbl, font=info_font)     # in the fiducials' text column: the
        self.comp_id_lbl.grid(row=4, column=4, sticky="w", padx=(8, 0))     # buttons' columns stay narrow
        row = ttk.Frame(cf); row.pack(fill="x", pady=(2, 0))
        self.comp_finish = ttk.Button(row, text="Finish & save", width=16,
                                      command=lambda: self.comp_step("compute", None))
        self.comp_finish.pack(side="left")              # enabled once every fiducial is recorded
        row = ttk.Frame(cf); row.pack(fill="x", pady=(6, 0))
        ttk.Label(row, text="check:").pack(side="left", padx=(0, 4))
        for which, txt in (("center", "Go to center"), ("CH1", "Go to CH1")):     # the ID: its own row
            ttk.Button(row, text=txt, width=13, command=lambda w=which: self.comp_point(w)).pack(side="left", padx=1)
        row = ttk.Frame(cf); row.pack(fill="x", pady=(2, 0))
        ttk.Label(row, text="silicon:").pack(side="left", padx=(0, 4))
        ttk.Button(row, text="Center check", width=13, command=self.comp_center_check).pack(side="left", padx=1)
        ttk.Button(row, text="CH1 check", width=10, command=self.comp_ch1_check).pack(side="left", padx=1)
        ttk.Button(row, text="CH1 reference", width=13, command=self.comp_ch1_reference).pack(side="left", padx=1)
        ttk.Button(row, text="Read ID", width=10, command=self.comp_read_id).pack(side="left", padx=1)
        ttk.Label(row, text="scan along").pack(side="left", padx=(6, 2))
        self.comp_id_axis = ttk.Combobox(row, values=["x", "y"], width=3, state="readonly")
        self.comp_id_axis.set(components.ID_SCAN["axis"])
        self.comp_id_axis.pack(side="left")
        self.comp_check_lbl = ttk.Label(cf, font=("Segoe UI", 10, "bold"))     # center check: complete?
        self.comp_check_lbl.pack(anchor="w", pady=(2, 0))
        for w in (self.comp_kind, self.comp_tray, self.comp_slot):
            w.bind("<<ComboboxSelected>>", lambda e: self.show_comp())
        self.comp_session = None
        self.comp_sessions = {}        # (kind, tray, slot) -> ComponentSession

        self._build_run_panel(right, trays)

        # Dispense page (Module LD Full): a measured assembly tray + position -> glue lines
        dp = self._scroll_tab("Dispense")       # operator 2026-12-12: the by-hand dispenser was cut off
        row = ttk.Frame(dp); row.pack(fill="x")
        ttk.Label(row, text="the type and the positions: the Run panel above", font=("Segoe UI", 9, "bold")).pack(
            side="left", padx=(0, 10))
        self.disp_measure = tk.BooleanVar(value=True)       # operator 2026-11-24: measure, then glue
        ttk.Checkbutton(row, text="measure the trays first", variable=self.disp_measure).pack(side="left")
        row = ttk.Frame(dp); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="extra clearance mm").pack(side="left")
        self.disp_clear = ttk.Entry(row, width=6)
        self.disp_clear.insert(0, "0")
        self.disp_clear.pack(side="left", padx=(4, 4))
        ttk.Label(row, text="(0 = LabVIEW)", style="Help.TLabel").pack(side="left")
        ttk.Label(dp, text="thickness: LabVIEW's 'Proposed thickness for assembly dispense' (from the parts "
                           "database). silicon: module only, the glue goes on the silicon (120 / 200 / 300 um, "
                           "default 300; its 80 um tape is added).\nA run: measure the chosen positions' trays (when ticked), Secure "
                           "syringe, the glue on every ticked position, Remove syringe.",
                  style="Help.TLabel", justify="left").pack(anchor="w")
        self.disp_info = ttk.Label(dp, font=info_font, justify="left")
        self.disp_info.pack(anchor="w", pady=(4, 0))
        # the glue timer: syringe secured -> the last dispense line done (operator 2026-12-03)
        self.disp_clock = ttk.Label(dp, font=("Segoe UI", 10, "bold"), justify="left")
        self.disp_clock.pack(anchor="w")
        self.disp_glue_lbls = self._glue_row(dp)
        row = ttk.Frame(dp); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Show plan", width=11, command=self.dispense_show).pack(side="left", padx=1)
        ttk.Button(row, text="Stop after line", width=15,
                   command=self.dispense_stop).pack(side="left", padx=1)
        row = ttk.Frame(dp); row.pack(fill="x", pady=(6, 0))
        tk.Button(row, text="Dispense GLUE", width=18, bg="#7fc97f", font=("Segoe UI", 10, "bold"),
                  command=self.dispense_run).pack(side="left", padx=1)
        # (no "No dry run" hint under it: operator 2026-12-05, obvious and a distraction)
        self.disp_stop_flag = False

        # the dispenser by hand, on the Dispense page (operator 2026-12-03: one page, not a Dispenser
        # page too): talk to the Ultimus directly (check, pressure, glue on/off, a timed shot)
        dsp = ttk.LabelFrame(dp, text="Dispenser by hand (testing)", padding=(8, 4))
        dsp.pack(fill="x", pady=(10, 0))
        self.dsp_state = ttk.Label(dsp, font=("Consolas", 10, "bold"))
        self.dsp_state.pack(anchor="w")
        row = ttk.Frame(dsp); row.pack(fill="x", pady=(6, 0))
        ttk.Button(row, text="Check (read only)", width=17, command=self.dispenser_check).pack(side="left", padx=1)
        ttk.Label(row, text="pressure").pack(side="left", padx=(12, 0))
        self.dsp_pressure = ttk.Entry(row, width=6)
        self.dsp_pressure.insert(0, "%g" % dispense.SETTINGS["Module LD Full"]["line_pressure"])
        self.dsp_pressure.pack(side="left", padx=4)
        ttk.Button(row, text="Set pressure", width=12, command=self.dsp_set_pressure).pack(side="left", padx=1)
        row = ttk.Frame(dsp); row.pack(fill="x", pady=(6, 0))
        tk.Button(row, text="Glue ON", width=10, bg="#7fc97f", command=lambda: self.dsp_glue(True)).pack(side="left", padx=1)
        tk.Button(row, text="Glue OFF", width=10, bg=WARN_BG, font=("Segoe UI", 9, "bold"),
                  command=lambda: self.dsp_glue(False)).pack(side="left", padx=1)
        ttk.Label(row, text="shot ms").pack(side="left", padx=(12, 0))
        self.dsp_shot = ttk.Entry(row, width=6)
        self.dsp_shot.insert(0, "500")
        self.dsp_shot.pack(side="left", padx=4)
        ttk.Button(row, text="Shot", width=6, command=self.dsp_shot_run).pack(side="left", padx=1)
        ttk.Button(row, text="Toggle (DI)", width=11, command=self.dsp_toggle).pack(side="left", padx=(12, 1))
        ttk.Label(dsp, justify="left", style="Help.TLabel", text=(
            "Glue ON/OFF and Shot need Arm. Hold the tip over a wipe or cup.\n"
            "The Ultimus must be in STEADY mode: pygantry (like LabVIEW) starts and stops the glue with the same\n"
            "toggle command (DI). If the unit runs on its own, Toggle sends one DI regardless of what pygantry thinks.\n"
            "ABORT (Esc) also stops glue that pygantry started.")).pack(anchor="w", pady=(6, 0))

        # Pick & place page (module): PUT from its fixture -> measured component -> assembly tray.
        # At the top, every ticked position in one run, as the Dispense and Assembly tabs (operator
        # 2026-12-04: measure the trays and parts, then PUT, part, place on each; no glue)
        ppt = self._scroll_tab("Pick & place")
        row = ttk.Frame(ppt); row.pack(fill="x")
        ttk.Label(row, text="the type and the positions: the Run panel above", font=("Segoe UI", 9, "bold")).pack(
            side="left", padx=(0, 10))
        self.pp_measure = tk.BooleanVar(value=True)
        ttk.Checkbutton(row, text="measure the trays and parts first", variable=self.pp_measure).pack(side="left")
        # operator 2026-12-12: optional, the QR labels of the component trays and PUTs read first
        # (webcam at Z 0) and compared with the Run panel and the DB record's baseplate; one tick,
        # shown on the Pick & place and Assembly tabs
        self.run_labels = tk.BooleanVar(value=False)
        ttk.Checkbutton(row, text="check the tray and PUT labels first", variable=self.run_labels).pack(
            side="left", padx=(10, 0))
        row = ttk.Frame(ppt); row.pack(fill="x", pady=(6, 0))
        tk.Button(row, text="Pick & place all", width=18, bg="#9cc3ea", font=("Segoe UI", 10, "bold"),
                  command=self.pp_run_all).pack(side="left", padx=1)
        ttk.Button(row, text="Stop after step", width=15, command=self.asm_stop).pack(side="left", padx=(8, 1))
        ttk.Label(ppt, justify="left", style="Help.TLabel", text=(
            "Runs, for every ticked position: vacuum ON -> measure the assembly trays and the parts (when ticked; "
            "else this session's measurements)" + NL + "-> PUT, part, place on each position -> Z up and home. "
            "No syringe, no glue (the glue: Dispense tab, or Assemble on the Assembly tab).")).pack(anchor="w",
                                                                                                 pady=(4, 0))
        pp_ = ttk.LabelFrame(ppt, text="One position, step by step: the Run panel's \"now working on\"",
                             padding=(8, 4))
        pp_.pack(fill="x", pady=(10, 0))
        # the slot, position, assembly tray and thickness: the Run panel's "now working on"
        self.pp_where = ttk.Label(pp_, font=("Segoe UI", 9, "bold"))
        self.pp_where.pack(anchor="w")
        row = ttk.Frame(pp_); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="component (measured, at this position)").pack(side="left")
        self.pp_comp = ttk.Combobox(row, width=34, state="readonly")
        self.pp_comp.pack(side="left", padx=(4, 10))
        self.pp_pairing = ttk.Label(pp_, font=("Segoe UI", 9))      # the slot's lines and PUT row, warnings
        self.pp_pairing.pack(anchor="w", pady=(2, 0))
        # where the slow lowering (2 mm/s) starts, per step; blank = 10 mm above the expected
        # contact (pickplace.SETTINGS contact_z_offset_mm, measured live, and approach_clearance_mm)
        row = ttk.Frame(pp_); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="start lowering at Z").pack(side="left")
        self.pp_startz = {}
        for key, text in (("put", "PUT"), ("comp", "part"), ("place", "place")):
            ttk.Label(row, text=text).pack(side="left", padx=(10, 2))
            e = ttk.Entry(row, width=7)
            e.pack(side="left")
            self.pp_startz[key] = e
        ttk.Label(row, text="(blank = 10 mm above the expected contact)",
                  style="Help.TLabel").pack(side="left", padx=(8, 0))
        # live status (read with the vacuum lights every 0.5 s): the compression sensor and the
        # two tool vacuum sensors pick and place waits on
        row = ttk.Frame(pp_); row.pack(fill="x", pady=(6, 0))
        ttk.Label(row, text="status:", font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 6))
        self.pp_lights = {}
        for key, text in (("compression", "compression"), ("put", "PUT held (Tool Primary)"),
                          ("part", "part held (Tool Secondary)")):
            lt = Light(row)
            lt.pack(side="left", padx=(6, 2))
            lb = ttk.Label(row, text=text, font=("Segoe UI", 9), width=20 if key == "compression" else 0)
            lb.pack(side="left")              # compression free / PRESSED: the lights beside stay put
            self.pp_lights[key] = (lt, lb, text)
        self.pp_info = ttk.Label(pp_, font=info_font, justify="left")   # packed under the buttons (2026-12-12)
        # each position's pick and place, as the glue's row (operator 2026-12-06): done, busy, to do, stopped
        self.pp_pos_lbls = self._glue_row(pp_, label="pick & place:")
        row = ttk.Frame(pp_); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Show plan", width=11, command=self.pp_show).pack(side="left", padx=1)
        ttk.Button(row, text="1 Pick up PUT", width=13, command=lambda: self.pp_step("put")).pack(side="left", padx=1)
        ttk.Button(row, text="2 Pick up part", width=14, command=lambda: self.pp_step("comp")).pack(side="left", padx=1)
        ttk.Button(row, text="3 Place", width=8, command=lambda: self.pp_step("place")).pack(side="left", padx=1)
        ttk.Button(row, text="Run 1-2-3", width=10, command=lambda: self.pp_step("all")).pack(side="left", padx=(8, 1))
        ttk.Button(row, text="Vacuum ON (trays + part)", width=-22,   # never cut off
                   command=lambda: self.comp_vacuum_on("pp")).pack(side="left", padx=(8, 1))
        ttk.Label(pp_, text="Measure the component (Component tab) and the assembly tray first. The tool lowers at "
                            "2 mm/s until the compression sensor trips.", style="Help.TLabel").pack(anchor="w", pady=(4, 0))
        self.pp_info.pack(anchor="w", pady=(4, 0))     # the plan and warnings under the buttons (operator 2026-12-12)
        self.tabs.bind("<<NotebookTabChanged>>", lambda e: (self._pp_refresh(), self.asm_show(quiet=True),
                                                            self._feature_for_tab()))
        self.pp_comp.bind("<<ComboboxSelected>>", lambda e: self._pp_apply_pairing())

        # Assembly page: glue on the base plate, then the component on top, with ONE tray
        # measurement (assembly.py; LabVIEW's Assembly Run.vi). The first page (TAB_ORDER).
        asm = self._scroll_tab("Assembly")      # its place: _order_tabs (TAB_ORDER)
        row = ttk.Frame(asm); row.pack(fill="x")
        ttk.Label(row, text="the type and the positions: the Run panel above", font=("Segoe UI", 9, "bold")).pack(
            side="left", padx=(0, 10))
        self.asm_measure = tk.BooleanVar(value=True)        # operator 2026-11-24: measure, then assemble
        ttk.Checkbutton(row, text="measure the trays and parts first", variable=self.asm_measure).pack(side="left")
        ttk.Checkbutton(row, text="check the tray and PUT labels first", variable=self.run_labels).pack(
            side="left", padx=(10, 0))
        row = ttk.Frame(asm); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="dispense clearance mm").pack(side="left")
        self.asm_clear = ttk.Entry(row, width=6)                   # 0 = LabVIEW's glue height
        self.asm_clear.insert(0, "0")
        self.asm_clear.pack(side="left", padx=(4, 4))
        ttk.Label(row, text="(0 = LabVIEW; > 0 raises the glue tip for a test; pick and place unchanged)",
                  style="Help.TLabel").pack(side="left")
        self.asm_info = ttk.Label(asm, font=info_font, justify="left")   # packed under the buttons (2026-12-12)
        # the glue's clock and positions: the Dispense tab only (operator 2026-12-04: no other step's
        # status is shown here either)
        row = ttk.Frame(asm); row.pack(fill="x", pady=(4, 0))
        ttk.Button(row, text="Show plan", width=11, command=self.asm_show).pack(side="left", padx=1)
        ttk.Button(row, text="Stop after step", width=15, command=self.asm_stop).pack(side="left", padx=1)
        ttk.Button(row, text="Vacuum ON (trays + part)", width=-22,   # never cut off
                   command=lambda: self.comp_vacuum_on("asm")).pack(side="left", padx=(8, 1))
        row = ttk.Frame(asm); row.pack(fill="x", pady=(6, 0))
        tk.Button(row, text="Assemble", width=18, bg="#7fc97f", font=("Segoe UI", 10, "bold"),
                  command=self.asm_run).pack(side="left", padx=1)
        ttk.Label(asm, justify="left", style="Help.TLabel", text=(
            "Runs, for every ticked position: vacuum ON -> measure the assembly trays and the parts (when "
            "ticked; else this session's measurements)" + NL
            + "-> Secure syringe -> the glue on each position -> Remove syringe -> PUT, part, place on each "
            "position, in the same order -> Z up and home." + NL
            + "A dummy run: the same, with an empty syringe. Start Z: the Pick & place tab's "
            "fields.")).pack(anchor="w", pady=(4, 0))
        self.asm_info.pack(anchor="w", pady=(4, 0))    # the plan under the buttons: Assemble always in view (operator 2026-12-12)
        self.asm_stop_flag = False
        self.comp_kind.bind("<<ComboboxSelected>>", lambda e: self._feature_for_tab(), add="+")

        # Vacuum page: one row per line, with the valve output and the line's vacuum sensor as
        # lights (read every 0.5 s), On/Off per valve; all off works without Arm
        vac = self._scroll_tab("Vacuum")
        vrow = ttk.Frame(vac); vrow.pack(fill="x")
        tk.Button(vrow, text="All valves OFF", bg=WARN_BG, font=("Segoe UI", 9, "bold"),
                  command=self.all_valves_off).pack(side="left")
        self.valve_lbl = ttk.Label(vrow, text="", font=("Consolas", 9))
        self.valve_lbl.pack(side="left", padx=(10, 0))
        self.valve_text = "valves: not read yet"
        cols = ttk.Frame(vac); cols.pack(fill="x", pady=(6, 0))
        try:
            vnames = [n for n, _ in self.g.cfg.valves.used()]
            snames = [n for n, _ in self.g.cfg.sensors.used()]
        except Exception:
            vnames, snames = [], []
        self.vac_rows = {}
        roles = {n: vacuum_role(n) for n in vnames}
        # two columns of groups, so all 14 lines fit without scrolling
        layout = {"tool": 0, "component": 0, "assembly": 1, "hold": 1, "other": 1}
        tbls, rows_used = [], [0, 0]
        for c in (0, 1):
            t = ttk.Frame(cols)
            t.grid(row=0, column=c, sticky="nw", padx=(0, 14) if c == 0 else 0)
            t.columnconfigure(0, weight=1)        # the names' column takes the room: lights stay together
            for cc, txt in ((1, "valve"), (2, "vac")):
                ttk.Label(t, text=txt, font=("Segoe UI", 8)).grid(row=0, column=cc, padx=3)
            tbls.append(t)
        for group, title in VACUUM_GROUPS:
            members = [n for n in vnames if roles[n][0] == group]
            if not members:
                continue
            c = layout[group]
            t = tbls[c]
            rows_used[c] += 1
            ttk.Label(t, text=title, font=("Segoe UI", 9, "bold"), wraplength=380, justify="left").grid(
                row=rows_used[c], column=0, columnspan=5, sticky="w", pady=(4 if rows_used[c] > 1 else 0, 0))
            for n in members:
                rows_used[c] += 1
                i = rows_used[c]
                sensor = vacuum_sensor_for(n, snames)
                ttk.Label(t, text=roles[n][1], font=("Segoe UI", 9)).grid(row=i, column=0, sticky="w", padx=(6, 4))
                vl = Light(t)
                vl.grid(row=i, column=1, padx=3)
                sl = Light(t) if sensor else tk.Label(t, text="?", font=("Segoe UI", 9))
                sl.grid(row=i, column=2, padx=3)
                ttk.Button(t, text="On", width=3, style="Small.TButton",
                           command=lambda n=n: self.set_valve(True, n)).grid(row=i, column=3, padx=1, pady=0)
                ttk.Button(t, text="Off", width=3, style="Small.TButton",
                           command=lambda n=n: self.set_valve(False, n)).grid(row=i, column=4, padx=1, pady=0)
                self.vac_rows[n] = (vl, sl, sensor)
        ttk.Label(vac, justify="left", style="Help.TLabel", text=(
            "valve: output on   vac: the line's sensor sees vacuum   ?: no sensor matched" + NL +
            "Valves.txt names: component line N = Region 2 pos N Si/PCB vac, assembly line N = Region 1 pos N "
            "o ring vac," + NL +
            "hold-down N = Region Valves [N], Primary/Secondary = Tool Primary/Secondary Valve")).pack(
            anchor="w", pady=(4, 0))
        self.io_state = None                       # (valves, sensors) from the poller
        self._build_db_tab(info_font)
        self._order_tabs()
        self._build_webcam_panel(self.right, info_font)
        self._run_load()
        self._run_summary()
        self._pp_refresh()

        r.bind("<Escape>", lambda e: self.abort())
        # keys follow the physical direction: Up = away from you (Y-), PageUp = Z up (Z-)
        for key, ax, sgn in (("<Left>", "x", -1), ("<Right>", "x", 1), ("<Up>", "y", -1), ("<Down>", "y", 1),
                             ("<Prior>", "z", -1), ("<Next>", "z", 1)):
            r.bind(key, lambda e, a=ax, s=sgn: self.jog(a, s))
        r.protocol("WM_DELETE_WINDOW", self.quit)

    # ------------------------------------------------------------------ helpers
    def say(self, text):
        """Thread-safe: queue a line for the message box (tkinter is only touched in _tick)."""
        line = time.strftime("%H:%M:%S ") + text
        with self.msg_lock:
            self.msg_hist.append((next(self.msg_seq), line))
        self.messages.put(line + "\n")
        st = getattr(self, "step_state", None)
        if st is not None and st["job"]:           # a job runs: its current step, in the log too
            st["text"], st["t"] = text, time.time()
            try:
                self.g.log.info("step [%s]: %s", st["job"], text)
            except Exception:
                pass

    def _msg_mark(self):
        with self.msg_lock:
            return self.msg_hist[-1][0] if self.msg_hist else 0

    def _msgs_since(self, mark):
        with self.msg_lock:
            return [l for n, l in self.msg_hist if n > mark]

    # ------------------------------------------------------------------ safe mode
    def toggle_safe(self):
        on = bool(self.safe_var.get())
        self.safe_mode = on
        self.safe_chk.configure(
            text="Safe mode: each motion waits for Move" if on
            else "Safe mode OFF: motions go WITHOUT asking",
            bg=self.root.cget("bg") if on else WARN_BG)
        self.g.log.warning("safe mode %s", "ON" if on else "OFF (motions are not confirmed)")
        self.say("safe mode ON: each motion is shown and waits for Move" if on
                 else "safe mode OFF: motions go without asking; keep ABORT / E-stop in reach")

    def _confirm_motion(self, title, text):
        """Gantry.confirm_fn: in safe mode ask (Move / Cancel); otherwise go, and say where."""
        if self.safe_mode:
            return self._ask_from_worker(title, text)
        self.say("%s (safe mode OFF, not asked):" % title)
        for line in text.splitlines():
            self.say("    " + line)
        return True

    # ------------------------------------------------------------------ remote jobs (pygantry.jobs)
    def toggle_remote(self):
        on = bool(self.remote_var.get())
        self.jobboard.enabled = on
        self.remote_chk.configure(bg=WARN_BG if on else self.root.cget("bg"))
        self.g.log.warning("remote jobs %s", "ON" if on else "OFF")
        self.say("remote jobs %s%s" % ("ON" if on else "OFF",
                                       " (port %d)" % self.job_server.server_address[1] if on and self.job_server else ""))

    def _process_jobs(self):
        """UI thread: start the jobs other programs submitted, through the GUI's own handlers."""
        while True:
            try:
                job = self.jobboard.pending.get_nowait()
            except queue.Empty:
                return
            mark = self._msg_mark()
            try:
                self._start_job(job)
            except Exception as e:
                job.fail("%s: %s" % (type(e).__name__, e))
            if self._job_ctx is job:          # the handler stopped before submitting: say why
                self._job_ctx = None
                msgs = self._msgs_since(mark)
                job.messages = msgs
                job.fail(msgs[-1][9:] if msgs else "not started")
            if job.state != "queued":
                self.g.log.info("remote job %d %s: %s %s", job.id, job.kind, job.state, job.error or "")

    def _start_job(self, job):
        if not self.jobboard.enabled:
            return job.fail("remote jobs were turned off", "refused")
        P = job.params
        # while the GUI works, only what is meant for then: answering its question, reading it,
        # and the stop buttons (Stop after line / step, Disarm)
        busy_ok = job.kind in ("answer", "read_gui") or (
            job.kind == "press" and P.get("button") in ("dispense_stop", "asm_stop", "disarm"))
        helping = job.kind in HELP_JOBS and self._help_open()   # the run asks; the person isn't on it
        if self.op_control.is_set() and job.kind not in ("read_gui",) and not helping:
            return job.fail("the operator has control (%s): wait until they Resume" % (
                self.op_reason or "taken"), "refused")
        if self.busy and not busy_ok and not helping:
            return job.fail("busy: the GUI is running something (wait or ABORT)", "refused")
        self.say("remote job %d: %s %s" % (job.id, job.kind, json.dumps(P)))
        if job.kind == "measure_tray":
            self._set_combo(self.tray, P.get("tray"), "tray")
            self.show_tray(quiet=True)
            self._tray_webcam_off = not self._flag(P, "webcam", True)     # webcam false: microscope only
            self._job_ctx = job
            self.measure_tray()
        elif job.kind == "measure_component":
            kind = P.get("kind")
            if kind not in components.TYPES:
                raise ValueError("kind must be one of %s" % ", ".join(components.TYPES))
            self.comp_kind.set(kind)
            self.show_comp(quiet=True)
            self._set_combo(self.comp_tray, P.get("tray"), "component tray")
            self._set_combo(self.comp_slot, P.get("position"), "position")
            self.show_comp(quiet=True)
            self._job_ctx = job
            self.measure_comp()
        elif job.kind in ("plan_assembly", "run_assembly"):
            self._set_assembly_fields(P)
            if job.kind == "plan_assembly":
                typ, targets, clear, measure = self._asm_settings()     # raises on a wrong input (job failed)
                if not measure:
                    self._asm_plans(typ, targets, clear)                 # and on a missing measurement
                text = self._asm_text()
                self.asm_info.configure(text=text)
                job.messages = text.splitlines()
                return job.done(text)
            self._job_ctx = job
            self.asm_run()
        elif job.kind in AGENT_JOBS:
            getattr(self, "_job_" + job.kind)(job, P)

    # ------------------------------------------------------------------ small jobs for an agent
    # The steps the operator takes to find a fiducial by eye (look, jog, Align, Record) and to
    # read a sensor ID, as remote jobs (operator 2026-11-16). Each runs in the GUI's worker like
    # its button; motion only through the usual checked, confirmed moves.
    def _agent_dir(self):
        import tempfile
        root = (os.path.join(tempfile.gettempdir(), "pygantry_agent") if self.g.is_simulated
                else os.path.join(config.PYGANTRY_DIR, "out", "images", "agent"))
        os.makedirs(root, exist_ok=True)
        return root

    def _job_dispense(self, job, P):
        """The Dispense tab's Dispense GLUE (glue=true required: there is no dry run since
        2026-12-03; a test without glue is the same run with an empty syringe)."""
        if str(P.get("glue", "false")).strip().lower() not in ("1", "true", "yes"):
            raise ValueError("dispense needs glue=true: there is no dry run (since 2026-12-03); "
                             "for a test without glue the operator leaves the syringe empty")
        self._set_combo(self.disp_type, P.get("type"), "assembly type")
        self._targets_set("disp", P)
        v = P.get("clearance", 0)
        float(v)
        self.disp_clear.delete(0, "end")
        self.disp_clear.insert(0, str(v))
        self.disp_measure.set(self._flag(P, "measure", True))
        self.push_defaults("disp")
        self._job_ctx = job
        self.dispense_run()

    # ------------------------------------------------------------------ every button, as a job
    def _gui_fields(self):
        """name -> widget or StringVar, for the fields a remote press may set and read_gui reads."""
        f = {n: getattr(self, n) for n in (
            "feature", "label", "step", "step_u", "goto_u", "exp_entry", "gain_entry",
            "tray", "comp_kind", "comp_tray", "comp_slot", "comp_id_axis",
            "disp_type", "disp_clear", "disp_measure", "dsp_pressure", "dsp_shot",
            "pp_slot", "pp_position", "pp_tray", "pp_comp", "pp_thick",
            "asm_type", "asm_clear", "asm_measure", "run_labels")
            if hasattr(self, n)}
        for key in ("disp", "asm"):                    # the positions: disp_s1_tray, asm_s1p2_use, ...
            tg = getattr(self, "tg_" + key, None)
            if tg is None:
                continue
            for slot in (1, 2):
                f["%s_s%d_tray" % (key, slot)] = tg["tray"][slot]
                if tg["ctray"]:
                    f["%s_s%d_comp_tray" % (key, slot)] = tg["ctray"][slot]
            for s, p in self.TARGETS:
                for name, w in (("use", tg["use"]), ("thickness", tg["thick"]), ("silicon", tg["si"])):
                    f["%s_s%dp%d_%s" % (key, s, p, name)] = w[(s, p)]
        f.update({"goto_" + k: e for k, e in self.goto.items()})
        f.update({"pp_start_" + k: e for k, e in getattr(self, "pp_startz", {}).items()})
        f.update({"db_" + k: v for k, v in getattr(self, "dbv", {}).items()})
        return f

    def _set_field(self, name, value):
        w = self._gui_fields().get(name)
        if w is None:
            raise ValueError("no field %r (read_gui lists them)" % name)
        v = "" if value is None else str(value)
        if isinstance(w, tk.BooleanVar):
            w.set(v.strip().lower() in ("1", "true", "yes", "on"))
            if name.endswith("_use"):
                self._targets_changed(name.split("_")[0])
        elif isinstance(w, tk.StringVar):
            w.set(v)
        elif isinstance(w, ttk.Combobox) and str(w.cget("state")) == "readonly":
            self._set_combo(w, v, name)
            w.event_generate("<<ComboboxSelected>>")          # what choosing it by hand does
        else:
            w.delete(0, "end")
            w.insert(0, v)

    def _gui_labels(self):
        """The info lines of the tabs (what the operator reads there)."""
        out = {}
        for n in ("tray_info", "comp_info", "comp_check_lbl", "disp_info", "pp_info",
                  "pp_pairing", "asm_info", "db_info", "db_lvpos_lbl", "valve_lbl", "mode"):
            w = getattr(self, n, None)
            if w is not None:
                try:
                    out[n] = w.cget("text")
                except tk.TclError:
                    pass
        out.update({"tray_rec_" + k: w.cget("text") for k, w in getattr(self, "tray_rec", {}).items()})
        try:
            names = components.TYPES[self.comp_kind.get()]["names"]
            out.update({"comp_rec_" + n: rec.cget("text") for (_, rec), n in zip(self.comp_rows, names)})
        except Exception:
            pass
        return out

    def _comp_index(self, P):
        names = components.TYPES[self.comp_kind.get()]["names"]
        if P.get("fiducial") not in names:
            raise ValueError("fiducial must be one of %s" % ", ".join(names))
        return names.index(P["fiducial"])

    def _buttons(self):
        """name -> (fn(P), its arguments): every button a remote press may use. Left out on purpose:
        Go live, Arm, Enable, Safe mode, Remote jobs (the operator's), DB Push (writes the shared
        database), Calibrate (changes the calibration), All valves OFF (the all_valves_off job)."""
        b = {
            "home": (lambda P: self.home(), ()),
            "jog": (lambda P: self.jog(P["axis"], int(P["sign"])), ("axis", "sign")),
            "go_to": (lambda P: self.go_to(), ()),
            "jog_u": (lambda P: self.jog_u(int(P["sign"])), ("sign",)),
            "go_to_u": (lambda P: self.go_to_u(), ()),
            "detect": (lambda P: self.detect(), ()),
            "center": (lambda P: self.center(), ()),
            "focus": (lambda P: self.focus(), ()),
            "record": (lambda P: self.record(), ()),
            "set_camera": (lambda P: self.set_camera(), ()),
            "camera_auto": (lambda P: self.camera_auto(), ()),
            "save_image": (lambda P: self.save_image(), ()),
            "exposure_series": (lambda P: self.exposure_series(), ()),
            "measure_tray": (lambda P: self.measure_tray(), ()),
            "tray_step": (lambda P: self.tray_step(P["step"], P["fiducial"]), ("step", "fiducial")),
            "tray_finish": (lambda P: self.tray_step("compute", None), ()),
            "measure_comp": (lambda P: self.measure_comp(), ()),
            "comp_step": (lambda P: self.comp_step(P["step"], self._comp_index(P)), ("step", "fiducial")),
            "comp_finish": (lambda P: self.comp_step("compute", None), ()),
            "comp_point": (lambda P: self.comp_point(P["which"]), ("which",)),
            "comp_center_check": (lambda P: self.comp_center_check(), ()),
            "comp_ch1_check": (lambda P: self.comp_ch1_check(), ()),
            "comp_read_id": (lambda P: self.comp_read_id(), ()),
            "dispense_show": (lambda P: self.dispense_show(), ()),
            "dispense_stop": (lambda P: self.dispense_stop(), ()),
            "dispenser_check": (lambda P: self.dispenser_check(), ()),
            "dispense_glue": (lambda P: self.dispense_run(), ()),
            "dsp_set_pressure": (lambda P: self.dsp_set_pressure(), ()),
            "dsp_glue_on": (lambda P: self.dsp_glue(True), ()),
            "dsp_glue_off": (lambda P: self.dsp_glue(False), ()),
            "dsp_shot": (lambda P: self.dsp_shot_run(), ()),
            "dsp_toggle": (lambda P: self.dsp_toggle(), ()),
            "pp_show": (lambda P: self.pp_show(), ()),
            "pp_step": (lambda P: self.pp_step(P["which"]), ("which",)),
            "pp_vacuum": (lambda P: self.comp_vacuum_on("pp"), ()),
            "pp_all": (lambda P: self.pp_run_all(), ()),
            "asm_show": (lambda P: self.asm_show(), ()),
            "asm_run": (lambda P: self.asm_run(), ()),
            "asm_stop": (lambda P: self.asm_stop(), ()),
            "asm_vacuum": (lambda P: self.comp_vacuum_on("asm"), ()),
            "set_valve": (lambda P: self.set_valve(str(P["on"]).lower() in ("1", "true", "on", "yes"), P["name"]),
                          ("name", "on")),
        }
        if hasattr(self, "dbv"):
            b.update({"db_next": (lambda P: self.db_next(), ()), "db_env": (lambda P: self.db_env(), ()),
                      "db_fill": (lambda P: self.db_fill(), ()), "db_check": (lambda P: self.db_check(), ()),
                      "db_save": (lambda P: self.db_save(), ())})
        return b

    def _job_press(self, job, P):
        """Set the fields given, then press the button, as the operator does. A button that starts
        work (a motion, a measurement) is followed like any job; one that answers at once (Show
        plan, Fill, Check...) is done at once, with the messages and the tabs' info lines."""
        name = P.get("button")
        reg = self._buttons()
        if name not in reg:
            raise ValueError("button %r is not available remotely (%s)" % (name, ", ".join(sorted(reg))))
        fn, args = reg[name]
        missing = [a for a in args if P.get(a) in (None, "")]
        if missing:
            raise ValueError("%s needs %s" % (name, ", ".join(missing)))
        for k, v in P.items():
            if k != "button" and k not in args:
                self._set_field(k, v)
        mark = self._msg_mark()
        self._job_ctx = job
        fn(P)
        if self._job_ctx is job:                     # nothing started in the worker: done now
            self._job_ctx = None
            self.root.update_idletasks()
            job.messages = self._msgs_since(mark)
            job.done(json.dumps({"messages": job.messages, "info": self._gui_labels()}))

    def _job_read_gui(self, job, P):
        fields = {}
        for k, w in self._gui_fields().items():
            try:
                fields[k] = w.get()
            except tk.TclError:
                pass
        job.done(json.dumps({"tab": self.tabs.tab(self.tabs.select(), "text"), "fields": fields,
                             "step": dict(self.step_state.get("status") or {}),
                             "info": self._gui_labels(), "buttons": sorted(self._buttons()),
                             "questions": [{k: v for k, v in q.items() if k not in ("win", "finish")}
                                           for q in self.questions.values()]}))

    def _job_answer(self, job, P):
        """Answer one of the worker's open questions, as its dialog's OK / Cancel (or the ID)."""
        try:
            qid = int(P.get("id"))
        except (TypeError, ValueError):
            raise ValueError("id: the question's number (GET /status questions)")
        q = self.questions.get(qid)
        if q is None:
            raise ValueError("no open question %s (open: %s)" % (qid, ", ".join(str(i) for i in self.questions)
                                                                  or "none"))
        a = P.get("answer")
        if q["kind"] == "sensor_id":
            ans = str(a or "").strip() or None
            if ans is not None and components.valid_id(ans):
                raise ValueError("sensor ID: %s" % components.valid_id(ans))
        else:
            ans = str(a).strip().lower() in ("1", "true", "yes", "ok", q["ok_text"].lower())
        win = q.get("win")
        self.say("remote answer to %r: %s" % (q["title"], ans))
        self.g.log.info("remote answer to question %d %r: %s", qid, q["title"], ans)
        if win is not None:
            try:
                win.grab_release()
                win.destroy()
            except tk.TclError:
                pass
        self._finish_question(qid, ans)       # the dialog's own done() is not called: finish as it would
        job.done(json.dumps({"id": qid, "title": q["title"], "answer": ans}))

    def _finish_question(self, qid, ans):
        q = self.questions.get(qid)
        if q is not None and q.get("finish"):
            q["finish"](ans)

    def _job_home(self, job, P):
        """The Home button (in safe mode its dialog is the operator's)."""
        self._job_ctx = job
        self.home()

    def _job_vacuum_hold(self, job, P):
        """The Assembly / Pick & place tabs' Vacuum ON (trays + part) for a table slot and position."""
        try:
            sl, ps = int(P.get("slot")), int(P.get("position"))
            n = pickplace.line(sl, ps)
        except (TypeError, ValueError, pickplace.PickPlaceError) as e:
            raise ValueError("slot and position must be 1 or 2 (%s)" % e)

        kind = self._run_part_kind()

        def run():
            pickplace.hold_trays(self.g, sl, say=self.say)
            pickplace.hold_component(self.g, n, say=self.say, kind=kind)
            return json.dumps(self._valve_state())
        self._job_ctx = job
        self.submit("vacuum ON (remote): trays of slot %d, component line %d" % (sl, n), run)

    def _job_valve(self, job, P):
        name = str(P.get("name", ""))
        names = [n for n, _ in self.g.cfg.valves.used()]
        if name not in names:
            raise ValueError("valve %r unknown (%s)" % (name, ", ".join(names)))
        on = str(P.get("on", "")).strip().lower()
        if on not in ("1", "true", "yes", "on", "0", "false", "no", "off"):
            raise ValueError("on must be true or false")
        on = on in ("1", "true", "yes", "on")

        def run():
            self.g.valve(name, on)
            self._read_valves()
            return json.dumps(self._valve_state())
        self._job_ctx = job
        self.submit("valve %s %s (remote)" % (name, "ON" if on else "off"), run)

    def _job_all_valves_off(self, job, P):
        def run():
            self.g.all_valves_off()
            self._read_valves()
            return json.dumps(self._valve_state())
        self._job_ctx = job
        self.submit("all valves off (remote)", run)

    def _valve_state(self):
        """Worker: valves that are ON and sensors that see vacuum, read now."""
        v, s = self.g.valves(), self.g.sensors()
        return {"valves_on": sorted(n for n, x in v.items() if x), "sensors_on": sorted(n for n, x in s.items() if x)}

    def _job_snapshot(self, job, P):
        feature = P.get("feature")
        if feature and feature not in fiducials.features():
            raise ValueError("feature %r unknown (%s)" % (feature, ", ".join(fiducials.features())))

        def run():
            import cv2
            g = self.g
            if feature:
                g.apply_camera_for(feature)
            exp = (getattr(g, "cam_settings", None) or {}).get("exposure_us") or 15000
            img = fiducials._fresh_frame(g, exp)
            p = g.positions()
            path = os.path.join(self._agent_dir(), "%s_X%.3f_Y%.3f.jpg" % (
                datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3], p["x"], p["y"]))
            cv2.imwrite(path, img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            cal = self.cal or fiducials.load_calibration()
            out = {"image": path, "position": {k: round(v, 4) for k, v in p.items()},
                   "image_size": [int(img.shape[1]), int(img.shape[0])],
                   "crosshair_px": [float(v) for v in cal.crosshair_px],
                   "mm_per_px": [[float(v) for v in row] for row in cal.A],
                   "to_gantry": "the gantry move (dx, dy) mm that puts pixel (u, v) on the crosshair = "
                                "mm_per_px @ (u - crosshair_x, v - crosshair_y)"}
            if feature:
                from fiducial_vision.detect import detect as fv_detect
                from fiducial_vision import config as fv_config
                d = fv_detect(img, fv_config.get_feature(feature))
                out["detection"] = {"feature": feature, "found": bool(d.found), "message": d.message}
                if d.found:
                    dx, dy = cal.offset_mm(d.x, d.y)
                    out["detection"].update(px=[round(float(d.x), 1), round(float(d.y), 1)],
                                            move_mm=[round(float(dx), 4), round(float(dy), 4)])
            self.say("snapshot: %s" % path)
            return json.dumps(out)
        self._job_ctx = job
        self.submit("snapshot", run)

    def _job_jog(self, job, P):
        try:
            dx, dy = float(P.get("dx", 0) or 0), float(P.get("dy", 0) or 0)
        except (TypeError, ValueError):
            raise ValueError("dx and dy must be numbers (mm)")
        lim = min(jobs.AGENT_JOG_MAX_MM, float(self.g.cfg.travel_min))
        if math.hypot(dx, dy) > lim + 1e-9:
            raise ValueError("jog %.3f mm is longer than %g mm: jog in steps (Z stays where it is)"
                             % (math.hypot(dx, dy), lim))
        if not (dx or dy):
            raise ValueError("dx or dy needed (mm)")
        self._check_from(P, ("x", "y"))

        def run():
            cur = self.g.positions()
            self._confirmed_move("Remote jog X %+.3f Y %+.3f mm" % (dx, dy), {"x": cur["x"] + dx, "y": cur["y"] + dy})
            p = self.g.positions()
            return json.dumps({"position": {k: round(v, 4) for k, v in p.items()}})
        self._job_ctx = job
        self.submit("remote jog X %+.3f Y %+.3f" % (dx, dy), run)

    def _check_from(self, P, axes):
        """from_x / from_y / from_z given: the head must still be there (Gloria 2026-11-17: the
        operator jogged between her snapshot and her jog, which then overshot by 0.5 mm)."""
        cur = self.g.positions()
        for a in axes:
            v = P.get("from_" + a)
            if v in (None, ""):
                continue
            if abs(float(v) - cur[a]) > jobs.FROM_TOL_MM:
                raise ValueError("the head moved: %s is %.4f, not %.4f (did someone jog?); look again first"
                                 % (a.upper(), cur[a], float(v)))

    def _job_jog_z(self, job, P):
        try:
            dz = float(P.get("dz"))
        except (TypeError, ValueError):
            raise ValueError("dz must be a number (mm)")
        if not dz or abs(dz) > jobs.AGENT_JOG_Z_MAX_MM + 1e-9:
            raise ValueError("dz must be non-zero and at most %g mm" % jobs.AGENT_JOG_Z_MAX_MM)
        self._check_from(P, ("z",))

        def run():
            cur = self.g.positions()
            self._confirmed_move("Remote jog Z %+.3f mm" % dz, {"z": cur["z"] + dz})
            return json.dumps({"position": {k: round(v, 4) for k, v in self.g.positions().items()}})
        self._job_ctx = job
        self.submit("remote jog Z %+.3f" % dz, run)

    def _job_component(self, P, fiducial=True):
        """Select the part on the Component tab like measure_component; (session, fiducial name).
        kind "assembly tray": the Assembly tray tab's session for P["tray"] (TF / BF)."""
        kind = P.get("kind")
        if str(kind).lower() == "assembly tray":
            self._set_combo(self.tray, P.get("tray"), "assembly tray")
            self.show_tray(quiet=True)
            s = self._tray_session()
            name = P.get("fiducial")
            if fiducial and name not in s.NAMES:
                raise ValueError("fiducial must be one of %s" % ", ".join(s.NAMES))
            return s, name
        if kind not in components.TYPES:
            raise ValueError("kind must be one of %s" % ", ".join(components.TYPES))
        self.comp_kind.set(kind)
        self.show_comp(quiet=True)
        self._set_combo(self.comp_tray, P.get("tray"), "component tray")
        self._set_combo(self.comp_slot, P.get("position"), "position")
        self.show_comp(quiet=True)
        s = self._comp_session()
        name = P.get("fiducial")
        if fiducial and name not in s.NAMES:
            raise ValueError("fiducial must be one of %s" % ", ".join(s.NAMES))
        return s, name

    def _help_target(self, P):
        """Helping the run: the part it waits on, and the fiducial (default: the one it asks for)."""
        s, name = self.help_ctx["session"], P.get("fiducial") or self.help_ctx["fiducial"]
        if name not in s.NAMES:
            raise ValueError("fiducial must be one of %s" % ", ".join(s.NAMES))
        return s, name

    def _job_hand_back(self, job, P):
        """Helping the run: Resume, as the button (a step running finishes first)."""
        if not self._help_open() or not self.op_jobs.empty():
            raise ValueError("no run waits for an agent's help, or a step is still queued")
        s = self.help_ctx["session"]
        self.hand_back()
        job.done(json.dumps({"handed_back": True, "part": s.label,
                             "recorded": sorted(n for n in s.NAMES if n in s.measured)}))

    def _job_stop_run(self, job, P):
        """Helping the run: Stop run, as the button."""
        if not self._help_open():
            raise ValueError("no run waits for an agent's help")
        self.op_stop_run()
        job.done(json.dumps({"stopped": True}))

    def _job_align(self, job, P):
        s, name = self._help_target(P) if self._help_open() else self._job_component(P)
        focus = str(P.get("focus", "true")).strip().lower() not in ("0", "false", "no", "off")

        def run():
            r = s.align(self.g, name, focus=focus)
            return json.dumps({"fiducial": name, "offset_um": None if r is None else r.get("offset_um"),
                               "position": {k: round(v, 4) for k, v in self.g.positions().items()}})
        self._job_ctx = job
        self.submit("%s align %s (remote)" % (s.label, name), run)

    def _job_record(self, job, P):
        helping = self._help_open()
        s, name = self._help_target(P) if helping else self._job_component(P)

        def run():
            # helping the run, an agent records only what the camera detects, never by eye
            m = s.record(self.g, name, strict=True) if helping else self._record(s, name)
            return json.dumps({"fiducial": name, "recorded": [round(v, 4) for v in m],
                               "missing": s.missing()})
        self._job_ctx = job
        self.submit("%s record %s (remote)" % (s.label, name), run)

    def _hb_result_for(self, s):
        if s.result is None or "measured" not in s.result:
            raise ValueError("%s: not computed yet (measure its 4 FDs, Finish & save)" % s.label)
        if s.kind not in hbcode.LABEL:
            raise ValueError("hexaboard IDs: %s only" % ", ".join(hbcode.LABEL))
        return s.result

    def _job_read_hexaboard_id(self, job, P):
        s, _ = self._job_component(P, fiducial=False)
        self._hb_result_for(s)

        def run():
            out = self._hexaboard_id(s)
            res = getattr(s, "hb_read", None) or {}
            return json.dumps({"result": out, "id": res.get("id"), "reads": res.get("reads"),
                               "image": res.get("image"), "head": res.get("head"), "z": res.get("z"),
                               "focus": res.get("focus"), "expected_px": res.get("expected_px")})
        self._job_ctx = job
        self.submit("%s read hexaboard ID (remote)" % s.label, run)

    def _job_set_hexaboard_id(self, job, P):
        s, _ = self._job_component(P, fiducial=False)
        r = self._hb_result_for(s)
        hid = str(P.get("id", "")).strip().upper().replace("-", "")
        if not hbcode.valid(hid):
            raise ValueError("id: %r is not a hexaboard ID like 320XLF4CQH00281" % hid)
        mark = self._msg_mark()
        components.set_hexaboard_id(self.g, r, hid, None, read_by="remote job (agent)")
        self.ui_calls.put(lambda: self._db_hexaboard_id(hid, s.tray, s.slot + 1))
        self.say("hexaboard ID %s kept (remote job) for %s" % (hid, s.label))
        job.messages = self._msgs_since(mark)
        return job.done(json.dumps({"id": hid, "component": s.label}))

    def _comp_result_for(self, s):
        if s.result is None or "ID" not in s.result:
            raise ValueError("%s: not computed yet (measure its 4 fiducials, Finish & save)" % s.label)
        if not components.is_sensor(s.result):
            raise ValueError("sensor IDs: silicon only")
        return s.result

    def _job_read_id(self, job, P):
        s, _ = self._job_component(P, fiducial=False)
        r = self._comp_result_for(s)
        axis = self.comp_id_axis.get() or components.ID_SCAN["axis"]

        def run():
            import cv2
            strip, folder = components.scan_id(self.g, r, self.cal, axis=axis, say=self.say)
            if strip is None:
                return json.dumps({"id": "", "message": "dry-run: no images"})
            cal = self.cal or fiducials.load_calibration()
            mm_px = math.sqrt(abs(float(cal.A[0][0]) * float(cal.A[1][1]) - float(cal.A[0][1]) * float(cal.A[1][0])))
            dec = components.decode_id(strip, mm_px / components.ID_SCAN["scale"], kind=r.get("kind", ""))
            path = os.path.join(folder or self._agent_dir(), "id_boxes.png")
            cv2.imwrite(path, dec["image"])
            self.say("sensor ID boxes: %s%s" % (dec["id"] + ", " if dec["id"] else "", dec["message"]))
            return json.dumps({"id": dec["id"], "ok": dec["ok"], "other": dec.get("other", ""),
                               "message": dec["message"], "strip": path, "images": folder,
                               "note": "nothing kept: set_sensor_id keeps it"})
        self._job_ctx = job
        self.submit("%s read ID (remote)" % s.label, run)

    def _job_set_sensor_id(self, job, P):
        s, _ = self._job_component(P, fiducial=False)
        r = self._comp_result_for(s)
        sid = str(P.get("id", "")).strip()
        why = components.valid_id(sid)
        if why:
            raise ValueError("id: %s" % why)
        mark = self._msg_mark()
        components.set_sensor_id(self.g, r, sid, None, read_by="remote job (agent)")
        self.say("sensor ID %s kept (remote job) for %s" % (sid, s.label))
        job.messages = self._msgs_since(mark)
        return job.done(json.dumps({"id": sid, "component": s.label}))

    @staticmethod
    def _set_combo(w, value, what):
        v = "" if value is None else str(value)
        if v not in [str(x) for x in w.cget("values")]:
            raise ValueError("%s %r not available (%s)" % (what, value, ", ".join(str(x) for x in w.cget("values"))))
        w.set(v)

    @staticmethod
    def _flag(P, name, default):
        v = P.get(name)
        if v is None or str(v).strip() == "":
            return default
        return str(v).strip().lower() in ("1", "true", "yes", "on")

    def _set_assembly_fields(self, P):
        self._set_combo(self.asm_type, P.get("type"), "assembly type")
        self._targets_comp_trays("asm")
        self._targets_set("asm", P)
        v = P.get("clearance", 0)
        float(v)
        self.asm_clear.delete(0, "end")
        self.asm_clear.insert(0, str(v))
        self.asm_measure.set(self._flag(P, "measure", True))
        self.run_labels.set(self._flag(P, "labels", self.run_labels.get()))   # labels=true: the label check
        self.push_defaults("asm")

    def _tracked(self, job, fn):
        """fn in the worker, with the remote job's state, result and messages kept up to date."""
        def run(*a, **kw):
            mark = self._msg_mark()
            job.start()
            try:
                r = fn(*a, **kw)
                job.done(None if r is None else str(r))
                return r
            except BaseException as e:
                job.fail("%s: %s" % (type(e).__name__, e))
                raise
            finally:
                job.messages = self._msgs_since(mark)
        return run

    def _drain_messages(self):
        while True:
            try:
                line = self.messages.get_nowait()
            except queue.Empty:
                break
            self.msg.insert("end", line)
            self.msg.see("end")

    def submit(self, name, fn, *args, **kw):
        job, self._job_ctx = self._job_ctx, None
        if self.busy and self.op_control.is_set() and job is None:
            if self.help_ctx is not None and self.help_by != "operator":
                self._help_claim("operator")            # the person acts: the help is theirs now
            self.op_jobs.put((name, fn, args, kw))      # the operator's own step while the run waits
            if not self.op_waiting:                     # (2026-11-25: was refused as "busy")
                self.say("%s: runs as soon as the measurement pauses (it stops at its current step)" % name)
            return True
        if self.busy and job is not None and job.kind in HELP_JOBS and self._help_open():
            if self.help_by != "agent":
                self._help_claim("agent")
            self.op_jobs.put((name, self._tracked(job, fn), args, kw))   # an agent's step, in the waiting run
            return True
        if self.busy:
            self.say("busy - wait or ABORT")
            if job is not None:
                job.fail("busy", "refused")
            return False
        if job is not None:
            fn = self._tracked(job, fn)
            name = "%s (remote job %d)" % (name, job.id)
        self.busy = True
        self.jobs.put((name, fn, args, kw))
        return True

    def _worker(self):
        while not self.stop.is_set():
            try:
                name, fn, args, kw = self.jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                self._run_step(name, fn, args, kw)
                # the operator's steps queued while it ran and it never paused: theirs now
                while self.op_control.is_set():
                    try:
                        item = self.op_jobs.get_nowait()
                    except queue.Empty:
                        break
                    self._run_step(*item)
            finally:
                self.busy = False
                if not self.op_waiting:
                    self.ui_calls.put(self._op_show)

    def _run_step(self, name, fn, args, kw):
        st = self.step_state
        # a step inside a waiting run (the operator's or an agent's): the run's own line comes back after
        outer = {k: st[k] for k in ("job", "text", "t", "job_t")} if st["job"] else None
        st.update(job=name, text="started", t=time.time(), job_t=time.time())
        self.g.log.info("step [%s]: started", name)
        outcome = "done"
        if outer is None:                          # an ABORT from now on ends this step, Arm or not
            self.g.begin_job()
        try:
            res = fn(*args, **kw)
            if self.g.dry_run and self.g.plan:
                self.say("%s: DRY-RUN planned %s" % (name, self.g.plan[-1]))
            else:
                self.say("%s: done%s" % (name, "" if res is None else " -> %s" % (res,)))
        except SafetyError as e:                   # in the log too (2026-12-04: the 15 s vacuum stops of
            outcome = "REFUSED"                    # 15:45 and 16:27 were only on the screen)
            self.g.log.error("%s REFUSED: %s", name, e)
            self.say("%s REFUSED: %s" % (name, e))
        except Exception as e:
            outcome = "FAILED"
            self.g.log.error("%s FAILED: %s: %s", name, type(e).__name__, e)
            self.say("%s FAILED: %s: %s" % (name, type(e).__name__, e))
        finally:
            st.update(job=None, last="%s: %s at %s after %s" % (name, outcome, time.strftime("%H:%M:%S"),
                                                                _mmss(time.time() - st["job_t"])))
            if outer is not None:
                st.update(outer)
            else:
                self.g.end_job()
                self.abort_pending = False

    # ------------------------------------------------------------------ the operator's control
    def _help_open(self):
        """The run asks for help and the person has not acted: an agent may help (HELP_JOBS)."""
        return bool(self.op_waiting and self.help_ctx is not None and self.help_by != "operator")

    def _help_claim(self, who):
        """"operator" (their first action or Pause: an agent is refused from then on) or "agent"."""
        self.help_by = who
        self.say("OPERATOR CONTROL: %s is helping" % ("the operator" if who == "operator" else "an agent"))
        self.ui_calls.put(self._op_show)

    def take_control(self):
        """UI thread: the operator takes over. A running measurement waits at its next step (the
        operator's jogs, Align, Record... then run there); remote jobs are refused. While the run
        already waits for help, it makes the help the operator's."""
        if self.op_control.is_set():
            if self.help_ctx is not None and self.help_by != "operator":
                self._help_claim("operator")
            return
        self.op_reason = "paused by the operator"
        self.op_stop = False
        self.op_control.set()
        self.say("OPERATOR CONTROL: paused. %s" % ("The run waits at its next step." if self.busy else
                                                   "Remote jobs are refused until Resume."))
        self._op_show()

    def hand_back(self):
        """UI thread: give control back; a waiting measurement goes on."""
        if not self.op_control.is_set():
            return
        self.op_control.clear()
        dropped = 0
        if not self.op_waiting:                   # steps queued for a pause that never came
            while True:
                try:
                    self.op_jobs.get_nowait()
                    dropped += 1
                except queue.Empty:
                    break
        self.say("operator: resumed%s" % (" (%d queued step(s) not run)" % dropped if dropped else ""))
        self._op_show()

    def op_stop_run(self):
        """UI thread: end the waiting measurement / run instead of going on."""
        if not self.op_waiting:
            return
        self.op_stop = True
        self.op_control.clear()
        self.say("operator: stop the run")
        self._op_show()

    def _op_show(self):
        """UI thread: the buttons and the line under them."""
        if not hasattr(self, "op_take_btn"):
            return
        on = self.op_control.is_set()
        claimable = on and self.help_ctx is not None and self.help_by != "operator"
        self.op_take_btn.configure(state="normal" if (not on or claimable) else "disabled",
                                   bg=WARN_BG if on else self.root.cget("bg"))
        self.op_back_btn.configure(state="normal" if on else "disabled")
        self.op_stop_btn.configure(state="normal" if on and self.op_waiting else "disabled")
        if not on:
            self.op_lbl.configure(text="")
        elif self.op_waiting and self.help_by == "agent":
            self.op_lbl.configure(text="AN AGENT IS HELPING - the run waits: %s (Pause to take over)"
                                  % self.op_reason)
        elif self.op_waiting:
            self.op_lbl.configure(text="YOU HAVE CONTROL - the run waits: %s" % self.op_reason)
        else:
            self.op_lbl.configure(text="YOU HAVE CONTROL%s" % (
                " - the run will pause at its next step" if self.busy else " - remote jobs refused"))

    def _op_wait(self, why=None, select=None, help_for=None):
        """Worker, at a safe point of a measurement: if the operator has control (Pause), or
        `why` (the program needs them: e.g. a fiducial not found), wait here, running the
        operator's own actions, until Resume. select: a UI-thread call that shows the part on
        its tab. help_for (session, fiducial): what the program asks help with; an agent may help
        then (HELP_JOBS, on that session) until the person acts. Returns True when it waited.
        Stop run: StepError."""
        if why:
            self.op_reason = why
            self.op_stop = False
            if help_for is not None:
                self.help_ctx, self.help_by = {"session": help_for[0], "fiducial": help_for[1]}, None
            self.op_control.set()
            self.say("OPERATOR CONTROL: %s" % why)
        if not self.op_control.is_set():
            return False
        if not why:
            self.say("PAUSED: the run waits here until Resume")
        if select is not None:
            self.ui_calls.put(select)
        self.op_waiting = True
        self.ui_calls.put(self._op_show)
        try:
            while self.op_control.is_set():
                if self.stop.is_set():
                    raise StepError("closing")
                try:
                    item = self.op_jobs.get(timeout=0.2)
                except queue.Empty:
                    continue
                self._run_step(*item)
        finally:
            self.op_waiting = False
            self.help_ctx, self.help_by = None, None
            self.ui_calls.put(self._op_show)
        if self.g.joystick_active:                # the run's moves would be refused with it ON
            self.g.joystick_off()
            self.say("joystick turned OFF: the run goes on")
        if self.op_stop:
            self.op_stop = False
            raise StepError("stopped by the operator")
        self.say("resumed: going on")
        return True

    def _run_pause(self, next_step):
        """Worker, between the steps of an assembly, glue or pick and place run (operator 2026-12-06:
        "pause the current operations so that operator has time fixing things, and resume"): Pause
        pressed -> the run waits here, the operator's own steps (jog, valves...) running meanwhile,
        until Resume (Stop run ends it). If the head was moved meanwhile and is below the travel
        height, Z goes up first (the run's next move goes across at the current Z)."""
        if not self.op_control.is_set():
            return
        g = self.g
        before = dict(g.positions())
        self.op_reason = "paused before %s" % next_step
        self.ui_calls.put(self._op_show)
        self._op_wait()
        after = g.positions()
        moved = any(abs(after[k] - before.get(k, after[k])) > 0.01 for k in after)
        if moved and g.cfg.travel_z is not None and g._head_below_travel(after):
            self.say("resumed: the head was moved; Z up to the travel height first")
            g._move_now({"z": float(g.cfg.travel_z)}, speed=g.z_travel_speed(g.cfg.travel_z))

    def _align_or_operator(self, s, name, select=None):
        """Worker: Align `name`; when it is not found (or not centered), the operator gets control to
        find it (jog, Align, Record) and hands back. Returns True to Record here, False when the
        operator recorded it already."""
        try:
            s.align(self.g, name)
            return True
        except StepError as e:
            if self.g.dry_run:
                raise
            self._op_wait(why="%s %s: %s -- find it (jog; Focus, Detect, Center), Record it, then Resume" % (s.label, name, e),
                          select=select, help_for=(s, name))
        if name in s.measured:
            return False
        self._after_hand_back(s, name)            # handed back without recording: try once more
        s.align(self.g, name)
        return True

    def _after_hand_back(self, s, name):
        """Worker: the operator handed back without recording `name`. It is looked for where the head
        is (the operator may have centred it: 2026-12-03, FD1 centred to 4.5 um, then lost when the run
        went back to the webcam's guess); only when the head is clearly on another fiducial (12-03: FD2
        recorded on FD5) does it go to `name`'s prediction first."""
        p = self.g.positions()
        actual, _, sure = s.identify(p["x"], p["y"])
        if actual != name and sure:
            self.say("%s: the head is on %s, not %s: going to %s" % (s.label, actual, name, name))
            s.go_to(self.g, name, strict=True)

    def _camera_loop(self):
        while not self.stop.is_set():
            try:
                self.frame = self.g.grab()
            except Exception as e:
                self.say("camera: %s" % e)
                time.sleep(1.0)
            time.sleep(0.05)

    def _ask_from_worker(self, title, text, ok_text="Move"):
        """Gantry.confirm_fn: ask the operator, from any thread. Tk dialogs may only be opened in
        the UI thread, so a worker-thread request is queued for _tick and waited for."""
        if threading.current_thread() is threading.main_thread():
            return ask_move(self.root, title, text, ok_text)
        ev, box = threading.Event(), {}
        self.asks.put((title, text, ok_text, ev, box))
        while not ev.wait(0.1):
            if self.stop.is_set():
                return False
        return bool(box.get("answer"))

    def _process_asks(self):
        """UI thread: open the worker's questions without waiting for them (the live view keeps
        running behind the dialog); the worker waits for the answer."""
        while True:
            try:
                item = self.asks.get_nowait()
            except queue.Empty:
                return
            ev, box = item[-2], item[-1]
            qid = next(self._qids)
            is_id = item[0] == "__id__"
            # listed in GET /status until answered (here or with the remote answer job)
            self.questions[qid] = {"id": qid, "kind": "sensor_id" if is_id else "ok_cancel",
                                   "title": item[1] if is_id else item[0], "text": item[2] if is_id else item[1],
                                   "ok_text": "OK" if is_id else item[2], "value": item[4] if is_id else None,
                                   "asked": time.strftime("%H:%M:%S"), "win": None}

            def finish(answer, ev=ev, box=box, qid=qid):
                if self.questions.pop(qid, None) is None and ev.is_set():
                    return                        # answered already (the other way)
                box["answer"] = answer
                ev.set()

            self.questions[qid]["finish"] = finish

            def opened(win, qid=qid):
                if qid in self.questions:
                    self.questions[qid]["win"] = win
            try:
                if is_id:
                    r = ask_id(self.root, item[1], item[2], item[3], on_done=finish, value=item[4], opened=opened)
                else:
                    r = ask_move(self.root, item[0], item[1], item[2], on_done=finish, opened=opened)
            except Exception:
                finish(None)
                raise
            if r is not None:                     # answered at once (a stand-in in the tests)
                finish(r)

    def _enter_id(self, image, text, value=""):
        """Worker: the operator checks (or types) the sensor ID on the joined images (None: cancelled)."""
        ev, box = threading.Event(), {}
        self.asks.put(("__id__", "Sensor ID", text, image, value, ev, box))
        while not ev.wait(0.1):
            if self.stop.is_set():
                return None
        return box.get("answer")

    def _view_width(self):
        """Camera view width that fits the left area (keeps the image's aspect ratio)."""
        w, h = self.left.winfo_width() - 4, self.left.winfo_height() - 4
        if w < 100 or h < 100 or self.frame is None:
            return VIEW_WIDTH
        fh, fw = self.frame.shape[:2]
        return max(200, int(min(w, h * fw / float(fh))))

    def _tick(self):
        try:
            self._process_asks()
            self._process_ui_calls()
            self._process_jobs()
            self._show_webcam()
            self._drain_messages()
            self._show_tray_records()
            self._show_comp_records()
            self._update_status()
            self._show_step()
            self._show_glue_clock()
            self._oring_check()
            self._show_glue_positions()
            self._blink_pages()
            if self.frame is not None:
                det = self.det if time.time() - self.det_time < 10 else None
                info = []
                if det is not None:
                    info.append("%s  (%.1f, %.1f) px  score %.2f" % (
                        self.feature.get(), det.x, det.y, det.score) if det.found else "not found: " + det.message)
                self.photo = tk.PhotoImage(data=to_ppm(render(self.frame, self.crosshair, det,
                                                              self._view_width(), info,
                                                              guide_r_px=self._guide_radius())))
                self.canvas.configure(image=self.photo)
        except Exception as e:
            self.say("display: %s" % e)
        if not self.stop.is_set():
            self.root.after(150, self._tick)

    def _show_glue_clock(self):
        """The glue timer (dispense.glue_clock_text) on the Dispense and Assembly tabs."""
        text = dispense.glue_clock_text(self.g)
        if text != getattr(self, "_glue_clock_shown", None):
            self._glue_clock_shown = text
            for lbl in (getattr(self, "disp_clock", None),):
                if lbl is not None:
                    lbl.configure(text=text)

    # ------------------------------------------------------------------ the o-ring clock
    # Operator 2026-12-10: after an assembly and the home, a clock (protomodule 5 min, module 20 min,
    # assembly.ORING_HOLD_MIN) on the status line; then a window asks to turn the o-ring vacuum off
    # (it holds the PUTs pressing on the parts). Released only on OK; Cancel leaves it ON. The clock is
    # part of the assembly: ABORT, or the next run or pick and place step, stops it; stopping it never
    # touches the vacuum (the operator decides).
    def _oring_start(self, info):
        """UI thread: start the o-ring clock of an assembly that ended with the home."""
        self._oring_stop("a new clock")
        if not info or not info.get("valves"):
            return
        t = dict(info, due=float(info["homed_at"]) + 60.0 * float(info["minutes"]), asked=False, cancelled=False)
        self.oring_timers.append(t)
        self.g.log.info("o-ring clock: %s (%s): the release asked %g min after the home, at %s", t["where"],
                        ", ".join(t["valves"]), t["minutes"], time.strftime("%H:%M:%S", time.localtime(t["due"])))
        # its window (operator 2026-12-10): the countdown; closing it = the operator times it themselves
        try:
            top = tk.Toplevel(self.root)
            top.title("O-ring clock")
            top.transient(self.root)
            ttk.Label(top, text="O-ring clock: %s" % t["where"], font=("Segoe UI", 12, "bold")).pack(
                anchor="w", padx=14, pady=(12, 4))
            t["lbl"] = ttk.Label(top, font=("Segoe UI", 20, "bold"))
            t["lbl"].pack(anchor="w", padx=14)
            ttk.Label(top, text="%s: %g min from the home. Then pygantry asks to release the %s\n"
                               "(%s). Close this window to time it yourself: the vacuum is not touched."
                      % (t.get("type", ""), t["minutes"], _orings(t), ", ".join(t["valves"])), style="Help.TLabel",
                      justify="left").pack(anchor="w", padx=14, pady=(4, 0))
            row = ttk.Frame(top)
            row.pack(fill="x", padx=14, pady=12)
            close = lambda: self._oring_stop("window closed: the operator times it")
            ttk.Button(row, text="Close: I'll time it myself", command=close).pack(side="right")
            top.protocol("WM_DELETE_WINDOW", close)
            t["win"] = top
            self._oring_paint(t)
            _place_right(self.root, top)
        except tk.TclError as e:
            self.say("o-ring clock window: %s (the clock is on the status line)" % e)

    def _oring_paint(self, t):
        if t.get("lbl") is not None:
            try:
                text = "%s until release %s" % (_mmss(max(0.0, t["due"] - time.time())), _orings(t))
                if t["lbl"].cget("text") != text:
                    t["lbl"].configure(text=text)
            except tk.TclError:
                pass

    def _oring_close_window(self, t):
        w, t["win"], t["lbl"] = t.get("win"), None, None
        if w is not None:
            try:
                w.destroy()
            except tk.TclError:
                pass

    def _oring_stop(self, why):
        """UI thread: stop the o-ring clock (the vacuum is not touched)."""
        for t in list(self.oring_timers):
            t["cancelled"] = True
            self.oring_timers.remove(t)
            self._oring_close_window(t)
            self.g.log.info("o-ring clock of %s stopped: %s; the o-ring vacuum is not touched", t["where"], why)
            self.say("o-ring clock of %s stopped (%s); the o-ring vacuum is not touched" % (t["where"], why))

    def _oring_text(self):
        now, out = time.time(), []
        for t in self.oring_timers:
            out.append("%s %s: %s" % (_orings(t), t["where"], "release? (asked)" if t["asked"] else
                                          "release in %s" % _mmss(max(0.0, t["due"] - now))))
        return "   ".join(out)

    def _oring_check(self):
        """UI thread, every tick: a clock that ran out asks once (its own thread waits for the answer)."""
        now = time.time()
        for t in self.oring_timers:
            self._oring_paint(t)
            if not t["asked"] and now >= t["due"]:
                t["asked"] = True
                self._oring_close_window(t)          # the countdown becomes the question
                threading.Thread(target=self._oring_ask, args=(t,), daemon=True).start()

    def _oring_ask(self, t):
        ok = self._ask_from_worker(
            "Release the %s?" % _orings(t),
            "%g min since the home after the %s assembly\nof %s.\n\n"
            "Turn the vacuum on the %s OFF now?\n  %s\nIt stops holding the PUTs down on the parts.\n\n"
            "Release: turn it off.  Cancel: leave it on."
            % (t["minutes"], t.get("type", ""), t["where"], _orings(t), "\n  ".join(t["valves"])), ok_text="Release")

        def done():
            if t in self.oring_timers:
                self.oring_timers.remove(t)
            if t["cancelled"]:
                self.say("o-ring vacuum of %s: not touched (its clock was stopped)" % t["where"])
                return
            if not ok:
                self.g.log.info("o-ring vacuum of %s left ON (the operator)", t["where"])
                self.say("o-ring vacuum of %s left ON (the operator)" % t["where"])
                return
            if not self.g.armed and not self.g.dry_run:
                self.say("o-ring vacuum NOT released: the gantry is not armed. Turn %s off on the Vacuum tab "
                         "(Arm first)" % ", ".join(t["valves"]))
                return

            def run():
                for v in t["valves"]:
                    self.g.valve(v, False)
                self.say("o-ring vacuum OFF (%s), the operator's OK: %s" % (", ".join(t["valves"]), t["where"]))
                return self._read_valves()
            if not self.submit("release o-rings %s" % t["where"], run):
                self.say("o-ring vacuum NOT released (busy): turn %s off on the Vacuum tab" % ", ".join(t["valves"]))
        self.ui_calls.put(done)

    AXIS_BG = "#eef3f8"         # the axes' boxes (operator 2026-12-04: soft, not black)
    AXIS_WARN_BG = "#fff1e0"    # an axis not enabled or not homed (orange border)

    # the glue's positions (operator 2026-12-03): dispensed green, being dispensed flashing green,
    # to dispense blue (ticked in the Run panel, or waiting in this run), stopped orange, not in it grey.
    # Colour review 2026-12-04: text >= 4.5:1; busy flashes LIGHT green with dark text, so it never
    # looks like done (dark green, white text, a check mark); stopped: dark text and "!"
    GLUE_COLOURS = {"done": ("#1e7b30", "white"), "busy": ("#7fcf8f", "#0b3d17"), "busy_off": ("#d6f0db", "#0b3d17"),
                    "todo": ("#1f5fbf", "white"), "stopped": ("#e08000", "black"), "off": ("#ececec", "#666666")}

    def _chip(self, parent, text, variable=None, value=None, command=None):
        """A position's (or slot's) box, one look everywhere (operator 2026-12-04: the Assembly tray,
        Component and Dispense tabs had the same colours in three styles): a page button (variable,
        value: the page shown is sunken and bold) or, without a variable, a status box (the glue).
        Colours: _paint_chip."""
        # a fixed width: a check mark or the page's bold text never pushes the boxes beside it
        kw = dict(text=text, font=("Segoe UI", 9), padx=6, pady=1, borderwidth=2, width=14)
        if variable is None:
            return tk.Label(parent, relief="groove", **kw)
        return tk.Radiobutton(parent, variable=variable, value=value, command=command, indicatoron=0,
                              relief="sunken", offrelief="groove", **kw)

    def _paint_chip(self, w, state, text):
        """A box's text and colours for its state (GLUE_COLOURS: done green, busy / busy_off flashing
        green, todo blue, stopped orange, off grey); the page shown in bold. w.page_state: the state."""
        bg, fg = self.GLUE_COLOURS[state]
        kw = {"text": text, "bg": bg, "fg": fg}
        if isinstance(w, tk.Radiobutton):
            try:
                sel = str(w.getvar(str(w.cget("variable")))) == str(w.cget("value"))
            except tk.TclError:
                sel = False
            kw.update(selectcolor=bg, activebackground=bg, activeforeground=fg,
                      font=("Segoe UI", 9, "bold" if sel else "normal"))
        w.configure(**kw)
        w.page_state = state

    def _glue_row(self, parent, label="glue:"):
        row = ttk.Frame(parent); row.pack(fill="x", pady=(2, 0))
        ttk.Label(row, text=label, font=("Segoe UI", 9, "bold")).pack(side="left", padx=(0, 4))
        out = {}
        for k in self.TARGETS:
            out[k] = self._chip(row, "slot %d pos %d" % k)
            out[k].pack(side="left", padx=(0, 3))
        return out

    def _glue_states(self, attr="glue_positions"):
        """{(slot, pos): state} for the glue row: this run's (dispense.run_many), else the Run panel's ticks.
        attr "pp_positions": the pick and place row (assembly.run_many, Run 1-2-3)."""
        gp = dict(getattr(self.g, attr, None) or {})
        used = self._run_keys() if hasattr(self, "tg_run") else set()
        blink = int(time.time() * 2) % 2 == 0
        out = {}
        for k in self.TARGETS:
            st = gp.get(k) or ("todo" if k in used else "off")
            out[k] = "busy_off" if st == "busy" and not blink else st
        return out

    def _show_glue_positions(self):
        for attr, lbls_name, shown in (("glue_positions", "disp_glue_lbls", "_glue_shown"),
                                       ("pp_positions", "pp_pos_lbls", "_pp_shown")):
            states = self._glue_states(attr)
            if states == getattr(self, shown, None):
                continue
            setattr(self, shown, states)
            for k, lbl in (getattr(self, lbls_name, None) or {}).items():
                st = states[k]
                mark = {"done": "  " + chr(0x2713), "stopped": "  !", "skipped": "  " + chr(0x2717)}.get(st, "")
                self._paint_chip(lbl, "stopped" if st == "skipped" else st, "slot %d pos %d%s" % (k[0], k[1], mark))

    def _guide_radius(self):
        """The Fiducials dropdown's fiducial size (features.json display_radius_px), drawn around
        the crosshair: center a fiducial by eye when detection fails."""
        cache = getattr(self, "_guide_cache", None)
        if cache is None:
            cache = {}
            try:
                for name, f in fiducials.fv_config.load_features().items():
                    if isinstance(f, dict) and f.get("display_radius_px"):
                        cache[name] = float(f["display_radius_px"])
            except Exception:
                pass
            self._guide_cache = cache
        return cache.get(self.feature.get())

    # the status line: (background, text colour) by state; the chips' meanings (colour review
    # 2026-12-04): working light green, slow amber, waiting for the operator orange (as stopped)
    STEP_COLOURS = {"idle": ("#e4e4e4", "#404040"), "running": ("#d6f0db", "#0b3d17"),
                    "slow": ("#ffe08a", "#4a3300"), "operator": ("#e08000", "#000000")}
    STEP_SLOW_S = 45.0                         # this long on one step: shown amber (stuck?)

    def _step_now(self):
        """(state, text, seconds on the step or waiting, seconds in the job) of the status line."""
        st, now = self.step_state, time.time()
        seen = st["q_seen"]
        for qid in list(seen):
            if qid not in self.questions:
                del seen[qid]
        for qid in list(self.questions):
            seen.setdefault(qid, now)
        job = st["job"]
        tj = now - st["job_t"] if job else 0.0
        qs = dict(self.questions)
        if qs:
            qid = min(qs)
            q = qs[qid]
            wait = now - seen.get(qid, now)
            return ("operator", "WAITING FOR THE OPERATOR %s:  %s  (asked %s)%s"
                    % (_mmss(wait), q.get("title", "?"), q.get("asked", "?"), ("  |  " + job) if job else ""),
                    wait, tj)
        if self.op_waiting:
            wait = now - st["t"]
            return ("operator", "WAITING %s: the operator has control%s%s"
                    % (_mmss(wait), (": " + self.op_reason) if self.op_reason else "", ("  |  " + job) if job else ""),
                    wait, tj)
        if job:
            on = now - st["t"]
            text = st["text"] if len(st["text"]) <= 240 else st["text"][:237] + "..."
            return ("slow" if on > self.STEP_SLOW_S else "running",
                    "%s on this step (%s in all)  |  %s  |  %s" % (_mmss(on), _mmss(tj), job, text), on, tj)
        return "idle", "Idle" + (("   (last: %s)" % st["last"]) if st["last"] else ""), 0.0, 0.0

    def _show_step(self):
        """UI thread: the status line above the camera view (every tick); its state for GET /status
        and read_gui ("step")."""
        st = self.step_state
        state, text, on, tj = self._step_now()
        oring = self._oring_text()
        if oring:                                  # the o-ring clock (operator 2026-12-10)
            text = "%s   |   %s" % (text, oring)
        if state != st["state"] and state == "operator":
            self.g.log.info("step: %s", text)       # waiting for the operator: in the log too
        st["state"] = state
        st["status"] = {"state": state, "text": text, "job": st["job"], "seconds_on_step": round(on, 1),
                        "seconds_in_job": round(tj, 1)}
        if st["shown"] != (state, text):
            bg, fg = self.STEP_COLOURS[state]
            self.step_lbl.configure(text=text, bg=bg, fg=fg)
            st["shown"] = (state, text)

    def _update_status(self):
        try:
            self._dsp_paint()
        except Exception:
            pass
        g = self.g
        if g.dry_run:
            self.mode.configure(text="DRY-RUN", bg=WARN_BG, fg="black")
        elif g.armed:
            self.mode.configure(text="LIVE + ARMED", bg="#e03030", fg="white")
        else:
            self.mode.configure(text="LIVE, not armed", bg="#f0e040", fg="black")
        pos = g.positions()
        st = g.status()
        # above the camera view: the 4 axes' boxes, then interlocks and calibration
        for k, (v, s) in getattr(self, "axis_box", {}).items():
            ok = k in st and st[k].enabled and st[k].homed
            text = "%.4f" % pos.get(k, float("nan"))
            state = ("enabled" if st[k].enabled else "NOT enabled") + "  " + ("homed" if st[k].homed else "NOT homed") \
                if k in st else "no axis"
            if v.cget("text") != text:
                v.configure(text=text)
            if s.cget("text") != state:
                s.configure(text=state, fg="#5f5f5f" if ok else TX_WARN)
            box, bg = v.master, self.AXIS_BG if ok else self.AXIS_WARN_BG    # not enabled / homed: tinted
            if box.cget("bg") != bg:
                box.configure(bg=bg, highlightbackground="#b8c7d8" if ok else ORANGE)
                for c in box.winfo_children():
                    c.configure(bg=bg)
        lines = []
        comp = "?"
        if self.io_state and self.io_state[1]:
            v = self.io_state[1].get(g.cfg.compression_sensor)
            if v is not None:
                comp = "PRESSED" if v == g.cfg.compression_pressed_state else "free"
        estop = g.estop_active()                  # read once: it asks the controller
        if hasattr(self, "joy_var") and not self.busy and self.joy_var.get() != bool(g.joystick_active):
            self.joy_var.set(bool(g.joystick_active))   # e.g. ABORT turned it off
        lines.append("e-stop %s   joystick %s   compression %s   calibration %s" % (
            "ACTIVE" if estop else "ok", "ON" if g.joystick_active else "off", comp,
            ("%.3f um/px" % self.cal.um_per_px) if self.cal and self.cal.calibrated else "NOT calibrated"))
        cs = getattr(g, "cam_settings", None)
        mode = "  MANUAL (kept for detection)" if getattr(g, "camera_manual", False) else "  auto (per feature)"
        self.cam_lbl.configure(text=("camera  %.1f ms  gain %.2f%s" % (cs["exposure_us"] / 1000.0, cs["gain"], mode))
                               if cs else "camera" + mode,
                               fg="#ffb040" if getattr(g, "camera_manual", False) else "#e8e8e8")
        lines.append(self.env_text)
        self.pos_lbl.configure(text=NL.join(lines), foreground=TX_ERR if estop else "")     # e-stop: red
        self._status_cache = {
            "mode": self.mode.cget("text"), "dry_run": g.dry_run, "armed": g.armed, "busy": self.busy,
            "operator_control": {"on": self.op_control.is_set(), "waiting": self.op_waiting,
                                 "reason": self.op_reason if self.op_control.is_set() else "",
                                 "agent_may_help": self._help_open(), "helped_by": self.help_by},
            "safe_mode": self.safe_mode,
            "step": dict(self.step_state.get("status") or {}),   # the status line: state, text, job, seconds
            "positions": {k: pos.get(k) for k in ("x", "y", "z", "u")}, "compression": comp,
            "estop": "ACTIVE" if g.estop_active() else "ok", "room": self.env_text,
            "camera": dict(cs) if cs else None,
            "trays_measured": {t: s.result.get("time") for t, s in self.tray_sessions.items()
                               if s.result and "centers" in s.result},
            "components_measured": sorted(self._pp_measured()),
            "questions": [{k: v for k, v in q.items() if k not in ("win", "finish")} for q in self.questions.values()],
            # every vacuum valve (output) and sensor (sealed), as the Vacuum tab's lights (0.5 s)
            "valves": dict(self.io_state[0]) if self.io_state else None,
            "sensors": dict(self.io_state[1]) if self.io_state else None,
            "selected": {"assembly_type": self.asm_type.get(),
                         "positions": ["%d:%d" % (t["slot"], t["pos"]) for t in self._targets("asm", check=False)],
                         "trays": {s: self.tg_asm["tray"][s].get() for s in (1, 2)}}}
        self.valve_lbl.configure(text=self.valve_text)
        self._paint_vacuum()

    # ------------------------------------------------------------------ camera and vacuum
    def set_camera(self):
        try:
            exp = self.exp_entry.get().strip()
            gain = self.gain_entry.get().strip()
            exp_us = float(exp) * 1000.0 if exp else None
            gain = float(gain) if gain else None
        except ValueError:
            self.say("camera: exposure (ms) and gain must be numbers")
            return
        if exp_us is None and gain is None:
            return

        def run():
            c = self.g.set_camera(exposure_us=exp_us, gain=gain)
            self.g.camera_manual = True               # Detect/Align/Record keep these until Auto
            return "exposure %.1f ms, gain %.2f (manual: kept for detection; Auto = per-feature defaults)" % (
                c["exposure_us"] / 1000.0, c["gain"])
        self.submit("camera", run)

    def camera_defaults(self, feature=None):
        """The Fiducials dropdown changed: the camera goes to that fiducial's own settings
        (machine.json camera.features: hexaboard 50 ms gain 2, silicon and tray 15 ms gain 1,
        operator 2026-11-14), shown in the exposure and gain fields. Settings set by hand
        were for the previous fiducial: back to auto."""
        feature = feature or self.feature.get()
        want = self.g.camera_for(feature)
        self.g.camera_manual = False
        self.g.camera_choice = None
        for entry, v in ((self.exp_entry, "%g" % (float(want.get("exposure_us", 0)) / 1000.0)),
                         (self.gain_entry, "%g" % float(want.get("gain", 1.0)))):
            entry.delete(0, "end")
            entry.insert(0, v)
        if self.g.camera is None:
            return

        def run():
            try:
                self.g.set_camera(exposure_us=want.get("exposure_us"), gain=want.get("gain"))
            except Exception as e:
                self.say("camera: %s" % e)
        threading.Thread(target=run, daemon=True).start()     # not a job: never refused as busy

    def camera_auto(self):
        """Back to each feature's own exposure/gain (machine.json), from the next Detect/Align."""
        self.g.camera_manual = False
        self.say("camera: auto, each feature's own settings from the next Detect/Align")

    def _read_valves(self):
        """Worker thread: read the valve outputs back for the Vacuum line."""
        try:
            v = self.g.valves()
            on = [n for n, x in v.items() if x]
            self.valve_text = ("ON: " + ", ".join(on)) if on else "all %d valves off" % len(v)
            # the lights follow right away, not at the next poll
            self.io_state = (v, self.io_state[1] if self.io_state else {})
        except Exception as e:
            self.valve_text = "valves: read failed (%s)" % e
        return self.valve_text

    ENV_PERIOD_S = 60.0

    def _read_env(self):
        """The room's latest temperature/humidity (database, read-only) as text. Never raises."""
        if self.g.is_simulated:
            return "T/RH: (simulator, no database)"
        try:
            r = db.temperature_humidity(timeout_s=5.0)
            self.env_last = r                         # the DB record takes T/RH from the run's start
            return "%s: %s" % (r["location"], db.describe(r))
        except Exception as e:
            return "T/RH: %s" % e

    def _poll_env(self):
        """Background: the room's temperature/humidity every ENV_PERIOD_S (the sensors log every
        few minutes)."""
        while not self.stop.is_set():
            self.env_text = self._read_env()
            self.stop.wait(self.ENV_PERIOD_S)

    def env_at_start(self, what):
        """Worker thread, at the start of a run: read and log the room's T/RH (LabVIEW reads it
        for the assembly record). A database problem never stops the run."""
        self.env_last = None
        text = self._read_env()
        self.env_text = text
        self.g.log.info("%s start: %s", what, text)
        self.say("%s start: %s" % (what, text))
        env = self.env_last
        if env and hasattr(self, "dbv"):            # the DB record's T/RH, when still empty (operator
            def fill():                             # 2026-11-25: at the start of every run)
                if not self.dbv["temp_c"].get().strip() and not self.dbv["rel_hum"].get().strip():
                    self._db_auto(env=env)
            self.ui_calls.put(fill)
        return text

    def _poll_io(self):
        """Background: read valve outputs and sensors every 0.5 s for the lights and status."""
        while not self.stop.is_set():
            try:
                self.io_state = (self.g.valves(), self.g.sensors())
            except Exception as e:
                self.io_state = None
                self.valve_text = "I/O read failed: %s" % e
            self.stop.wait(0.5)

    def _paint_vacuum(self):
        if not self.io_state:
            return
        valves, sensors = self.io_state
        for n, (vl, sl, sensor) in self.vac_rows.items():
            vl.configure(fg=GREEN if valves.get(n) else GRAY)
            if sensor:
                sl.configure(fg=GREEN if sensors.get(sensor) else GRAY)
        on = [n for n, x in valves.items() if x]
        self.valve_text = ("ON: " + ", ".join(on)) if on else "all %d valves off" % len(valves)
        self._paint_pp_status(sensors)

    def _paint_pp_status(self, sensors):
        """Pick & place status lights: compression PRESSED (orange) / free, PUT and part held (green)."""
        g = self.g
        lights = getattr(self, "pp_lights", None)
        if not lights:
            return
        c = sensors.get(g.cfg.compression_sensor)
        lt, lb, _ = lights["compression"]
        if c is None:
            lt.configure(fg=GRAY)
            lb.configure(text="compression ?")
        else:
            pressed = c == g.cfg.compression_pressed_state
            lt.configure(fg=ORANGE if pressed else GRAY)
            lb.configure(text="compression PRESSED" if pressed else "compression free")
        for key, sensor in (("put", "Tool Primary Sensor"), ("part", "Tool Secondary Sensor")):
            lt, lb, text = lights[key]
            lt.configure(fg=GREEN if sensors.get(sensor) else GRAY)

    def set_valve(self, on, name):

        def run():
            self.g.valve(name, on)
            return self._read_valves()
        self.submit("valve %s %s" % (name, "ON" if on else "off"), run)

    def all_valves_off(self):
        text = NL.join(["Turn every vacuum valve OFF?", "",
                        "This releases anything held by vacuum (tools, parts, the tray).",
                        "Allowed without Arm."])
        if ask_move(self.root, "All valves OFF", text, ok_text="All OFF"):
            def run():
                self.g.all_valves_off()
                return self._read_valves()
            self.submit("all valves off", run)

    # ------------------------------------------------------------------ actions
    def abort(self):
        """UI thread: stop all motion and end the running step for good (2026-12-06: Arm right
        after ABORT let a run go on; operator: "abort should be a full give up"). ABORT while a
        run is paused ends it too, its queued steps dropped. (Pause alone never ends a run.)"""
        self.disp_stop_flag = True
        self._oring_stop("ABORT")                  # the clock is part of the assembly (2026-12-10)
        try:
            self.g.abort()
            if self.busy:
                self.abort_pending = True
                self.say("ABORT sent, disarmed: the running step ends at its next gantry command "
                         "(it may finish a picture first); Arm does not resume it")
            else:
                self.say("ABORT sent, disarmed")
        except Exception as e:
            self.say("ABORT error: %s" % e)
        if self.op_control.is_set():
            if self.op_waiting:
                self.op_stop = True                    # the paused run ends ("stopped by the operator")
            self.op_control.clear()
            while True:
                try:
                    self.op_jobs.get_nowait()
                except queue.Empty:
                    break
            self._op_show()

    def joystick_off(self):
        try:
            self.g.joystick_off()
            self.say("joystick off")
        except Exception as e:
            self.say("joystick off error: %s" % e)

    def go_live(self):
        if not self.allow_live:
            return
        if messagebox.askyesno("Go live", "Leave DRY-RUN? Moves will be sent to the gantry once armed."):
            self.g.dry_run = False
            self.g.plan.clear()
            self.g._planned.clear()
            self.live_btn.configure(state="disabled")
            self.say("LIVE mode (still needs Arm)")
            try:
                self.g.check_drives()
            except SafetyError as e:
                self.say("WARNING: " + str(e).replace("arm refused: ", ""))

    def arm(self):
        """Arm, then clear the axes' faults and enable the motors (operator 2026-12-06: one button for
        what were Arm, Ack faults and Enable). While a job runs: only armed."""
        try:
            self.g.arm()
        except SafetyError as e:
            self.say("arm REFUSED: %s" % e)
            return
        if not self.g.armed:
            self.say("arm: dry-run, nothing to arm")
            return
        if self.busy and getattr(self, "abort_pending", False):
            self.say("armed for the next step; the aborted step still ends (at its next gantry command)")
            return
        if self.busy and not self.op_control.is_set():
            self.say("armed (a job is running: the faults and the motors' enable are left as they are)")
            return

        def run():
            self.g.acknowledge_faults()
            self.g.enable()
            return "armed: faults cleared, motors enabled"
        self.submit("arm", run)

    def joystick_toggle(self):
        """UI thread: the Joystick box. Ticked: joystick ON (needs Arm); unticked: OFF. A paused run
        turns it off when it resumes (_op_wait)."""
        if not self.joy_var.get():
            self.joystick_off()
            return

        def run():
            try:
                self.g.joystick_on()
            except Exception:
                self.ui_calls.put(lambda: self.joy_var.set(bool(self.g.joystick_active)))
                raise
            return "joystick ON (untick to use pygantry's moves again)"
        if not self.submit("joystick on", run):
            self.joy_var.set(False)

    def home_waypoints(self):
        """The home procedure as waypoints: each HOME step ends at 0 on its axes."""
        cur = dict(self.g.positions())
        points = [("now", dict(cur), "")]
        for st in self.g.cfg.home_steps:
            if "home" in st:
                cur.update({k: 0.0 for k in st["home"]})
                note = "HOME " + " ".join(self.g.cfg.axes[k].name for k in st["home"])
            else:
                cur.update({k: float(v) for k, v in st["move"].items()})
                note = "move " + " ".join(self.g.cfg.axes[k].name for k in st["move"])
            points.append(("->", dict(cur), note))
        return points

    def home(self):
        text = ("Z homes first, alone; X and Y may travel the whole table" + NL
                + format_waypoints(self.home_waypoints()))
        if not self.safe_mode:                   # safe mode off: no dialog, the steps go to the messages
            self.say("Home (safe mode OFF, not asked):")
            for line in text.splitlines():
                self.say("    " + line)
            self.submit("home", self._home_run)
        elif ask_move(self.root, "Home", text):
            self.submit("home", self._home_run)

    def _home_run(self):
        """Worker: home, then say what the axes report (a virtual axis homes instantly too)."""
        t0 = time.monotonic()
        self.g.home()
        st = self.g.status()
        p = self.g.positions()
        not_homed = [a.upper() for a, s in st.items() if not s.homed]
        return "homed in %.1f s: %s; %s" % (
            time.monotonic() - t0, "all axes homed" if not not_homed else "NOT homed: " + ", ".join(not_homed),
            " ".join("%s %.4f" % (a.upper(), v) for a, v in p.items()))

    def _confirmed_move(self, title, targets, long_xy=False):
        """Worker thread: show where the move goes (every step, including Z up / XY / Z down for a
        travel), ask, then send exactly those steps."""
        g = self.g
        if g.joystick_active:
            raise SafetyError("refused: hardware joystick is active")
        travel = True if long_xy else None
        steps = g.plan_move(targets, travel=travel, chunk=True)
        g.confirm(title, g.describe(steps))
        g.run_steps(steps)

    def jog(self, axis, sign):
        step = float(self.step.get()) * sign
        self.say("jog %s %+g mm (GUI)" % (axis.upper(), step))
        if abs(step) <= self.g.cfg.travel_min:          # fine jog: at this height, no question
            self.submit("jog %s %+g" % (axis, step), self.g.jog, axis, step)
            return

        def run():
            cur = self.g.positions()
            self._confirmed_move("Jog %s %+g mm" % (axis.upper(), step), {axis: cur[axis] + step})
        self.submit("jog %s %+g" % (axis, step), run)

    def go_to(self):
        try:
            t = {k: float(e.get()) for k, e in self.goto.items() if e.get().strip()}
        except ValueError:
            self.say("go to: not a number")
            return
        if not t:
            return

        def run():
            import math
            cur = self.g.positions()
            dist = math.hypot(t.get("x", cur["x"]) - cur["x"], t.get("y", cur["y"]) - cur["y"])
            self._confirmed_move("Go to", t, long_xy=dist > self.g.cfg.travel_min)
        self.submit("go to %s" % t, run)

    def jog_u(self, sign):
        step = float(self.step_u.get()) * sign
        if abs(step) <= U_FINE_DEG:
            self.submit("jog u %+g deg" % step, self.g.jog, "u", step)
            return

        def run():
            cur = self.g.positions()
            self._confirmed_move("Jog U %+g deg" % step, {"u": cur["u"] + step})
        self.submit("jog u %+g deg" % step, run)

    def go_to_u(self):
        text = self.goto_u.get().strip()
        if text:
            u = float(text)
            self.submit("go to u=%g deg" % u, self._confirmed_move, "Go to U", {"u": u})

    def show_tray(self, quiet=False):
        """Show where the chosen tray will send the gantry (no motion)."""
        tray_id = self.tray.get()
        if not tray_id:
            return
        try:
            lines = tray.preview(tray_id, here=self.g.positions())
        except Exception as e:
            lines = ["tray %s: %s" % (tray_id, e)]
        for line in ([] if quiet else lines):
            self.say(line)
        try:
            s = self._tray_session()
            rel = s.rel
            ogp = ((rel["BF"][0] - rel["TF"][0]) ** 2 + (rel["BF"][1] - rel["TF"][1]) ** 2) ** 0.5
            self.tray_info.configure(text="TF-BF %.3f mm (OGP)" % ogp)
        except Exception as e:
            self.tray_info.configure(text=str(e)[:60])
        self._show_tray_records()
        self._pages_refresh()

    # widget values are read here, in the UI thread; the jobs run in the worker thread
    def detect(self):
        feature = self.feature.get()

        def run():
            det, _ = fiducials.detect(self.g, feature)
            self.det, self.det_time = det, time.time()
            if det.found and self.cal is not None and self.cal.calibrated:
                dx, dy = self.cal.offset_mm(det.x, det.y)
                return "(%.2f, %.2f) px, offset %.1f um" % (det.x, det.y, 1000 * (dx * dx + dy * dy) ** 0.5)
            return "(%.2f, %.2f) px" % (det.x, det.y) if det.found else det.message
        self.submit("detect", run)

    def center(self):
        feature = self.feature.get()

        def run():
            r = fiducials.center(self.g, feature, cal=self.cal)
            self.det, _ = fiducials.detect(self.g, feature)        # refresh the overlay
            self.det_time = time.time()
            return "%s, %.1f um after %d move(s)" % ("OK" if r["ok"] else "NOT on target", r["offset_um"], r["iterations"])
        self.submit("center", run)

    def focus(self):
        feature = self.feature.get()

        def run():
            self.g.apply_camera_for(feature)      # the selected feature's exposure, then focus
            zb, n, how = fiducials.focus_auto(self.g, first=True, say=self.say, what="Focus button", feature=feature)
            return "best Z %.4f (%d images, %s)" % (zb, n, {"steps": "stepping", "sweep": "careful sweep"}.get(
                how, "nothing in view to focus on: Z kept"))
        self.submit("focus", run)

    def calibrate(self):
        if messagebox.askyesno("Calibrate camera",
                               "Center ONE fiducial first. The gantry visits a 3x3 grid of 0.1 mm steps "
                               "and returns.\n\nIf the fit RMS is 5 um or less, the result REPLACES the "
                               "current calibration (TTU's LabVIEW calibration, 0.442 um/px). Continue?"):
            feature = self.feature.get()

            def run():
                # simulated runs must never overwrite the real fiducial_vision calibration.json
                cal, resid = fiducials.calibrate(self.g, feature, save=not self.g.is_simulated)
                self.cal = cal
                return cal.summary()
            self.submit("calibrate", run)

    def record(self):
        lbl = self.label.get().strip() or "point"
        feature = self.feature.get()
        self.submit("record", lambda: fiducials.record(self.g, lbl, feature=feature))

    def _tray_session(self):
        """The measuring session for the chosen tray (a new one when the tray changes)."""
        tray_id = self.tray.get()
        tray_id = str(tray_id)
        if tray_id not in self.tray_sessions:
            # the tray fiducials are always the tray circle (independent of the Fiducials dropdown)
            self.tray_sessions[tray_id] = tray.TraySession(tray_id, cal=self.cal, say=self.say)
        self.session = self.tray_sessions[tray_id]
        self.session.cal = self.cal
        return self.session

    def _fid_state(self, s, name):
        """A fiducial's (or "ID": the part's ID) box, in the positions' colours (operator 2026-12-04):
        green recorded (read), flashing green measured now, orange the run waits for help with it,
        blue still to do, grey no part."""
        if s is None:
            return "off"
        if name == "ID":
            key = "hexaboard_id" if "hexaboard" in str(s.kind).lower() else "sensor_id"
            done = bool(s.result and (s.result.get(key) or {}).get("id"))
        else:
            done = name in s.measured
        if done:
            return "done"
        ctx = self.help_ctx
        if self.op_waiting and ctx is not None and ctx["session"] is s and ctx["fiducial"] == name:
            return "stopped"
        if self.measuring is s and getattr(s, "now_fid", None) == name:
            return "busy" if int(time.time() * 2) % 2 == 0 else "busy_off"
        return "todo"

    def _paint_fid(self, w, s, name):
        state = self._fid_state(s, name)
        text = name + {"done": "  " + chr(0x2713), "stopped": "  !"}.get(state, "")
        if getattr(w, "page_state", None) != state or w.cget("text") != text:
            self._paint_chip(w, state, text)

    def _show_tray_records(self):
        s = self.session
        for name, lbl in self.tray_rec.items():
            lbl.configure(text=self._rec_text(s, name))
            if name in getattr(self, "tray_chips", {}):
                self._paint_fid(self.tray_chips[name], s, name)
        self._finish_state(getattr(self, "tray_finish", None), s)

    def tray_step(self, step, name):
        """One tray step from its button: go_to / align / record a fiducial, or compute."""
        if not self.tray.get():
            return
        try:
            s = self._tray_session()
        except Exception as e:
            self.say("tray: %s" % e)
            return
        save = not self.g.is_simulated                 # simulated runs are not saved with real results

        def run():
            if step == "compute":
                r = s.compute(self.g, save=save)
                for line in tray.summary(r).splitlines():
                    self.say(line)
                return r.get("saved_to", "not saved")
            if step == "record":
                return "X %.4f Y %.4f Z %.4f" % tuple(self._record(s, name))
            getattr(s, step)(self.g, name)
        self.submit("tray %s %s%s" % (s.tray, step.replace("_", " "), "" if name is None else " " + name), run)

    def _record(self, s, name, strict=False):
        """Worker thread: Record with the detection check; if the fiducial is not detected at
        all (e.g. the detector does not work on this mark yet), offer to record by eye.
        strict (Measure all): refused when it is clearly another fiducial (FiducialSession.record)."""
        try:
            return s.record(self.g, name, strict=strict)
        except StepError as e:
            if "not found" not in str(e) or self.g.dry_run:
                raise
            p = self.g.positions()
            text = NL.join(["%s was not detected in the image." % name,
                            "Only if you centered it on the crosshair by eye, record this position:",
                            "", format_waypoints([("here", p, "")])])
            if not self._ask_from_worker("Record %s by eye?" % name, text, ok_text="Record"):
                raise
            return s.record(self.g, name, manual=True)

    def _say_kept(self, s, todo, kept):
        if kept:
            self.say("%s: keeping %s (recorded by hand: %s); auto: %s. Clear a row to measure it again."
                     % (s.label, ", ".join(kept), ", ".join("%s %s%s" % (n, s.recorded_at.get(n, "?"),
                                                                           " by eye" if n in s.manual else "")
                                                             for n in kept),
                        ", ".join(todo) if todo else "nothing (all recorded): Compute only"))
        else:
            self.say("%s: measuring %s" % (s.label, ", ".join(todo)))

    def measure_tray(self):
        """Measure all (auto): Go to, Align, Record for TF then BF, then Compute. Every motion is
        shown and confirmed; it stops at the first problem, and the step buttons continue from there."""
        if not self.tray.get():
            return
        try:
            s = self._tray_session()
        except Exception as e:
            self.say("tray: %s" % e)
            return
        save = not self.g.is_simulated

        if self.busy:                              # before touching the session
            self.say("busy - wait or ABORT")
            return
        def run():
            self.env_at_start("measure tray %s" % s.tray)
            return self._measure_tray_work(s, save).get("saved_to", "not saved")
        self.submit("measure tray %s" % s.tray, run)

    # ---- Measure all for every ticked position (operator 2026-12-03: what the assembly run measures
    # first, and what Gary's measure-only runs did, in one button): the Run panel's ticked positions
    def _ticked(self, what):
        """UI thread: the Run panel's ticked positions, each with its assembly tray (what "tray") or
        component tray (what "part"); raises when none is ticked or one is missing."""
        targets = self._targets("asm", check=False)
        if not targets:
            raise ValueError("no position ticked in the Run panel")
        key, name = ("tray", "assembly tray") if what == "tray" else ("comp_tray", "component tray")
        miss = ["slot %d pos %d" % (t["slot"], t["pos"]) for t in targets if not t[key]]
        if miss:
            raise ValueError("%s: no %s chosen in the Run panel" % (", ".join(miss), name))
        return targets

    def _measure_each(self, items):
        """Worker: each (name, fn) in turn; one that fails is reported and the next one measured,
        unless the gantry is no longer armed (ABORT): then it stops. Returns the summary."""
        out = []
        for name, fn in items:
            try:
                r = fn()
                out.append("%s: done%s" % (name, " (%s)" % r if isinstance(r, str) and r else ""))
            except Exception as e:                    # noqa: BLE001 - reported, the next one measured
                if not self.g.armed:
                    raise
                self.say("measure all: %s FAILED: %s" % (name, e))
                out.append("%s: FAILED (%s)" % (name, e))
        return "; ".join(out)

    @staticmethod
    def _trays_by_slot(targets):
        """The assembly trays of these positions in table order: slot 1's first, then slot 2's
        (operator 2026-12-06: left to right, whatever the tray numbers; was by tray number)."""
        out = []
        for t in sorted(targets, key=lambda t: (int(t["slot"]), int(t["pos"]))):
            if t["tray"] not in out:
                out.append(t["tray"])
        return out

    def measure_all_trays(self):
        """Measure all (auto) of every assembly tray the ticked positions use: their slots' trays
        held down, then each tray measured (webcam first, then the microscope), as the assembly run."""
        try:
            targets = self._ticked("tray")
        except Exception as e:
            self.say("tray: %s" % e)
            return
        if self.busy:
            self.say("busy - wait or ABORT")
            return
        save = not self.g.is_simulated
        trays = self._trays_by_slot(targets)
        slots = sorted({t["slot"] for t in targets})

        def run():
            self.env_at_start("measure trays %s" % ", ".join(trays))
            for sl in slots:                           # nothing moves on the trays while measured
                pickplace.hold_trays(self.g, sl, say=self.say)
            return self._measure_each([("tray %s" % tid, lambda tid=tid: self._measure_tray_work(
                self._tray_session_id(tid), save) and None) for tid in trays])
        self.submit("measure trays %s" % ", ".join(trays), run)

    def measure_all_parts(self):
        """Measure all (auto) of the part at every ticked position (the Run panel's type: its part,
        on the slot's component tray): the trays and the parts held down, then each part measured
        (webcam first, the 4 fiducials, the ID), as the assembly run."""
        typ = self.asm_type.get()
        try:
            if typ not in assembly.COMPONENT_KIND:
                raise ValueError("choose the type in the Run panel first")
            targets = self._ticked("part")
            parts = [(t, self._asm_part(typ, t)) for t in targets]
        except Exception as e:
            self.say("component: %s" % e)
            return
        if self.busy:
            self.say("busy - wait or ABORT")
            return
        save = not self.g.is_simulated
        axis = self.comp_id_axis.get() or components.ID_SCAN["axis"]
        names = ", ".join(s.label for _, s in parts)

        def run():
            self.env_at_start("measure %s" % names)
            for sl in sorted({t["slot"] for t, _ in parts}):
                pickplace.hold_trays(self.g, sl, say=self.say)
            for t, _ in parts:
                pickplace.hold_component(self.g, pickplace.line(t["slot"], t["pos"]), say=self.say,
                                         kind=assembly.COMPONENT_KIND[typ])
            return self._measure_each([("%s (slot %d pos %d)" % (s.label, t["slot"], t["pos"]),
                                        lambda s=s: self._measure_comp_work(s, save, axis)) for t, s in parts])
        self.submit("measure %s" % names, run)

    def _webcam_tray_guess(self, s):
        """Worker: the webcam's look at the tray's TF and BF before the microscope (operator
        2026-11-24): what it finds becomes their start positions (s.guess, 2 look-around rings).
        Never in the way: no calibration, nothing found or a webcam problem -> the last record."""
        if self.wc_cal is None or self.g.dry_run:
            return None
        marks = {n: s.last[n][:3] for n in s.NAMES if n in s.last}
        try:
            found = webcam.locate_marks(self.g, self._webcam(), self.wc_cal, marks, xlim=self._xlim(), say=self.say,
                                        head_z=self._refine_z("tray"),
                                        key=None if self.g.is_simulated else "tray %s" % s.tray)
        except (webcam.WebcamError, OSError) as e:
            self.say("%s: webcam: %s; starting from the last record" % (s.label, e))
            return None
        if not found:
            self.say("%s: the webcam found neither mark: starting from the last record" % s.label)
            return None
        s.webcam_raw = {n: list(found[n]["xy"][:2]) for n in found}   # before the learned correction
        s.guess = {}
        for n in s.NAMES:
            if n not in found:
                s.guess[n] = list(s.last[n])
                continue
            bx, by, k = (0.0, 0.0, 0) if self.g.is_simulated else webcam.tray_bias("tray %s %s" % (s.tray, n))
            if not self.g.is_simulated and not (bx or by):      # a tray new to the webcam (2026-12-10)
                bx, by, others = webcam.tray_bias_from_others("tray %s %s" % (s.tray, n))
                if others:
                    self.say("%s %s: %d run(s) of its own (3 needed): webcam guess corrected by the other "
                             "trays' %s error (%+.2f, %+.2f) mm, median of %d trays" % (s.label, n, k, n, bx, by, others))
                k = 0
            s.guess[n] = [found[n]["xy"][0] + bx, found[n]["xy"][1] + by, s.last[n][2]]
            if k and (bx or by):                   # the webcam's usual error on this mark (2026-12-04)
                self.say("%s %s: webcam guess corrected by its usual error here (%+.2f, %+.2f) mm, median of %d"
                         % (s.label, n, bx, by, k))
        s.guess_from = "webcam"
        s.own_guess = set(found)               # each mark found in its own picture: not shifted by the other's
        s.webcam_found = found                 # kept: with the measured TF, an observation for the camera
        return found

    def _show_tab(self, text):
        """UI thread: bring the tab called `text` to the front."""
        for t in self.tabs.tabs():
            if self.tabs.tab(t, "text") == text:
                self.tabs.select(t)
                return

    def _follow(self, tab, select=None):
        """Worker: the run's step on screen (operator 2026-12-06: the panel follows the run by
        itself): its tab, then its page (select, a UI-thread call, e.g. _op_select_comp). The
        operator may look at other tabs meanwhile; the next step switches again."""
        def ui():
            try:
                self._show_tab(tab)
                if select is not None:
                    select()
            except Exception as e:
                self.say("could not show the %s tab: %s" % (tab, e))
        self.ui_calls.put(ui)

    def _run_stage(self, what, p=None):
        """Worker, from assembly.run_many: the glue starts ("glue") or a position's pick and place
        ("pick and place"): its tab to the front."""
        self._follow({"glue": "Dispense", "pick and place": "Pick & place"}.get(what, "Pick & place"))

    def _op_select_tray(self, s):
        """UI thread: the Assembly tray tab on this tray (the operator's Align / Record act on it)."""
        try:
            self._show_tab("Assembly tray")
            self.tray.set(str(s.tray))
            self.show_tray(quiet=True)
        except Exception as e:
            self.say("operator control: could not show tray %s: %s" % (s.tray, e))

    def _op_select_comp(self, s):
        """UI thread: the Component tab on this part (the operator's Align / Record act on it)."""
        try:
            self._show_tab("Component")
            self.comp_kind.set(s.kind)
            self.show_comp(quiet=True)
            self.comp_tray.set(str(s.tray))
            self.comp_slot.set(str(s.slot + 1))
            self.show_comp(quiet=True)
        except Exception as e:
            self.say("operator control: could not show %s: %s" % (s.label, e))

    def _tray_session_id(self, tid):
        """The measuring session of tray tid (made when needed), without switching the tab to it."""
        tid = str(tid)
        if tid not in self.tray_sessions:
            self.tray_sessions[tid] = tray.TraySession(tid, cal=self.cal, say=self.say)
        self.tray_sessions[tid].cal = self.cal
        return self.tray_sessions[tid]

    def _measure_tray_work(self, s, save):
        """Worker: Measure all of a tray: Go to, Align, Record for TF then BF, then Compute (its
        page button flashing meanwhile)."""
        return self._measuring(s, self._measure_tray_steps, s, save)

    def _measuring(self, s, fn, *a):
        """Worker: fn(*a) with s as what is being measured now (the page buttons' colours)."""
        self.measuring = s
        try:
            return fn(*a)
        finally:
            self.measuring = None
            s.now_fid = None                       # the fiducial (or "ID") measured now: its box flashes
            self.ui_calls.put(self._pages_refresh)

    def _measure_tray_steps(self, s, save):
        self._follow("Assembly tray", lambda: self._op_select_tray(s))   # the panel follows the run
        self._show_run_feature(s.feature)
        todo, kept = s.start_measure_all()
        self._say_kept(s, todo, kept)
        s.interrupt = self.op_control.is_set          # Pause stops a look-around (2026-11-25)
        skip, self._tray_webcam_off = getattr(self, "_tray_webcam_off", False), False
        if not s.measured and not s.guess and webcam.TRACK.get("tray_before_measure", True) and not skip:
            self._webcam_tray_guess(s)             # where TF and BF are now, from the webcam (2026-11-24)
        sel = lambda: self._op_select_tray(s)
        for name in todo:
            self._op_wait(select=sel)              # Pause pressed: wait here
            if name in s.measured:                 # recorded by the operator meanwhile
                continue
            s.now_fid = name
            s.go_to(self.g, name, strict=True)
            if self._align_or_operator(s, name, sel):
                s.record(self.g, name, strict=True)
        r = s.compute(self.g, save=save)
        for line in tray.summary(r).splitlines():
            self.say(line)
        found = getattr(s, "webcam_found", None)
        if found and "TF" in found and not self.g.is_simulated and "TF" in s.measured:
            # TF only: the template's point is on TF's V; BF's is ~0.6 mm off it (2026-11-24)
            webcam.add_observations([{"head": list(found["TF"]["head"]) + [float(found["TF"].get("head_z", 0.0))], "world": [float(x) for x in s.measured["TF"][:3]],
                                      "px": found["TF"]["px"], "group": "tray %s TF" % s.tray,
                                      "file": datetime.datetime.now().strftime("%Y%m%d_%H%M%S")}])
        raw = getattr(s, "webcam_raw", None) or {}
        if found and not self.g.is_simulated:      # learn the webcam's error on each mark (2026-12-04)
            for n in raw:
                if n in s.measured:
                    webcam.add_tray_bias("tray %s %s" % (s.tray, n), s.measured[n][0] - raw[n][0],
                                         s.measured[n][1] - raw[n][1])
        s.webcam_found = None
        s.webcam_raw = None
        return r

    # ------------------------------------------------------------------ dispense (Module LD Full)
    def _disp_tray_result(self, tid):
        """Tray tid's TF/BF measurement from THIS session (Assembly tray tab: TF and BF
        recorded, then Finish & save; or measured at the start of a run). Saved files from
        earlier sessions are not used: the trays are reseated, so they are measured again."""
        tid = str(tid)
        s = self.tray_sessions.get(tid)
        if s is None or not s.result or "centers" not in s.result:
            missing = s.missing() if s is not None else list(tray.TraySession.NAMES)
            raise dispense.DispenseError(
                "tray %s is not measured yet: on the Assembly tray tab %sthen Finish & save"
                % (tid, "record %s, " % " and ".join(missing) if missing else ""))
        return s.result

    def _disp_settings(self):
        """UI thread: (pattern, ticked positions, clearance, measure first) of the Dispense tab;
        raises on a missing type, no position, a wrong thickness..."""
        if not self.disp_type.get():
            dispense.plan(None, 0, None, pattern="")           # raises: choose the assembly type first
        targets = self._targets("disp")
        try:
            clear = float(self.disp_clear.get().strip() or 0)
        except ValueError:
            raise dispense.DispenseError("the extra clearance must be a number (0 = LabVIEW)")
        return self.disp_type.get(), targets, clear, bool(self.disp_measure.get())

    def _disp_plans(self, pattern, targets, clear):
        """One dispense plan per position, from this session's tray measurements."""
        return [dispense.plan(self._disp_tray_result(t["tray"]), t["pos"], t["thickness"], pattern=pattern,
                              clearance_mm=clear, z_up_sign=self.g.cfg.z_up_sign,
                              allow_unmeasured=self.g.dry_run or self.g.is_simulated, silicon=t["silicon"],
                              slot=t["slot"]) for t in targets]

    def dispense_show(self, quiet=False):
        try:
            pattern, targets, clear, measure = self._disp_settings()
            if measure:
                text = ["%s on %s" % (pattern, ", ".join("slot %d pos %d" % (t["slot"], t["pos"]) for t in targets)),
                        "at the start: measure tray%s %s (TF, BF)" % (
                            "s" if len({t["tray"] for t in targets}) > 1 else "",
                            " and ".join(self._trays_by_slot(targets)))]
                try:                                   # what this session's measurements give (if any)
                    plans = self._disp_plans(pattern, targets, clear)
                    text += ["%s: glue Z %.3f (now)" % (dispense.where(p), p["glue_z"]) for p in plans]
                except Exception:
                    pass
            else:
                plans = self._disp_plans(pattern, targets, clear)
                text = ["%s: glue Z %.3f  wait Z %.3f  pressure %g  (tray measured %s)"
                        % (dispense.where(p), p["glue_z"], p["wait_z"], p["settings"]["line_pressure"],
                           p["tray_time"][11:]) for p in plans]
        except Exception as e:
            self.disp_info.configure(text=str(e))
            if not quiet:
                self.say("dispense: %s" % e)
            return
        self.disp_info.configure(text=NL.join(text))
        if not quiet:
            for line in text:
                self.say("dispense: " + line)
            if not measure:
                for p in plans:
                    for line in dispense.describe(p).splitlines():
                        self.say("dispense: " + line)

    def dispenser_check(self):
        """Read-only: talk to the Ultimus and show what it reports (no glue, no settings changed)."""
        def run():
            r = self.g.dispenser_check()
            self.say("dispenser: answers on %s" % self.g.cfg.dispenser_port)
            self.say("dispenser: parameters %r%s" % (r["params"], "" if r["pressure"] is None
                                                      else "  -> pressure %g" % r["pressure"]))
            self.say("dispenser: alarm options %r" % r["alarms"])
            self.say("dispenser: check on its display that the mode is STEADY (pygantry starts and stops "
                     "the glue with the same toggle command, like LabVIEW) and that it is not dispensing now")
            return "ok" if r["pressure"] is None else "pressure %g" % r["pressure"]
        self.submit("dispenser check", run)

    def _dsp_paint(self):
        g = self.g
        if g.dispenser is None:
            txt = "dispenser: NOT CONNECTED (%s busy at start? close LabVIEW / other pygantry, restart)" % \
                  g.cfg.dispenser_port
        else:
            txt = "dispenser: connected on %s   glue: %s (as pygantry commanded it)" % (
                g.cfg.dispenser_port, "ON" if g.dispensing else "off")
        self.dsp_state.configure(text=txt)

    def dsp_set_pressure(self):
        try:
            v = float(self.dsp_pressure.get())
        except ValueError:
            self.say("dispenser: pressure must be a number")
            return
        def run():
            self.g.set_pressure(v)
            return "pressure %g sent (PS %04d)" % (v, int(round(10 * v)))
        self.submit("dispenser set pressure", run)

    def dsp_glue(self, on):
        g = self.g
        if on:
            def run():
                if g.dispensing:
                    return "already ON (pygantry started it)"
                g.toggle_dispense()
                return "glue ON"
            self.submit("dispenser glue ON", run)
        else:
            # stopping must work even while another job runs, and without Arm
            try:
                if not g.dispensing:
                    self.say("dispenser: pygantry did not start the glue; if the unit is dispensing, use Toggle (DI)")
                    return
                g.dispense_off()
                self.say("dispenser: glue OFF")
            except Exception as e:
                self.say("dispenser glue OFF FAILED: %s" % e)

    def dsp_shot_run(self):
        try:
            ms = float(self.dsp_shot.get())
        except ValueError:
            self.say("dispenser: shot ms must be a number")
            return
        if not 0 < ms <= 10000:
            self.say("dispenser: shot must be 1..10000 ms")
            return
        g = self.g

        def run():
            if g.dispensing:
                return "glue is already ON: press Glue OFF first"
            g.toggle_dispense()
            try:
                if not g.dry_run:
                    time.sleep(ms / 1000.0)
            finally:
                g.dispense_off()
            return "shot of %g ms" % ms
        self.submit("dispenser shot", run)

    def dsp_toggle(self):
        g = self.g

        def run():
            if not g._require_armed("dispense toggle"):
                return g._plan("toggle_dispense",)
            g._require_dispenser()
            with g._disp_lock:
                g.dispenser.toggle_dispense()
            g.log.warning("dispenser: raw toggle (DI) sent; pygantry's glue state is unchanged (%s)",
                          "ON" if g.dispensing else "off")
            return "DI sent"
        self.submit("dispenser toggle", run)

    def dispense_stop(self):
        self.disp_stop_flag = True
        self.say("dispense: will stop before the next line")

    def dispense_run(self):
        """Dispense on every ticked position (operator 2026-11-24): measure their trays (when
        ticked), Secure syringe, the glue on each position, Remove syringe."""
        try:
            pattern, targets, clear, measure = self._disp_settings()
            if not measure:
                self._disp_plans(pattern, targets, clear)      # every tray measured in this session
        except Exception as e:
            self.say("dispense: %s" % e)
            self.disp_info.configure(text=str(e))
            return
        if self.g.dispenser is None and not self.g.dry_run:
            self.say("dispense: the dispenser is NOT CONNECTED (COM port busy at start): restart pygantry "
                     "with LabVIEW closed")
            return
        self.disp_stop_flag = False
        ask = lambda title, text: self._ask_from_worker(title, text, ok_text="OK")
        save = not self.g.is_simulated
        names = ", ".join("slot %d pos %d" % (t["slot"], t["pos"]) for t in targets)
        ids = self._db_ids()                       # the DB record's names now (the glue pictures' folders)

        def run():
            self.env_at_start("dispense")
            if measure:
                for tid in self._trays_by_slot(targets):
                    self._run_pause("measuring tray %s" % tid)
                    if self.disp_stop_flag:
                        raise dispense.DispenseError("stopped by the operator before measuring tray %s" % tid)
                    self.say("dispense: measuring tray %s" % tid)
                    self._measure_tray_work(self._tray_session_id(tid), save)
            plans = self._disp_plans(pattern, targets, clear)
            for p in plans:
                self.g.log.info("DISPENSE plan %s: %s", dispense.where(p), dispense.describe(p).replace(NL, " | "))
            now, env = datetime.datetime.now(), self.env_last   # the DB record: the assembly starts with the glue
            self.ui_calls.put(lambda: self._db_auto(begin=now, env=env))
            self._run_pause("the glue")
            self._follow("Dispense")
            dispense.run_many(self.g, plans, say=self.say, stop=lambda: self.disp_stop_flag, ask=ask,
                              pause=self._run_pause)
            self._glue_pictures(plans, pattern, ids)   # after Remove syringe (2026-12-06)
            return "glue on %s" % names
        self.submit("dispense %s GLUE" % names, run)

    # ------------------------------------------------------------------ pick and place (module)
    def _pp_measured(self):
        """{label: ComponentSession} of components measured in this session."""
        out = {}
        for (kind, tid, slot), s in self.comp_sessions.items():
            if s.result and "center" in s.result:
                out["%s, tray %s pos %d" % (kind, tid, slot + 1)] = s
        return out

    def _pp_refresh(self):
        if hasattr(self, "pp_where"):
            self.pp_where.configure(text="slot %s, position %s, assembly tray %s, thickness %s mm   (the Run panel: "
                                         "now working on)" % (self.pp_slot.get(), self.pp_position.get(),
                                                               self.pp_tray.get() or "-", self.pp_thick.get().strip() or "-"))
        pos = int(self.pp_position.get() or 1)
        labels = [k for k, s in self._pp_measured().items() if pickplace.component_pos(s.result) == pos]
        self.pp_comp.configure(values=labels)
        if self.pp_comp.get() not in labels:
            self.pp_comp.set(labels[-1] if labels else "")
        self._pp_apply_pairing()

    def comp_vacuum_on(self, tab):
        """The slot's two trays held down and the chosen position's component vacuum ON, each
        waiting for its seal (no motion); a hexaboard's line (the Run panel's type) ON without the
        seal check (operator 2026-12-04)."""
        try:
            if tab == "pp":
                pairs = [(int(self.pp_slot.get() or 1), int(self.pp_position.get() or 1))]
            else:                                  # Assembly: every ticked position
                pairs = [(t["slot"], t["pos"]) for t in self._targets("asm", check=False)]
                if not pairs:
                    raise ValueError("tick at least one position")
            lines = [pickplace.line(s, p) for s, p in pairs]
        except (ValueError, pickplace.PickPlaceError) as e:
            self.say("vacuum: %s" % e)
            return
        slots = sorted({s for s, _ in pairs})
        kind = self._run_part_kind()

        def run():
            for sl in slots:
                pickplace.hold_trays(self.g, sl, say=self.say)
            for n in lines:
                pickplace.hold_component(self.g, n, say=self.say, kind=kind)
            return True
        self.submit("vacuum ON: trays of slot %s, component line %s" % (
            " and ".join(map(str, slots)), ", ".join(map(str, lines))), run)

    def _pp_selection(self):
        """pickplace.selection() for the chosen slot, position, part and assembly tray."""
        s = self._pp_measured().get(self.pp_comp.get())
        return pickplace.selection(int(self.pp_slot.get() or 1), int(self.pp_position.get() or 1),
                                   s.result if s is not None else None, assembly_tray=self.pp_tray.get())

    def _pp_apply_pairing(self):
        """Show what the chosen slot and position use: PUT fixture row, vacuum lines; warnings."""
        try:
            sel = self._pp_selection()
        except pickplace.PickPlaceError as e:
            self.pp_pairing.configure(text="!! " + str(e), foreground=TX_WARN)
            return
        part = "" if self.pp_comp.get() else "  (no part measured at position %d yet)" % sel["pos"]
        text = ("slot %d position %d: PUT fixture row %d, component vacuum line %d, assembly o-ring line %d%s"
                % (sel["slot"], sel["pos"], sel["put_row"], sel["comp_line"], sel["ring_line"], part))
        for w in sel["warnings"]:
            text += NL + "!! " + w
        self.pp_pairing.configure(text=text, foreground=TX_WARN if sel["warnings"] else "")

    def _pp_inputs(self):
        self._pp_refresh()
        s = self._pp_measured().get(self.pp_comp.get())
        comp = s.result if s is not None else None
        tid = str(self.pp_tray.get())
        ts = self.tray_sessions.get(tid)
        tr = ts.result if ts is not None and ts.result and "centers" in ts.result else None
        return comp, tr, self.pp_thick.get()

    def pp_show(self):
        try:
            comp, tr, thick = self._pp_inputs()
            sel = self._pp_selection()
            lines = ["PUT position %d of slot %d (fixture row %d): target %s"
                     % (sel["pos"], sel["slot"], sel["put_row"],
                        self._pp_with_start(pickplace.put_target(sel["put_row"]), "put"))]
            lines += ["!! " + w for w in sel["warnings"]]
            lines.append("part: " + (self._pp_with_start(pickplace.component_target(comp), "comp") if comp else
                                     "not measured yet (Component tab: 4 fiducials, Finish & save)"))
            if tr is None:
                lines.append("tray %s: not measured yet (Assembly tray tab: TF, BF, Finish & save)" % self.pp_tray.get())
            else:
                lines.append("place: " + self._pp_with_start(pickplace.place_target(
                    tr, sel["pos"], thick, pattern=self._pp_pattern(), z_up_sign=self.g.cfg.z_up_sign,
                    allow_unmeasured=self.g.dry_run or self.g.is_simulated), "place"))
        except Exception as e:
            lines = [str(e)]
        self.pp_info.configure(text=NL.join(lines))
        for line in lines:
            self.say("pick&place: " + line)

    def _run_part_kind(self):
        """The part on the component trays, by the Run panel's type (Module: hexaboards, Protomodule:
        silicons); None when no type is chosen (then the component vacuum waits for its seal)."""
        return assembly.COMPONENT_KIND.get(self.run_type.get() or "")

    def _pp_pattern(self):
        """The tray corrections' pattern: the Run panel's assembly type (2026-12-04: the tab used the
        module's on a protomodule run, 20 um in X on tray 3 pos 2)."""
        return self.run_type.get() or "Module LD Full"

    def _pp_start(self, key):
        """The typed start Z for a step (float), or None (blank: LabVIEW's height)."""
        v = self.pp_startz[key].get().strip()
        return float(v) if v else None

    def _pp_with_start(self, t, key):
        """The target as text, with the Z where lowering actually starts (typed or the default)."""
        z = self._pp_start(key)
        if z is None:
            z = pickplace.default_start_z(t[2], self.g.cfg.z_up_sign)
            return _xyzu([t[0], t[1], z, t[3]])
        return _xyzu([t[0], t[1], z, t[3]]) + "  (typed Z)"

    def pp_step(self, which):
        try:
            comp, tr, thick = self._pp_inputs()
        except Exception as e:
            self.say("pick&place: %s" % e)
            return
        g = self.g
        try:
            sel = self._pp_selection()
        except pickplace.PickPlaceError as e:
            self.say("pick&place: %s" % e)
            return
        slot, pos, put, vac = sel["slot"], sel["pos"], sel["put_row"], sel["comp_line"]
        for w in sel["warnings"]:
            self.say("pick&place: WARNING " + w)
        if which in ("comp", "place", "all") and comp is None:
            self.say("pick&place: no part measured at position %d: Component tab, 4 fiducials, then Compute "
                     "center" % pos)
            return
        # the silicon center check takes the camera down to the fiducials' height: never with a PUT on the
        # head (2026-12-04: Run 1-2-3 checked silicon 101276 again with PUT 2 on and drove it into the part).
        # Done after measuring; if not, Run 1-2-3 does it before the PUT pick-up, and Pick up part refuses.
        check_first = (which in ("comp", "all") and components.is_sensor(comp)
                       and not (comp.get("center_check") or {}).get("ok"))
        if check_first and which == "comp":
            self.say("pick&place: the silicon center check is not done yet, and it cannot be done with a PUT on "
                     "the head: Run 1-2-3 (it checks before picking up the PUT), or the Component tab first")
            return
        pattern = self._pp_pattern()
        unmeasured_ok = g.dry_run or g.is_simulated
        if which in ("place", "all") and tr is None:
            self.say("pick&place: tray %s is not measured yet: Assembly tray tab, TF and BF, then Finish & save"
                     % self.pp_tray.get())
            return
        ask = lambda title, text: self._ask_from_worker(title, text, ok_text="OK")
        try:                                       # read in the UI thread, before the job starts
            z_put, z_comp, z_place = self._pp_start("put"), self._pp_start("comp"), self._pp_start("place")
        except ValueError:
            self.say("pick&place: a start Z must be a number (or blank for LabVIEW's)")
            return
        self._oring_stop("a pick and place step started")          # the last assembly is over (2026-12-10)

        def run():
            out = []
            self.env_at_start("pick&place %s" % which)
            key = (int(slot), int(pos))                # the tab's pick & place row (operator 2026-12-06)
            if which in ("place", "all"):
                g.pp_positions = dict(getattr(g, "pp_positions", None) or {})
                g.pp_positions[key] = "busy"
            try:
                if check_first:
                    components.check_center(g, comp, ask=ask, say=self.say)       # no PUT on the head yet
                if which in ("put", "all"):
                    out.append("PUT contact Z %.3f" % pickplace.pick_up_put(g, put, say=self.say, start_z=z_put))
                if which in ("comp", "all"):
                    out.append("part contact Z %.3f" % pickplace.pick_up_component(g, comp, vac, say=self.say,
                                                                                  ask=ask, start_z=z_comp))
                if which in ("place", "all"):
                    out.append("placed, contact Z %.3f" % pickplace.put_down(g, tr, pos, slot, thick, say=self.say,
                                                                              start_z=z_place, pattern=pattern,
                                                                              allow_unmeasured=unmeasured_ok))
                    g.pp_positions[key] = "done"
                    now = datetime.datetime.now()      # the DB record: placed = the assembly's end
                    self.ui_calls.put(lambda: self._db_auto(end=now))
            except BaseException:
                if (getattr(g, "pp_positions", None) or {}).get(key) == "busy":
                    g.pp_positions[key] = "stopped"
                raise
            return "; ".join(out)
        self.submit("pick&place %s" % which, run)

    # ------------------------------------------------------------------ defaults between tabs
    # ------------------------------------------------------------------ positions of a run
    TARGETS = ((1, 1), (1, 2), (2, 1), (2, 2))
    RUN_FILE = os.path.join(config.PYGANTRY_DIR, "out", "run.json")

    def _build_run_panel(self, parent, trays):
        """The run (operator 2026-11-25: one place, not chosen again on every tab): the assembly
        type, each table slot's assembly and component tray, the positions used (thickness,
        silicon) and the one worked on now. Dispense, Assembly, Pick & place and the DB record use
        it; the measurement tabs take the position worked on as their default."""
        box = ttk.LabelFrame(parent, text="Run", padding=(8, 2))
        box.grid(row=3, column=0, columnspan=2, sticky="ew", pady=(0, 4))
        head = ttk.Frame(box)
        head.pack(fill="x")
        ttk.Label(head, text="type").pack(side="left")
        # no default type: it sets the glue pattern and the pressure, so the operator chooses it
        # (2026-11-16: a protomodule was glued with the module's pattern and pressure)
        self.run_type = ttk.Combobox(head, values=list(assembly.COMPONENT_KIND), width=19, state="readonly")
        self.run_type.pack(side="left", padx=(4, 14))
        self.asm_type = self.disp_type = self.run_type        # the names the jobs and tests use
        ttk.Label(head, text="now working on:  slot", font=("Segoe UI", 9, "bold")).pack(side="left")
        self.pp_slot = ttk.Combobox(head, values=["1", "2"], width=3, state="readonly")
        self.pp_slot.set("1")
        self.pp_slot.pack(side="left", padx=(4, 8))
        ttk.Label(head, text="position", font=("Segoe UI", 9, "bold")).pack(side="left")
        self.pp_position = ttk.Combobox(head, values=["1", "2"], width=3, state="readonly")
        self.pp_position.set("1")
        self.pp_position.pack(side="left", padx=(4, 8))
        self.run_hide_btn = ttk.Button(head, text="Hide", width=6, command=self._run_toggle)
        self.run_hide_btn.pack(side="right")
        self.run_sum = ttk.Label(box, font=("Segoe UI", 8), justify="left")
        self.run_body = ttk.Frame(box)
        self.run_body.pack(fill="x")
        tg = self._targets_frame(self.run_body, "run", trays, comp=True)
        self.tg_run = self.tg_asm = self.tg_disp = tg
        self._targets_comp_trays("run")
        self.run_type.bind("<<ComboboxSelected>>", lambda e: self._run_type_changed())
        self.pp_slot.bind("<<ComboboxSelected>>", lambda e: self._run_now_changed("slot"))
        self.pp_position.bind("<<ComboboxSelected>>", lambda e: self._run_now_changed("pos"))

    @property
    def pp_tray(self):
        """The assembly tray of the slot worked on (the Run panel's field)."""
        return self.tg_run["tray"][int(self.pp_slot.get() or 1)]

    @property
    def pp_thick(self):
        """The thickness of the position worked on (the Run panel's field)."""
        return self.tg_run["thick"][(int(self.pp_slot.get() or 1), int(self.pp_position.get() or 1))]

    def _run_type_changed(self):
        self._targets_comp_trays("run")
        self.push_defaults("asm", "type")
        self._run_summary()
        self._run_save()

    def _run_now_changed(self, key):
        """The position worked on changed: the measurement tabs' and the DB form's default."""
        self.push_defaults("pp", key)
        if key == "slot":
            self.push_defaults("pp", "tray")
        self._run_summary()
        self._run_save()

    def _run_toggle(self):
        if self.run_body.winfo_manager():
            self.run_body.pack_forget()
            self.run_sum.pack(anchor="w")
            self.run_hide_btn.configure(text="Show")
        else:
            self.run_sum.pack_forget()
            self.run_body.pack(fill="x")
            self.run_hide_btn.configure(text="Hide")
        self._run_summary()

    def _run_keys(self):
        """The positions ticked in the Run panel: {(slot, pos)}."""
        tg = getattr(self, "tg_run", None)
        return {k for k in self.TARGETS if tg is not None and tg["use"][k].get()}

    def _comp_key(self):
        """The assembly position whose part the Component tab shows: its component tray is the
        slot's on the Run panel and its position the same; None for a part outside the run."""
        tg = getattr(self, "tg_run", None)
        if tg is None or not tg["ctray"]:
            return None
        hits = [k for k in self.TARGETS if tg["ctray"][k[0]].get() == self.comp_tray.get()
                and str(k[1]) == self.comp_slot.get()]
        if len(hits) > 1:                              # both slots on one component tray: the run's
            hits = [k for k in hits if k in self._run_keys()] or hits
        return hits[0] if hits else None

    def _page_state(self, used, done, busy):
        """A page button's state (_paint_chip): grey when not in the run, else flashing green while
        measured, green when measured, blue when still to measure (operator 2026-12-03)."""
        if not used:
            return "off"
        if busy:
            return "busy" if self._blink_on else "busy_off"
        return "done" if done else "todo"

    def _pages_style(self):
        """UI thread: the Component and Assembly tray tabs' page buttons' colours and marks."""
        used = self._run_keys()
        now = self.measuring
        kind = assembly.COMPONENT_KIND.get(self.run_type.get()) or self.comp_kind.get()     # the run's part
        measured = {(s.tray, s.slot + 1) for (k, tid, slot), s in self.comp_sessions.items()
                    if s.result and "center" in s.result and k == kind}
        tg = self.tg_run
        for k, b in self.comp_page_btns.items():
            ct = tg["ctray"][k[0]].get() if tg["ctray"] else ""
            done = (ct, k[1]) in measured
            busy = (isinstance(now, components.ComponentSession) and now.kind == kind
                    and (str(now.tray), now.slot + 1) == (ct, k[1]))
            self._paint_chip(b, self._page_state(k in used, done, busy),
                             "slot %d pos %d%s" % (k[0], k[1], "  " + chr(0x2713) if done else ""))
        for sl, b in self.tray_page_btns.items():
            t = tg["tray"][sl].get()
            s = self.tray_sessions.get(t) if t else None
            done = bool(s is not None and s.result)
            busy = isinstance(now, tray.TraySession) and bool(t) and str(now.tray) == t
            self._paint_chip(b, self._page_state(any(k[0] == sl for k in used), done, busy),
                             "slot %d: tray %s%s" % (sl, t or "-", "  " + chr(0x2713) if done else ""))

    def _blink_pages(self):
        """UI thread, every tick: the page button of what is being measured flashes (0.5 s)."""
        on = self.measuring is not None and int(time.time() * 2) % 2 == 0
        if on != self._blink_on or (self.measuring is not None) != self._blink_was:
            self._blink_on, self._blink_was = on, self.measuring is not None
            if hasattr(self, "comp_page_btns") and hasattr(self, "tg_run") and hasattr(self, "tray_page_btns"):
                self._pages_style()

    def _pages_refresh(self):
        """UI thread: the page buttons of the Component, Assembly tray and DB tabs: which one is
        shown, grey for positions (slots) the Run panel does not use (operator 2026-11-25); the
        colours: _pages_style."""
        if not hasattr(self, "comp_page_btns") or not hasattr(self, "tg_run") or not hasattr(self, "tray_page_btns"):
            return
        tg = self.tg_run
        key = self._comp_key()
        self.comp_page.set("%d:%d" % key if key else "")
        hit = [sl for sl in (1, 2) if tg["tray"][sl].get() and tg["tray"][sl].get() == self.tray.get()]
        self.tray_page.set(str(hit[0]) if hit else "")
        self._pages_style()                          # after the pages shown are set: those in bold
        if hasattr(self, "db_pos_btns"):
            self._db_tabs()

    def _comp_pick(self, key):
        """UI thread: the Component tab's page of an assembly position: the run's part type, the
        slot's component tray (Run panel), the position."""
        slot, pos = key
        kind = assembly.COMPONENT_KIND.get(self.run_type.get())
        if kind:
            self.comp_kind.set(kind)
        trays = components.tray_ids(self.comp_kind.get())
        ct = self.tg_run["ctray"][slot].get() if self.tg_run["ctray"] else ""
        if ct in trays:
            self.comp_tray.set(ct)
        else:
            self.say("slot %d: no component tray on the Run panel" % slot)
        self.comp_slot.set(str(pos))
        self.show_comp(quiet=True)

    def _tray_pick(self, slot):
        """UI thread: the Assembly tray tab's page of a table slot: its tray from the Run panel."""
        t = self.tg_run["tray"][slot].get()
        if t and t in self.tray.cget("values"):
            self.tray.set(t)
            self.show_tray(quiet=True)
        else:
            self.say("slot %d: no assembly tray on the Run panel" % slot)
            self._pages_refresh()

    def _run_summary(self):
        """One line for the hidden panel: the type, each slot's trays and positions."""
        self._pages_refresh()
        if not hasattr(self, "run_sum"):
            return
        tg = self.tg_run
        parts = []
        for slot in (1, 2):
            used = ["pos %d%s" % (pos, (" " + tg["thick"][(slot, pos)].get().strip() + " mm")
                                  if tg["thick"][(slot, pos)].get().strip() else "")
                    for pos in (1, 2) if tg["use"][(slot, pos)].get()]
            if used:
                parts.append("slot %d (tray %s, component tray %s): %s" % (
                    slot, tg["tray"][slot].get() or "-", tg["ctray"][slot].get() or "-", ", ".join(used)))
        self.run_sum.configure(text="%s  |  %s  |  now: slot %s position %s" % (
            self.run_type.get() or "no type", "; ".join(parts) or "no position ticked",
            self.pp_slot.get(), self.pp_position.get()))

    def _run_state(self):
        tg = self.tg_run
        return {"type": self.run_type.get(), "now": [self.pp_slot.get(), self.pp_position.get()],
                "trays": {str(k): w.get() for k, w in tg["tray"].items()},
                "comp_trays": {str(k): w.get() for k, w in tg["ctray"].items()},
                "positions": {"%d:%d" % k: {"use": bool(tg["use"][k].get()), "thickness": tg["thick"][k].get(),
                                            "silicon": tg["si"][k].get()} for k in self.TARGETS}}

    def _run_save(self):
        """The run as it is now, for the next start of the GUI (real gantry only)."""
        if self.g.is_simulated or getattr(self, "_run_loading", False) or not hasattr(self, "tg_run"):
            return
        try:
            os.makedirs(os.path.dirname(self.RUN_FILE), exist_ok=True)
            with open(self.RUN_FILE, "w") as f:
                json.dump(self._run_state(), f, indent=1)
        except OSError:
            pass

    def _run_load(self):
        """The run of the last session (real gantry only): what can still be chosen is set."""
        if self.g.is_simulated:
            return
        try:
            with open(self.RUN_FILE) as f:
                d = json.load(f)
        except (OSError, ValueError):
            return
        tg = self.tg_run
        self._run_loading = True
        try:
            def combo(w, v):
                if v not in (None, "") and str(v) in [str(x) for x in w.cget("values")]:
                    w.set(str(v))
            combo(self.run_type, d.get("type"))
            self._targets_comp_trays("run")
            for k, w in tg["tray"].items():
                combo(w, (d.get("trays") or {}).get(str(k)))
            for k, w in tg["ctray"].items():
                combo(w, (d.get("comp_trays") or {}).get(str(k)))
            for k in self.TARGETS:
                v = (d.get("positions") or {}).get("%d:%d" % k) or {}
                tg["use"][k].set(bool(v.get("use", k == (1, 1))))
                tg["thick"][k].delete(0, "end")
                tg["thick"][k].insert(0, str(v.get("thickness", "")))
                if v.get("silicon"):
                    tg["si"][k].set(str(v["silicon"]))
            now = d.get("now") or ["1", "1"]
            combo(self.pp_slot, now[0])
            combo(self.pp_position, now[1])
        finally:
            self._run_loading = False
        self._targets_changed("run")
        self.push_defaults("pp")

    def _targets_frame(self, parent, key, trays, comp):
        """The positions of a run (operator 2026-11-24: dispense / assemble several in one run):
        per table slot its assembly tray (and component tray), per position a tick, its
        thickness (mm) and silicon (um, under a module's glue: 120 / 200 / 300, default 300).
        Dispense and Assembly describe the same run: a change in one is copied to the other."""
        f = ttk.Frame(parent)
        f.pack(fill="x", pady=(4, 0))
        tg = {"tray": {}, "ctray": {}, "use": {}, "thick": {}, "si": {}}
        odd = [t for t in trays if pickplace.tray_slot_warning(t, 1) is None]
        even = [t for t in trays if pickplace.tray_slot_warning(t, 2) is None]
        for slot in (1, 2):
            # the two slots side by side (the Run panel stays three rows high)
            r, c0 = 0, (slot - 1) * 7
            if slot == 2:
                ttk.Separator(f, orient="vertical").grid(row=0, column=6, rowspan=3, sticky="ns", padx=10)
            # two input columns per slot, labels right-aligned (colour review 2026-12-04): the trays
            # above the thickness and silicon of each position
            ttk.Label(f, text="slot %d" % slot, font=("Segoe UI", 9, "bold")).grid(row=r, column=c0, sticky="w")
            ttk.Label(f, text="assembly tray").grid(row=r, column=c0 + 2, sticky="e")
            cb = ttk.Combobox(f, values=trays, width=4, state="readonly")
            first = self.tray.get() if (slot == 1 and self.tray.get() in odd) else ((odd if slot == 1 else even) or [""])[0]
            cb.set(first)
            cb.grid(row=r, column=c0 + 3, sticky="w", padx=(4, 8))
            cb.bind("<<ComboboxSelected>>", lambda e, k=key: self._targets_changed(k))
            tg["tray"][slot] = cb
            if comp:
                ttk.Label(f, text="component tray").grid(row=r, column=c0 + 4, sticky="e")
                cc = ttk.Combobox(f, values=[], width=5, state="readonly")
                cc.grid(row=r, column=c0 + 5, sticky="w", padx=(4, 0))
                cc.bind("<<ComboboxSelected>>", lambda e, k=key: self._targets_changed(k))
                tg["ctray"][slot] = cc
            r += 1
            for pos in (1, 2):
                var = tk.BooleanVar(value=(slot, pos) == (1, 1))
                ttk.Checkbutton(f, text="position %d" % pos, variable=var,
                                command=lambda k=key: self._targets_changed(k)).grid(row=r, column=c0, columnspan=2,
                                                                                    sticky="w", padx=(16, 0))
                ttk.Label(f, text="thickness mm").grid(row=r, column=c0 + 2, sticky="e")
                th = ttk.Entry(f, width=7)                     # no default: LabVIEW takes it from the DB
                th.grid(row=r, column=c0 + 3, sticky="w", padx=(4, 8))
                ttk.Label(f, text="silicon um").grid(row=r, column=c0 + 4, sticky="e")
                si = ttk.Combobox(f, values=[str(v) for v in dispense.SILICON_UM], width=5)
                si.set(str(dispense.SILICON_DEFAULT_UM))
                si.grid(row=r, column=c0 + 5, sticky="w", padx=(4, 0))
                for w in (th, si):
                    for ev in ("<FocusOut>", "<Return>"):
                        w.bind(ev, lambda e, k=key, sp=(slot, pos): self._targets_changed(k, sp))
                si.bind("<<ComboboxSelected>>", lambda e, k=key, sp=(slot, pos): self._targets_changed(k, sp))
                tg["use"][(slot, pos)], tg["thick"][(slot, pos)], tg["si"][(slot, pos)] = var, th, si
                r += 1
        return tg

    def _targets_comp_trays(self, key):
        """Component tray choices of each slot for the assembly type's part (odd trays: slot 1)."""
        tg = getattr(self, "tg_" + key, None)
        if tg is None or not tg["ctray"]:
            return
        kind = assembly.COMPONENT_KIND.get(self.asm_type.get()) if hasattr(self, "asm_type") else None
        trays = components.tray_ids(kind) if kind else []
        for slot, cc in tg["ctray"].items():
            fit = [t for t in trays if pickplace.tray_slot_warning(t, slot) is None]
            cc.configure(values=trays)
            if cc.get() not in trays:
                cc.set((fit or trays or [""])[0])

    def _targets_changed(self, key, sp=None):
        """A tick, tray, thickness or silicon changed on the Run panel: blank thicknesses of the
        ticked positions take the one just typed; each ticked position's DB record takes its trays
        and its silicon; the slot worked on passes its trays on to the measurement tabs."""
        tg = self.tg_run
        if sp is not None:
            v = tg["thick"][sp].get().strip()
            if v:
                for k, e in tg["thick"].items():
                    if k != sp and tg["use"][k].get() and not e.get().strip():
                        e.insert(0, v)
        if hasattr(self, "dbv"):
            for t in self._targets(key, check=False):
                vals = {"ass_tray_id": str(t["tray"])}
                if t.get("comp_tray"):
                    vals["comp_tray_id"] = str(t["comp_tray"])
                try:
                    um = int(float(t["silicon"]))
                except ValueError:
                    um = None
                if um in dbrecord.THICKNESS:
                    vals["sen_thickness"] = str(um)
                self._db_put((t["slot"], t["pos"]), vals)
        if hasattr(self, "tray"):
            self.push_defaults("pp", "tray")
        self._run_summary()
        self._run_save()

    def _targets(self, key, check=True):
        """The ticked positions: [{slot, pos, tray, comp_tray, thickness, silicon}] (slot, pos order).
        check: dispense.check_targets (raises on a missing tray, a wrong thickness...)."""
        tg = getattr(self, "tg_" + key)
        out = []
        for slot, pos in self.TARGETS:
            if not tg["use"][(slot, pos)].get():
                continue
            out.append({"slot": slot, "pos": pos, "tray": tg["tray"][slot].get(),
                        "comp_tray": tg["ctray"][slot].get() if tg["ctray"] else None,
                        "thickness": tg["thick"][(slot, pos)].get().strip(),
                        "silicon": tg["si"][(slot, pos)].get().strip()})
        if check:
            out = dispense.check_targets(out, need_comp_tray=(key == "asm"))
        return out

    def _targets_set(self, key, P):
        """A job's positions (operator 2026-11-24). P: positions "1:1,2:1" (slot:position; or slot
        and position for one), trays "1:3,2:4" (slot:assembly tray; or tray for all), comp_trays
        (the same, assembly only), thickness and silicon: one value for all, or "1:1=1.6,2:1=1.7"."""
        tg = getattr(self, "tg_" + key)
        if P.get("positions"):
            pairs = []
            for item in str(P["positions"]).replace(" ", "").split(","):
                try:
                    s, p = item.split(":")
                    pairs.append((int(s), int(p)))
                except ValueError:
                    raise ValueError("positions: slot:position pairs, e.g. 1:1,2:1 (got %r)" % item)
        elif P.get("slot") is not None or P.get("position") is not None:
            pairs = [(int(P.get("slot") or 1), int(P.get("position") or 1))]
        else:
            raise ValueError("positions (e.g. 1:1,2:1) or slot and position are required")
        for k in pairs:
            if k not in self.TARGETS:
                raise ValueError("slot %s position %s: both are 1 or 2" % k)

        def per(name, keys, conv=lambda x: x):
            v = P.get(name)
            if v is None or str(v).strip() == "":
                return {}
            v = str(v).replace(" ", "")
            if "=" not in v and ":" not in v:
                return {k: v for k in keys}
            out = {}
            for item in v.split(","):
                if "=" in item:
                    a, b = item.split("=")
                else:
                    a, b = item.split(":", 1)
                try:
                    out[conv(a)] = b
                except ValueError:
                    raise ValueError("%s: %r" % (name, item))
            return out

        slots = sorted({s for s, _ in pairs})
        trays = per("trays", slots, int) or per("tray", slots, int)
        ctrays = per("comp_trays", slots, int)
        sp = lambda a: tuple(int(x) for x in a.split(":"))
        thick = per("thickness", pairs, sp)
        si = per("silicon", pairs, sp)
        for slot, t in trays.items():
            self._set_combo(tg["tray"][slot], t, "slot %d assembly tray" % slot)
        for slot, t in ctrays.items():
            if tg["ctray"]:
                self._set_combo(tg["ctray"][slot], t, "slot %d component tray" % slot)
        for k in self.TARGETS:
            tg["use"][k].set(k in pairs)
        for k, v in thick.items():
            float(v)
            tg["thick"][k].delete(0, "end")
            tg["thick"][k].insert(0, v)
        for k, v in si.items():
            dispense.silicon_um("Module LD Full", v)        # raises on a wrong value
            tg["si"][k].set(v)
        missing = [k for k in pairs if not tg["thick"][k].get().strip()]
        if missing:
            raise ValueError("thickness is required (slot:position %s)" % ", ".join("%d:%d" % k for k in missing))
        self._targets_changed(key)

    def push_defaults(self, src, key=None):
        """Assembly, Dispense and Pick & place describe the same assembly: what one of them
        selects becomes the default of the others and of the measurement tabs (Assembly tray:
        the tray; Component: the part type, the position, a component tray of the table
        slot). Only defaults: every field can still be changed by hand. key ("type", "slot",
        "pos", "tray"): only that field is passed on (the operator changed it); None: all."""
        if src in ("asm", "disp"):                     # the first ticked position
            first = (self._targets(src, check=False) or [None])[0]
            typ = (self.asm_type if src == "asm" else self.disp_type).get()
            slot, pos, tid = ((str(first["slot"]), str(first["pos"]), str(first["tray"])) if first
                              else (None, None, None))
        elif src == "db":
            v = {k: x.get().strip() for k, x in self.dbv.items()}
            typ = (dbrecord.TAB_TYPE.get(v["ass_type"])
                   if (v["resolution"], v["geometry"]) == ("LD", "Full") else None)
            slot, pos, tid = v["slot"], v["pos"], v["ass_tray_id"]
        else:                                   # Pick & place: module only, no type chosen
            typ, slot, pos, tid = None, self.pp_slot.get(), self.pp_position.get(), self.pp_tray.get()
        if key is not None:
            typ, slot, pos, tid = (v if k == key else None for k, v in
                                   (("type", typ), ("slot", slot), ("pos", pos), ("tray", tid)))
        # (the slot's assembly tray: below, on that slot's own field of the Run panel)
        for w, v in ((self.asm_type, typ), (self.pp_slot, slot), (self.pp_position, pos), (self.tray, tid)):
            if v not in (None, "") and v in w.cget("values"):
                w.set(v)
        if slot in ("1", "2") and tid not in (None, ""):  # the slot's assembly tray on Dispense and Assembly
            for k in ("asm", "disp"):
                cb = getattr(self, "tg_" + k)["tray"][int(slot)]
                if tid in cb.cget("values"):
                    cb.set(tid)
        if typ:
            self._targets_comp_trays("asm")
        if hasattr(self, "dbv"):                       # the DB record tab
            if typ in dbrecord.ASSEMBLY_TYPE:
                self.dbv["ass_type"].set(dbrecord.ASSEMBLY_TYPE[typ])
                self.dbv["resolution"].set("LD")
                self.dbv["geometry"].set("Full")
            for k, v in (("slot", slot), ("pos", pos)) + ((("ass_tray_id", tid),) if src == "db" else ()):
                if v not in (None, ""):
                    self.dbv[k].set(str(v))
        # Component tab: the part of the assembly type, at the position, on a tray of the slot; with
        # no type passed on (a restart: the last run loaded), the Run panel's (operator 2026-12-04:
        # module -> hexaboard, protomodule -> silicon, not chosen by hand)
        run_typ = self.run_type.get() if key is None and hasattr(self, "run_type") else None
        kind = assembly.COMPONENT_KIND.get(typ or run_typ or "")
        if kind:
            self.comp_kind.set(kind)
        if pos in ("1", "2"):
            self.comp_slot.set(pos)
        if slot in ("1", "2"):
            trays = components.tray_ids(self.comp_kind.get())
            ct = self.tg_run["ctray"][int(slot)].get() if hasattr(self, "tg_run") else ""
            if ct in trays:                            # the Run panel's component tray of the slot
                self.comp_tray.set(ct)
            elif pickplace.tray_slot_warning(self.comp_tray.get(), slot) is not None or self.comp_tray.get() not in trays:
                fit = [t for t in trays if pickplace.tray_slot_warning(t, slot) is None]
                if fit:
                    self.comp_tray.set(fit[0])
        self.show_tray(quiet=True)
        self.show_comp(quiet=True)
        self._pp_refresh()
        self.asm_show(quiet=True)
        self.dispense_show(quiet=True)
        self._feature_for_tab()

    def _show_run_feature(self, feature):
        """Worker: the Fiducials dropdown, and so the microscope view's guide circle, shows the
        fiducial a run measures now (operator 2026-11-25: automatic runs left the silicon's guide
        on the hexaboard's FDs). The camera is not touched: the run sets its own."""
        def show():
            if feature in self.feature.cget("values") and self.feature.get() != feature:
                self.feature.set(feature)
        self.ui_calls.put(show)

    def _feature_for_tab(self):
        """The Fiducials dropdown (Detect, Center, Focus, Record) follows the measurement tab:
        the tray circle on Assembly tray, the part's own fiducial on Component. Other tabs
        leave it as it is; it can always be changed by hand."""
        try:
            tab = self.tabs.tab(self.tabs.select(), "text")
        except tk.TclError:
            return
        if tab == "Assembly tray":
            feat = "Assembly Tray Circle"                  # TraySession's feature
        elif tab == "Component":
            feat = components.TYPES.get(self.comp_kind.get(), {}).get("feature")
        else:
            return
        if feat and feat in self.feature.cget("values") and self.feature.get() != feat:
            self.feature.set(feat)
            self.camera_defaults()

    # ------------------------------------------------------------------ assembly (glue + pick and place)
    def _asm_settings(self):
        """UI thread: (type, ticked positions, clearance, measure first) of the Assembly tab;
        raises on a missing type, no position, a missing tray, a wrong thickness..."""
        if not self.asm_type.get():
            assembly.plan(None, None, "", 0, 0, None)          # raises: choose the assembly type first
        try:
            targets = self._targets("asm")
        except dispense.DispenseError as e:
            raise assembly.AssemblyError(str(e))
        try:
            clear = float(self.asm_clear.get().strip() or 0)
        except ValueError:
            raise assembly.AssemblyError("the dispense clearance must be a number (0 = LabVIEW)")
        return self.asm_type.get(), targets, clear, bool(self.asm_measure.get())

    def _asm_part(self, typ, t):
        """The part's measuring session of a position: the assembly type's part, on the slot's
        component tray, at the same position."""
        kind = assembly.COMPONENT_KIND[typ]
        return self._comp_session_for(kind, t["comp_tray"], t["pos"] - 1)

    def _asm_plans(self, typ, targets, clear):
        """One assembly plan per position, from this session's tray and part measurements."""
        plans = []
        for t in targets:
            s = self._asm_part(typ, t)
            if not s.result or "center" not in s.result:
                raise assembly.AssemblyError(
                    "slot %d pos %d: %s not measured in this session (Component tab: 4 fiducials, Finish & save; "
                    "or tick 'measure first')" % (t["slot"], t["pos"], s.label))
            tr = self._disp_tray_result(t["tray"])
            plans.append(assembly.plan(tr, s.result, typ, t["slot"], t["pos"], t["thickness"],
                                       z_up_sign=self.g.cfg.z_up_sign,
                                       allow_unmeasured=self.g.dry_run or self.g.is_simulated, clearance_mm=clear,
                                       silicon=t["silicon"]))
        return assembly.check_many(plans)

    def _asm_start_z(self):
        return {"put": self._pp_start("put"), "comp": self._pp_start("comp"), "place": self._pp_start("place")}

    def asm_show(self, quiet=False):
        text = self._asm_text()
        self.asm_info.configure(text=text)
        if not quiet:
            for line in text.splitlines():
                self.say("assembly: " + line)

    def _asm_text(self):
        """What a run would do: the measurements first (when ticked), then each position's plan
        from this session's measurements (when there are any yet)."""
        try:
            typ, targets, clear, measure = self._asm_settings()
            rows = ["%s on %s" % (typ, ", ".join("slot %d pos %d" % (t["slot"], t["pos"]) for t in targets))]
            if measure:
                rows.append("at the start: vacuum ON, measure tray%s %s, then %s" % (
                    "s" if len({t["tray"] for t in targets}) > 1 else "", " and ".join(self._trays_by_slot(targets)),
                    ", ".join(self._asm_part(typ, t).label for t in targets)))
            try:
                plans = self._asm_plans(typ, targets, clear)
                for p in plans:
                    rows += ["-- %s%s" % (assembly.where(p), " (this session's measurements)" if measure else "")]
                    rows += assembly.describe(p, self.g.cfg.z_up_sign, self._asm_start_z()).splitlines()
            except Exception as e:
                if not measure:
                    raise
                rows.append("(plans after the measurements: %s)" % e)
            return NL.join(rows)
        except Exception as e:
            return str(e)

    def asm_stop(self):
        self.asm_stop_flag = True
        self.say("assembly: will stop before the next step (or glue line)")

    def pp_run_all(self):
        """Pick & place tab: "Pick & place all" (operator 2026-12-04): the Assembly run without the
        glue, on every position ticked in the Run panel: vacuum ON, measure the trays and the parts
        (when ticked), PUT, part, place on each, home."""
        self.asm_run(glue=False)

    def _check_labels(self, want, what="assembly"):
        """Worker: the tray and PUT labels read with the webcam at the travel height (Z 0, nothing
        lowered, no valve) and compared with the run (operator 2026-12-12). Every mismatch, or a
        label not read, is asked about (always, safe mode or not): OK goes on, Cancel stops the
        run before anything else (no glue, no vacuum change). A PUT for another baseplate than the
        DB record's is one more line of the same question; nothing is changed in the record."""
        if getattr(self.g, "is_simulated", False) and not getattr(self, "_labels_take", None):
            self.say("%s: label check skipped in the simulator (no labels to read)" % what)
            return []
        self.say("%s: reading the labels: %s" % (what, ", ".join(w["place"] for w in want)))
        res = labels.scan(self.g, self._webcam(), want, say=self.say, take=getattr(self, "_labels_take", None))
        for r in res:
            self.g.log.info("labels: %s -> %s%s", r["place"], r["text"],
                            "; " + "; ".join(r["problems"]) if r["problems"] else "")
        bad = [p for r in res for p in r["problems"]]
        stop = "nothing glued or picked up yet"
        if bad:
            for b in bad:
                self.say("%s: LABEL %s" % (what, b))
            ok = self._ask_from_worker(
                "Tray and PUT labels: check",
                "%s\n\nCheck the trays and PUTs on the table, the Run panel and the DB record's baseplate.\n- "
                "OK: they are right (or you "
                "have just put the right ones in place): the run goes on.\n- Cancel: the run stops (%s)."
                % ("\n".join(bad), stop), ok_text="OK")
            if not ok:
                raise assembly.AssemblyError("label check: stopped by the operator (%s): %s" % (stop, "; ".join(bad)))
            self.g.log.info("labels: the operator went on past: %s", "; ".join(bad))
        self.say("%s: labels %s: %s" % (what, "checked" if bad else "OK",
                                        ", ".join(r["text"] or "(not read)" for r in res)))
        return res

    def asm_run(self, glue=True):
        """Assemble every ticked position (operator 2026-11-24): vacuum ON, measure the assembly
        trays and the parts (when ticked), then assembly.run_many: Secure syringe, the glue on
        every position, Remove syringe, pick and place on every position, home. glue=False: the
        Pick & place tab's run (its own "measure first" tick; no syringe, no glue)."""
        what = "assembly" if glue else "pick and place"
        try:
            typ, targets, clear, measure = self._asm_settings()
            if not glue:
                measure = bool(self.pp_measure.get())
            start_z = self._asm_start_z()
            if not measure:
                self._asm_plans(typ, targets, clear)            # everything measured in this session
        except ValueError:
            self.say("%s: a start Z (Pick & place tab) must be a number or blank" % what)
            return
        except Exception as e:
            self.say("%s: %s" % (what, e))
            (self.asm_info if glue else self.pp_info).configure(text=str(e))
            return
        if glue and self.g.dispenser is None and not self.g.dry_run:
            self.say("assembly: the dispenser is NOT CONNECTED (COM port busy at start): restart pygantry "
                     "with LabVIEW closed")
            return
        if glue:
            self.asm_info.configure(text=self._asm_text())
        self.asm_stop_flag = False
        ask = lambda title, text: self._ask_from_worker(title, text, ok_text="OK")
        checklist = self.safe_mode                 # the before-glue checklist: safe mode only (2026-11-17)
        save = not self.g.is_simulated
        axis = self.comp_id_axis.get() or components.ID_SCAN["axis"]
        parts = [self._asm_part(typ, t) for t in targets]
        names = ", ".join("slot %d pos %d" % (t["slot"], t["pos"]) for t in targets)
        want = None
        if self.run_labels.get():                  # what the labels must say (operator 2026-12-12)
            mats = {(t["slot"], t["pos"]): self._db_record((t["slot"], t["pos"])).get("bp_material")
                    for t in targets}
            want = labels.expected(targets, assembly.COMPONENT_KIND.get(typ), mats, pickplace.put_row)

        ids = self._db_ids()                       # the DB record's names now (the glue pictures' folders)
        self._oring_stop("a new %s started" % what)               # the last assembly is over (2026-12-10)

        def stopped(step):
            self._run_pause(step)                  # Pause: waits here until Resume (2026-12-06)
            if self.asm_stop_flag:
                raise assembly.AssemblyError("stopped by the operator before %s%s" % (step, " (no glue yet)" if glue
                                                                                      else ""))

        def pictures(plans):
            comp = {(q["selection"]["slot"], q["selection"]["pos"]): q["comp_result"] for q in plans}
            self._glue_pictures([q["glue"] for q in plans], typ, ids, comp)

        def run():
            self.env_at_start(what)
            begin, env = datetime.datetime.now(), self.env_last
            self.ui_calls.put(lambda: self._db_auto(begin=begin, env=env))
            if want is not None:
                stopped("reading the tray and PUT labels")
                self._check_labels(want, what)
            if measure:
                stopped("holding the trays and the parts")
                for sl in sorted({t["slot"] for t in targets}):         # nothing moves on the trays while
                    pickplace.hold_trays(self.g, sl, say=self.say)       # they are measured
                for t in targets:
                    pickplace.hold_component(self.g, pickplace.line(t["slot"], t["pos"]), say=self.say,
                                             kind=assembly.COMPONENT_KIND.get(typ))
                for tid in self._trays_by_slot(targets):
                    stopped("measuring tray %s" % tid)
                    self.say("%s: measuring assembly tray %s" % (what, tid))
                    self._measure_tray_work(self._tray_session_id(tid), save)
                for t, s in zip(targets, parts):
                    stopped("measuring %s" % s.label)
                    self.say("%s: measuring %s (slot %d pos %d)" % (what, s.label, t["slot"], t["pos"]))
                    self._measure_comp_work(s, save, axis)
            plans = self._asm_plans(typ, targets, clear)
            for p in plans:
                for w in p["selection"]["warnings"]:
                    self.say("%s: WARNING %s: %s" % (what, assembly.where(p), w))
            r = assembly.run_many(self.g, plans, say=self.say, ask=ask, stop=lambda: self.asm_stop_flag,
                                  start_z=start_z, checklist=checklist, glue=glue, pause=self._run_pause,
                                  stage=self._run_stage, after_glue=pictures if glue else None)
            self.ui_calls.put(lambda: self._oring_start(r.get("oring")))     # the o-ring clock (2026-12-10)
            end = datetime.datetime.now()
            done = [(p, x) for p, x in zip(plans, r["positions"]) if not x["skipped"]]
            self.asm_last_all = [{"type": typ, "slot": x["slot"], "pos": x["pos"], "tray": p["tray"],
                                  "comp_result": p["comp_result"], "begin": begin, "end": end} for p, x in done]
            if self.asm_last_all:                  # the DB record tab: the first placed position
                self.asm_last = self.asm_last_all[0]
                self.ui_calls.put(self.db_fill)
            out = []                               # assembly.run_many ends with Z up and home
            for p, x in zip(plans, r["positions"]):
                if x["skipped"]:
                    out.append("%s SKIPPED" % assembly.where(p))
                else:
                    c = x["contact"]
                    out.append("%s: contacts PUT %.3f, part %.3f, place %.3f%s"
                               % (assembly.where(p), c["put"], c["part"], c["place"],
                                  "" if x["glue_to_place_s"] is None else
                                  "; placed %.0f s after its glue" % x["glue_to_place_s"]))
            return "; ".join(out)
        self.submit("%s %s" % (what, names), run)

    # ------------------------------------------------------------------ DB record (parts database)
    def _process_ui_calls(self):
        while True:
            try:
                fn = self.ui_calls.get_nowait()
            except queue.Empty:
                return
            fn()

    # ------------------------------------------------------------------ the webcam (on the head)
    def _webcam(self):
        """The webcam: the real one, or the simulator's (the fiducial template at the trays' fiducials)."""
        if self.webcam is None:
            if self.g.is_simulated:
                dots = []
                for t in tray.tray_ids() if hasattr(tray, "tray_ids") else []:
                    try:
                        tf, bf = tray.read_last_fiducials(t)
                        dots += [tf[:2], bf[:2]]
                    except Exception:
                        pass
                g = self.g
                self.webcam = webcam.SimWebcam(lambda: (g.positions()["x"], g.positions()["y"]), dots)
            else:
                m = getattr(self.g.cfg, "webcam", None) or {}
                self.webcam = webcam.Webcam(m.get("index"), m.get("width"), m.get("height"))
        return self.webcam

    WC_W = 480        # the webcam picture's width (operator 2026-11-25: larger; was 330)

    def _build_webcam_panel(self, parent, info_font):
        """The webcam in the top-right corner (operator 2026-11-25: it is not a step like the
        tabs): its live picture (Live ticked, not while a run uses the webcam), Snapshot, its
        calibration on an assembly tray fiducial (webcam.py; only Calibrate moves) and the
        Component tab's part (Reference, Locate)."""
        f = ttk.LabelFrame(parent, text="Webcam", padding=(6, 2))
        f.grid(row=0, column=1, rowspan=3, sticky="nsew", padx=(8, 0), pady=(0, 4))
        self.wc_view = tk.Label(f, text="(the webcam's picture: tick Live)", bg="#202020", fg="#c0c0c0",
                                width=66, height=15)
        self.wc_view.pack(anchor="w")
        row = ttk.Frame(f); row.pack(fill="x", pady=(4, 0))
        self.wc_live = tk.BooleanVar(value=not self.g.is_simulated)
        ttk.Checkbutton(row, text="Live", variable=self.wc_live).pack(side="left")
        ttk.Button(row, text="Snapshot", width=10, command=self.webcam_snapshot).pack(side="left", padx=(6, 1))
        row = ttk.Frame(f); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="calibrate on tray").pack(side="left", padx=(0, 2))
        self.wc_tray = ttk.Combobox(row, values=list(self.tray.cget("values")), width=4, state="readonly")
        if self.tray.get():
            self.wc_tray.set(self.tray.get())
        self.wc_tray.pack(side="left")
        self.wc_fid = ttk.Combobox(row, values=["TF", "BF"], width=4, state="readonly")
        self.wc_fid.set("TF")
        self.wc_fid.pack(side="left", padx=(4, 4))
        ttk.Button(row, text="Calibrate", width=10, command=self.webcam_calibrate).pack(side="left", padx=1)
        row = ttk.Frame(f); row.pack(fill="x", pady=(4, 0))
        ttk.Label(row, text="Component tab's part:").pack(side="left", padx=(0, 4))
        ttk.Button(row, text="Reference", width=10, command=lambda: self.webcam_comp("reference")).pack(side="left", padx=1)
        ttk.Button(row, text="Locate", width=10, command=lambda: self.webcam_comp("locate")).pack(side="left", padx=1)
        self.wc_info = ttk.Label(f, font=("Segoe UI", 8), justify="left", wraplength=self.WC_W)
        self.wc_info.pack(anchor="w", pady=(4, 0))
        self._webcam_info()

    def _webcam_info(self):
        c = self.wc_cal
        self.wc_info.configure(text="calibration: " + (c.describe() if c is not None else "none yet"))

    def _webcam_loop(self):
        """Background: about 7 pictures a second while Live is ticked (the window redraws every
        150 ms), during runs too (operator 2026-11-25: the view froze for a whole run; the
        webcam's lock takes the run's and these pictures one at a time). One frame each: read
        all the time, the driver keeps no old ones. The camera is released when Live is off, so
        other programs can use it."""
        while not self.stop.is_set():
            if self.wc_visible:
                try:
                    cam = self._webcam()
                    try:
                        self.wc_frame = cam.grab(frames=1)
                    except TypeError:                  # a stand-in webcam (tests): its own grab
                        self.wc_frame = cam.grab()
                except Exception as e:
                    self.wc_frame = None
                    self.wc_error = str(e)
                self.stop.wait(0.1)
            else:
                if self.webcam is not None and not self.g.is_simulated and not self.busy:
                    try:
                        self.webcam.close()
                    except Exception:
                        pass
                self.stop.wait(0.3)

    def _show_webcam(self):
        """UI thread (_tick): the newest webcam picture, scaled to the corner."""
        self.wc_visible = bool(getattr(self, "wc_live", None) and self.wc_live.get())
        f = self.wc_frame
        if not self.wc_visible or f is None or f is self.wc_shown:
            if self.wc_visible and f is None and getattr(self, "wc_error", None):
                self.wc_view.configure(text="webcam: %s" % self.wc_error, image="")
            return
        import cv2
        h, w = f.shape[:2]
        W = self.WC_W
        k = float(W) / w
        small = cv2.resize(f, (W, int(h * k)), interpolation=cv2.INTER_AREA)
        cv2.drawMarker(small, (W // 2, int(h * k / 2)), (0, 0, 255), cv2.MARKER_CROSS, 16, 1)
        self.wc_photo = tk.PhotoImage(data=to_ppm(small))
        self.wc_view.configure(image=self.wc_photo, text="", width=W, height=int(h * k))
        self.wc_shown = f

    def _webcam_snapshot_run(self):
        """Worker: one picture saved, with where the head was."""
        import cv2
        img = self._webcam().grab()
        p = self.g.positions()
        d = webcam.IMG_DIR if not self.g.is_simulated else os.path.join(self._agent_dir(), "webcam")
        os.makedirs(d, exist_ok=True)
        path = os.path.join(d, "%s_X%.3f_Y%.3f_Z%.3f.jpg" % (datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3],
                                                             p["x"], p["y"], p["z"]))
        cv2.imwrite(path, img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        self.say("webcam: %s" % path)
        c = self.wc_cal
        return {"image": path, "position": {k: round(v, 4) for k, v in p.items()},
                "image_size": [int(img.shape[1]), int(img.shape[0])],
                "calibration": c.to_dict() if c is not None else None,
                "to_gantry": "with the head at the travel height: (x, y) = head + offset_mm + A_mm_per_px @ "
                             "(pixel - center_px)" if c is not None else "not calibrated yet"}

    def webcam_snapshot(self):
        self.submit("webcam snapshot", lambda: json.dumps(self._webcam_snapshot_run()))

    # the webcam's pictures of the glue (operator 2026-12-06): after the glue and Remove syringe,
    # before any pick and place, for studying the glue and the modules' quality later
    GLUE_PIC_DIR = os.path.join(config.PYGANTRY_DIR, "data", "glue_pictures")
    GLUE_PIC_SIDE_MM = 50.0        # the side pictures: this far from the center along the picture's short side

    def _db_ids(self):
        """UI thread: {(slot, pos): the DB record tab's stack name and part IDs} (for the worker)."""
        out = {}
        for k in self.TARGETS:
            try:
                v = self._db_fields_of(k)
            except Exception:
                continue
            out[k] = {f: str(v.get(f, "")).strip() for f in ("stack_name", "base_layer_id", "top_layer_id")}
        return out

    @staticmethod
    def _glue_pic_name(typ, key, ids, comp_result=None):
        """(folder name, where it came from) of a glued position: the DB record's name, else (a module)
        its protomodule's name with P -> M, else the part's ID read when measuring, else slot/pos."""
        v = (ids or {}).get(key) or {}
        part = ""
        for k in ("sensor_id", "hexaboard_id"):
            d = (comp_result or {}).get(k)
            if isinstance(d, dict) and d.get("id"):
                part = "%s_%s" % (k.split("_")[0], d["id"])
        if v.get("stack_name"):
            name, how = v["stack_name"], "DB record name"
        elif "proto" not in str(typ).lower() and dbrecord.module_name_for(v.get("base_layer_id")):
            name, how = dbrecord.module_name_for(v["base_layer_id"]), "protomodule name P -> M"
        elif part:
            name, how = part, "part ID read when measuring"
        else:
            name, how = ("slot%d_pos%d" % key) if key else "unknown", "no ID yet"
        safe = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in name.replace("-", ""))
        return safe or "unknown", how

    def _glue_pictures(self, glue_plans, typ, ids=None, comp_results=None):
        """Worker, after the glue and Remove syringe (operator 2026-12-06): the webcam's pictures of
        each glued base plate / protomodule at the travel height, over its center and
        GLUE_PIC_SIDE_MM to each side along the picture's short side (the webcam sees ~210 x 118 mm
        there; a module is ~190 mm across), saved in GLUE_PIC_DIR/<date>/<protomodule|module>/<name>/
        with an info file. ids: _db_ids() taken at the start; comp_results {(slot, pos): the part's
        measurement}. A failed position is said and skipped; ABORT stops."""
        import cv2
        if self.g.dry_run:
            return "glue pictures: none in dry run"
        c = self.wc_cal
        if c is None:
            self.say("glue pictures: not taken (the webcam is not calibrated)")
            return "glue pictures: webcam not calibrated"
        self._follow("Dispense")
        kind = "protomodule" if "proto" in str(typ).lower() else "module"
        base = self.GLUE_PIC_DIR if not self.g.is_simulated else os.path.join(self._agent_dir(), "glue_pictures")
        v = np.asarray(c.A, float).dot([0.0, 1.0])
        v = v / (np.linalg.norm(v) or 1.0)
        lim = {k: (self.g.cfg.axes[k].low, self.g.cfg.axes[k].high) for k in ("x", "y")}
        saved = []
        for p in glue_plans:
            key = (int(p["slot"]), int(p["position"])) if p.get("slot") else None
            where = dispense.where(p)
            try:
                name, how = self._glue_pic_name(typ, key, ids, (comp_results or {}).get(key))
                cx, cy = float(p["center"][0]), float(p["center"][1])
                s = self.GLUE_PIC_SIDE_MM
                heads = {}
                for n, t in (("center", (cx, cy)), ("side_a", (cx - s * v[0], cy - s * v[1])),
                             ("side_b", (cx + s * v[0], cy + s * v[1]))):
                    h = c.head_for(t)
                    if all((lo is None or lo <= h[i]) and (hi is None or h[i] <= hi)
                           for i, (lo, hi) in enumerate((lim["x"], lim["y"]))):
                        heads[n] = (float(h[0]), float(h[1]))
                if not heads:
                    self.say("glue pictures %s: out of the webcam's reach" % where)
                    continue
                imgs = webcam.take_pictures(self.g, self._webcam(), heads, say=self.say)
                now = datetime.datetime.now()
                d = os.path.join(base, now.strftime("%Y-%m-%d"), kind, name)
                os.makedirs(d, exist_ok=True)
                stamp = now.strftime("%H%M%S")
                files = {}
                for n, img in imgs.items():
                    f = "%s_%s.jpg" % (stamp, n)
                    cv2.imwrite(os.path.join(d, f), img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
                    files[n] = {"file": f, "head_xy": list(heads[n]), "head_z": 0.0}
                info = {"time": now.isoformat(timespec="seconds"), "type": typ, "kind": kind, "name": name,
                        "named_from": how, "slot": key[0] if key else None, "position": p["position"],
                        "tray": p["tray"], "pattern": p.get("pattern"), "center": [float(x) for x in p["center"]],
                        "db_record": (ids or {}).get(key), "pictures": files,
                        "webcam_calibration": c.to_dict()}
                with open(os.path.join(d, "%s_info.json" % stamp), "w") as fh:
                    json.dump(info, fh, indent=1, default=str)
                self.say("glue pictures %s: %d saved in %s (%s)" % (where, len(files), d, how))
                saved.append(d)
            except Exception as e:
                if not self.g.armed:
                    raise                          # ABORT
                self.g.log.error("glue pictures %s: %s", where, e)
                self.say("glue pictures %s: not taken (%s)" % (where, e))
        return "glue pictures: %d position(s)" % len(saved)

    def _webcam_mark(self, tray_id, fid):
        """The gantry X, Y of an assembly tray fiducial: measured in this session, else its last record."""
        s = self.tray_sessions.get(str(tray_id))
        if s is not None and fid in s.measured:
            return s.measured[fid][:3], "measured in this session"
        tf, bf, src = tray.last_record(str(tray_id))
        return (tf if fid == "TF" else bf)[:3], src

    def webcam_calibrate(self, tray_id=None, fid=None):
        tray_id = tray_id or self.wc_tray.get()
        fid = fid or self.wc_fid.get() or "TF"
        if not tray_id:
            self.say("webcam: choose the tray")
            return
        try:
            xy, src = self._webcam_mark(tray_id, fid)
        except Exception as e:
            self.say("webcam: tray %s %s: %s" % (tray_id, fid, e))
            return
        name = "tray %s %s" % (tray_id, fid)
        self.say("webcam calibration on %s at X %.4f Y %.4f (%s)" % (name, xy[0], xy[1], src))

        def run():
            cal = webcam.calibrate(self.g, self._webcam(), xy[:2], mark_name=name, say=self.say,
                                   mark_z=xy[2] if len(xy) > 2 else None)
            self.wc_cal = cal
            self.ui_calls.put(self._webcam_info)
            return cal.describe()
        self.submit("webcam calibration (%s)" % name, run)

    # -- finding components with the webcam: references and comparisons (webcam.locate_part)
    def _xlim(self):
        a = self.g.cfg.axes.get("x")
        return (a.low if a.low is not None else -1e9, a.high if a.high is not None else 1e9)

    def _refine_z(self, what):
        """The head's Z for the webcam's closer pictures of `what` ("tray" or a part kind; operator
        2026-12-03: Z 0 estimate, a lowered picture from it, then the microscope). The simulator's
        webcam draws every picture as at Z 0: 0 there. A webcam_locate job's head_z (the 2026-12-03
        experiment) is used instead while it runs."""
        if self.g.is_simulated:
            return 0.0
        hz = getattr(self, "_exp_head_z", None)
        return webcam.refine_head_z(what) if hz is None else hz

    # the heights a webcam_locate job may lower the head to (operator 2026-12-03: trays and silicon
    # have room; the hexaboard stands ~12 mm higher: Z 40 at first; operator 2026-12-04: Z 60 is about
    # the same for hexaboards, if needed; the microscope measures them at Z ~63.5)
    EXP_MAX_HEAD_Z = {"LD Full hexaboard": 60.0}
    EXP_MAX_HEAD_Z_OTHER = 70.0

    def _exp_settings(self, what, P):
        """A webcam_locate job's {head_z, focus} (None: as configured), checked."""
        hz = P.get("head_z")
        hz = None if hz in (None, "") else float(hz)
        top = self.EXP_MAX_HEAD_Z.get(what, self.EXP_MAX_HEAD_Z_OTHER)
        if hz is not None and not 0.0 <= hz <= top:
            raise ValueError("head_z for %s: 0 .. %g" % (what, top))
        f = P.get("focus")
        if f in (None, ""):
            f = None
        elif str(f).lower() == "sweep":
            f = "sweep"
        else:
            f = int(float(f))
            if not 0 <= f <= 250:
                raise ValueError("focus 0..250 (C922: 0 = far), or sweep")
        return {"head_z": hz, "focus": f}

    def _with_exp(self, exp, fn):
        """Worker: fn() with a job's head_z / focus, both back as configured after; its result (a dict)
        with the height and focus used."""
        old = webcam.TRACK.get("refine_focus")
        self._exp_head_z = exp["head_z"]
        webcam.LAST_SWEEP.clear()
        if exp["focus"] is not None:
            webcam.TRACK["refine_focus"] = exp["focus"]
        try:
            r = fn()
            used = webcam.TRACK.get("refine_focus")
        finally:
            self._exp_head_z = None
            webcam.TRACK["refine_focus"] = old
        r["focus_lowered"] = used
        if webcam.LAST_SWEEP:
            r["focus_sweep"] = [list(x) for x in webcam.LAST_SWEEP.get("scores", [])]
        return json.dumps(r)

    def _webcam_refs(self):
        """Where the webcam references are: out/webcam_refs, or for the simulator a folder of its
        own that starts empty (never the real references)."""
        if not self.g.is_simulated:
            return webcam.REF_DIR
        if getattr(self, "_sim_refs", None) is None:
            import tempfile
            self._sim_refs = tempfile.mkdtemp(prefix="pygantry_webcam_refs_")
        return self._sim_refs

    def _webcam_guess(self, s):
        """Worker: where the part is now, from webcam pictures compared with the reference of its tray
        position; a found movement becomes the start positions (s.guess). Never in the way: without
        a reference or calibration, or on a webcam problem, Measure all goes on from the last record."""
        # the real machine's model only (the simulator has its own empty references too)
        model = None if self.g.is_simulated else partmodel.load(s.kind)
        if model is not None and self.wc_cal is not None and not self.g.dry_run:
            try:
                return self._partmodel_guess(s, model)
            except (partmodel.PartModelError, webcam.WebcamError, OSError) as e:
                self.say("%s: part model: %s; trying this position's reference" % (s.label, e))
        ref = webcam.load_reference(s.kind, s.tray, s.slot + 1, base=self._webcam_refs())
        if ref is not None and self.wc_cal is not None and not self._ref_after_calibration(ref):
            # taken before the webcam was (re)calibrated: the camera may have moved since (2026-11-25:
            # a 2 deg tilt change read as the silicon moving 5.6 mm)
            self.say("%s: webcam reference from before the webcam's calibration: not used (a new one is "
                     "taken after this Measure all)" % s.label)
            ref = None
        if ref is None or self.wc_cal is None:
            self.say("%s: no webcam reference%s: starting from the last record" % (
                s.label, "" if self.wc_cal is not None else " (webcam not calibrated)"))
            return None
        try:
            pred, m = webcam.locate_part(self.g, self._webcam(), self.wc_cal, ref, say=self.say)
        except (webcam.WebcamError, OSError) as e:
            self.say("%s: webcam: %s; starting from the last record" % (s.label, e))
            return None
        if m["moved"]:
            s.guess = {n: [float(v) for v in pred[n]] for n in s.last if n in pred}
            s.guess_from = "webcam"
        return {"motion": m, "predicted": pred}

    def _ref_after_calibration(self, ref):
        """A reference taken after the webcam's calibration (its time "YYYYmmdd_HHMMSS" vs the
        calibration's ISO time; a camera-model refit counts as a calibration)."""
        import datetime as dt
        try:
            t_ref = dt.datetime.strptime(str(ref.get("time")), "%Y%m%d_%H%M%S")
        except (TypeError, ValueError):
            return False
        times = [self.wc_cal.time] + ([self.wc_cal.camera.time] if getattr(self.wc_cal, "camera", None) else [])
        for t in times:
            try:
                if t and t_ref < dt.datetime.fromisoformat(str(t)):
                    return False
            except ValueError:
                pass
        return True

    def _partmodel_guess(self, s, model):
        """Worker: where the part is now from its outline in webcam pictures and the part type's
        model (partmodel.py; operator 2026-11-24: one model per type, not a reference per position).
        Pictures from the usual heads around where it was last; the fit becomes the start positions."""
        prior = {n: list(s.last[n]) for n in s.NAMES}
        heads = webcam.reference_heads(prior, self.wc_cal, xlim=self._xlim())
        if not heads:
            raise partmodel.PartModelError("out of the webcam's reach")
        imgs = webcam.take_pictures(self.g, self._webcam(), heads, say=self.say)
        if webcam.KEEP_DEBUG_PICTURES and not getattr(self.g, "is_simulated", False):   # every part's outline pictures (operator 2026-12-12)
            kept = partmodel.keep_outline_pictures(s.label, heads, imgs)
            if kept:
                self.g.log.info("%s: webcam outline pictures kept in %s", s.label, kept)
        zs = [p[2] for p in prior.values() if len(p) > 2]
        L = partmodel.locate(s.kind, model, prior, [(heads[n], imgs[n]) for n in heads], self.wc_cal,
                             part_z=sum(zs) / len(zs) if zs else None, z_up_sign=getattr(self.g.cfg, "z_up_sign", -1))
        s.guess = {n: [L["fiducials"][n][0], L["fiducials"][n][1], prior[n][2]] for n in s.NAMES}
        s.guess_from = "webcam"
        s.webcam_centred = None
        if partmodel.CENTER["on"] and s.kind in partmodel.SEARCH["dot_kinds"]:
            # then the webcam centred on two FDs (lens and tilt out of the way), the layout for the rest
            z = sum(zs) / len(zs) if zs else None
            local = model.get("fiducials") or partmodel.to_frame(prior, s.kind)
            out, got = partmodel.center_fds(self.g, self._webcam(), self.wc_cal, s.kind, dict(s.guess),
                                            {n: local[n] for n in s.NAMES}, z, say=self.say, xlim=self._xlim(),
                                            model=model, head_z=self._refine_z(s.kind))
            if got:
                s.guess = {n: [out[n][0], out[n][1], prior[n][2]] for n in s.NAMES}
                s.webcam_centred = got
        elif partmodel.CORNER["on"] and s.kind in partmodel.CORNER["kinds"]:
            c = L.get("corners") or {}
            msg = None
            if "failed" in c:
                msg = "webcam: silicon corners not used (%s): the outline's estimate" % c["failed"]
            elif c:
                msg = "webcam: %d silicon corners read in the pictures (off the hexagon by %.2f mm at most)" % (
                    c["n"], c["res_mm"])
            if msg:
                self.say(msg)
                self.g.log.info("%s %s", s.label, msg)                   # in the log file too (2026-12-03)
            # then the webcam centred on the two corners on the -X side (as the hexaboard's left FDs)
            z = sum(zs) / len(zs) if zs else None
            out, got = partmodel.center_corners(self.g, self._webcam(), self.wc_cal, s.kind, model, dict(s.guess), z,
                                                say=self.say, xlim=self._xlim(), head_z=self._refine_z(s.kind))
            if got:
                s.guess = {n: [out[n][0], out[n][1], prior[n][2]] for n in s.NAMES}
                s.webcam_centred = got
            elif "failed" in c or not c:
                # neither read nor centred: the outline alone was 2.5-3.6 mm off (2026-12-03, silicon
                # 100296 twice); the operator decides, not a guess sent to the microscope
                s.webcam_unconfirmed = "the webcam could not find the silicon's corners (%s)" % (
                    c.get("failed") or "none read")
        self.say("webcam (part model): the part moved (%+.2f, %+.2f) mm and turned %+.2f deg from the last record "
                 "(%d outline points, contrast %.1f)" % (L["shift_mm"][0], L["shift_mm"][1], L["turn_deg"], L["points"],
                                                         L["contrast"]))
        return {"motion": L, "predicted": L["fiducials"], "how": "part model"}

    def _partmodel_learn(self, s, fids, heads, imgs):
        """Worker, after a part is measured and its pictures taken: one more sample of the webcam's
        bias for its type's model, and (hexaboards) its FD dots as webcam observations for the camera
        refit (no operator step; both get better with every part)."""
        if not self.g.is_simulated and s.kind in partmodel.SEARCH["dot_kinds"] and self.wc_cal is not None:
            import cv2
            new = []
            for n, img in imgs.items():
                gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
                for f, v in fids.items():
                    px = self.wc_cal.project(heads[n], [v[:2]], v[2])[0]
                    d = partmodel.find_dot(gray, px, r=10)
                    if d is not None:
                        new.append({"head": [heads[n][0], heads[n][1], 0.0], "world": [float(x) for x in v[:3]],
                                    "px": [d[0], d[1]], "group": "FD " + s.label, "file": "%s %s %s" % (
                                        datetime.datetime.now().strftime("%Y%m%d_%H%M%S"), n, f)})
            if new:
                total = webcam.add_observations(new)
                self.say("%s: %d FD dots kept for the webcam's camera model (%d kept in all; job webcam_refit)"
                         % (s.label, len(new), total))
        model = partmodel.load(s.kind)
        if model is None or self.g.is_simulated:
            return None
        try:
            zs = [p[2] for p in fids.values() if len(p) > 2]
            b = partmodel.bias(s.kind, model, fids, [(heads[n], imgs[n]) for n in heads], self.wc_cal,
                               part_z=sum(zs) / len(zs) if zs else None, z_up_sign=getattr(self.g.cfg, "z_up_sign", -1))
        except (partmodel.PartModelError, ValueError) as e:
            self.say("%s: part model not updated: %s" % (s.label, e))
            return None
        if b["contrast"] < partmodel.SEARCH["min_contrast"] or math.hypot(*b["xy"]) > 5.0:
            self.say("%s: part model not updated (outline unclear: contrast %.1f, bias %.1f mm)" % (
                s.label, b["contrast"], math.hypot(*b["xy"])))
            return None
        partmodel.add_bias(model, b)
        cen = getattr(s, "webcam_centred", None) or {}
        fd_cen = {n: r for n, r in cen.items() if n in fids}
        hz = 0.0
        for n, r in fd_cen.items():               # the centre offset at this height: microscope - webcam
            if r.get("centred"):
                hz = float(r.get("head_z", 0.0))
                d = np.asarray(fids[n][:2], float) - np.asarray(r["raw"], float)
                if math.hypot(*d) < 3.0:
                    partmodel.add_center_sample(model, d, head_z=hz)
        if fd_cen and model.get("center_corr"):
            self.say("%s: webcam centre offset at this height corrected by (%+.2f, %+.2f) mm (%d samples)" % (
                s.label, model["center_corr"][0], model["center_corr"][1], len(model.get("center_samples", []))))
        if partmodel.CORNER["on"] and s.kind in partmodel.CORNER["kinds"]:
            self._corner_learn(s, model, fids, heads, imgs, cen)
        s.webcam_centred = None
        partmodel.save(model)
        self.say("%s: part model: webcam bias here (%+.2f, %+.2f) mm, %+.2f deg (%d samples)" % (
            s.label, b["xy"][0], b["xy"][1], b["turn_deg"], model["bias_n"]))
        return b

    def _corner_learn(self, s, model, fids, heads, imgs, cen):
        """Worker: the webcam's offset on the silicon's corners (true, from the CH marks, minus read):
        from the centred corners of this run, and from the pictures after Measure all."""
        truth = partmodel.ch_corners(fids, s.kind)
        o = np.mean([np.asarray(v[:2], float) for v in fids.values()], axis=0)
        zs = [p[2] for p in fids.values() if len(p) > 2]
        z = sum(zs) / len(zs) if zs else None
        got = [r for r in cen.values() if r.get("corner") is not None and r.get("centred")]
        if got:
            d = np.mean([np.subtract(truth[r["corner"]], r["raw"]) for r in got], axis=0)
            if math.hypot(*d) < 3.0:
                partmodel.add_corner_bias(model, d, True, o, note=s.label, head_z=float(got[0].get("head_z", 0.0)))
        try:
            read, _ = partmodel.corners_seen(s.kind, model, fids, [(heads[n], imgs[n]) for n in heads], self.wc_cal, z)
        except (ValueError, np.linalg.LinAlgError):
            read = {}
        if len(read) >= 2:
            d = np.mean([np.subtract(truth[k], read[k]) for k in read], axis=0)
            if math.hypot(*d) < 3.0:
                partmodel.add_corner_bias(model, d, False, o, note=s.label)
        self.say("%s: silicon corners: webcam offset (%+.2f, %+.2f) mm in the pictures, (%+.2f, %+.2f) centred "
                 "(%d samples)" % (s.label, model.get("corner_corr", [0, 0])[0], model.get("corner_corr", [0, 0])[1],
                                   model.get("corner_corr_centred", [0, 0])[0], model.get("corner_corr_centred", [0, 0])[1],
                                   len(model.get("corner_bias_samples", []))))

    def _job_webcam_refit(self, job, P):
        """No motion: refit the webcam's camera model from the kept observations (tray TFs and
        hexaboard FD dots measured with the microscope) and keep it when the fit is good."""
        if self.wc_cal is None:
            raise ValueError("the webcam is not calibrated")

        def run():
            old = self.wc_cal.camera
            cam, e, dropped = webcam.refit_camera(self.wc_cal)
            self.wc_cal.camera = cam
            path = webcam.save_calibration(self.wc_cal)
            self.say("webcam camera model refitted: %d points, rms %.2f px (was %s), %d left out; saved %s" % (
                cam.n, cam.rms_px, "%.2f px" % old.rms_px if old is not None and old.rms_px else "none", len(dropped),
                path))
            return json.dumps({"n": cam.n, "rms_px": cam.rms_px, "max_px": float(e.max()), "dropped": len(dropped),
                               "params": cam.p})
        self._job_ctx = job
        self.submit("webcam refit (remote)", run)

    def _job_teach_part_model(self, job, P):
        """Teach the part type's outline model from a measured part (its 4 fiducials) and webcam
        pictures of it from the usual heads: {kind, tray, position}."""
        s, _ = self._job_component(P, fiducial=False)
        if s.result is None or "measured" not in s.result:
            raise ValueError("%s: not computed yet (Measure all first)" % s.label)
        if self.wc_cal is None:
            raise ValueError("the webcam is not calibrated")

        def run():
            fids = s.result["measured"]
            heads = webcam.reference_heads(fids, self.wc_cal, xlim=self._xlim())
            imgs = webcam.take_pictures(self.g, self._webcam(), heads, say=self.say)
            zs = [p[2] for p in fids.values() if len(p) > 2]
            m = partmodel.teach(s.kind, fids, [(heads[n], imgs[n]) for n in heads], self.wc_cal,
                                part_z=sum(zs) / len(zs) if zs else None, z_up_sign=getattr(self.g.cfg, "z_up_sign", -1))
            m["taught_on"] = s.label
            path = partmodel.save(m)
            self.say("part model for %s: W %.2f mm, centre (%+.2f, %+.2f) mm (%s)" % (s.kind, m["W"], m["cu"], m["cv"], path))
            return json.dumps({"kind": s.kind, "W": m["W"], "cu": m["cu"], "cv": m["cv"], "saved": path})
        self._job_ctx = job
        self.submit("%s teach part model (remote)" % s.label, run)

    def _webcam_reference(self, s, allow_last=False):
        """Worker, after a part's fiducials are measured: its webcam reference for this tray
        position (pictures from fixed head positions, kept with the measured fiducials)."""
        if self.wc_cal is None:
            return "no webcam reference (webcam not calibrated)"
        fids = {n: s.measured[n] for n in s.NAMES if n in s.measured}
        how = "measured"
        if len(fids) < len(s.NAMES):
            if not allow_last:
                return "no webcam reference (not all fiducials measured)"
            fids, how = {n: s.last[n] for n in s.NAMES}, "last record"
        old = webcam.load_reference(s.kind, s.tray, s.slot + 1, base=self._webcam_refs())
        heads = webcam.reference_heads(fids, self.wc_cal, xlim=self._xlim())
        if old and set(old.get("heads") or {}) == set(heads):
            heads = old["heads"]          # the same pictures: from the same head positions as before
        # (a new set of pictures, e.g. "left" added on component tray 2 on 2026-11-24: the new heads)
        if not heads:
            return "no webcam reference (its fiducials are out of the webcam's reach)"
        try:
            imgs = webcam.take_pictures(self.g, self._webcam(), heads, say=self.say)
        except (webcam.WebcamError, OSError) as e:
            self.say("%s: webcam reference not taken: %s" % (s.label, e))
            return "no webcam reference (%s)" % e
        ref = webcam.save_reference(s.kind, s.tray, s.slot + 1, fids, heads, imgs, note="%s, %s" % (s.label, how),
                                    base=self._webcam_refs())
        self.say("%s: webcam reference saved (%d pictures, fiducials %s)" % (s.label, len(imgs), how))
        if how == "measured":
            self._partmodel_learn(s, fids, heads, imgs)
        return "webcam reference saved (%d pictures: %s)" % (len(imgs), ", ".join(sorted(ref["heads"])))

    def webcam_comp(self, what):
        """Webcam corner: Reference / Locate for the part chosen on the Component tab."""
        try:
            s = self._comp_session()
        except Exception as e:
            self.say("webcam: %s" % e)
            return
        if what == "reference":
            self.submit("webcam reference (%s)" % s.label, lambda: self._webcam_reference(s, allow_last=True))
        else:
            self.submit("webcam locate (%s)" % s.label, lambda: json.dumps(self._webcam_located(s)))

    def _webcam_located(self, s):
        r = self._webcam_guess(s)
        if r is None:
            return {"located": False, "message": "no webcam reference or calibration for %s" % s.label}
        m = r["motion"]
        if r.get("how") == "part model":
            # the estimate the microscope would start from (after any centring), each against its last
            # record (the 2026-12-03 experiment: the parts left where the microscope measured them)
            g = getattr(s, "guess", None) or {}
            cen = getattr(s, "webcam_centred", None) or {}
            return {"located": True, "how": "part model", "head_z": self._refine_z(s.kind),
                    "guess": {n: [round(v, 4) for v in g[n][:2]] for n in g},
                    "vs_last_mm": {n: self._vs_last(g[n], s.last[n]) for n in g if n in s.last},
                    "centred": sorted(str(r_.get("corner", k)) for k, r_ in cen.items() if r_.get("centred")),
                    "shift_mm": [round(v, 3) for v in m["shift_mm"]], "turn_deg": round(m["turn_deg"], 3),
                    "unconfirmed": getattr(s, "webcam_unconfirmed", None)}
        return {"located": True, "moved": m["moved"], "shift_mm": [round(v, 3) for v in m["shift_mm"]],
                "turn_deg": round(math.degrees(m["turn_rad"]), 3), "patches_agreeing": m["patches"],
                "rms_mm": None if m["rms_mm"] is None else round(m["rms_mm"], 3),
                "predicted": {n: [round(v, 4) for v in p] for n, p in r["predicted"].items()},
                "start_positions": "webcam" if m["moved"] else "last record"}

    def _job_webcam_reference(self, job, P):
        s, _ = self._job_component(P, fiducial=False)
        self._job_ctx = job
        self.submit("webcam reference (remote, %s)" % s.label, lambda: self._webcam_reference(s, allow_last=True))

    def _job_webcam_locate(self, job, P):
        """The webcam's estimate only (no microscope): a part, or (kind "assembly tray") a tray's TF and
        BF; optional head_z and focus for the closer pictures (the 2026-12-03 experiment)."""
        s, _ = self._job_component(P, fiducial=False)
        if isinstance(s, tray.TraySession):
            exp = self._exp_settings("tray", P)
            self._job_ctx = job
            self.submit("webcam locate (remote, tray %s)" % s.tray,
                        lambda: self._with_exp(exp, lambda: self._webcam_tray_located(s)))
            return
        exp = self._exp_settings(s.kind, P)
        self._job_ctx = job
        self.submit("webcam locate (remote, %s)" % s.label, lambda: self._with_exp(exp, lambda: self._webcam_located(s)))

    @staticmethod
    def _vs_last(xy, last):
        return round(1000 * math.hypot(xy[0] - last[0], xy[1] - last[1])) / 1000.0

    def _webcam_tray_located(self, s):
        """Worker: the webcam's TF and BF of a tray, each against its last record (no microscope)."""
        found = self._webcam_tray_guess(s) or {}
        return {"located": bool(found), "head_z": self._refine_z("tray"),
                "marks": {n: {"xy": [round(v, 4) for v in f["xy"]], "score": round(float(f["score"]), 3),
                              "how": f.get("how"), "vs_last_mm": self._vs_last(f["xy"], s.last[n])}
                          for n, f in found.items()}}

    def _job_webcam_snapshot(self, job, P):
        focus = P.get("focus")
        if focus not in (None, ""):
            focus = int(float(focus))
            if not 0 <= focus <= 250:
                raise ValueError("focus 0..250 (C922: 0 = far)")

        def run():
            if focus not in (None, ""):
                cam = self._webcam()
                if hasattr(cam, "set_focus"):
                    cam.set_focus(focus)
                    cam.grab()                   # a frame from before the change
            return json.dumps(self._webcam_snapshot_run())
        self._job_ctx = job
        self.submit("webcam snapshot (remote)", run)

    def _job_webcam_focus(self, job, P):
        """No motion: the webcam's focus swept (lo..hi step), left at the sharpest; returns the scores."""
        lo, hi, step = (int(float(P.get(k, d))) for k, d in (("lo", 0), ("hi", 120), ("step", 5)))
        if not (0 <= lo < hi <= 250 and step >= 5):
            raise ValueError("lo < hi within 0..250, step >= 5")

        def run():
            cam = self._webcam()
            if not hasattr(cam, "focus_sweep"):
                return json.dumps({"focus": None, "note": "this webcam has no focus control"})
            res, best = cam.focus_sweep(lo, hi, step)
            self.say("webcam focus: %s -> %d" % (" ".join("%d:%.0f" % r for r in res), best))
            self.g.log.info("webcam focus sweep: %s -> %d", res, best)
            return json.dumps({"focus": best, "scores": res})
        self._job_ctx = job
        self.submit("webcam focus (remote)", run)

    def _job_webcam_calibrate(self, job, P):
        self._set_combo(self.wc_tray, P.get("tray"), "assembly tray")
        fid = P.get("fiducial", "TF")
        if fid not in ("TF", "BF"):
            raise ValueError("fiducial must be TF or BF")
        self._job_ctx = job
        self.webcam_calibrate(P.get("tray"), fid)

    # the pages' order (operator 2026-12-03: the most used first; 2026-12-04: the runs first, then
    # the detailed pages): the rest after, as built
    TAB_ORDER = ("Assembly", "DB record", "Dispense", "Pick & place", "Assembly tray", "Component", "Vacuum")

    def _order_tabs(self):
        tabs = {self.tabs.tab(t, "text"): t for t in self.tabs.tabs()}
        for i, n in enumerate([n for n in self.TAB_ORDER if n in tabs]):
            self.tabs.insert(i, tabs[n])
        self.tabs.select(0)

    def _scroll_tab(self, text, padding=(8, 6)):
        """A tab whose page scrolls (the mouse wheel over it, or its scroll bar) when it is taller
        than the window (operator 2026-11-25: the DB page's last lines were cut off). Returns the
        page's frame."""
        outer = ttk.Frame(self.tabs)
        self.tabs.add(outer, text=text)
        bg = ttk.Style().lookup("TFrame", "background") or None
        cv = tk.Canvas(outer, highlightthickness=0, borderwidth=0, background=bg)
        sb = ttk.Scrollbar(outer, orient="vertical", command=cv.yview)
        cv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        cv.pack(side="left", fill="both", expand=True)
        f = ttk.Frame(cv, padding=padding)
        win = cv.create_window(0, 0, window=f, anchor="nw")
        f.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))
        cv.bind("<Configure>", lambda e: cv.itemconfigure(win, width=e.width))

        def wheel(e):
            w = self.root.winfo_containing(e.x_root, e.y_root)
            if w is not None and str(w).startswith(str(cv)) and cv.yview() != (0.0, 1.0):
                cv.yview_scroll(int(-e.delta / 120) or (-1 if e.delta > 0 else 1), "units")
        self.root.bind_all("<MouseWheel>", wheel, add="+")
        return f

    def _build_db_tab(self, info_font):
        """DB record page: the assembly's record for the parts database (dbrecord.py; LabVIEW's
        Stack Data entry form + postgres_tools.py). On its own for now: nothing here moves the
        gantry, and nothing is sent unless the operator presses Push and confirms."""
        f = self._scroll_tab("DB record")
        rec = dbrecord.new("proto")
        rec.update(dbrecord.load_last())
        rec["date"] = rec.get("date") or datetime.date.today().isoformat()
        rec["slot"], rec["pos"] = (str(v) for v in dbrecord.slot_pos(rec["position"]))
        self.dbv = {}

        def var(key):
            v = tk.StringVar(value="" if rec.get(key) is None else str(rec.get(key)))
            self.dbv[key] = v
            return v

        def row(pad=3, parent=None):
            r_ = ttk.Frame(f if parent is None else parent)
            r_.pack(fill="x", pady=(pad, 0))
            return r_

        def lab(r_, text, **kw):
            w = ttk.Label(r_, text=text, **kw)
            w.pack(side="left", padx=(0, 3))
            return w

        self.db_widgets = {}

        def combo(r_, key, values, width, free=False):
            c = ttk.Combobox(r_, textvariable=var(key), values=values, width=width,
                             state="normal" if free else "readonly")
            c.pack(side="left", padx=(0, 8))
            self.db_widgets[key] = c
            return c

        def entry(r_, key, width):
            e = ttk.Entry(r_, textvariable=var(key), width=width)
            e.pack(side="left", padx=(0, 8))
            return e

        # the run's own fields (the same for all its positions)
        r_ = row(0)
        lab(r_, "type", font=("Segoe UI", 9, "bold"))
        self.db_type_cb = combo(r_, "ass_type", ["proto", "module"], 7)
        combo(r_, "resolution", list(dbrecord.RESOLUTION), 4)
        combo(r_, "geometry", list(dbrecord.GEOMETRY), 7)
        lab(r_, "baseplate")
        combo(r_, "bp_material", list(dbrecord.BP_IN_USE), 11)
        lab(r_, "ROC")
        combo(r_, "roc_version", list(dbrecord.ROC), 12)
        r_ = row()
        lab(r_, "operator")
        combo(r_, "operator", dbrecord.operators(), 10, free=True)
        lab(r_, "glue batch")
        entry(r_, "glue_batch", 18)
        lab(r_, "tape batch")
        entry(r_, "tape_batch", 10)
        lab(r_, "adhesive")
        entry(r_, "adhesive", 8)
        r_ = row()
        lab(r_, "date")                        # automatic: the runs fill them (see _db_auto)
        entry(r_, "date", 11)
        lab(r_, "start")
        entry(r_, "time_begin", 9)
        lab(r_, "end")
        entry(r_, "time_end", 9)
        lab(r_, "T C")
        entry(r_, "temp_c", 6)
        lab(r_, "RH %")
        entry(r_, "rel_hum", 6)
        ttk.Button(r_, text="Read T/RH", width=10, command=self.db_env).pack(side="left")
        # one record per position (operator 2026-11-25: a panel per position, not one form switched
        # by slot and position): its button, then its own fields. The positions: the Run panel's
        # ticked ones, and any with something typed in.
        var("slot")
        var("pos")
        r_ = row(8)
        lab(r_, "record of", font=("Segoe UI", 9, "bold"))
        self.db_posvar = tk.StringVar(value="%s:%s" % (rec["slot"], rec["pos"]))
        self.db_pos_btns = {k: self._chip(r_, "slot %d pos %d" % k, self.db_posvar, "%d:%d" % k, self._db_pick)
                            for k in self.TARGETS}
        self.db_pos_row = r_
        self.db_lvpos_lbl = ttk.Label(r_, text="", font=("Segoe UI", 8))
        pf = ttk.LabelFrame(f, text="this position", padding=(6, 2))
        pf.pack(fill="x", pady=(2, 0))
        r_ = row(0, pf)
        self.db_base_lbl = lab(r_, "", width=14)
        entry(r_, "base_layer_id", 20)
        self.db_top_lbl = lab(r_, "", width=12)
        entry(r_, "top_layer_id", 20)
        self.db_grade_lbl = lab(r_, "sensor grade")
        self.db_grade = entry(r_, "sen_grade", 4)
        lab(r_, "sensor um")
        combo(r_, "sen_thickness", [str(t) for t in dbrecord.THICKNESS], 4)
        r_ = row(parent=pf)
        self.db_name_lbl = lab(r_, "", width=18, font=("Segoe UI", 9, "bold"))
        entry(r_, "stack_name", 20)
        # no "Next number" (operator 2026-12-06): the name is the one on the QR label, scanned.
        # A protomodule has no label of its own (operator 2026-12-12): the module label scanned on
        # a protomodule record turns into the protomodule's name, M -> P, as soon as it is complete
        lab(r_, "(scan the QR code; on a protomodule the module label's M becomes P)", style="Help.TLabel")
        for k in ("stack_name", "ass_type"):
            self.dbv[k].trace_add("write", lambda *a: self._db_proto_name())
        r_ = row(parent=pf)
        lab(r_, "assembly tray ID")
        self.db_tray_cb = combo(r_, "ass_tray_id", list(self.tray.cget("values")), 4, free=True)
        lab(r_, "component tray ID")
        entry(r_, "comp_tray_id", 4)
        lab(r_, "PUT ID")
        entry(r_, "put_id", 4)
        r_ = row(parent=pf)
        lab(r_, "comment")
        entry(r_, "comment", 80)
        r_ = row(6)
        ttk.Button(r_, text="Fill from assembly", width=17, command=self.db_fill).pack(side="left", padx=1)
        ttk.Button(r_, text="Check all", width=10, command=self.db_check).pack(side="left", padx=1)
        ttk.Button(r_, text="Save all", width=10, command=self.db_save).pack(side="left", padx=1)
        tk.Button(r_, text="Push all to DB", width=14, bg=WARN_BG, font=("Segoe UI", 9, "bold"),
                  command=self.db_push).pack(side="left", padx=(12, 1))
        self.db_recs_lbl = ttk.Label(f, font=("Segoe UI", 8, "bold"), justify="left")
        self.db_recs_lbl.pack(anchor="w", pady=(4, 0))
        self.db_info = ttk.Label(f, font=info_font, justify="left")
        self.db_info.pack(anchor="w", pady=(4, 0))
        ttk.Label(f, justify="left", style="Help.TLabel", text=(
            "Fill from assembly: the last assembly run. Check: asks the database (read-only). Push: writes "
            "after you confirm (a name already in the database is refused)." + NL + "Every record is saved "
            "in out/db_records/. No base or top layer ID = a dummy run: saved locally, never sent (as "
            "LabVIEW)." + NL + "Date, start, end and T/RH fill in by themselves (Dispense GLUE / Assemble: "
            "date, start, T/RH; Place: end); they can still be edited.")).pack(anchor="w", pady=(4, 0))
        self.dbv["ass_type"].trace_add("write", lambda *a: self._db_labels())
        self.db_recs = {}                       # (slot, pos) -> its own fields (DB_PER_POSITION), not shown
        self._db_key = self._db_form_key()      # the position the form shows
        for k in ("slot", "pos"):
            self.dbv[k].trace_add("write", lambda *a: self._db_labels())
            self.dbv[k].trace_add("write", lambda *a: self._db_switch())
        # what is chosen here becomes the default of the other tabs too (and theirs of this one)
        for key, w in (("type", self.db_type_cb), ("tray", self.db_tray_cb)):
            w.bind("<<ComboboxSelected>>", lambda e, key=key: self.push_defaults("db", key), add="+")
        self._db_labels()
        self._db_status()

    def _db_widget_values(self, key):
        return tuple(str(v) for v in self.db_widgets[key].cget("values"))

    def _db_labels(self):
        rec = {"ass_type": self.dbv["ass_type"].get()}
        self.db_base_lbl.configure(text=dbrecord.label(rec, "base_layer_id"))
        self.db_top_lbl.configure(text=dbrecord.label(rec, "top_layer_id"))
        self.db_name_lbl.configure(text=dbrecord.label(rec, "stack_name"))
        self.db_grade.configure(state="normal" if rec["ass_type"] == "proto" else "disabled")
        try:
            n = dbrecord.lv_position(self.dbv["slot"].get(), self.dbv["pos"].get())
            self.db_lvpos_lbl.configure(text="(database position %d)" % n)
        except Exception:
            self.db_lvpos_lbl.configure(text="")
        if hasattr(self, "db_posvar"):
            self.db_posvar.set("%s:%s" % (self.dbv["slot"].get(), self.dbv["pos"].get()))

    def _db_record(self, key=None):
        """The record of position key (default: the one shown): the run's fields and its own."""
        v = {k: x.get().strip() for k, x in self.dbv.items()}
        if key is not None and key != getattr(self, "_db_key", None):
            v.update({k: str(x).strip() for k, x in self._db_fields_of(key).items()})
            v["slot"], v["pos"] = str(key[0]), str(key[1])
        rec = dbrecord.new(v.get("ass_type") or "proto")
        for k, x in v.items():
            if k in rec:
                rec[k] = x
        for k in ("temp_c", "rel_hum"):
            try:
                rec[k] = float(v[k]) if v[k] else None
            except ValueError:
                raise dbrecord.RecordError("%s must be a number" % k.replace("_", " "))
        rec["sen_thickness"] = int(v["sen_thickness"] or 300)
        rec["position"] = rec["put_position"] = dbrecord.lv_position(v.get("slot") or 1, v.get("pos") or 1)
        if rec["ass_type"] != "proto":
            rec["sen_grade"] = ""
        return rec

    def _db_set(self, rec, keys=None):
        for k in keys or rec:
            if k == "position" and rec.get(k) is not None:
                sl, ps = dbrecord.slot_pos(rec[k])
                self.dbv["slot"].set(str(sl))
                self.dbv["pos"].set(str(ps))
            elif k in self.dbv and rec.get(k) is not None:
                self.dbv[k].set(str(rec[k]))

    def _db_auto(self, begin=None, end=None, env=None):
        """UI thread: the record's date and times from the runs (operator 2026-11-16): a GLUE
        dispense (or an assembly) starts it: date, start, the room's T/RH, and no end yet; Place (or
        the end of the assembly) ends it."""
        if not hasattr(self, "dbv"):
            return
        if begin is not None:
            self.dbv["date"].set(begin.strftime("%Y-%m-%d"))
            self.dbv["time_begin"].set(begin.strftime("%H:%M:%S"))
            self.dbv["time_end"].set("")
        if end is not None:
            if not self.dbv["date"].get().strip():
                self.dbv["date"].set(end.strftime("%Y-%m-%d"))
            self.dbv["time_end"].set(end.strftime("%H:%M:%S"))
        if env:
            self.dbv["temp_c"].set("%.1f" % env["temp_c"])
            self.dbv["rel_hum"].set("%.1f" % env["rel_hum"])

    def _db_no_database(self, what):
        if self.g.is_simulated:
            self.say("DB record: %s: simulator, no database" % what)
            self.db_info.configure(text="%s: simulator, no database" % what)
            return True
        return False

    def _db_bg(self, what, fn, done):
        """Run a database call off the UI thread; done(result) back in the UI thread."""
        if self.db_busy:
            self.say("DB record: busy with the database, wait")
            return
        self.db_busy = True

        def run():
            try:
                res = fn()
            except Exception as e:
                msg = "%s failed: %s" % (what, e)
                self.say("DB record: " + msg)
                self.ui_calls.put(lambda: self.db_info.configure(text=msg))
            else:
                self.ui_calls.put(lambda: done(res))
            finally:
                self.db_busy = False
        threading.Thread(target=run, daemon=True).start()

    def db_fill(self):
        """What pygantry knows, for every position: the last assembly run (each placed position), or
        the Assembly tab's ticked positions. One record per position (operator 2026-11-24); the form
        then shows the first. The part IDs read on the gantry (sensor boxes, hexaboard label) become
        each record's top layer."""
        try:
            last = list(self.asm_last_all) or ([self.asm_last] if self.asm_last else [])
            if last:
                items = [dict(a) for a in last]
                src = "the last assembly (%s)" % items[0]["end"].strftime("%H:%M")
            else:
                items = []
                for t in self._targets("asm", check=False) or [{"slot": 1, "pos": 1, "tray": "", "comp_tray": None}]:
                    s = None
                    if self.asm_type.get() in assembly.COMPONENT_KIND and t.get("comp_tray"):
                        s = self.comp_sessions.get((assembly.COMPONENT_KIND[self.asm_type.get()], str(t["comp_tray"]),
                                                    t["pos"] - 1))
                    items.append({"type": self.asm_type.get(), "slot": t["slot"], "pos": t["pos"], "tray": t["tray"],
                                  "comp_result": s.result if s is not None and s.result else None,
                                  "begin": None, "end": None})
                src = "the Assembly tab (no assembly run yet: no times)"
            shared, done = None, []
            for a in items:
                key = (int(a["slot"]), int(a["pos"]))
                rec = self._db_record()
                rec.update({k: v for k, v in self._db_fields_of(key).items() if k != "sen_thickness"})
                dbrecord.from_assembly(rec, a["type"], a["slot"], a["pos"], a["tray"], a["comp_result"],
                                       a["begin"], a["end"])
                self._db_put(key, {k: "" if rec.get(k) is None else str(rec[k])
                                   for k in ("ass_tray_id", "comp_tray_id", "top_layer_id")})
                shared = shared or rec
                done.append(key)
        except Exception as e:
            self.db_info.configure(text="fill: %s" % e)
            return
        self._db_set(shared, ("ass_type", "resolution", "geometry", "date", "time_begin", "time_end"))
        self._db_set({"position": dbrecord.lv_position(*done[0])}, ("position",))
        names = ", ".join("slot %d pos %d" % k for k in done)
        self.db_info.configure(text="filled %s from %s; type the IDs, the names and the batches (the record buttons "
                                    "pick the position)" % (names, src))
        self.say("DB record: filled %s from %s" % (names, src))

    def db_env(self):
        if self._db_no_database("T/RH"):
            return

        def done(r):
            self.dbv["temp_c"].set("%.1f" % r["temp_c"])
            self.dbv["rel_hum"].set("%.1f" % r["rel_hum"])
            self.db_info.configure(text="T/RH: %s" % db.describe(r))
        self._db_bg("T/RH", lambda: db.temperature_humidity(timeout_s=5.0), done)

    def _db_records(self):
        """[(key, record)] of every position with a record (_db_all_keys); raises on a bad field."""
        out = []
        for k in self._db_all_keys():
            try:
                out.append((k, self._db_record(k)))
            except dbrecord.RecordError as e:
                raise dbrecord.RecordError("slot %d pos %d: %s" % (k[0], k[1], e))
        return out

    def db_check(self):
        """Every position's record: its errors and warnings, then (not a dummy) the database."""
        try:
            recs = self._db_records()
        except Exception as e:
            self.db_info.configure(text=str(e))
            return
        lines = []
        for k, rec in recs:
            errors, warnings = dbrecord.check(rec)
            tag = "slot %d pos %d: " % k
            lines += [tag + "ERROR " + e for e in errors] + [tag + "warning: " + w for w in warnings]
            if not errors and not warnings:
                lines.append(tag + "the record is complete")
        self.db_info.configure(text=NL.join(lines))
        real = [(k, r) for k, r in recs if not dbrecord.is_dummy(r)]
        if not real or self.g.is_simulated:
            return
        self._db_bg("database check", lambda: [("slot %d pos %d: " % k, dbrecord.lookup(r)) for k, r in real],
                    lambda found: self.db_info.configure(text=NL.join(
                        lines + [tag + "database: " + x for tag, xs in found for x in xs])))

    def db_save(self):
        """Every position's record saved locally (out/db_records/)."""
        try:
            recs = self._db_records()
            paths = [dbrecord.save(rec) for _, rec in recs]
            for _, rec in recs:
                dbrecord.save_last(rec)
        except Exception as e:
            self.db_info.configure(text="save: %s" % e)
            return
        # still saved (the run saves by itself), but a wrong name is shown at once, not at Push
        # (operator 2026-12-11: the module records kept the protomodule run's names)
        bad = ["slot %d pos %d: %s" % (k[0], k[1], e) for k, rec in recs if not dbrecord.is_dummy(rec)
               for e in dbrecord.name_kind_errors(rec)]
        self.db_info.configure(text=NL.join(["saved " + NL.join(paths)] + ["!! fix before Push: " + b for b in bad]))
        for path in paths:
            self.say("DB record: saved %s" % path)
        for b in bad:
            self.say("DB record: !! fix before Push: %s" % b)

    def db_push(self):
        """Every position's record: all checked first (one with an error: nothing is sent); dummies
        (no IDs) saved locally only; the others after one confirmation, each its own transaction."""
        try:
            recs = self._db_records()
        except Exception as e:
            self.db_info.configure(text=str(e))
            return
        errs, real, warns = [], [], {}
        for k, rec in recs:
            errors, warnings = dbrecord.check(rec)
            if dbrecord.is_dummy(rec):
                dbrecord.save(rec)
                self.say("DB record: slot %d pos %d: dummy run (no IDs), saved locally and not sent" % k)
                continue
            errs += ["slot %d pos %d: ERROR %s" % (k[0], k[1], e) for e in errors]
            warns[k] = warnings
            real.append((k, rec))
        if errs:
            self.db_info.configure(text=NL.join(errs + ["nothing sent"]))
            return
        if not real:
            self.db_info.configure(text="no record with IDs: nothing to send")
            return
        if self._db_no_database("push"):
            return
        self._db_bg("database check", lambda: [dbrecord.lookup(r) for _, r in real],
                    lambda found: self._db_confirm_push(real, warns, found))

    def _db_confirm_push(self, real, warns, found):
        """LabVIEW's questions first (Cancel = "Rectify parts", the default; OK = "Continue with
        current parts"), for all the records at once, then the rows, record by record."""
        blocks, notes_all, ask = [], [], False
        for (k, rec), fnd in zip(real, found):
            notes = ["!! " + w for w in warns.get(k, [])] + ["database: " + x for x in fnd]
            ask = ask or bool(warns.get(k)) or any(x.startswith("Some ") for x in fnd)
            notes_all += ["slot %d pos %d: %s" % (k[0], k[1], n) for n in notes]
            wrapped = [textwrap.fill(n, 110, subsequent_indent="   ") for n in notes]   # read in full
            blocks.append("--- slot %d pos %d ---" % k + NL + NL.join(wrapped + [dbrecord.describe(rec)]))
        self.db_info.configure(text=NL.join(notes_all))
        q = ("Push = continue with current parts and write these rows; Cancel = rectify parts." if ask
             else "Write these rows to the parts database (%d records)?" % len(real))
        # ask_move, not a message box: four records ran off the screen with no way to the buttons
        # (operator 2026-12-11); ask_move scrolls, keeps its buttons in view and focuses Cancel
        if not ask_move(self.root, "Push to the database", q + NL + NL + (NL + NL).join(blocks), ok_text="Push"):
            self.say("DB record: not sent")
            return
        for _, rec in real:
            dbrecord.save(rec)
            dbrecord.save_last(rec)

        def push_all():
            out = []
            for k, rec in real:
                try:
                    res = dbrecord.push(rec)
                except Exception as e:
                    dbrecord.save(rec, result={"error": str(e)})
                    out.append((k, rec, None, str(e)))
                    continue
                dbrecord.save(rec, result=res)
                out.append((k, rec, res, None))
            return out

        def done(results):
            lines = []
            for k, rec, res, err in results:
                if err:
                    lines.append("slot %d pos %d: NOT SENT: %s" % (k[0], k[1], err))
                else:
                    lines.append("slot %d pos %d: SENT %s %s no %s" % (k[0], k[1], res["table"], res["name"], res["no"]))
                    lines += ["   " + x for x in res["done"]]
            self.db_info.configure(text=NL.join(lines))
            for line in lines:
                self.say("DB record: " + line.strip())
        self.say("DB record: sending %s" % ", ".join(rec["stack_name"] for _, rec in real))
        self._db_bg("push", push_all, done)

    # ------------------------------------------------------------------ component (sensor / hexaboard)
    def _comp_choice(self):
        kind = self.comp_kind.get()
        slot = int(self.comp_slot.get()) - 1 if self.comp_slot.get() in ("1", "2") else 0
        return kind, self.comp_tray.get(), slot

    def _comp_session(self):
        kind, tray_id, slot = self._comp_choice()
        key = (kind, str(tray_id), slot)
        if key not in self.comp_sessions:            # one per part, so several can be measured
            self.comp_sessions[key] = components.ComponentSession(tray_id, kind, slot, cal=self.cal, say=self.say)
        self.comp_session = self.comp_sessions[key]
        self.comp_session.cal = self.cal
        return self.comp_session

    def show_comp(self, quiet=False):
        """Show the chosen part's 4 fiducials and where they were last (no motion)."""
        kind = self.comp_kind.get()
        trays = components.tray_ids(kind)
        self.comp_tray.configure(values=trays)
        if self.comp_tray.get() not in trays:
            self.comp_tray.set(trays[0] if trays else "")
        names = components.TYPES[kind]["names"]
        for (name_lbl, _), n in zip(self.comp_rows, names):
            name_lbl.configure(text=n)
        kind, tray_id, slot = self._comp_choice()
        try:
            lines = components.preview(tray_id, kind, slot, here=self.g.positions())
        except Exception as e:
            lines = ["component: %s" % e]
        for line in ([] if quiet else lines):
            self.say(line)
        s = self.comp_session
        if s is not None and (s.kind, s.tray, s.slot) != (kind, str(tray_id), slot):
            self.comp_session = None                  # another part: switch to its own session
        try:
            self._comp_session()
            self.comp_info.configure(text="component tray %s = folder %s, %s" % (
                tray_id, components.folder(tray_id), components.TYPES[kind]["file"]))
        except Exception as e:
            self.comp_info.configure(text=str(e)[:70])
        self._show_comp_records()
        self._pages_refresh()

    def _comp_id_text(self, s):
        """The Component tab's ID line (operator 2026-12-04: the IDs were on the DB record tab only):
        the part measured in this session, else its last record's, with that record's time (a new
        part may sit there now). As the fiducials' rows (operator 2026-12-04: the box says "ID"):
        "rec" read in this session, "last" the last record's."""
        if s is None:
            return ""
        key = "hexaboard_id" if "hexaboard" in str(s.kind).lower() else "sensor_id"
        if s.result:
            v = (s.result.get(key) or {}).get("id")
            return "rec  %s" % v if v else "not read yet"
        c = getattr(s, "id_last_text", None)
        if c is None:                                 # read once per session (this runs every tick)
            try:
                last = components.last_measurement(s.tray, s.kind, s.slot)
            except Exception:
                last = None
            v = ((last or {}).get(key) or {}).get("id")
            c = ("last %s  (%s; not measured in this session)" % (v, str(last.get("time", "?")).replace("T", " ")[:16])
                 if v else "none yet (not measured in this session)")
            s.id_last_text = c
        return c

    def _show_comp_records(self):
        s = self.comp_session
        for (chip, rec), n in zip(self.comp_rows, components.TYPES[self.comp_kind.get()]["names"]):
            rec.configure(text=self._rec_text(s, n))
            self._paint_fid(chip, s, n)
        lbl = getattr(self, "comp_id_lbl", None)
        if lbl is not None:
            t = self._comp_id_text(s)
            if str(lbl.cget("text")) != t:
                lbl.configure(text=t, foreground="black" if s is not None and s.result else "#606060")
            self._paint_fid(self.comp_id_chip, s, "ID")
        self._finish_state(getattr(self, "comp_finish", None), s)
        lbl = getattr(self, "comp_check_lbl", None)
        if lbl is not None:
            if s is not None and s.result is None and getattr(s, "ch1_failed", None):
                text, color = components.ch1_status({"kind": s.kind, "ch1_check": s.ch1_failed}), TX_ERR
            elif s is not None and s.result is None and getattr(s, "center_failed", None):
                text, color = components.center_status({"kind": s.kind, "center_check": s.center_failed}), TX_ERR
            elif s is not None and s.result:
                text = components.center_status(s.result)
                ch1 = components.ch1_status(s.result)
                color = TX_OK if "COMPLETE" in text else (TX_ERR if "FAILED" in text else TX_WARN)
                if ch1:
                    text += "; " + ch1
                    if "FAILED" in ch1:
                        color = TX_ERR
                    elif "not done" in ch1 and color == TX_OK:
                        color = TX_WARN
            else:
                text, color = "", "black"
            if lbl.cget("text") != text:
                lbl.configure(text=text, foreground=color)

    @staticmethod
    def _finish_state(button, s):
        """Finish & save only when every fiducial is recorded (compute() refuses otherwise)."""
        if button is None:
            return
        ready = s is not None and not s.missing()
        button.state(["!disabled"] if ready else ["disabled"])

    @staticmethod
    def _rec_text(s, name):
        """rec: the recorded position; next: where Go to will look (predicted from the fiducials
        recorded so far); found: where Find part put it; last: the last record, before anything
        is recorded in this session."""
        if s is None or name not in s.last:
            return ""
        v = s.measured.get(name)
        if v:
            return "rec  X %.4f Y %.4f Z %.4f%s%s" % (v[0], v[1], v[2], " by eye" if name in s.manual else "",
                                                     " (check)" if name in s.warned else "")
        x, y, z, _ = s.predicted(name)
        return "%s X %.4f Y %.4f Z %.4f" % ("next" if s.measured else ("found" if s.guess else "last"), x, y, z)

    def comp_step(self, step, index):
        """One component step from its button: go_to / align / record fiducial `index`, or compute."""
        if not self.comp_tray.get():
            return
        try:
            s = self._comp_session()
        except Exception as e:
            self.say("component: %s" % e)
            return
        name = None if index is None else s.NAMES[index]
        save = not self.g.is_simulated

        axis = self.comp_id_axis.get() or components.ID_SCAN["axis"]            # read in the UI thread

        def run():
            if step == "compute":
                return self._comp_finish(s, save, axis)
            if step == "record":
                return "X %.4f Y %.4f Z %.4f" % tuple(self._record(s, name))
            getattr(s, step)(self.g, name)
        self.submit("%s %s%s" % (s.label, step.replace("_", " "), "" if name is None else " " + name), run)

    def comp_point(self, which):
        """Validation: go to the computed center / CH1 / ID (shown and confirmed first)."""
        s = self.comp_session
        if s is None or s.result is None:
            self.say("component: press Finish & save first")
            return
        self.submit("%s go to %s" % (s.label, which), s.go_to_point, self.g, which)

    def measure_comp(self):
        """Measure all (auto): Go to, Align, Record for each of the 4 fiducials, then Compute.
        Every motion is shown and confirmed; it stops at the first problem."""
        if not self.comp_tray.get():
            return
        try:
            s = self._comp_session()
        except Exception as e:
            self.say("component: %s" % e)
            return
        save = not self.g.is_simulated

        if self.busy:                              # before touching the session
            self.say("busy - wait or ABORT")
            return
        axis = self.comp_id_axis.get() or components.ID_SCAN["axis"]

        def run():
            self.env_at_start("measure %s" % s.label)
            return self._measure_comp_work(s, save, axis)
        self.submit("measure %s" % s.label, run)

    def _comp_session_for(self, kind, tray_id, slot):
        """The measuring session of a part (slot: 0/1 = position 1/2), made when needed."""
        key = (kind, str(tray_id), int(slot))
        if key not in self.comp_sessions:
            self.comp_sessions[key] = components.ComponentSession(tray_id, kind, int(slot), cal=self.cal, say=self.say)
        self.comp_sessions[key].cal = self.cal
        return self.comp_sessions[key]

    def _measure_comp_work(self, s, save, axis):
        """Worker: Measure all of a part (the webcam's guess first, then the 4 fiducials, Compute;
        a sensor's center check and ID; the webcam reference; its page button flashing meanwhile).
        Returns the summary text."""
        return self._measuring(s, self._measure_comp_steps, s, save, axis)

    def _measure_comp_steps(self, s, save, axis):
        self._follow("Component", lambda: self._op_select_comp(s))       # the panel follows the run
        self._show_run_feature(s.feature)
        todo, kept = s.start_measure_all()
        self._say_kept(s, todo, kept)
        s.webcam_unconfirmed = None
        if not s.measured and webcam.TRACK["before_measure"]:
            # where the part is now, from the webcam (2026-11-21): fresh pictures of this part right
            # before its microscope step, never an earlier guess (operator 2026-12-04: one part at a
            # time, webcam then microscope, as for silicons; a 15:13 guess taken while a silicon sat
            # there sent the 15:57 hexaboard FD1 3.4 mm off). Nothing found: the last record.
            s.guess, s.guess_from, s.own_guess = {}, "edge search", set()
            self._webcam_guess(s)
        if getattr(s, "webcam_unconfirmed", None) and not s.measured and not self.g.dry_run:
            # operator 2026-12-03: report rather than guide the microscope to a wrong spot. The part's own
            # exposure first (2026-12-06: a silicon was handed over at the assembly tray's 15 ms, not its 5)
            try:
                self.g.camera_choice = None
                self.g.apply_camera_for(s.feature)
            except Exception as e:                     # noqa: BLE001 - the operator can set it
                self.g.log.warning("camera for %s before the handover: %s", s.feature, e)
            first = [n for n in todo if n not in s.measured][:1]
            self._op_wait(why="%s: %s; its outline's guess can be mm off. Find %s with the microscope (Go to, jog, "
                              "Align), Record it, then Resume" % (s.label, s.webcam_unconfirmed,
                                                                     first[0] if first else "the first fiducial"),
                          select=lambda: self._op_select_comp(s), help_for=(s, first[0] if first else None))
        sel = lambda: self._op_select_comp(s)
        s.interrupt = self.op_control.is_set          # Pause stops a look-around (2026-11-25)
        for name in todo:
            self._op_wait(select=sel)              # Pause pressed: wait here
            if name in s.measured:                 # recorded by the operator meanwhile
                continue
            s.now_fid = name
            s.go_to(self.g, name, strict=True)
            try:
                s.align(self.g, name)
            except components.ComponentError as e:
                # not found (in view, nor in the images around): the operator finds it
                if self.g.dry_run:
                    raise
                self._op_wait(why="%s %s: %s -- find it (jog; Focus, Detect, Center), Record it, then Resume"
                              % (s.label, name, e), select=sel, help_for=(s, name))
                if name in s.measured:
                    continue
                self._after_hand_back(s, name)
                s.align(self.g, name)
            self._record(s, name, strict=True)
        out = self._comp_finish(s, save, axis)
        if components.is_sensor(s.result or {}):
            out = "%s; %s" % (out, self._silicon_checks(s, axis))
        if s.result is not None and save:
            out = "%s; %s" % (out, self._webcam_reference(s))
            if s.kind in hbcode.LABEL:
                s.now_fid = "ID"
                out = "%s; %s" % (out, self._hexaboard_id(s))   # its label's ID (operator 2026-11-24)
                if getattr(s, "hb_id_failed", None):
                    self._hb_id_rotation_check(s)
        return out

    def _hb_id_rotation_check(self, s):
        """Worker: the label's code was looked for and not found or not read. That can mean the board
        is turned (e.g. 180 deg: FD1 where FD4 should be, the label elsewhere), so the operator checks
        its rotation and confirms (operator 2026-12-06); Cancel stops here. Always asked (by eye)."""
        why = s.hb_id_failed
        self.say("!! %s: hexaboard ID not read (%s): check the board's rotation" % (s.label, why))
        self.g.log.warning("%s: hexaboard ID not read (%s): rotation check asked", s.label, why)
        ok = self._ask_ok("!! Hexaboard ID not read: check the rotation",
                          "%s: the label's code was not found or not read (%s).\n\n"
                          "This can mean the board is turned on the tray (e.g. by 180 deg: FD1 where FD4 "
                          "should be, the label in another place).\n"
                          "Check the board's rotation on the tray.\n\n"
                          "OK: the rotation is right, go on (read the ID again later: Read HB ID).\n"
                          "Cancel: stop here (its 4 FDs are recorded; turn the board and measure it again)."
                          % (s.label, why))
        if not ok:
            raise components.ComponentError("%s: stopped: hexaboard ID not read, the operator is checking its "
                                            "rotation" % s.label)
        self.g.log.info("%s: rotation confirmed by the operator (ID not read)", s.label)

    def _hexaboard_id(self, s):
        """Worker, after a hexaboard's 4 FDs and its webcam reference: its ID from the label's Data
        Matrix (hbcode.read: head over the label, lowered, focused), kept with the measurement and
        put into the DB record tab. Never in the way: not read, the measurement stands and the ID
        can be read again (Read HB ID, job read_hexaboard_id) or typed (job set_hexaboard_id)."""
        s.hb_id_failed = None                  # looked for and not read: the rotation check (2026-12-06)
        if self.wc_cal is None:
            return "hexaboard ID not read (webcam not calibrated)"
        if self.g.dry_run:
            return "hexaboard ID: dry-run"
        r = s.result
        try:
            res = hbcode.read(self.g, self._webcam(), self.wc_cal, r["measured"], kind=s.kind, say=self.say,
                              xlim=self._xlim(), save_dir=os.path.join(config.PYGANTRY_DIR, "out", "images",
                                                                       "hexaboard_labels"))
        except (hbcode.HBCodeError, webcam.WebcamError, ImportError, OSError) as e:
            self.say("%s: hexaboard ID not read: %s" % (s.label, e))
            s.hb_id_failed = str(e)
            return "hexaboard ID not read (%s)" % e
        s.hb_read = res
        if not res["id"]:
            s.hb_id_failed = ("code read differently: " + ", ".join(res["reads"]) if res["reads"]
                              else "no code found where the label should be")
            return "hexaboard ID not read (reads: %s; picture %s)" % (", ".join(res["reads"]) or "none", res["image"])
        hid = res["id"]
        components.set_hexaboard_id(self.g, r, hid, res["image"], read_by="label (webcam, %d reads)" % len(res["reads"]))
        self.ui_calls.put(lambda: self._db_hexaboard_id(hid, s.tray, s.slot + 1))
        return "hexaboard ID %s" % hid

    def _db_hexaboard_id(self, hid, comp_tray=None, comp_pos=None):
        """UI thread: the hexaboard ID as the top layer of the module record(s) of the assembly
        position(s) that take this part (_db_part_id)."""
        self._db_part_id("module", hid, comp_tray, comp_pos, "hexaboard ID")

    def _silicon_checks(self, s, axis):
        """Worker, right after a sensor's 4 fiducials (operator 2026-11-16): the center check,
        then the ID read from its boxes (kept without a question when they read cleanly) and put
        into the DB record tab. A failed center check drops the result, as its button does."""
        try:
            components.check_center(self.g, s.result, ask=self._ask_ok, say=self.say)
        except components.ComponentError:
            s.center_failed = s.result.get("center_check")
            s.result = None
            raise
        ch1 = self._ch1_check_run(s)
        s.now_fid = "ID"
        sid = self._read_id(s.result, axis, auto=True)
        return "center check OK; %s; sensor ID %s" % ("CH1 check OK" if ch1 else "no CH1 check", sid)

    def _ch1_check_run(self, s):
        """Worker: the CH1 check of the session's silicon (operator 2026-11-25, as LabVIEW's).
        A failed one drops the result: the silicon must be placed again and measured."""
        try:
            return components.check_ch1(self.g, s.result, ask=self._ask_ok, say=self.say,
                                        feature=getattr(s, "feature", "LD Sensor Fiducial"))
        except components.ComponentError:
            s.ch1_failed = s.result.get("ch1_check")
            s.result = None
            raise

    def comp_ch1_check(self):
        s = self.comp_session
        if s is None or s.result is None:
            self.say("component: press Finish & save first")
            return
        if not components.is_sensor(s.result):
            self.say("CH1 check: silicon only for now")
            return
        self.submit("%s CH1 check" % s.label, self._ch1_check_run, s)

    def comp_ch1_reference(self):
        """Keep the microscope's picture as the reference CH1 picture of this part type (no motion).
        Press Go to CH1 first, and check by eye that it is CH1: the pad with a step cut into one
        corner, with slanted pads next to it."""
        s = self.comp_session
        if s is None or s.result is None:
            self.say("component: press Finish & save first, then Go to CH1")
            return
        p, ch = self.g.positions(), s.result["CH1"]
        if math.hypot(p["x"] - ch[0], p["y"] - ch[1]) > 0.2:
            self.say("CH1 reference: the camera is not at the computed CH1 (press Go to CH1 first)")
            return

        def run():
            from pygantry import fiducials as F
            frame = F._fresh_frame(self.g, (self.g.camera_settings() or {}).get("exposure_us") or 15000, settle_s=0.2)
            if not self._ask_ok("CH1 reference", "Keep the picture in view as the reference of CH1 (%s)?" % s.kind
                                + NL + "It must show CH1's pad (a step cut into one corner, slanted pads next "
                                "to it), sharp, at the day's exposure."):
                return "CH1 reference: not changed"
            path = components.set_ch1_reference(s.kind, frame, s.slot, source=s.label)
            return "CH1 reference kept: %s" % path
        self.submit("%s CH1 reference" % s.label, run)

    def _comp_finish(self, s, save, axis=None):
        """Worker: Finish & save: compute and save. The silicon Center check and Read ID are
        their own buttons (operator, 2026-11-14)."""
        r = s.compute(self.g, save=save)
        for line in components.summary(r).splitlines():
            self.say(line)
        if components.is_sensor(r):
            self.say("silicon: Center check next (and Read ID if needed)")
        return r.get("saved_to", "not saved")

    def _ask_ok(self, title, text):
        return self._ask_from_worker(title, text, ok_text="OK")

    def _read_id(self, r, axis=None, auto=False):
        """Worker: scan the ID, the operator types it, kept with the measurement. axis: read from
        the dropdown in the UI thread (tkinter is not touched here)."""
        strip, folder = components.scan_id(self.g, r, self.cal, axis=axis, say=self.say)
        if self.g.dry_run:
            return None
        cal = self.cal or fiducials.load_calibration()
        mm_px = math.sqrt(abs(float(cal.A[0][0]) * float(cal.A[1][1]) - float(cal.A[0][1]) * float(cal.A[1][0])))
        try:
            dec = components.decode_id(strip, mm_px / components.ID_SCAN["scale"], kind=r.get("kind", ""))
        except Exception as e:                   # never in the way: the operator can still type it
            dec = {"ok": False, "id": "", "message": "not read (%s)" % e, "image": strip}
        self.g.log.info("sensor ID boxes: %s%s (%s)", dec["id"] + ", " if dec["id"] else "", dec["message"], folder)
        self.say("sensor ID boxes: %s%s" % (dec["id"] + ", " if dec["id"] else "", dec["message"]))
        if dec["id"]:
            text = ("Read from the boxes: %s (green box = 1; each group of 4 is one digit, its first box the "
                    "lowest bit). Check it against the image, correct it if needed, OK." % dec["id"])
        else:
            text = ("The boxes could not be read (%s). Read the 6 digits from the boxes in the image: groups "
                    "of 4, a burn mark = 1, the first box of a group the lowest bit, the last group first."
                    % dec["message"])
        if auto and dec.get("ok") and dec["id"] and not dec.get("other"):
            sid = dec["id"]                       # read cleanly: no question (operator 2026-11-16)
            how = "read from the boxes"
            components.set_sensor_id(self.g, r, sid, folder, read_by=how)
            self.say("sensor ID %s, %s (component tray %s %s)" % (sid, how, r.get("component_tray"), r.get("slot")))
            self.ui_calls.put(lambda: self._db_sensor_id(sid, r.get("component_tray"), r.get("slot")))
            return sid
        sid = self._enter_id(dec.get("image", strip), text + NL + ("images: %s" % folder if folder else ""),
                             value=dec["id"])
        if sid is None:
            raise components.ComponentError("not entered")
        how = ("read from the boxes, checked by the operator" if dec["id"] and sid == dec["id"]
               else "typed by the operator" + (" (the boxes read %s)" % dec["id"] if dec["id"] else ""))
        components.set_sensor_id(self.g, r, sid, folder, read_by=how)
        self.say("sensor ID %s, %s (component tray %s %s)" % (sid, how, r.get("component_tray"), r.get("slot")))
        self.ui_calls.put(lambda: self._db_sensor_id(sid, r.get("component_tray"), r.get("slot")))
        return sid

    def _db_sensor_id(self, sid, comp_tray=None, comp_pos=None):
        """UI thread: the sensor ID (TTU's database names: <ID>_0) as the top layer of the protomodule
        record(s) of the assembly position(s) that take this part (_db_part_id)."""
        if comp_pos in components.SLOTS:
            comp_pos = components.SLOTS.index(comp_pos) + 1
        self._db_part_id("proto", "%s_0" % sid, comp_tray, comp_pos, "sensor ID")

    # -- one record per assembled position (operator 2026-11-24: N positions -> N parts, N baseplates,
    #    N (proto)modules). The form shows one; its table slot / position pick which. The fields
    #    below are kept per position, the rest (type, batches, operator, times...) are shared.
    def _db_proto_name(self):
        """UI thread: on a protomodule record, a module name (the module label scanned) becomes
        the protomodule's, M -> P (operator 2026-12-12)."""
        if self.dbv["ass_type"].get().strip() != "proto":
            return
        name = self.dbv["stack_name"].get()
        p = dbrecord.proto_name_for(name)
        if p and p != name:
            self.dbv["stack_name"].set(p)
            self.say("DB record: protomodule name %s (from the module label %s, M -> P)" % (p, name.strip()))

    DB_PER_POSITION = ("base_layer_id", "top_layer_id", "stack_name", "sen_grade", "sen_thickness", "ass_tray_id",
                       "comp_tray_id", "put_id", "comment")
    DB_PART_FIELDS = ("base_layer_id", "top_layer_id", "stack_name", "sen_grade", "put_id", "comment")

    def _db_form_key(self):
        try:
            return int(self.dbv["slot"].get()), int(self.dbv["pos"].get())
        except (ValueError, KeyError):
            return None

    def _db_switch(self):
        """UI thread (the form's slot or position changed): keep the shown position's own fields,
        show the new one's (blank part IDs and name for a position not filled yet)."""
        if getattr(self, "_db_switching", False) or not hasattr(self, "db_recs"):
            return
        new, old = self._db_form_key(), getattr(self, "_db_key", None)
        if new is None or new == old:
            return
        if old is not None:
            self.db_recs[old] = {k: self.dbv[k].get() for k in self.DB_PER_POSITION}
        self._db_key = new
        stored = self.db_recs.get(new)
        self._db_switching = True
        try:
            for k in self.DB_PER_POSITION:
                if stored is not None:
                    self.dbv[k].set(stored.get(k, ""))
                elif k in self.DB_PART_FIELDS:
                    self.dbv[k].set("")
        finally:
            self._db_switching = False
        self._db_status()

    def _db_fields_of(self, key):
        """The per-position fields of position key (the form's, when it is the one shown)."""
        if key == getattr(self, "_db_key", None):
            return {k: self.dbv[k].get() for k in self.DB_PER_POSITION}
        return dict(self.db_recs.get(key) or {})

    def _db_put(self, key, values):
        """Set per-position fields of position key (in the form, when it is the one shown)."""
        if key == getattr(self, "_db_key", None):
            for k, v in values.items():
                self.dbv[k].set(v)
        else:
            rec = self.db_recs.setdefault(key, {k: "" for k in self.DB_PER_POSITION})
            rec.update(values)
        self._db_status()

    def _db_status(self):
        """UI thread: one line with each position's record: what it has."""
        if not hasattr(self, "db_recs_lbl"):
            return
        cur = getattr(self, "_db_key", None)
        keys = sorted(set(self.db_recs) | ({cur} if cur else set()))
        parts = []
        for k in keys:
            v = self._db_fields_of(k)
            have = ["%s %s" % (n, v[f]) for n, f in (("base", "base_layer_id"), ("top", "top_layer_id"),
                                                     ("name", "stack_name")) if str(v.get(f, "")).strip()]
            if not have and k != cur:
                continue
            parts.append("%sslot %d pos %d: %s" % ("> " if k == cur else "", k[0], k[1], ", ".join(have) or "empty"))
        self.db_recs_lbl.configure(text="records:  " + "   |   ".join(parts))
        self._db_tabs()

    def _db_pick(self):
        """A record button: the form shows that position's record."""
        sl, ps = self.db_posvar.get().split(":")
        self.dbv["slot"].set(sl)
        self.dbv["pos"].set(ps)
        self._db_tabs()                              # the record shown in bold

    def _db_all_keys(self):
        """The positions with a record: the Run panel's ticked ones, any with a part field typed in,
        and the one shown."""
        ks = {(int(t["slot"]), int(t["pos"])) for t in self._targets("run", check=False)}
        for k in self.TARGETS:
            v = self._db_fields_of(k)
            if any(str(v.get(f, "")).strip() for f in self.DB_PART_FIELDS):
                ks.add(k)
        cur = getattr(self, "_db_key", None)
        if cur is not None:
            ks.add(cur)
        return sorted(ks)

    def _db_tabs(self):
        """The record buttons: one per position with a record, a check mark when its IDs and name
        are in."""
        if not hasattr(self, "db_pos_btns"):
            return
        used = self._run_keys()
        for b in self.db_pos_btns.values():
            b.pack_forget()
        self.db_lvpos_lbl.pack_forget()
        for k in self.TARGETS:                      # every position; grey when not in the run
            v = self._db_fields_of(k)               # (operator 2026-11-25)
            done = all(str(v.get(f, "")).strip() for f in ("base_layer_id", "top_layer_id", "stack_name"))
            self._paint_chip(self.db_pos_btns[k], "off" if k not in used else ("done" if done else "todo"),
                             "slot %d pos %d%s" % (k[0], k[1], "  " + chr(0x2713) if done else ""))
            self.db_pos_btns[k].pack(side="left", padx=(0, 2))
        self.db_lvpos_lbl.pack(side="left", padx=(8, 0))

    def _db_part_id(self, ass_type, value, comp_tray, comp_pos, what):
        """UI thread: a part's ID read on the gantry as the top layer of the record of every ticked
        assembly position that takes this part (its slot's component tray, the same position); with
        none ticked, the record shown (as before)."""
        if not hasattr(self, "dbv"):
            return
        keys = []
        if comp_tray is not None and comp_pos is not None:
            for t in self._targets("asm", check=False):
                if str(t.get("comp_tray")) == str(comp_tray) and int(t["pos"]) == int(comp_pos):
                    keys.append((int(t["slot"]), int(t["pos"])))
        if not keys and comp_tray is not None and comp_pos is not None:
            # none ticked: the slot whose component tray it is on the Run panel, the same position
            # (2026-12-03: comp tray 2's hexaboards went into slot 1's records, the record shown)
            tg = getattr(self, "tg_asm", None)
            for slot in (1, 2):
                ct = tg["ctray"][slot].get() if tg and tg.get("ctray") else ""
                if str(ct).strip() == str(comp_tray) and (slot, int(comp_pos)) in self.TARGETS:
                    keys.append((slot, int(comp_pos)))
        if not keys:
            msg = ("DB record: %s %s not put in a record (no slot takes component tray %s on the Run panel)"
                   % (what, value, comp_tray))
            self.say(msg)
            self.g.log.warning(msg)
            return
        for k in keys:
            vals = {"top_layer_id": value}
            if comp_tray not in (None, ""):
                vals["comp_tray_id"] = str(comp_tray)
            self._db_put(k, vals)
            self.say("DB record slot %d pos %d: %s %s" % (k[0], k[1], what, value))
            self.g.log.info("DB record slot %d pos %d: %s %s (component tray %s pos %s)", k[0], k[1], what, value,
                            comp_tray, comp_pos)

    def comp_center_check(self):
        s = self.comp_session
        if s is None or s.result is None:
            self.say("component: press Finish & save first")
            return
        if not components.is_sensor(s.result):
            self.say("center check: silicon only (a hexaboard's center is a big hole)")
            return
        def run():
            try:
                return components.check_center(self.g, s.result, ask=self._ask_ok, say=self.say)
            except components.ComponentError:
                s.center_failed = s.result.get("center_check")
                s.result = None               # not usable for pick and place: measure it again
                raise
        self.submit("%s center check" % s.label, run)

    def comp_read_id(self):
        s = self.comp_session
        if s is None or s.result is None:
            self.say("component: press Finish & save first")
            return
        if not components.is_sensor(s.result):
            self.say("Read ID: silicon only")
            return
        self.submit("%s read ID" % s.label, self._read_id, s.result, self.comp_id_axis.get() or components.ID_SCAN["axis"])

    def exposure_series(self):
        """No motion: images of what is in view at several exposures and gains (fiducials.SERIES),
        each run through the detector of the Fiducials dropdown; saved under out/images/series_*.
        The camera settings are restored afterwards."""
        feature = self.feature.get()
        self.say("exposure series: %d images of %s, no motion" % (len(fiducials.SERIES), feature))

        def run():
            folder, rows = fiducials.exposure_series(self.g, feature, say=self.say)
            return "%d/%d found; saved in %s" % (sum(r["found"] for r in rows), len(rows), folder)
        self.submit("exposure series", run)

    def save_image(self):
        if self.frame is None:
            return
        import cv2
        d = os.path.join(fiducials.config_mod.PYGANTRY_DIR, "out", "images")
        os.makedirs(d, exist_ok=True)
        p = os.path.join(d, time.strftime("%Y%m%d_%H%M%S.png"))
        cv2.imwrite(p, self.frame)
        self.say("saved %s" % p)

    def release_ui(self, timeout_s=10.0):
        """Stop the background threads and drop the Tk image while the window still exists.
        Tk/Tcl objects must never be released from another thread (Tcl panics), so the threads
        are joined here, in the UI thread, before the window is destroyed."""
        self.stop.set()
        if self.job_server is not None:
            try:
                self.job_server.shutdown()
                self.job_server.server_close()
            except Exception:
                pass
        for t in self._threads:
            t.join(timeout_s)
        try:
            self.canvas.configure(image="")
            self.wc_view.configure(image="")
        except Exception:
            pass
        self.photo = None
        self.wc_photo = None
        if getattr(self, "webcam", None) is not None:
            try:
                self.webcam.close()
            except Exception:
                pass

    LAYOUT_FILE = os.path.join(config.PYGANTRY_DIR, "out", "gui_layout.json")
    LAYOUT_DEFAULT = 0.62               # the left side's share of the window's width

    def _layout_restore(self):
        """UI thread: the divider where the operator left it (as a share of the width)."""
        frac = self.LAYOUT_DEFAULT
        try:
            with open(self.LAYOUT_FILE) as f:
                frac = float(json.load(f).get("left_share", frac))
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        frac = min(0.9, max(0.2, frac))
        try:
            w = self.split.winfo_width()
            if w > 100:
                self.split.sashpos(0, int(w * frac))
        except tk.TclError:
            pass

    def _layout_save(self):
        """UI thread: keep the divider's place (after the operator moved it)."""
        try:
            w = self.split.winfo_width()
            if w <= 100:
                return
            frac = round(self.split.sashpos(0) / float(w), 3)
            os.makedirs(os.path.dirname(self.LAYOUT_FILE), exist_ok=True)
            with open(self.LAYOUT_FILE, "w") as f:
                json.dump({"left_share": frac}, f)
        except (tk.TclError, OSError):
            pass

    def _valves_on(self):
        try:
            return sorted(n for n, v in self.g.valves().items() if v)
        except Exception as e:
            self.g.log.warning("close: could not read the valves: %s", e)
            return []

    def quit(self):
        """Close. With vacuum valves ON, a reminder: the operator decides (2026-11-24: never turn
        the vacuum off by itself on close). Yes = all off, then close; No = close and leave them ON;
        Cancel = stay open."""
        on = self._valves_on()
        if on:
            ans = messagebox.askyesnocancel(
                "Vacuum still ON", NL.join(["These vacuum valves are ON:", ""] + ["  " + n for n in on] + [
                    "", "Turn them OFF before closing?", "",
                    "Yes = turn every valve off, then close",
                    "No = leave them ON and close",
                    "Cancel = do not close"]), default="cancel", parent=self.root)
            if ans is None:
                return
            if ans:
                try:
                    self.g.all_valves_off()
                    self.g.log.warning("close: the operator turned all valves off")
                except Exception as e:
                    messagebox.showerror("Vacuum", "Could not turn the valves off: %s" % e, parent=self.root)
                    return
            else:
                self.g.log.warning("close: the operator left these valves ON: %s", ", ".join(on))
        self.release_ui()
        try:
            self.g.close()
        finally:
            self.root.destroy()


def _xyzu(t):
    return "X %.3f  Y %.3f  Z %.3f  U %.3f deg" % (t[0], t[1], t[2], math.degrees(t[3]))


def make_sim_gantry():
    import cv2
    import numpy as np
    from .. import config
    scene = cv2.imread(os.path.join(config.FIDUCIAL_VISION_DIR, "tests", "data", "newcam_tray.png"), 0)
    cfg = config.load()
    # the simulated camera uses the same pixel scale as the real calibration (TTU: 0.44 um/px,
    # field of view about 1.15 x 0.86 mm), so Detect/Center behave as on the gantry
    try:
        cal = fiducials.load_calibration()
        A = np.asarray(cal.A, float) if cal.calibrated else None
    except Exception:
        A = None
    if A is None:
        A = 0.00044246 * np.eye(2)
    g = Gantry.simulated(cfg, dry_run=False, scene=scene, mm_per_px=A,
                         scene_origin=(0.15, 0.1),       # tray dot about 0.18 mm from home: in view
                         focus_z=0.12)                   # sharp at Z = 0.12 mm (Z+ is down)
    return g


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="simulated gantry and camera")
    ap.add_argument("--live", action="store_true", help="allow leaving dry-run on the real gantry")
    ap.add_argument("--job-port", type=int, default=jobs.DEFAULT_PORT,
                    help="local job interface port (127.0.0.1; 0 = none); remote jobs stay OFF until ticked")
    a = ap.parse_args(argv)
    g = make_sim_gantry() if a.sim else Gantry.hardware(dry_run=True)
    root = tk.Tk()
    try:
        root.state("zoomed")               # maximized (operator 2026-12-12: it opened wider than the screen)
    except tk.TclError:
        pass
    JogCamApp(root, g, allow_live=a.live or a.sim, job_port=a.job_port or None)
    root.mainloop()


if __name__ == "__main__":
    main()
