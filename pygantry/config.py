"""Configuration: pygantry's own copy of the gantry's Assembly Data text files (the same
formats as LabVIEW's) plus machine.json (axis names, safety limits, speeds).

pygantry is self-contained: assembly_data/ and fiducial_vision/ are its own copies, made
2026-11-12 from TTU's LabVIEW (Desktop/GantryDB_newCam_v2) and the gantry-main repo. Nothing
is read from or written to the LabVIEW folders.
"""
import json
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

PKG_DIR = os.path.dirname(os.path.abspath(__file__))
PYGANTRY_DIR = os.path.dirname(PKG_DIR)

# pygantry's own copy of fiducial_vision (copied from the LabVIEW repo 2026-11-12)
FIDUCIAL_VISION_DIR = os.path.join(PYGANTRY_DIR, "fiducial_vision")
# pygantry's own copy of Assembly Data (Controllers, Coordinate Data, Glue Pattern Data,
# Database Config without conn.txt), from TTU's LabVIEW on 2026-11-12. PYGANTRY_ASSEMBLY_DATA
# overrides it (e.g. to try another copy).
ASSEMBLY_DATA = os.path.normpath(os.environ.get("PYGANTRY_ASSEMBLY_DATA")
                                 or os.path.join(PYGANTRY_DIR, "assembly_data"))
CONTROLLERS_DIR = os.path.join(ASSEMBLY_DATA, "Controllers")
MACHINE_JSON = os.path.join(PYGANTRY_DIR, "config", "machine.json")


@dataclass
class PinMap:
    """A Sensors.txt / Valves.txt file: DAQ module plus named lines (channel -1 = not used)."""
    module: str
    pins: List[Tuple[str, int]]

    def used(self) -> List[Tuple[str, int]]:
        return [(n, c) for n, c in self.pins if c >= 0]

    def channel(self, name: str) -> int:
        for n, c in self.pins:
            if n == name:
                return c
        raise KeyError("no line named %r (known: %s)" % (name, ", ".join(n for n, _ in self.pins)))


def read_pin_map(path: str) -> PinMap:
    rows = [l.rstrip("\r\n").split("\t") for l in open(path) if l.strip()]
    module = rows[0][-1].strip()
    pins, seen = [], set()
    for r in rows[1:]:
        name = r[0].strip()
        ch = int(r[-1].split()[-1])
        if ch >= 0 and name in seen:
            # LabVIEW reads these files by row, so repeated names went unnoticed there
            # (TTU Sensors.txt lists "Region 2 pos 1/2 Si/PCB sensor" twice). Keep both lines.
            name = "%s [line %d]" % (name, ch)
        seen.add(name)
        pins.append((name, ch))
    return PinMap(module, pins)


def read_first_line(path: str) -> str:
    with open(path) as f:
        return f.readline().strip()


def read_screen(path: str) -> Tuple[float, str]:
    """Screen.txt: rotation (deg) and mirroring ('None', 'Vertical', ...)."""
    lines = [l.strip() for l in open(path) if l.strip()]
    return float(lines[0]), (lines[1] if len(lines) > 1 else "None")


@dataclass
class AxisConfig:
    name: str                       # controller axis name, e.g. "X"
    low: Optional[float]            # pygantry soft limit (None = no limit, e.g. rotation)
    high: Optional[float]
    max_speed: float                # pygantry speed cap (units/s), below the controller clamp
    default_speed: float


@dataclass
class MachineConfig:
    axes: Dict[str, AxisConfig]     # logical name ("x", "y", "z", "u") -> axis config
    max_step: Optional[float]       # longest single XY move (mm); None = no limit
    z_safe: Optional[float]         # XY moves only allowed with Z at/above this height; None = not enforced
    light_curtain_sensor: Optional[str]
    sensors: PinMap
    valves: PinMap
    dispenser_port: str
    camera_name: str
    screen_rotation: float
    screen_mirror: str
    compression_sensor: str = "Compression Sensor"
    compression_pressed_state: bool = False   # TTU: ON at rest, OFF when pressed
    home_preamble: List[str] = field(default_factory=list)      # controller commands, sent as written
    home_speeds: Dict[str, float] = field(default_factory=dict)  # temporary controller HomeSpeed per axis
    z_up_sign: int = 1              # +1: Z+ is up (UCSB); -1: Z+ is down (TTU)
    travel_z: Optional[float] = None  # Z to raise to before long XY travel (None = travel at the current Z)
    travel_min: float = 1.0         # XY moves longer than this (mm) with the head below travel_z are travels
    travel_z_speeds: dict = field(default_factory=dict)   # {"up": mm/s, "down": mm/s} for travel Z moves
    travel_xy_speed: Optional[float] = None   # XY speed of routine travels (travel_to); None = default_speed
    camera_default: dict = field(default_factory=lambda: {"exposure_us": 15000.0, "gain": 1.0})
    camera_features: dict = field(default_factory=dict)   # feature -> {exposure_us, gain}
    home_steps: List[dict] = field(default_factory=lambda: [{"home": ["z"]}, {"home": ["x", "y", "u"]}])
    notes: List[str] = field(default_factory=list)

    def axis(self, logical: str) -> AxisConfig:
        return self.axes[logical]


def load(machine_json: str = MACHINE_JSON, controllers_dir: str = CONTROLLERS_DIR) -> MachineConfig:
    with open(machine_json) as f:
        m = json.load(f)
    axes = {k: AxisConfig(name=v["name"], low=v.get("low"), high=v.get("high"),
                          max_speed=float(v["max_speed"]), default_speed=float(v["default_speed"]))
            for k, v in m["axes"].items()}
    rot, mir = read_screen(os.path.join(controllers_dir, "Screen.txt"))
    comp = m.get("compression_sensor", {})
    home = m.get("home", {})
    extra = {}
    if "steps" in home:
        for st in home["steps"]:
            kinds = set(st) & {"home", "move"}
            if len(kinds) != 1 or set(st) - {"home", "move", "speed"} or ("speed" in st and "move" not in st):
                raise ValueError("home step must be {'home': [...]} or {'move': {...}, 'speed': s}: %r" % st)
        extra["home_steps"] = home["steps"]
    if int(m.get("z_up_sign", 1)) not in (1, -1):
        raise ValueError("z_up_sign must be 1 or -1")
    return MachineConfig(
        home_preamble=list(home.get("preamble", [])),
        home_speeds={k: float(v) for k, v in home.get("home_speeds", {}).items()},
        **extra,
        compression_sensor=comp.get("name", "Compression Sensor"),
        compression_pressed_state=bool(comp.get("pressed_state", False)),
        axes=axes,
        max_step=m.get("max_step_mm"),
        z_safe=m.get("z_safe_mm"),
        z_up_sign=int(m.get("z_up_sign", 1)),
        travel_z=m.get("travel_z_mm"),
        travel_min=float(m.get("travel_min_mm", 1.0)),
        travel_z_speeds={k: float(v) for k, v in m.get("travel_z_speeds", {}).items()},
        travel_xy_speed=(float(m["travel_xy_speed"]) if m.get("travel_xy_speed") is not None else None),
        camera_default=dict(m.get("camera", {}).get("default", {"exposure_us": 15000.0, "gain": 1.0})),
        camera_features=dict(m.get("camera", {}).get("features", {})),
        light_curtain_sensor=m.get("light_curtain_sensor"),
        sensors=read_pin_map(os.path.join(controllers_dir, "Sensors.txt")),
        valves=read_pin_map(os.path.join(controllers_dir, "Valves.txt")),
        dispenser_port=read_first_line(os.path.join(controllers_dir, "Dispenser.txt")),
        camera_name=m.get("camera_name", "cam7"),
        screen_rotation=rot,
        screen_mirror=mir,
        notes=m.get("_notes", []),
    )
