import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PYGANTRY_DIR = os.path.dirname(HERE)
sys.path.insert(0, PYGANTRY_DIR)
from pygantry import config as _config  # noqa: E402
sys.path.insert(0, _config.FIDUCIAL_VISION_DIR)


def pytest_configure(config):
    config.addinivalue_line("markers", "hardware: talks to the real gantry (read-only); run with PYGANTRY_HW=1")


def pytest_collection_modifyitems(config, items):
    if os.environ.get("PYGANTRY_HW") == "1":
        return
    skip = pytest.mark.skip(reason="hardware test: set PYGANTRY_HW=1 (close LabVIEW first)")
    for item in items:
        if "hardware" in item.keywords:
            item.add_marker(skip)


@pytest.fixture(scope="session", autouse=True)
def _vision_log_in_tmp(tmp_path_factory):
    """Simulator detections log to a temporary folder, not fiducial_vision/logs."""
    old = os.environ.get("FIDUCIAL_VISION_LOG")
    os.environ["FIDUCIAL_VISION_LOG"] = str(tmp_path_factory.mktemp("vision_logs"))
    yield
    if old is None:
        os.environ.pop("FIDUCIAL_VISION_LOG", None)
    else:
        os.environ["FIDUCIAL_VISION_LOG"] = old


@pytest.fixture(scope="session", autouse=True)
def _gantry_log_in_tmp(tmp_path_factory):
    """The gantry log of simulator runs goes to a temporary folder, not pygantry/logs (where the
    operator's real runs are logged)."""
    import logging
    from pygantry import gantry
    log = logging.getLogger("pygantry")
    for h in list(log.handlers):
        log.removeHandler(h)
        h.close()
    old = gantry.LOG_DIR
    gantry.LOG_DIR = str(tmp_path_factory.mktemp("gantry_logs"))
    yield
    for h in list(log.handlers):
        log.removeHandler(h)
        h.close()
    gantry.LOG_DIR = old


@pytest.fixture(autouse=True)
def _results_in_tmp(tmp_path, monkeypatch):
    """Measurement results (the start positions of the next measurement) go to a temporary
    folder: tests never read or replace the real out/trays and out/components."""
    from pygantry import components, tray
    monkeypatch.setattr(tray, "OUT_DIR", str(tmp_path / "out_trays"))
    monkeypatch.setattr(components, "OUT_DIR", str(tmp_path / "out_components"))
    # nor the gantry's CH1 reference picture (a test that wants one sets it)
    monkeypatch.setattr(components, "CH1_REF_DIR", str(tmp_path / "ch1_check"))


@pytest.fixture()
def cfg():
    from pygantry import config
    return config.load()


@pytest.fixture()
def sim(cfg):
    """Simulated gantry, not dry-run, axes enabled and homed, armed."""
    from pygantry.gantry import Gantry
    g = Gantry.simulated(cfg, dry_run=False)
    g.arm()
    g.enable()
    g.home()
    return g


@pytest.fixture(scope="session")
def tk_root():
    """One Tk interpreter for the whole test session. Creating and destroying a new tk.Tk() per
    test intermittently failed on this PC ("Can't find a usable ..."); GUI tests open their
    window as a Toplevel of this root instead."""
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    yield root
    root.destroy()


@pytest.fixture(autouse=True)
def _safe_mode_on_in_tests(monkeypatch):
    """The GUI starts with safe mode OFF (operator 2026-12-12); the GUI tests check the motion
    dialogs, so they start it ON as before."""
    from pygantry.apps import jogcam
    monkeypatch.setattr(jogcam.JogCamApp, "SAFE_MODE_AT_START", True)
