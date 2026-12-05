import json
import os
import shutil
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_ROOT = os.path.dirname(HERE)
sys.path.insert(0, PKG_ROOT)

DATA = os.path.join(HERE, "data")
TEMPLATES = os.path.join(PKG_ROOT, "config", "templates")


@pytest.fixture(scope="session")
def images():
    """Real camera images (2560x1920) from cmu-hgc-mac/Gantry's Calibration Images."""
    return {
        "fd1": os.path.join(DATA, "FD1.png"),
        "tray": os.path.join(DATA, "tray113.png"),
    }


@pytest.fixture()
def env(tmp_path, images, monkeypatch):
    """Isolated config + log folders; templates from the package."""
    cfg = tmp_path / "config"
    cfg.mkdir()
    shutil.copyfile(os.path.join(PKG_ROOT, "config", "features.json"), str(cfg / "features.json"))
    # an uncalibrated placeholder (TTU new camera size), independent of the shipped
    # config/calibration.json, which holds the real TTU calibration
    with open(str(cfg / "calibration.json"), "w") as f:
        json.dump({"calibrated": False, "A_mm_per_px": [[0.0, 0.0], [0.0, 0.0]],
                   "crosshair_px": [1296.0, 972.0], "image_size": [2592, 1944],
                   "rms_um": None, "n_points": 0}, f)
    monkeypatch.setenv("FIDUCIAL_VISION_CONFIG", str(cfg))
    monkeypatch.setenv("FIDUCIAL_VISION_TEMPLATES", TEMPLATES)
    monkeypatch.setenv("FIDUCIAL_VISION_LOG", str(tmp_path / "logs"))
    return tmp_path


def write_calibration(cfg_dir, A, image_size=(2560, 1920)):
    from fiducial_vision.calibration import Calibration
    cal = Calibration(A, [image_size[0] / 2.0, image_size[1] / 2.0], image_size, rms_um=0.1, n_points=9)
    with open(os.path.join(str(cfg_dir), "calibration.json"), "w") as f:
        json.dump(cal.to_dict(), f)
    return cal
