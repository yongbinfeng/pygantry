"""Exposure series with the camera only (no motion controller, nothing moves).

Run with the GUI (and LabVIEW) closed, since the camera allows one program at a time:

    .venv\\Scripts\\python.exe scripts\\exposure_series.py "Hexaboard FD"

Takes pygantry.fiducials.SERIES (exposure ms, gain) at whatever is in view, runs the feature's
detector on each image, saves everything under out/images/series_<time>/ and puts the
camera's settings back.
"""
import logging
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from pygantry import config, fiducials  # noqa: E402
from pygantry.drivers.imaqdx import ImaqdxCamera  # noqa: E402


class CameraOnly:
    """The part of Gantry that fiducials.exposure_series uses: the camera, no motion."""

    is_simulated = False

    def __init__(self, cam):
        self.camera = cam
        self.log = logging.getLogger("exposure_series")

    def camera_settings(self):
        return self.camera.get_settings()

    def set_camera(self, exposure_us=None, gain=None):
        return self.camera.set_settings(exposure_us=exposure_us, gain=gain)

    def grab(self):
        return self.camera.grab()

    def positions(self):
        return {}                     # not read: the motion controller is not opened


def main():
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    feature = sys.argv[1] if len(sys.argv) > 1 else "Hexaboard FD"
    cfg = config.load()
    cam = ImaqdxCamera(cfg.camera_name, cfg.screen_rotation, cfg.screen_mirror)
    try:
        folder, rows = fiducials.exposure_series(CameraOnly(cam), feature, say=print)
    finally:
        cam.close()
    print("saved in", folder)


if __name__ == "__main__":
    main()
