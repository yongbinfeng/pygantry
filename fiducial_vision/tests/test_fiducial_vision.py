import json
import math
import os

import cv2
import numpy as np
import pytest

from conftest import write_calibration
from fiducial_vision import config, measure
from fiducial_vision.calibration import calibration_moves, fit_calibration
from fiducial_vision.detect import best_focus, detect, focus_score, to_gray
from fiducial_vision.sim import SimWorld

# camera model used by the simulations: 3.5 um/px, rotated 0.7 deg, Y mirrored
ROT = math.radians(0.7)
A_TRUE = 0.0035 * np.array([[math.cos(ROT), -math.sin(ROT)], [math.sin(ROT), math.cos(ROT)]]).dot(np.diag([1, -1]))


def shifted(img, dx, dy):
    M = np.float32([[1, 0, dx], [0, 1, dy]])
    return cv2.warpAffine(to_gray(img), M, to_gray(img).shape[::-1], flags=cv2.INTER_LINEAR,
                          borderMode=cv2.BORDER_REFLECT)


# ------------------------------------------------------------------ detection on real images

def test_hexaboard_fd_found(env, images):
    d = detect(images["fd1"], config.get_feature("Hexaboard FD"))
    assert d.found, d.message
    assert abs(d.x - 1295) < 5 and abs(d.y - 971) < 5
    assert 500 < d.extra["radius_px"] < 560


def test_tray_circle_found(env, images):
    d = detect(images["tray"], config.get_feature("Assembly Tray Circle"))
    assert d.found, d.message
    assert abs(d.x - 1287) < 5 and abs(d.y - 944) < 5


@pytest.mark.parametrize("name,key", [("Hexaboard FD", "fd1"), ("Assembly Tray Circle", "tray")])
def test_subpixel_shift(env, images, name, key):
    """A known fractional image shift must be measured to < 0.2 px (~0.7 um at 3.5 um/px)."""
    feat = config.get_feature(name)
    d0 = detect(images[key], feat)
    d1 = detect(shifted(images[key], 37.3, -21.6), feat)
    assert d0.found and d1.found
    assert abs((d1.x - d0.x) - 37.3) < 0.2
    assert abs((d1.y - d0.y) + 21.6) < 0.2


def test_blank_image_not_found(env):
    blank = np.full((1920, 2560), 128, np.uint8)
    for name in ("Hexaboard FD", "Assembly Tray Circle", "LD Sensor Fiducial"):
        assert not detect(blank, config.get_feature(name)).found


def test_focus_score_prefers_sharp(images):
    g = to_gray(images["fd1"])
    sharp = focus_score(g)
    blurry = focus_score(cv2.GaussianBlur(g, (0, 0), 4))
    assert sharp > 2 * blurry
    assert abs(best_focus([0, 1, 2, 3, 4], [1, 4, 6, 4, 1]) - 2.0) < 1e-6


# ------------------------------------------------------------------ calibration + measurement loop

def test_calibration_recovers_camera_model(env, images):
    world = SimWorld(images["fd1"], A_TRUE, noise=2.0)
    feat = config.get_feature("Hexaboard FD")
    stage, pix = [], []
    for dx, dy in calibration_moves(0.5):
        world.move_xy(world.S0[0] + dx, world.S0[1] + dy)
        d = detect(world.grab(), feat)
        assert d.found
        stage.append(world.position())
        pix.append((d.x, d.y))
    cal, resid, _ = fit_calibration(stage, pix, world.image_size)
    assert np.allclose(cal.A, A_TRUE, atol=2e-6)
    assert abs(cal.um_per_px - 3.5) < 0.01
    assert abs(cal.rotation_deg - math.degrees(math.atan2(A_TRUE[1, 0], A_TRUE[0, 0]))) < 0.05
    assert cal.mirrored
    assert cal.rms_um < 1.0


@pytest.mark.parametrize("name,key", [("Hexaboard FD", "fd1"), ("Assembly Tray Circle", "tray")])
def test_align_converges_to_truth(env, images, name, key):
    cal = write_calibration(env / "config", A_TRUE)
    world = SimWorld(images[key], A_TRUE, noise=2.0, position_error_um=0.5, seed=1)
    d = detect(images[key], config.get_feature(name))
    truth = world.true_fiducial_xy((d.x, d.y))
    start = (truth[0] + 0.8, truth[1] - 0.6)  # 1 mm off, still in view (FOV ~9 x 6.7 mm)
    r = measure.align(world.gantry(), world.camera(), name, start, cal=cal)
    assert r["ok"], r["message"]
    assert r["iterations"] <= 3
    err_um = 1000 * math.hypot(r["fid_x"] - truth[0], r["fid_y"] - truth[1])
    assert err_um < 3.0, err_um


def test_align_uses_search_pattern(env, images):
    cal = write_calibration(env / "config", A_TRUE)
    world = SimWorld(images["fd1"], A_TRUE, noise=0)
    d = detect(images["fd1"], config.get_feature("Hexaboard FD"))
    truth = world.true_fiducial_xy((d.x, d.y))
    start = (truth[0] + 6.0, truth[1])  # out of view
    r = measure.align(world.gantry(), world.camera(), "Hexaboard FD", start, cal=cal,
                      search_offsets_mm=[(0, 3), (-3, -3), (-3, 0)])
    assert r["ok"], r["message"]


def test_align_reports_not_found(env, images):
    cal = write_calibration(env / "config", A_TRUE)
    world = SimWorld(np.full((1920, 2560), 128, np.uint8), A_TRUE)
    r = measure.align(world.gantry(), world.camera(), "Hexaboard FD", (0, 0), cal=cal)
    assert not r["ok"] and "not found" in r["message"]


def test_confirm_rejects_offset_and_logs(env, images):
    cal = write_calibration(env / "config", A_TRUE)
    world = SimWorld(images["fd1"], A_TRUE, noise=0)
    d = detect(images["fd1"], config.get_feature("Hexaboard FD"))
    truth = world.true_fiducial_xy((d.x, d.y))
    world.move_xy(truth[0] + 0.05, truth[1])  # 50 um off
    r = measure.confirm(world.grab(), "Hexaboard FD", *world.position(), cal=cal)
    assert r["found"] and not r["ok"]
    assert abs(r["offset_um"] - 50) < 1
    assert r["annotated"] is None                         # no images by default, only the JSON line
    logs = [l for l in open(r["log"])]
    assert json.loads(logs[-1])["kind"] == "confirm"


def test_check_distance():
    assert measure.check_distance(0, 0, 3, 4, 5.0, 0.01)["ok"]
    assert not measure.check_distance(0, 0, 3, 4, 5.1, 0.01)["ok"]


# ------------------------------------------------------------------ LabVIEW-facing API

def test_labview_api_status_codes(env, images):
    from fiducial_vision import labview_api as lv
    out = lv.lv_locate(images["fd1"], "Hexaboard FD", 100.0, 200.0)
    assert out[0] == -1 and "not calibrated" in lv.lv_message()  # placeholder calibration
    assert out[1] != out[1]  # NaN
    write_calibration(env / "config", A_TRUE)
    out = lv.lv_locate(images["fd1"], "Hexaboard FD", 100.0, 200.0)
    assert out[0] == 1 and len(out) == 7
    assert lv.lv_locate(images["fd1"], "No Such Feature", 0, 0)[0] == -1
    assert "Unknown feature" in lv.lv_message()


def test_labview_detect_needs_no_calibration(env, images):
    from fiducial_vision import labview_api as lv
    out = lv.lv_detect(images["fd1"], "Hexaboard FD")  # placeholder (uncalibrated) config
    assert out[0] == 1 and len(out) == 6, lv.lv_message()
    assert out[4:] == [2560.0, 1920.0]
    assert lv.lv_detect(images["fd1"], "No Such Feature")[0] == -1


def test_recalibration_keeps_crosshair(env, images):
    from fiducial_vision import labview_api as lv
    path = env / "config" / "calibration.json"
    d = json.load(open(str(path)))
    d["crosshair_px"] = [1290.0, 950.0]
    json.dump(d, open(str(path), "w"))
    # same image size as the placeholder calibration from the env fixture (TTU new camera, 2592x1944);
    # the crosshair is only kept when the image size matches
    world = SimWorld(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "newcam_hexfd.png"),
                     A_TRUE, noise=0.5)
    lv.lv_calibration_reset()
    for i, (dx, dy) in enumerate(calibration_moves(0.5)):
        world.move_xy(world.S0[0] + dx, world.S0[1] + dy)
        p = str(env / ("cal_%d.png" % i))
        cv2.imwrite(p, world.grab())
        lv.lv_calibration_add(p, "Hexaboard FD", *world.position())
    assert lv.lv_calibration_finish(1, 5.0)[0] == 1, lv.lv_message()
    assert list(config.load_calibration().crosshair_px) == [1290.0, 950.0]


def test_labview_calibration_flow(env, images):
    from fiducial_vision import labview_api as lv
    world = SimWorld(images["fd1"], A_TRUE, noise=1.0)
    assert lv.lv_calibration_reset()[0] == 1
    for i, (dx, dy) in enumerate(calibration_moves(0.5)):
        world.move_xy(world.S0[0] + dx, world.S0[1] + dy)
        p = str(env / ("cal_%d.png" % i))
        cv2.imwrite(p, world.grab())
        assert lv.lv_calibration_add(p, "Hexaboard FD", *world.position())[0] == 1
    out = lv.lv_calibration_finish(1, 5.0)
    assert out[0] == 1, lv.lv_message()
    assert abs(out[1] - 3.5) < 0.01 and out[3] == 1  # um/px, mirrored
    assert config.load_calibration().calibrated


def test_refuses_implausible_move(env, images):
    """A wrong calibration (here 10x too coarse) must not send the gantry far away."""
    cal = write_calibration(env / "config", A_TRUE * 10)
    world = SimWorld(images["fd1"], A_TRUE, noise=0)
    world.move_xy(world.S0[0] + 1.0, world.S0[1])  # fiducial ~290 px off center -> "move" ~10 mm
    r = measure.locate(world.grab(), "Hexaboard FD", *world.position(), cal=cal)
    assert not r["found"] and "max_move_mm" in r["message"]


# ------------------------------------------------------------------ TTU new camera (2592x1944)

NEWCAM = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
NEWCAM_IMAGES = {
    # speckled assembly-tray dot with dark rim (Desktop/TRAYFD_NEW.png)
    "Assembly Tray Circle": (os.path.join(NEWCAM, "newcam_tray.png"), (1303.3, 1036.6), (100, 120)),
    # hexaboard FD hole (Desktop/NEWCAM_V2.png)
    "Hexaboard FD": (os.path.join(NEWCAM, "newcam_hexfd.png"), (1352.4, 971.6), (470, 500)),
    # LD Full sensor fiducial at CH1, saved from pygantry on the gantry (2026-11-12): round
    # opening in a square pad; center ring fitted separately at (1398.3, 1568.6)
    "LD Sensor Fiducial": (os.path.join(NEWCAM, "newcam_sensor_ch1.png"), (1399.0, 1569.3), (270, 295)),
}


@pytest.mark.parametrize("name", sorted(NEWCAM_IMAGES))
def test_newcam_found(env, name):
    path, (x, y), (rmin, rmax) = NEWCAM_IMAGES[name]
    d = detect(path, config.get_feature(name))
    assert d.found, d.message
    assert d.extra["image_size"] == [2592, 1944]
    assert abs(d.x - x) < 2 and abs(d.y - y) < 2
    assert rmin < d.extra["radius_px"] < rmax


def test_newcam_features_do_not_cross_match(env):
    """The tray dot must not be reported on the FD image and vice versa."""
    assert not detect(NEWCAM_IMAGES["Hexaboard FD"][0], config.get_feature("Assembly Tray Circle")).found
    assert not detect(NEWCAM_IMAGES["Assembly Tray Circle"][0], config.get_feature("Hexaboard FD")).found
    assert not detect(NEWCAM_IMAGES["Assembly Tray Circle"][0], config.get_feature("LD Sensor Fiducial")).found
    assert not detect(NEWCAM_IMAGES["Hexaboard FD"][0], config.get_feature("LD Sensor Fiducial")).found
    assert not detect(NEWCAM_IMAGES["LD Sensor Fiducial"][0], config.get_feature("Assembly Tray Circle")).found


@pytest.mark.parametrize("name", sorted(NEWCAM_IMAGES))
def test_newcam_subpixel_shift(env, name):
    path = NEWCAM_IMAGES[name][0]
    feat = config.get_feature(name)
    d0 = detect(path, feat)
    d1 = detect(shifted(path, 37.3, -21.6), feat)
    assert d0.found and d1.found
    assert abs((d1.x - d0.x) - 37.3) < 0.2
    assert abs((d1.y - d0.y) + 21.6) < 0.2


@pytest.mark.parametrize("name", sorted(NEWCAM_IMAGES))
def test_newcam_align_converges_to_truth(env, name):
    path = NEWCAM_IMAGES[name][0]
    cal = write_calibration(env / "config", A_TRUE, image_size=(2592, 1944))
    world = SimWorld(path, A_TRUE, noise=2.0, position_error_um=0.5, seed=1)
    d = detect(path, config.get_feature(name))
    truth = world.true_fiducial_xy((d.x, d.y))
    start = (truth[0] + 0.8, truth[1] - 0.6)
    r = measure.align(world.gantry(), world.camera(), name, start, cal=cal)
    assert r["ok"], r["message"]
    assert r["iterations"] <= 3
    assert 1000 * math.hypot(r["fid_x"] - truth[0], r["fid_y"] - truth[1]) < 3.0


def test_newcam_dim_hexaboard_hole(env):
    """A hexaboard hole that gets little light (FD2, component tray 2, 2026-11-12), taken at
    50 ms exposure: jagged rim (fit ~14 px) but a repeatable center."""
    path = os.path.join(NEWCAM, "newcam_hexfd_dim.png")
    feat = config.get_feature("Hexaboard FD")
    d0 = detect(path, feat)
    assert d0.found, d0.message
    assert abs(d0.x - 1239.6) < 2 and abs(d0.y - 902.3) < 2 and 440 < d0.extra["radius_px"] < 480
    for dx, dy in ((37.3, -21.6), (-55.7, 33.2)):
        d1 = detect(shifted(path, dx, dy), feat)
        assert d1.found
        assert abs((d1.x - d0.x) - dx) < 0.6 and abs((d1.y - d0.y) - dy) < 0.6
    assert not detect(path, config.get_feature("Assembly Tray Circle")).found
    assert not detect(path, config.get_feature("LD Sensor Fiducial")).found
