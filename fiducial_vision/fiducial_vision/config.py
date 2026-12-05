"""Load feature definitions (features.json) and camera calibration (calibration.json).

Paths:
* FIDUCIAL_VISION_CONFIG env var, if set, points to a directory holding both files.
  Otherwise the package's own ``config`` directory is used.
* FIDUCIAL_VISION_TEMPLATES env var, if set, overrides the template image folder
  (default: _template_dir in features.json, i.e. config/templates).
"""
import json
import os

PKG_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG_DIR = os.path.join(os.path.dirname(PKG_DIR), "config")
# Repo layout: <repo>/fiducial_vision/config  and  <repo>/UCSB-Gantry-HEP-main/Assembly Data/Machine Vision
DEFAULT_TEMPLATE_DIR = os.path.join(os.path.dirname(PKG_DIR), "config", "templates")


def config_dir():
    return os.environ.get("FIDUCIAL_VISION_CONFIG", DEFAULT_CONFIG_DIR)


def _read_json(path):
    with open(path, "r") as f:
        return json.load(f)


def load_features(path=None):
    """Return {feature_name: settings dict}. Keys starting with '_' are comments."""
    path = path or os.path.join(config_dir(), "features.json")
    data = _read_json(path)
    feats = {k: v for k, v in data.items() if not k.startswith("_")}
    tdir = (os.environ.get("FIDUCIAL_VISION_TEMPLATES") or data.get("_template_dir")
            or DEFAULT_TEMPLATE_DIR)
    if not os.path.isabs(tdir):
        tdir = os.path.normpath(os.path.join(os.path.dirname(path), tdir))
    for v in feats.values():
        t = v.get("template")
        if t and not os.path.isabs(t):
            v["template"] = os.path.join(tdir, t)
    return feats


def get_feature(name, features=None):
    features = features if features is not None else load_features()
    if name not in features:
        raise KeyError("Unknown feature '%s'. Known: %s" % (name, ", ".join(sorted(features))))
    return features[name]


def load_calibration(path=None):
    from .calibration import Calibration
    path = path or os.path.join(config_dir(), "calibration.json")
    return Calibration.from_dict(_read_json(path))


def save_calibration(cal, path=None):
    path = path or os.path.join(config_dir(), "calibration.json")
    with open(path, "w") as f:
        json.dump(cal.to_dict(), f, indent=2)
    return path
