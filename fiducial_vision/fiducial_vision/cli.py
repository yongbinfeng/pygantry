"""Command line tools, for people and for a tuning agent.

  python -m fiducial_vision features
  python -m fiducial_vision detect  "Hexaboard FD" img1.png img2.png ... [--annotate DIR]
  python -m fiducial_vision calibrate "Hexaboard FD" points.csv [--save]
        points.csv columns: image,stage_x,stage_y  (views of ONE fixed fiducial)
  python -m fiducial_vision review [LOG_DIR]       summary of measurements.jsonl
"""
import argparse
import csv
import glob
import json
import math
import os
import sys

import cv2

from . import config, measure
from .calibration import fit_calibration
from .detect import detect


def _fmt(v):
    return round(v, 4) if isinstance(v, float) and not math.isnan(v) else v


def cmd_features(a):
    for name, s in sorted(config.load_features().items()):
        print("%-24s %s" % (name, json.dumps({k: v for k, v in s.items() if k != "template"})))


def cmd_detect(a):
    feat = config.get_feature(a.feature)
    paths = [p for pat in a.images for p in sorted(glob.glob(pat))]
    n_found = 0
    for p in paths:
        d = detect(p, feat)
        n_found += d.found
        print(json.dumps(dict({k: _fmt(v) for k, v in d.to_dict().items()}, image=p)))
        if a.annotate:
            if not os.path.isdir(a.annotate):
                os.makedirs(a.annotate)
            cal = config.load_calibration()
            from .detect import to_gray
            img = measure.annotate(to_gray(p), d, cal, ["%s: %s" % (a.feature, "found" if d.found else "NOT found"),
                                                         "score %.2f" % d.score, d.message])
            cv2.imwrite(os.path.join(a.annotate, os.path.splitext(os.path.basename(p))[0] + "_annotated.jpg"), img)
    print("found %d / %d" % (n_found, len(paths)), file=sys.stderr)


def cmd_calibrate(a):
    feat = config.get_feature(a.feature)
    stage, pix, size = [], [], None
    with open(a.points) as f:
        for row in csv.DictReader(f):
            d = detect(row["image"], feat)
            if not d.found:
                print("skip (not found): %s  %s" % (row["image"], d.message), file=sys.stderr)
                continue
            stage.append((float(row["stage_x"]), float(row["stage_y"])))
            pix.append((d.x, d.y))
            size = d.extra["image_size"]
    from .labview_api import _current_crosshair
    cal, resid, fid = fit_calibration(stage, pix, size, crosshair_px=_current_crosshair(size),
                                      notes="cli, feature %s" % a.feature)
    print(cal.summary())
    print("residuals (um):", [round(float(r), 2) for r in resid])
    print("fiducial at gantry (%.4f, %.4f)" % fid)
    if a.save:
        if cal.rms_um > a.max_rms_um:
            sys.exit("NOT saved: fit rms %.2f um > %.2f um" % (cal.rms_um, a.max_rms_um))
        print("saved", config.save_calibration(cal))


def cmd_review(a):
    root = a.log_dir or os.path.dirname(measure.log_dir())
    files = sorted(glob.glob(os.path.join(root, "**", "measurements.jsonl"), recursive=True))
    rows = [json.loads(l) for fp in files for l in open(fp)]
    if not rows:
        print("no measurements under", root)
        return
    by = {}
    for r in rows:
        k = (r["feature"], r["kind"])
        by.setdefault(k, []).append(r)
    print("%-24s %-8s %5s %5s %8s %10s" % ("feature", "kind", "n", "ok%", "score", "offset_um"))
    for (feat, kind), rs in sorted(by.items()):
        ok = sum(1 for r in rs if r.get("ok"))
        sc = [r["score"] for r in rs if r.get("found")]
        off = [r["offset_um"] for r in rs if r.get("found")]
        print("%-24s %-8s %5d %5.0f %8.2f %10.1f" % (
            feat, kind, len(rs), 100.0 * ok / len(rs), sum(sc) / len(sc) if sc else float("nan"),
            sorted(off)[len(off) // 2] if off else float("nan")))
    fails = [r for r in rows if not r.get("ok")]
    if fails:
        print("\nlatest failures:")
        for r in fails[-10:]:
            print("  %s %s %s: %s  -> %s" % (r["time"][:19], r["kind"], r["feature"], r["message"], r.get("annotated")))


def main(argv=None):
    p = argparse.ArgumentParser(prog="fiducial_vision", description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd")
    sub.add_parser("features").set_defaults(fn=cmd_features)
    s = sub.add_parser("detect")
    s.add_argument("feature")
    s.add_argument("images", nargs="+")
    s.add_argument("--annotate", metavar="DIR")
    s.set_defaults(fn=cmd_detect)
    s = sub.add_parser("calibrate")
    s.add_argument("feature")
    s.add_argument("points")
    s.add_argument("--save", action="store_true")
    s.add_argument("--max-rms-um", type=float, default=5.0)
    s.set_defaults(fn=cmd_calibrate)
    s = sub.add_parser("review")
    s.add_argument("log_dir", nargs="?")
    s.set_defaults(fn=cmd_review)
    a = p.parse_args(argv)
    if not getattr(a, "fn", None):
        p.print_help()
        return
    a.fn(a)


if __name__ == "__main__":
    main()
