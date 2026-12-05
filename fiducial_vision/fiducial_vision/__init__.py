"""Fiducial detection, alignment and confirmation for the HGCal assembly gantry.

The gantry (LabVIEW today, Python later) owns all motion. This package only
looks at camera images and answers two questions:

* locate:  where is the fiducial, in gantry coordinates?
* confirm: is the camera crosshair on the fiducial, within tolerance?

Python 3.6 compatible, to match the LabVIEW Python Node setup on the gantry PC.
"""

__version__ = "0.1.0"

from .config import load_features, load_calibration  # noqa: F401
from .detect import detect, focus_score  # noqa: F401
from .calibration import Calibration, fit_calibration  # noqa: F401
from .measure import locate, confirm, check_distance, align  # noqa: F401
