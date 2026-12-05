"""Pixel -> gantry mapping for the camera.

Model: if a feature appears at pixel p while the gantry is at S (mm), the gantry
position that puts the feature under the crosshair is

    F = S + A @ (p - c)

where c is the crosshair pixel (image center by default) and A is a 2x2 matrix
in mm/pixel. A absorbs pixel size, camera rotation, and any mirroring that
LabVIEW applies from Screen.txt, so nothing about the camera orientation needs
to be known in advance.

Fit A by looking at one fixed feature from several gantry positions (a 3x3 grid
of small moves is plenty): each view gives S_i = F - A @ (p_i - c), linear in
the 6 unknowns (F, A).
"""
import datetime
import math

import numpy as np


class Calibration(object):
    def __init__(self, A, crosshair_px, image_size, calibrated=True, rms_um=None,
                 n_points=0, date=None, notes=""):
        self.A = np.asarray(A, float).reshape(2, 2)
        self.crosshair_px = [float(v) for v in crosshair_px]
        self.image_size = [int(v) for v in image_size]
        self.calibrated = bool(calibrated)
        self.rms_um = rms_um
        self.n_points = n_points
        self.date = date
        self.notes = notes

    # ---- mapping
    def offset_mm(self, x_px, y_px):
        """Gantry move (dx, dy) in mm that brings pixel (x_px, y_px) under the crosshair."""
        d = self.A.dot([x_px - self.crosshair_px[0], y_px - self.crosshair_px[1]])
        return float(d[0]), float(d[1])

    def fiducial_position(self, stage_x, stage_y, x_px, y_px):
        dx, dy = self.offset_mm(x_px, y_px)
        return stage_x + dx, stage_y + dy

    # ---- summary numbers, for humans
    @property
    def um_per_px(self):
        return 1000.0 * math.sqrt(abs(np.linalg.det(self.A)))

    @property
    def rotation_deg(self):
        return math.degrees(math.atan2(self.A[1, 0], self.A[0, 0]))

    @property
    def mirrored(self):
        return bool(np.linalg.det(self.A) < 0)

    def summary(self):
        return ("%.3f um/px, rotation %.2f deg, mirrored=%s, crosshair=(%.1f, %.1f), fit rms=%s um, n=%d"
                % (self.um_per_px, self.rotation_deg, self.mirrored, self.crosshair_px[0],
                   self.crosshair_px[1], "%.2f" % self.rms_um if self.rms_um is not None else "n/a",
                   self.n_points))

    # ---- io
    def to_dict(self):
        return {"calibrated": self.calibrated, "A_mm_per_px": self.A.tolist(),
                "crosshair_px": self.crosshair_px, "image_size": self.image_size,
                "rms_um": self.rms_um, "n_points": self.n_points, "date": self.date,
                "notes": self.notes,
                "_summary": self.summary() if self.calibrated else "NOT CALIBRATED"}

    @classmethod
    def from_dict(cls, d):
        return cls(d["A_mm_per_px"], d["crosshair_px"], d["image_size"],
                   calibrated=d.get("calibrated", False), rms_um=d.get("rms_um"),
                   n_points=d.get("n_points", 0), date=d.get("date"), notes=d.get("notes", ""))


def calibration_moves(step_mm, n=3):
    """Gantry offsets (dx, dy) for an n x n grid centered on the start position."""
    k = np.arange(n) - (n - 1) / 2.0
    return [(float(i * step_mm), float(j * step_mm)) for j in k for i in k]


def fit_calibration(stage_xy, pixel_xy, image_size, crosshair_px=None, notes=""):
    """Fit A from views of ONE fixed feature at several gantry positions.

    stage_xy: [(x_mm, y_mm), ...] gantry position when each image was taken
    pixel_xy: [(x_px, y_px), ...] detected feature position in each image
    Returns (Calibration, residuals_um array, fiducial_xy_mm).
    """
    S = np.asarray(stage_xy, float)
    P = np.asarray(pixel_xy, float)
    if len(S) != len(P) or len(S) < 3:
        raise ValueError("need >= 3 views (got %d stage, %d pixel)" % (len(S), len(P)))
    c = np.asarray(crosshair_px if crosshair_px is not None
                   else [image_size[0] / 2.0, image_size[1] / 2.0], float)
    q = P - c
    if np.linalg.matrix_rank(np.column_stack([q, np.ones(len(q))])) < 3:
        raise ValueError("views are collinear; move in both X and Y")
    # unknowns u = [Fx, Fy, a11, a12, a21, a22];  S_x = Fx - a11 qx - a12 qy ;  S_y = Fy - a21 qx - a22 qy
    M = np.zeros((2 * len(S), 6))
    b = np.zeros(2 * len(S))
    M[0::2, 0] = 1
    M[0::2, 2] = -q[:, 0]
    M[0::2, 3] = -q[:, 1]
    M[1::2, 1] = 1
    M[1::2, 4] = -q[:, 0]
    M[1::2, 5] = -q[:, 1]
    b[0::2], b[1::2] = S[:, 0], S[:, 1]
    u = np.linalg.lstsq(M, b, rcond=None)[0]
    A = u[2:].reshape(2, 2)
    resid = (M.dot(u) - b).reshape(-1, 2)
    resid_um = 1000.0 * np.hypot(resid[:, 0], resid[:, 1])
    cal = Calibration(A, c, image_size, calibrated=True,
                      rms_um=float(np.sqrt(np.mean(resid_um ** 2))), n_points=len(S),
                      date=datetime.datetime.now().isoformat(timespec="seconds"), notes=notes)
    return cal, resid_um, (float(u[0]), float(u[1]))
