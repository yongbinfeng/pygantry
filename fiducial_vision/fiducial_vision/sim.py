"""Simulated gantry + camera built from one real camera image, for offline testing.

The source image is treated as the view at stage position S0. Moving the stage
to S shifts the view by A^-1 (S0 - S) pixels (from F = S + A (p - c)), so the
camera sees the same scene translated, plus sensor noise. The gantry can have a
positioning error, to check that confirm() catches it.

    world = SimWorld("fd1.png", A_true)
    gantry, camera = world.gantry(), world.camera()
"""
import numpy as np
import cv2

from .detect import to_gray


class SimWorld(object):
    def __init__(self, image, A_true_mm_per_px, S0=(100.0, 200.0), noise=2.0,
                 position_error_um=0.0, seed=0):
        self.src = to_gray(image)
        self.A = np.asarray(A_true_mm_per_px, float).reshape(2, 2)
        self.Ainv = np.linalg.inv(self.A)
        self.S0 = np.asarray(S0, float)
        self.noise = noise
        self.pos_err = position_error_um / 1000.0
        self.rng = np.random.RandomState(seed)
        self.stage = np.array(self.S0)       # where the gantry really is
        self.reported = np.array(self.S0)    # where it says it is
        H, W = self.src.shape
        self.image_size = [W, H]
        self.crosshair = np.array([W / 2.0, H / 2.0])

    def true_fiducial_xy(self, pixel_in_source):
        """Gantry XY that puts a source-image pixel under the crosshair (ground truth)."""
        return self.S0 + self.A.dot(np.asarray(pixel_in_source, float) - self.crosshair)

    def grab(self):
        shift = self.Ainv.dot(self.S0 - self.stage)  # pixels the scene moves in the camera
        M = np.float32([[1, 0, shift[0]], [0, 1, shift[1]]])
        H, W = self.src.shape
        # outside the source image: plain background. A mirrored border would show a fake copy of
        # a fiducial that sits near the image edge (seen with the LD sensor pad at the bottom).
        img = cv2.warpAffine(self.src, M, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                             borderValue=int(np.median(self.src)))
        if self.noise:
            img = np.clip(img + self.rng.normal(0, self.noise, img.shape), 0, 255).astype(np.uint8)
        return img

    def move_xy(self, x, y):
        self.reported = np.array([x, y], float)
        err = self.rng.normal(0, self.pos_err, 2) if self.pos_err else 0.0
        self.stage = self.reported + err

    def position(self):
        return float(self.reported[0]), float(self.reported[1])

    # objects with the interface measure.align() expects
    def gantry(self):
        return self

    def camera(self):
        return self
