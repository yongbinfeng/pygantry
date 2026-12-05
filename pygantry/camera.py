"""Camera interface and a simulator.

grab() returns a 2D uint8 numpy array, rotated/mirrored like the operator view
(Assembly Data/Controllers/Screen.txt), which is what fiducial_vision expects.
"""
import abc

import numpy as np


def apply_screen(img, rotation_deg: float, mirror: str):
    """Rotate by a multiple of 90 deg and mirror, like LabVIEW's Camera.vi does from Screen.txt."""
    k = int(round(rotation_deg / 90.0)) % 4
    if k:
        img = np.rot90(img, -k)          # positive angle = clockwise on screen
    m = (mirror or "None").lower()
    if m.startswith("vert"):
        img = img[::-1, :]
    elif m.startswith("hor"):
        img = img[:, ::-1]
    return np.ascontiguousarray(img)


class Camera(abc.ABC):
    @abc.abstractmethod
    def grab(self) -> np.ndarray: ...

    def close(self) -> None:
        pass

    # exposure (microseconds) and gain; a simulated camera only stores them
    def get_settings(self) -> dict:
        return dict(getattr(self, "_settings", {"exposure_us": 15000.0, "gain": 1.0}))

    def set_settings(self, exposure_us=None, gain=None) -> dict:
        s = self.get_settings()
        if exposure_us is not None:
            s["exposure_us"] = float(exposure_us)
        if gain is not None:
            s["gain"] = float(gain)
        self._settings = s
        return s


class SimCamera(Camera):
    """Views a fixed scene image; moving the (simulated) gantry shifts the view.

    scene        : 2D array, the view when the gantry is at `origin_xy`
    origin_xy    : (x, y), or a list of them: the same scene then appears at each origin, and
                   the camera shows the one nearest the gantry (e.g. two tray fiducials)
    mm_per_px    : 2x2 matrix A with  gantry_delta = A @ pixel_delta  (see fiducial_vision)
    position_fn  : callable returning the current gantry (x, y)
    """

    def __init__(self, scene, mm_per_px, origin_xy, position_fn, noise=0.0, seed=0,
                 z_fn=None, focus_z=None, blur_px_per_mm=40.0):
        import cv2  # noqa: F401  (only needed when used)
        self.scene = np.asarray(scene, np.uint8)
        self.A = np.asarray(mm_per_px, float)
        self.Ainv = np.linalg.inv(self.A)
        self.origins = np.atleast_2d(np.asarray(origin_xy, float))
        self.origin = self.origins[0]
        self.position_fn = position_fn
        self.noise = noise
        self.rng = np.random.RandomState(seed)
        self.z_fn, self.focus_z, self.blur_px_per_mm = z_fn, focus_z, blur_px_per_mm

    def grab(self):
        import cv2
        x, y = self.position_fn()
        here = np.array([x, y])
        origin = self.origins[np.argmin(np.hypot(*(self.origins - here).T))]
        shift = self.Ainv.dot(origin - here)                      # pixels the scene moves
        M = np.float32([[1, 0, shift[0]], [0, 1, shift[1]]])
        h, w = self.scene.shape
        # outside the scene image: plain background (a mirrored border would show a fake fiducial)
        img = cv2.warpAffine(self.scene, M, (w, h), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                             borderValue=int(np.median(self.scene)))
        if self.z_fn is not None and self.focus_z is not None:
            sigma = abs(self.z_fn() - self.focus_z) * self.blur_px_per_mm
            if sigma > 3.0:                      # large blur: blur a smaller copy (much faster)
                f = sigma / 2.0
                small = cv2.resize(img, (max(1, int(w / f)), max(1, int(h / f))), interpolation=cv2.INTER_AREA)
                img = cv2.resize(cv2.GaussianBlur(small, (0, 0), 2.0), (w, h), interpolation=cv2.INTER_LINEAR)
            elif sigma > 0.3:
                img = cv2.GaussianBlur(img, (0, 0), sigma)
        if self.noise:
            img = np.clip(img + self.rng.normal(0, self.noise, img.shape), 0, 255).astype(np.uint8)
        return img


class SimWorldCamera(Camera):
    """A simulated camera over a flat world drawn in gantry coordinates (mm), seen through the
    camera calibration: e.g. a part (a polygon) on its tray, with fiducials (image patches).

    mm_per_px, crosshair_px : the calibration (gantry_delta = A @ (pixel - crosshair))
    polygons : [(points (N, 2) mm, gray value, texture amplitude)], drawn in order over the tray
    patches  : [(center (x, y) mm, uint8 image, anchor (col, row) in the patch drawn at center)]
    background, texture : the tray's gray value and texture amplitude (random detail, per image)
    """

    def __init__(self, mm_per_px, crosshair_px, image_size, position_fn, background=90.0, texture=0.0,
                 polygons=(), patches=(), noise=0.0, z_fn=None, focus_z=None, blur_px_per_mm=40.0, seed=0):
        import cv2  # noqa: F401  (only needed when used)
        self.A = np.asarray(mm_per_px, float)
        self.Ainv = np.linalg.inv(self.A)
        self.c = np.asarray(crosshair_px, float)
        self.size = (int(image_size[0]), int(image_size[1]))
        self.position_fn = position_fn
        self.background, self.texture = float(background), float(texture)
        self.polygons, self.patches = list(polygons), list(patches)
        self.noise = noise
        self.rng = np.random.RandomState(seed)
        self.z_fn, self.focus_z, self.blur_px_per_mm = z_fn, focus_z, blur_px_per_mm

    def to_px(self, pts, here):
        pts = np.atleast_2d(np.asarray(pts, float))
        return self.c + (pts - np.asarray(here, float)).dot(self.Ainv.T)

    def grab(self):
        import cv2
        w, h = self.size
        here = np.asarray(self.position_fn(), float)
        img = np.full((h, w), self.background, np.float32)
        tex = np.full((h, w), self.texture, np.float32)
        for pts, value, amp in self.polygons:
            q = self.to_px(pts, here)
            # clip far-away vertices (fillPoly works in int32 with 4 fraction bits)
            q = np.clip(q, -1e6, 1e6)
            mask = np.zeros((h, w), np.uint8)
            cv2.fillPoly(mask, [np.round(q * 16).astype(np.int32)], 1, lineType=cv2.LINE_AA, shift=4)
            img[mask > 0] = float(value)
            tex[mask > 0] = float(amp)
        if np.any(tex > 0):
            img += tex * self.rng.normal(0, 1, (h, w)).astype(np.float32)
        for center, patch, anchor in self.patches:
            p = np.asarray(patch, np.float32)
            tl = self.to_px(center, here)[0] - np.asarray(anchor, float)
            x0, y0 = int(round(tl[0])), int(round(tl[1]))
            ph, pw = p.shape
            ax0, ay0, ax1, ay1 = max(0, x0), max(0, y0), min(w, x0 + pw), min(h, y0 + ph)
            if ax1 > ax0 and ay1 > ay0:
                img[ay0:ay1, ax0:ax1] = p[ay0 - y0:ay1 - y0, ax0 - x0:ax1 - x0]
        if self.z_fn is not None and self.focus_z is not None:
            sigma = abs(self.z_fn() - self.focus_z) * self.blur_px_per_mm
            if sigma > 3.0:                      # large blur (head up): blur a small copy, as SimCamera
                f = min(sigma / 2.0, min(w, h) / 8.0)      # (a full-size blur of thousands of px runs
                small = cv2.resize(img, (max(1, int(w / f)), max(1, int(h / f))),   # 32-bit Python
                                   interpolation=cv2.INTER_AREA)                     # out of memory)
                img = cv2.resize(cv2.GaussianBlur(small, (0, 0), 2.0), (w, h), interpolation=cv2.INTER_LINEAR)
            elif sigma > 0.3:
                img = cv2.GaussianBlur(img, (0, 0), sigma)
        if self.noise:
            img += self.rng.normal(0, self.noise, img.shape).astype(np.float32)
        return np.clip(img, 0, 255).astype(np.uint8)
