"""Camera driver: NI-IMAQdx (niimaqdx.dll) through ctypes, the same driver LabVIEW uses.

No NI Vision license or driver switch is needed. Only exposure time and gain are ever
written (set_settings), as LabVIEW does per feature. Close LabVIEW (or anything else using
the camera) first.

TTU: IDS USB3 Vision camera, "cam7" in NI MAX, 2592x1944 Mono8.
Do not call IMAQdxEnumerateCameras with a hand-written struct: this IMAQdx version's
camera-information struct is larger than documented and the call corrupts the heap.
"""
import ctypes as C

import numpy as np

from ..camera import Camera, apply_screen

_VALUE_U32, _VALUE_F64, _VALUE_STRING = 0, 2, 3
# IDS U3-368xXCP-M (read 2026-11-12): ExposureTime 148 us .. 2 s (15015 us as LabVIEW left it),
# Gain 1..15, frame rate up to 6.45 fps; no auto exposure, no gamma
_EXPOSURE = "CameraAttributes::AcquisitionControl::ExposureTime"
_GAIN = "CameraAttributes::AnalogControl::Gain"
_BUFFER_NEXT = 0


class ImaqdxError(RuntimeError):
    pass


class ImaqdxCamera(Camera):
    def __init__(self, name="cam7", rotation_deg=0.0, mirror="None", timeout_ms=5000):
        self.dx = C.WinDLL("niimaqdx.dll")
        self.name = name
        self.rotation_deg, self.mirror = rotation_deg, mirror
        self.timeout_ms = timeout_ms
        self.sid = None
        self._open()

    def _check(self, err, what):
        if err != 0:
            buf = C.create_string_buffer(512)
            self.dx.IMAQdxGetErrorString(C.c_int32(err), buf, C.c_uint32(512))
            raise ImaqdxError("%s: 0x%08X %s" % (what, err & 0xFFFFFFFF, buf.value.decode(errors="replace")))

    def _open(self):
        sid = C.c_uint32(0)
        self._check(self.dx.IMAQdxOpenCamera(self.name.encode(), C.c_uint32(0), C.byref(sid)),
                    "open " + self.name)
        self.sid = sid
        self.width = self.get_u32("Width")
        self.height = self.get_u32("Height")
        self.pixel_format = self.get_str("PixelFormat")
        if self.pixel_format != "Mono8":
            self.close()
            raise ImaqdxError("only Mono8 is supported, camera is %s" % self.pixel_format)

    def get_u32(self, attr):
        v = C.c_uint32(0)
        self._check(self.dx.IMAQdxGetAttribute(self.sid, attr.encode(), C.c_uint32(_VALUE_U32), C.byref(v)),
                    "get " + attr)
        return v.value

    def get_str(self, attr):
        # IMAQdx writes up to its max API string length (512); a smaller buffer corrupts the heap
        v = C.create_string_buffer(2048)
        self._check(self.dx.IMAQdxGetAttribute(self.sid, attr.encode(), C.c_uint32(_VALUE_STRING), v),
                    "get " + attr)
        return v.value.decode(errors="replace")

    def _get_f64(self, attr):
        v = C.c_double(0)
        self._check(self.dx.IMAQdxGetAttribute(self.sid, attr.encode(), C.c_uint32(_VALUE_F64), C.byref(v)),
                    "get " + attr)
        return v.value

    def _range_f64(self, attr):
        lo, hi = C.c_double(0), C.c_double(0)
        self._check(self.dx.IMAQdxGetAttributeMinimum(self.sid, attr.encode(), C.c_uint32(_VALUE_F64), C.byref(lo)),
                    "min " + attr)
        self._check(self.dx.IMAQdxGetAttributeMaximum(self.sid, attr.encode(), C.c_uint32(_VALUE_F64), C.byref(hi)),
                    "max " + attr)
        return lo.value, hi.value

    def get_settings(self):
        return {"exposure_us": self._get_f64(_EXPOSURE), "gain": self._get_f64(_GAIN)}

    def set_settings(self, exposure_us=None, gain=None):
        """Write exposure time (us) and/or gain, clamped to the camera's range. Takes effect on
        the next grab (each grab is a fresh one-shot acquisition)."""
        for attr, val in ((_EXPOSURE, exposure_us), (_GAIN, gain)):
            if val is None:
                continue
            lo, hi = self._range_f64(attr)
            v = min(max(float(val), lo), hi)
            self._check(self.dx.IMAQdxSetAttribute(self.sid, attr.encode(), C.c_uint32(_VALUE_F64), C.c_double(v)),
                        "set " + attr)
        return self.get_settings()

    def grab_raw(self) -> np.ndarray:
        """One fresh frame, as the sensor delivers it (no rotation)."""
        n = self.width * self.height
        buf = (C.c_uint8 * n)()
        got = C.c_uint32(0)
        # one-shot acquisition with a single buffer: nothing keeps running after this call
        self._check(self.dx.IMAQdxConfigureAcquisition(self.sid, C.c_uint32(0), C.c_uint32(1)), "configure")
        try:
            self._check(self.dx.IMAQdxStartAcquisition(self.sid), "start")
            try:
                self._check(self.dx.IMAQdxGetImageData(self.sid, buf, C.c_uint32(n), C.c_uint32(_BUFFER_NEXT),
                                                       C.c_uint32(0), C.byref(got)), "get image")
            finally:
                self.dx.IMAQdxStopAcquisition(self.sid)
        finally:
            self.dx.IMAQdxUnconfigureAcquisition(self.sid)
        return np.frombuffer(buf, np.uint8).reshape(self.height, self.width).copy()

    def grab(self) -> np.ndarray:
        return apply_screen(self.grab_raw(), self.rotation_deg, self.mirror)

    def close(self):
        if self.sid is not None:
            self.dx.IMAQdxCloseCamera(self.sid)
            self.sid = None

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
