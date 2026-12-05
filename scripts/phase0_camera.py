"""Phase 0: list cameras via NI-IMAQdx (the driver LabVIEW uses) and grab ONE frame.

Uses niimaqdx.dll directly through ctypes, so no NI Vision license or driver change is needed.
Camera settings are only read, never written. Close LabVIEW first: a camera can be open in
only one program at a time.

Usage: python phase0_camera.py [camera name, e.g. cam0] [output.png]
"""
import ctypes as C
import os
import sys

import numpy as np

dx = C.WinDLL("niimaqdx.dll")


class CamInfo(C.Structure):
    _fields_ = [("Type", C.c_uint32), ("Version", C.c_uint32), ("Flags", C.c_uint32),
                ("SerialNumberHi", C.c_uint32), ("SerialNumberLo", C.c_uint32), ("BusType", C.c_uint32),
                ("InterfaceName", C.c_char * 256), ("VendorName", C.c_char * 256),
                ("ModelName", C.c_char * 256), ("CameraFileName", C.c_char * 256),
                ("CameraAttributeURL", C.c_char * 256)]


def check(err, what):
    if err != 0:
        buf = C.create_string_buffer(512)
        dx.IMAQdxGetErrorString(C.c_int32(err), buf, C.c_uint32(512))
        raise RuntimeError("%s failed: 0x%08X %s" % (what, err & 0xFFFFFFFF, buf.value.decode(errors="replace")))


def list_cameras():
    n = C.c_uint32(0)
    check(dx.IMAQdxEnumerateCameras(None, C.byref(n), C.c_uint32(1)), "EnumerateCameras(count)")
    arr = (CamInfo * max(1, n.value))()
    check(dx.IMAQdxEnumerateCameras(arr, C.byref(n), C.c_uint32(1)), "EnumerateCameras")
    return [arr[i] for i in range(n.value)]


def get_u32(sid, name):
    v = C.c_uint32(0)
    check(dx.IMAQdxGetAttribute(sid, name.encode(), C.c_uint32(0), C.byref(v)), "GetAttribute " + name)
    return v.value


def get_str(sid, name):
    v = C.create_string_buffer(2048)   # IMAQdx writes up to 512 bytes; 256 corrupted the heap
    check(dx.IMAQdxGetAttribute(sid, name.encode(), C.c_uint32(3), v), "GetAttribute " + name)
    return v.value.decode(errors="replace")


def grab(name, out_png):
    sid = C.c_uint32(0)
    check(dx.IMAQdxOpenCamera(name.encode(), C.c_uint32(0), C.byref(sid)), "OpenCamera " + name)
    try:
        w, h = get_u32(sid, "Width"), get_u32(sid, "Height")
        fmt = get_str(sid, "PixelFormat")
        print("open %s: %dx%d %s" % (name, w, h, fmt))
        check(dx.IMAQdxConfigureGrab(sid), "ConfigureGrab")
        try:
            nbytes = w * h * (2 if "16" in fmt or "12" in fmt or "10" in fmt else 1)
            buf = (C.c_uint8 * nbytes)()
            got = C.c_uint32(0)
            # buffer number mode 1 = last buffer
            check(dx.IMAQdxGetImageData(sid, buf, C.c_uint32(nbytes), C.c_uint32(1), C.c_uint32(0),
                                        C.byref(got)), "GetImageData")
        finally:
            dx.IMAQdxStopAcquisition(sid)
            dx.IMAQdxUnconfigureAcquisition(sid)
        dtype = np.uint16 if nbytes == 2 * w * h else np.uint8
        img = np.frombuffer(buf, dtype=dtype).reshape(h, w)
        print("frame #%d  min %d  max %d  mean %.1f" % (got.value, img.min(), img.max(), img.mean()))
        if out_png:
            import cv2
            os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
            cv2.imwrite(out_png, img)
            print("saved", out_png)
        return img
    finally:
        dx.IMAQdxCloseCamera(sid)


def main():
    # NOTE: list_cameras() corrupts the heap with this IMAQdx version (its camera-info struct is
    # larger than declared above), so open by name. TTU camera: "cam7" (IDS, USB3 Vision), as in NI MAX.
    name = sys.argv[1] if len(sys.argv) > 1 else "cam7"
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(__file__), "..", "out", "phase0_frame.png")
    grab(name, out)


if __name__ == "__main__":
    main()
