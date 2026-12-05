"""Phase 0, READ-ONLY: connect to the Aerotech A3200, read one diagnostics packet, disconnect.

Never enables, homes, resets, acknowledges or moves anything. Only these calls are used:
Controller.Connect(), controller.Information, controller.DataCollection.RetrieveDiagnostics(),
Controller.Disconnect().
"""
import os
import sys

A3200_BIN = r"C:\Program Files (x86)\Aerotech\A3200\Bin"
os.environ["PATH"] = A3200_BIN + os.pathsep + os.environ["PATH"]
if hasattr(os, "add_dll_directory"):
    os.add_dll_directory(A3200_BIN)
sys.path.append(A3200_BIN)

import clr  # noqa: E402

clr.AddReference("Aerotech.A3200")
from Aerotech.A3200 import Controller  # noqa: E402


def main():
    print("controller running:", Controller.IsRunning)
    ctrl = Controller.Connect()
    try:
        info = ctrl.Information
        try:
            print("controller:", info.ControllerName if hasattr(info, "ControllerName") else info)
        except Exception as e:  # informational only
            print("controller info unavailable:", e)
        diag = ctrl.DataCollection.RetrieveDiagnostics()
        print("%-8s %12s %-6s %8s %6s %6s %6s  %s" % ("axis", "position", "unit", "enabled", "homed",
                                                       "estop", "fault", "active status bits"))
        for ax in diag.Axes:
            ds, st = ax.DriveStatus, ax.AxisStatus
            fault = ax.AxisFault.MaskValue if hasattr(ax.AxisFault, "MaskValue") else ax.AxisFault
            print("%-8s %12.4f %-6s %8s %6s %6s %6s  %s" % (
                ax.AxisName, ax.PositionFeedback, ax.PositionUnitName, ds.Enabled, st.Homed,
                ds.EmergencyStopInput, fault, ",".join(list(st.ActiveBits))))
    finally:
        Controller.Disconnect()
        print("disconnected")


if __name__ == "__main__":
    main()
