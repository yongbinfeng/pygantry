"""List the Aerotech A3200 .NET API (no connection to the controller, nothing moves).

Usage: pygantry\\.venv\\Scripts\\python.exe pygantry\\scripts\\a3200_explore_api.py [filter]
"""
import os
import sys

A3200_BIN = r"C:\Program Files (x86)\Aerotech\A3200\Bin"

os.environ["PATH"] = A3200_BIN + os.pathsep + os.environ["PATH"]
if hasattr(os, "add_dll_directory"):
    os.add_dll_directory(A3200_BIN)
sys.path.append(A3200_BIN)

import clr  # noqa: E402  (pythonnet)

asm = clr.AddReference("Aerotech.A3200")
print("loaded:", asm.FullName)
flt = sys.argv[1].lower() if len(sys.argv) > 1 else ""

for t in sorted(asm.GetExportedTypes(), key=lambda t: t.FullName):
    if flt and flt not in t.FullName.lower():
        continue
    print("TYPE", t.FullName)
    if flt:
        for m in t.GetMembers():
            if m.DeclaringType == t:
                print("    %-10s %s" % (m.MemberType, m))
