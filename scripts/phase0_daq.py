"""Phase 0, READ-ONLY: read the sensor inputs listed in Assembly Data/Controllers/Sensors.txt.

Only the lines named in Sensors.txt (channel >= 0) are opened, as digital INPUTS, on the
module named there (TTU: cDAQ1Mod5, an NI 9403). No output is written; the valve module
(Valves.txt, cDAQ1Mod1) is never touched.
"""
import os
import sys

import nidaqmx
from nidaqmx.constants import LineGrouping

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from pygantry.config import CONTROLLERS_DIR  # noqa: E402
SENSORS = os.path.join(CONTROLLERS_DIR, "Sensors.txt")


def read_pin_map(path):
    rows = [l.rstrip("\r\n").split("\t") for l in open(path) if l.strip()]
    slot = rows[0][1].strip()
    pins = [(r[0].strip(), int(r[-1].split()[-1])) for r in rows[1:]]
    return slot, [(name, ch) for name, ch in pins if ch >= 0]


def main():
    slot, pins = read_pin_map(SENSORS)
    print("module:", slot)
    with nidaqmx.Task() as task:
        for _, ch in pins:
            task.di_channels.add_di_chan("%s/port0/line%d" % (slot, ch),
                                         line_grouping=LineGrouping.CHAN_PER_LINE)
        values = task.read()
    for (name, ch), v in zip(pins, values):
        print("  line %2d  %-32s %s" % (ch, name, "ON" if v else "off"))


if __name__ == "__main__":
    main()
