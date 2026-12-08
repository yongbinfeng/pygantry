"""NI-DAQmx digital I/O: sensors (inputs) and vacuum valves (outputs), per Sensors.txt/Valves.txt.

Reads open input tasks only on the lines named in Sensors.txt. Writes (valves) go only to the
module named in Valves.txt and must be called through pygantry.gantry.Gantry (arm switch).
Verified read-only on the TTU gantry (2026-11-11). all_valves_off and read_valves ran on the
gantry 2026-11-12 (all 14 valves read off before and after). set_valve ON has run in every
pick and place and assembly on the gantry since mid-November 2026.
"""
import nidaqmx
from nidaqmx.constants import LineGrouping

from ..io import DigitalIO


class NidaqIO(DigitalIO):
    def _line(self, module, ch):
        return "%s/port0/line%d" % (module, ch)

    def read_sensors(self):
        used = self.sensors.used()
        with nidaqmx.Task() as t:
            for _, ch in used:
                t.di_channels.add_di_chan(self._line(self.sensors.module, ch),
                                          line_grouping=LineGrouping.CHAN_PER_LINE)
            vals = t.read()
        if not isinstance(vals, list):
            vals = [vals]
        return {name: bool(v) for (name, _), v in zip(used, vals)}

    def set_valve(self, name, on):
        ch = self.valves.channel(name)
        if ch < 0:
            raise KeyError("valve %r is not connected (channel -1)" % name)
        with nidaqmx.Task() as t:
            t.do_channels.add_do_chan(self._line(self.valves.module, ch),
                                      line_grouping=LineGrouping.CHAN_PER_LINE)
            t.write(bool(on))

    def read_valves(self):
        """Read back the valve outputs (a DO task read does not change the lines)."""
        used = self.valves.used()
        with nidaqmx.Task() as t:
            for _, ch in used:
                t.do_channels.add_do_chan(self._line(self.valves.module, ch),
                                          line_grouping=LineGrouping.CHAN_PER_LINE)
            vals = t.read()
        if not isinstance(vals, list):
            vals = [vals]
        return {name: bool(v) for (name, _), v in zip(used, vals)}

    def all_valves_off(self):
        used = self.valves.used()
        with nidaqmx.Task() as t:
            for _, ch in used:
                t.do_channels.add_do_chan(self._line(self.valves.module, ch),
                                          line_grouping=LineGrouping.CHAN_PER_LINE)
            t.write([False] * len(used))
