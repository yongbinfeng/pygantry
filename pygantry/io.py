"""Digital I/O interface (sensors in, vacuum valves out) and a simulator.

Line names are the ones in Assembly Data/Controllers/Sensors.txt and Valves.txt.
"""
import abc
from typing import Dict

from .config import PinMap


class DigitalIO(abc.ABC):
    def __init__(self, sensors: PinMap, valves: PinMap):
        self.sensors = sensors
        self.valves = valves

    @abc.abstractmethod
    def read_sensors(self) -> Dict[str, bool]:
        """All used sensor lines: name -> state."""

    def read_sensor(self, name: str) -> bool:
        return self.read_sensors()[name]

    @abc.abstractmethod
    def set_valve(self, name: str, on: bool) -> None: ...

    @abc.abstractmethod
    def all_valves_off(self) -> None: ...

    def read_valves(self) -> Dict[str, bool]:
        """Current state of each connected valve output."""
        raise NotImplementedError

    def close(self) -> None:
        pass


class SimIO(DigitalIO):
    def __init__(self, sensors, valves):
        super().__init__(sensors, valves)
        self.sensor_state = {n: False for n, _ in sensors.used()}
        self.valve_state = {n: False for n, _ in valves.used()}
        self.history = []
        self.sensor_fn = None              # optional (name, stored state) -> state, e.g. a contact model

    def read_sensors(self):
        if self.sensor_fn is None:
            return dict(self.sensor_state)
        return {n: bool(self.sensor_fn(n, v)) for n, v in self.sensor_state.items()}

    def set_valve(self, name, on):
        self.valves.channel(name)          # KeyError for unknown names
        if name not in self.valve_state:
            raise KeyError("valve %r is not connected (channel -1)" % name)
        self.valve_state[name] = bool(on)
        self.history.append(("valve", name, bool(on)))

    def all_valves_off(self):
        for n in self.valve_state:
            self.valve_state[n] = False
        self.history.append(("all_valves_off",))

    def read_valves(self):
        return dict(self.valve_state)
