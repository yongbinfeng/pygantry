"""Nordson EFD Ultimus V dispenser: serial protocol, client, and a simulated unit.

Protocol, from the LabVIEW driver in Drivers/EFD Ultimus V:

    frame   = STX + count(2 hex) + command(4 chars) + data + checksum(2 hex) + ETX
    count   = len(command + data)
    checksum= two's complement of the low byte of the sum of (count + command + data) bytes

    write:  host ENQ -> unit ACK -> host frame -> unit frame "A0" (ok) / "A2" (fail) -> host EOT
    query:  as write, then host ACK -> unit data frame -> host EOT

Example from the driver: "EJ  " is sent as  STX "04EJ  CD" ETX ; success reply STX "02A02D" ETX.

Command codes (from the driver VIs): DI = dispense (start/stop in steady mode), PS = set pressure
(%04d), VS = set vacuum (%04d), DS = set dispense time ("DS  T%04d"), MT = mode, UD = read
dispense parameters, EJ = read alarm options.
"""
import time

STX, ETX, ENQ, ACK, NAK, EOT = b"\x02", b"\x03", b"\x05", b"\x06", b"\x15", b"\x04"


class DispenserError(RuntimeError):
    pass


def checksum(body: bytes) -> str:
    return "%02X" % ((-sum(body)) & 0xFF)


def encode(command: str, data: str = "") -> bytes:
    if len(command) != 4:
        raise ValueError("command must be 4 characters, e.g. 'DI  '")
    payload = (command + data).encode("ascii")
    body = ("%02X" % len(payload)).encode("ascii") + payload
    return STX + body + checksum(body).encode("ascii") + ETX


def decode(frame: bytes) -> str:
    """STX..ETX frame -> payload string (command/reply + data). Checks count and checksum."""
    if not (frame.startswith(STX) and frame.endswith(ETX)):
        raise DispenserError("not a frame: %r" % frame)
    inner = frame[1:-1]
    body, cs = inner[:-2], inner[-2:].decode("ascii")
    n = int(body[:2], 16)
    payload = body[2:]
    if len(payload) != n:
        raise DispenserError("length mismatch in %r" % frame)
    if checksum(body) != cs.upper():
        raise DispenserError("bad checksum in %r" % frame)
    return payload.decode("ascii")


class Ultimus:
    """Client for the dispenser. `transport` needs write(bytes), read(n) -> bytes, and an
    optional reset_input_buffer(). Use serial_transport() for the real unit."""

    def __init__(self, transport, timeout_s=1.0):
        self.t = transport
        self.timeout_s = timeout_s

    # -- low level
    def _read_byte(self) -> bytes:
        b = self.t.read(1)
        if not b:
            raise DispenserError("no reply from dispenser")
        return b

    def _read_frame(self) -> str:
        buf = b""
        deadline = time.time() + self.timeout_s
        while not buf.startswith(STX):
            buf = self._read_byte()
            if time.time() > deadline:
                raise DispenserError("timeout waiting for STX")
        while not buf.endswith(ETX):
            buf += self._read_byte()
            if len(buf) > 512:
                raise DispenserError("frame too long")
        return decode(buf)

    def _start(self):
        if hasattr(self.t, "reset_input_buffer"):
            self.t.reset_input_buffer()
        self.t.write(ENQ)
        if self._read_byte() != ACK:
            raise DispenserError("dispenser did not ACK the ENQ")

    def ping(self) -> bool:
        """ENQ handshake only (sends no command)."""
        self._start()
        self.t.write(EOT)
        return True

    def command(self, command: str, data: str = "") -> None:
        self._start()
        try:
            self.t.write(encode(command, data))
            reply = self._read_frame()
            if reply != "A0":
                raise DispenserError("%r rejected (%s)" % (command + data, reply))
        finally:
            self.t.write(EOT)

    def query(self, command: str, data: str = "") -> str:
        self._start()
        try:
            self.t.write(encode(command, data))
            reply = self._read_frame()
            if reply != "A0":
                raise DispenserError("%r rejected (%s)" % (command + data, reply))
            self.t.write(ACK)
            return self._read_frame()
        finally:
            self.t.write(EOT)

    # -- high level (actuating calls must go through Gantry, which checks the arm state)
    def toggle_dispense(self):
        """DI: in steady mode starts dispensing if stopped, stops it if running."""
        self.command("DI  ")

    def set_pressure_raw(self, value: int):
        """PS with the raw 4-digit value: the pressure x 10 (LabVIEW Classes/Controller/Dispenser/
        Pressure.vi multiplies by 10, Drivers/EFD Ultimus V Configure Pressure.vi sends "PS" +
        "%04d"; 18.5 -> "PS  0185"). Use Gantry.set_pressure()."""
        self.command("PS  ", "%04d" % int(value))

    def read_dispense_parameters(self) -> str:
        return self.query("UD  ")

    def read_alarm_options(self) -> str:
        return self.query("EJ  ")


def serial_transport(port: str):
    import serial
    return serial.Serial(port, 115200, bytesize=8, parity="N", stopbits=1, timeout=1.0)


class SimUltimusTransport:
    """Pretends to be the dispenser on the other end of the serial line."""

    def __init__(self):
        self._out = bytearray()
        self._in = bytearray()
        self.dispensing = False
        self.pressure_raw = 0
        self.commands = []
        self._pending_query = None

    def reset_input_buffer(self):
        self._out.clear()

    def write(self, data: bytes):
        self._in += data
        while self._in:
            b = bytes(self._in[:1])
            if b == ENQ:
                del self._in[:1]
                self._out += ACK
            elif b == EOT:
                del self._in[:1]
                self._pending_query = None
            elif b == ACK:
                del self._in[:1]
                if self._pending_query is not None:
                    self._out += encode_reply(self._pending_query)
                    self._pending_query = None
            elif b == STX:
                end = self._in.find(ETX)
                if end < 0:
                    return
                frame = bytes(self._in[:end + 1])
                del self._in[:end + 1]
                self._handle(decode(frame))
            else:
                del self._in[:1]

    def _handle(self, payload):
        cmd, data = payload[:4], payload[4:]
        self.commands.append(payload)
        if cmd == "DI  ":
            self.dispensing = not self.dispensing
        elif cmd == "PS  ":
            self.pressure_raw = int(data)
        elif cmd in ("UD  ", "EJ  "):
            self._pending_query = "D0" + ("PD%04d" % self.pressure_raw if cmd == "UD  " else "00")
        self._out += encode_reply("A0")

    def read(self, n=1) -> bytes:
        chunk = bytes(self._out[:n])
        del self._out[:n]
        return chunk


def encode_reply(payload: str) -> bytes:
    body = ("%02X" % len(payload)).encode("ascii") + payload.encode("ascii")
    return STX + body + checksum(body).encode("ascii") + ETX
