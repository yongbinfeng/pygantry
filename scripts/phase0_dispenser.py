"""Phase 0, READ-ONLY: check the Nordson EFD Ultimus V dispenser answers on its serial port.

Sends a single ENQ byte (0x05), the protocol's "are you there" handshake, and expects ACK (0x06).
No command frame (STX...ETX) is sent, so nothing can dispense or change a setting.
Port from Assembly Data/Controllers/Dispenser.txt (TTU: COM3); 115200 8N1 as in the LabVIEW driver.
"""
import os
import sys

import serial

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from pygantry.config import CONTROLLERS_DIR  # noqa: E402
PORT_FILE = os.path.join(CONTROLLERS_DIR, "Dispenser.txt")
ENQ, ACK, NAK = b"\x05", b"\x06", b"\x15"


def main():
    port = open(PORT_FILE).read().strip()
    print("port:", port)
    with serial.Serial(port, 115200, bytesize=8, parity="N", stopbits=1, timeout=1.0) as s:
        s.reset_input_buffer()
        s.write(ENQ)
        reply = s.read(1)
    names = {ACK: "ACK - dispenser is answering", NAK: "NAK", b"": "no reply (off, wrong port, or cable)"}
    print("reply:", reply.hex() if reply else "-", "=", names.get(reply, "unexpected byte"))


if __name__ == "__main__":
    main()
