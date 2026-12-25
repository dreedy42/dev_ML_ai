"""Read the HLK-LD2450 24 GHz radar.

The module sends a 30-byte frame about ten times a second at 256000 baud:
    AA FF 03 00 | 3 targets x 8 bytes | 55 CC
Each target is four little-endian 16-bit values: x (mm), y (mm), speed (cm/s),
distance resolution (mm). x, y and speed carry their sign in the top bit:
top bit set means positive, clear means negative. An all-zero target is empty.

The layout and the example frame in the tests match the Hi-Link manual (V1.00). The module
runs on 5 V and its serial pins are 3.3 V, so it wires straight to the Pi 5's GPIO header.
Still untested against a real module.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Iterator, List

HEADER = b"\xAA\xFF\x03\x00"
TAIL = b"\x55\xCC"
FRAME_LEN = 30
BAUD = 256000


@dataclass
class RadarTarget:
    x_mm: int            # across the radar, + to one side
    y_mm: int            # away from the radar
    speed_cm_s: int      # along the line of sight
    resolution_mm: int


def _signed(raw: int) -> int:
    return raw - 0x8000 if raw & 0x8000 else -raw


def parse_frame(frame: bytes) -> List[RadarTarget]:
    if len(frame) != FRAME_LEN or not frame.startswith(HEADER) or not frame.endswith(TAIL):
        raise ValueError("not an LD2450 frame")
    targets = []
    for i in range(3):
        x, y, speed, res = struct.unpack_from("<HHHH", frame, 4 + 8 * i)
        if x == 0 and y == 0 and speed == 0 and res == 0:
            continue
        targets.append(RadarTarget(_signed(x), _signed(y), _signed(speed), res))
    return targets


class FrameReader:
    """Feed it raw bytes as they arrive; it yields complete frames and skips garbage."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes) -> Iterator[List[RadarTarget]]:
        self.buf.extend(data)
        while True:
            start = self.buf.find(HEADER)
            if start < 0:
                # keep the last few bytes in case a header is split across two reads
                del self.buf[:max(len(self.buf) - (len(HEADER) - 1), 0)]
                return
            del self.buf[:start]
            if len(self.buf) < FRAME_LEN:
                return
            frame = bytes(self.buf[:FRAME_LEN])
            if frame.endswith(TAIL):
                del self.buf[:FRAME_LEN]
                yield parse_frame(frame)
            else:
                del self.buf[:1]        # false header inside data: move on one byte


def read_serial(port: str) -> Iterator[List[RadarTarget]]:
    """Yield target lists from a serial port, e.g. 'COM5' or '/dev/ttyS2'. Needs pyserial."""
    import serial
    reader = FrameReader()
    with serial.Serial(port, BAUD, timeout=0.2) as ser:
        while True:
            yield from reader.feed(ser.read(64))
