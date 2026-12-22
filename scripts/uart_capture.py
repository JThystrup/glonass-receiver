#!/usr/bin/env python
"""Capture the receiver's serial stream (NMEA + $PGLNS lines) to a log, optionally restarting the scenario.

    python scripts/uart_capture.py --port COMx --seconds 150 [--restart] --out <log>

Opens the port once, with its baud (default 115,200 = glonass/host_proto.py RECEIVER_BAUD) and timeout set
at open and never changed after it, optionally writes SCN_STATE (0x48) = 1 (a harness build restarts its
scenario from sample 0: a cold start), then writes every received line as
"<host seconds since start> <line>" to --out (binary frames are dropped from the text log; the raw
bytes go to <out>.bin).  scripts/handoff_truth.py grades the $PGLNS,A / H / D lines of such a log.
"""
from __future__ import annotations

import argparse
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def frame(ftype: int, payload: bytes = b"") -> bytes:
    body = bytes([ftype]) + struct.pack("<H", len(payload)) + payload
    return b"\xa5\x5a" + body + struct.pack("<H", crc16(body))


def main(argv=None) -> int:
    import serial

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="COMx, or /dev/ttyACM0 on Linux")
    from glonass import host_proto

    ap.add_argument("--baud", type=int, default=host_proto.RECEIVER_BAUD,
                    help=f"set once at open (default {host_proto.RECEIVER_BAUD}, the receiver firmware)")
    ap.add_argument("--seconds", type=float, default=150.0)
    ap.add_argument("--restart", action="store_true", help="write SCN_STATE = 1 (harness build: cold start)")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    ser = serial.Serial(a.port, a.baud, timeout=0.05)
    raw = bytearray()
    t0 = time.time()
    if a.restart:
        ser.write(frame(0x02, struct.pack("<BI", 0x48, 1)))
        ser.flush()
    buf = bytearray()
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, "w", encoding="ascii", errors="replace") as f:
        while time.time() - t0 < a.seconds:
            d = ser.read(4096)
            if not d:
                continue
            raw += d
            buf += d
            while b"\n" in buf:
                ln, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                i = ln.rfind(b"$")
                txt = ln[i:].decode("ascii", errors="replace").strip() if i >= 0 else ""
                if txt:
                    f.write(f"{time.time() - t0:8.3f} {txt}\n")
            f.flush()
    ser.close()
    a.out.with_suffix(a.out.suffix + ".bin").write_bytes(bytes(raw))
    print(f"uart_capture: {len(raw)} bytes in {a.seconds:.0f} s -> {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
