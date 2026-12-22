#!/usr/bin/env python3
"""Drive the LiteX BIOS console of the carrier over its serial port, and log everything.

The console is on the STM32's USB port (USB VID:PID 1209:0001) in ``--host-link mcu_spi`` builds, and on the
test-point UART (TP6 / TP7, through a 3.3 V USB-UART dongle: give ``--port``) in the others.  Run it with the
repository's own venv: the LiteX venv has no NumPy, which the ``glonass`` package needs.

  # the ROM-BIOS self-test SoC (nothing in the flash to boot: it waits at the prompt)
  .venv/Scripts/python gateware/litex/bios_console.py --port COMx --cmd "mem_read 0xf0000000 16" --log out.log

  # a board that boots the receiver: press SW1 while --stop waits
  .venv/Scripts/python gateware/litex/bios_console.py --stop 30 --cmd "mem_test 0x40000000 0x200000" \
                                                      --cmd "reboot" --listen 8

Steps run in command-line order: --stop S (send ESC until the prompt appears: ESC within ~250 ms of the BIOS banner
cancels the boot sequence), --listen S, --cmd TEXT, --expect REGEX.  Through the STM32 the first banner is lost
unless the port is open when the BIOS starts, so open it first and then press SW1.

The port's settings are fixed once at open and never reassigned (glonass/flash_update.py SerialTransport): with some
USB-serial bridges, assigning pyserial's ``timeout`` on an open port drops bytes.

Commands are typed with a small per-character pace: the LiteX UART RX FIFO is only 16 deep
and the BIOS echoes as it reads, so a long line sent in one burst could overrun it.
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from glonass import flash_update  # noqa: E402

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
PROMPT_RE = r"litex> ?$"
STEPS = ("--stop", "--listen", "--cmd", "--expect")


def strip_ansi(text: str) -> str:
    return ANSI_RE.sub("", text)


class Console:
    """The BIOS console on ``transport`` (write(bytes), read(timeout) -> bytes, close())."""

    def __init__(self, transport, log_path: Path | None = None):
        self.t = transport
        self.log_f = open(log_path, "a", encoding="utf-8", newline="") if log_path else None
        self.buf = ""
        self._pending = ""  # raw text that may end inside an escape sequence

    def _decode(self, data: bytes) -> str:
        """Decode + strip ANSI, holding back an escape sequence split across reads."""
        raw = self._pending + data.decode("latin1")
        cut = raw.rfind("\x1b")
        if cut != -1 and not ANSI_RE.match(raw, cut):
            self._pending, raw = raw[cut:], raw[:cut]
            if len(self._pending) > 16:  # not an escape sequence after all
                raw, self._pending = raw + self._pending, ""
        else:
            self._pending = ""
        return strip_ansi(raw)

    def note(self, msg: str) -> None:
        self._emit(f"\n[bios_console] {msg}\n")

    def _emit(self, text: str) -> None:
        sys.stdout.write(text)
        sys.stdout.flush()
        if self.log_f:
            self.log_f.write(text)
            self.log_f.flush()

    def pump(self, seconds: float) -> str:
        """Read for `seconds`, echo + log, return the (ANSI-stripped) text read."""
        out = []
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            data = self.t.read(0.1)
            if data:
                s = self._decode(data)
                out.append(s)
                self._emit(s)
        text = "".join(out)
        self.buf += text
        return text

    def until(self, regex: str, timeout: float, nudge: bytes = b"") -> tuple[bool, str]:
        """Read until ``regex`` matches or ``timeout`` s have passed; ``nudge`` is sent before every read."""
        rx = re.compile(regex, re.M)
        out = []
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            if nudge:
                self.t.write(nudge)
            data = self.t.read(0.05 if nudge else 0.1)
            if data:
                s = self._decode(data)
                out.append(s)
                self._emit(s)
                if rx.search("".join(out)):
                    break
        text = "".join(out)
        self.buf += text
        return bool(rx.search(text)), text

    def stop(self, timeout: float) -> bool:
        """Get the BIOS to its prompt: ESC until it appears (it cancels the boot sequence at the serial-boot check)."""
        ok, _ = self.until(PROMPT_RE, timeout, nudge=flash_update.ESC)
        if ok:
            self.pump(0.2)
            self.t.write(b"\r")  # a fresh prompt, clear of the ESCs
            ok, _ = self.until(PROMPT_RE, 2.0)
        return ok

    def cmd(self, line: str, timeout: float = 10.0) -> str:
        """Type a command, wait for the next prompt, return the output between them."""
        self.pump(0.05)
        for ch in line:
            self.t.write(ch.encode("latin1"))
            time.sleep(0.002)
        self.t.write(b"\r")
        ok, text = self.until(PROMPT_RE, timeout)
        if not ok:
            self.note(f"no prompt within {timeout:g} s after {line!r}")
        return text

    def close(self) -> None:
        self.t.close()
        if self.log_f:
            self.log_f.close()


def step_list(raw: list[str]) -> list[tuple[str, str]]:
    """The step options in the order they were given on the command line."""
    steps, i = [], 0
    while i < len(raw):
        key, eq, val = raw[i].partition("=")
        if key in STEPS:
            steps.append((key, val if eq else raw[i + 1]))
            i += 1 if eq else 2
        else:
            i += 1
    return steps


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="auto", help="serial port (auto: the carrier's STM32, VID:PID 1209:0001)")
    ap.add_argument("--baud", type=int, default=115_200,
                    help="the test-point UART's baud, 115200 8N1 (the STM32's USB port ignores it)")
    ap.add_argument("--log", type=Path, help="append everything read to this file")
    ap.add_argument("--stop", type=float, action="append", default=[],
                    help="wait up to S seconds for the BIOS and stop it at its prompt (press SW1 meanwhile)")
    ap.add_argument("--listen", type=float, action="append", default=[], help="read for S seconds")
    ap.add_argument("--cmd", action="append", default=[], help="BIOS command to type (waits for the prompt)")
    ap.add_argument("--cmd-timeout", type=float, default=15.0)
    ap.add_argument("--expect", action="append", default=[], help="regex that must appear in everything read so far")
    raw = list(sys.argv[1:] if argv is None else argv)
    args = ap.parse_args(raw)
    port = flash_update.find_port() if args.port == "auto" else args.port
    if port is None:
        raise SystemExit("bios_console: no 1209:0001 port (the carrier's STM32); give --port")
    con = Console(flash_update.SerialTransport(port, args.baud), args.log)
    rc = 0
    try:
        con.note(f"port {port} @ {args.baud}")
        for key, val in step_list(raw):
            if key == "--stop":
                if not con.stop(float(val)):
                    con.note(f"no BIOS prompt within {val} s")
                    return 2
            elif key == "--listen":
                con.pump(float(val))
            elif key == "--cmd":
                con.cmd(val, args.cmd_timeout)
            elif key == "--expect":
                if re.search(val, con.buf, re.M):
                    con.note(f"expect OK: {val!r}")
                else:
                    con.note(f"EXPECT FAILED: {val!r}")
                    rc = 1
    finally:
        con.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
