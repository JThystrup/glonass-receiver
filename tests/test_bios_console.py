"""gateware/litex/bios_console.py against a fake LiteX BIOS: stopping the boot sequence, typing commands, the steps
of the command line, and escape sequences cut in two by a read.  No serial port is opened.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
PROMPT = b"\x1b[92;1mlitex\x1b[0m> "


def _load():
    spec = importlib.util.spec_from_file_location("bios_console_test", REPO / "gateware" / "litex" / "bios_console.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


BC = _load()


class FakeBios:
    """The BIOS's side of the line: silent until it is reset (``resets_after`` reads), then its banner, and the prompt
    once ESC arrives.  At the prompt it echoes and answers ``commands``."""

    def __init__(self, resets_after: int = 0, commands: dict[str, bytes] | None = None):
        self.resets_after, self.commands = resets_after, commands or {}
        self.reads, self.state, self.line = 0, "off", b""
        self.out: list[bytes] = []
        self.typed = bytearray()
        self.closed = False

    def read(self, timeout: float) -> bytes:
        self.reads += 1
        if self.state == "off" and self.reads > self.resets_after:
            self.state = "boot"
            self.out.append(b"\r\n BIOS built on Jan  2 2026 10:00:00\r\nBooting from serial...\r\n")
        return self.out.pop(0) if self.out else b""

    def write(self, data: bytes) -> None:
        self.typed += data
        for c in (bytes([b]) for b in data):
            if self.state == "boot" and c == b"\x1b":
                self.state = "prompt"
                self.out.append(b"Cancelled\r\n" + PROMPT)
            elif self.state == "prompt" and c == b"\r":
                line = self.line.decode().replace("\x1b", "")
                self.line = b""
                self.out.append(b"\r\n" + self.commands.get(line, b"") + PROMPT)
            elif self.state == "prompt":
                self.line += c
                self.out.append(c)

    def close(self) -> None:
        self.closed = True


def test_stop_cancels_the_boot_sequence(capsys):
    bios = FakeBios(resets_after=3)  # SW1 is pressed while --stop waits
    con = BC.Console(bios)
    assert con.stop(5.0)
    assert bios.state == "prompt" and bios.typed.startswith(b"\x1b") and bios.typed.endswith(b"\r")
    assert "BIOS built on" in con.buf and "\x1b" not in capsys.readouterr().out


def test_stop_gives_up_at_its_timeout():
    assert not BC.Console(FakeBios(resets_after=10**9)).stop(0.2)


def test_cmd_returns_the_text_between_the_prompts(tmp_path):
    bios = FakeBios(commands={"mem_read 0xf0000000 4": b"0xf0000000  00 00 00 00  ....\r\n"})
    log = tmp_path / "bios.log"
    con = BC.Console(bios, log)
    assert con.stop(5.0)
    text = con.cmd("mem_read 0xf0000000 4", timeout=5.0)
    assert text.startswith("mem_read 0xf0000000 4") and "0xf0000000  00 00 00 00" in text and text.endswith("litex> ")
    con.close()
    assert bios.closed and "00 00 00 00" in log.read_text(encoding="utf-8")


def test_a_command_without_a_prompt_is_noted(capsys):
    bios = FakeBios()
    con = BC.Console(bios)
    assert con.stop(5.0)
    bios.state = "gone"  # e.g. `reboot`
    con.cmd("reboot", timeout=0.2)
    assert "no prompt within 0.2 s after 'reboot'" in capsys.readouterr().out


def test_escape_sequences_split_across_reads():
    con = BC.Console(FakeBios())
    assert con._decode(b"abc\x1b[9") == "abc"          # held back: the sequence may go on
    assert con._decode(b"2;1mlitex\x1b[0m") == "litex"
    assert con._decode(b"> \x1b") == "> " and con._decode(b"[0mx") == "x"
    assert con._decode(b"\x1b" + b"1" * 20) == "\x1b" + "1" * 20  # no escape sequence after all


def test_steps_keep_the_command_lines_order():
    raw = ["--port", "COM5", "--stop", "30", "--cmd=mem_list", "--listen", "2", "--cmd", "reboot", "--expect", "x"]
    assert BC.step_list(raw) == [("--stop", "30"), ("--cmd", "mem_list"), ("--listen", "2"), ("--cmd", "reboot"), ("--expect", "x")]


def test_main_exit_codes(monkeypatch, capsys):
    made = []

    def transport(port, baud):
        made.append((port, baud))
        return FakeBios(resets_after=0 if port == "COM5" else 10**9, commands={"ident": b"GLONASS-L1 LiteX SoC\r\n"})

    monkeypatch.setattr(BC.flash_update, "SerialTransport", transport)
    monkeypatch.setattr(BC.flash_update, "find_port", lambda: "COM5")
    assert BC.main(["--stop", "5", "--cmd", "ident", "--expect", "GLONASS-L1"]) == 0
    assert made == [("COM5", 115_200)] and "expect OK" in capsys.readouterr().out
    assert BC.main(["--stop", "5", "--cmd", "ident", "--expect", "no such text"]) == 1
    assert BC.main(["--port", "COM8", "--stop", "0.2"]) == 2  # no BIOS on that port
    monkeypatch.setattr(BC.flash_update, "find_port", lambda: None)
    with pytest.raises(SystemExit, match="no 1209:0001 port"):
        BC.main(["--listen", "1"])
