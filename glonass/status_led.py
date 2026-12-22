"""The status LED: what register 0x54 says it shows, and the check of its polarity.

The board has one LED, the green DS1 on ball B5 (glonass/boards.py).  The firmware drives it through the SoC
register ledctl_control: bit 0 = firmware override, bit 1 = the LED.  The gateware applies the board profile's
polarity, so a set bit lights the LED when the profile is right.  Register 0x54 (firmware/gnss/proto.h) returns
those bits, plus bit 8 while a led-test hold is active; :func:`single_describe` puts a register value into words.
The blink codes are in firmware/gnss/led_status.h, and this module reads the hold command's constants from there.

The polarity check holds the LED through register 0x54 at both values of :func:`single_schedule`
(:func:`hold_command`), somebody notes what the LED shows, and :func:`single_infer` / :func:`single_diagnosis`
say whether the profile is right and what to change (docs/CARRIER_BRINGUP.md, "LED polarity").
"""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
HEADER = REPO / "firmware" / "gnss" / "led_status.h"

HEARTBEAT_HZ = 48e6 / 2 ** 25  # 1.43 Hz: the gateware's own blink while the firmware does not drive the LED
SINGLE_BIT = 1  # ledctl_control bit of the LED (led_status.h LED_ON); bit 0 is the override
# register 0x54 above the ledctl_control bits (led_status.h LED_REG_*)
REG_HOLD, REG_GW_FIXED, REG_SINGLE = 1 << 8, 1 << 9, 1 << 11


@dataclass(frozen=True)
class LedConfig:
    """The led-test hold of led_status.h: write ``hold_magic | op << 8 | value`` to register 0x54."""

    hold_magic: int
    hold_ms: int
    op_release: int
    op_set: int
    op_raw: int


def config(header: Path | None = None) -> LedConfig:
    """Parse LED_HOLD_* from firmware/gnss/led_status.h."""
    text = Path(header or HEADER).read_text(encoding="utf-8")

    def define(name: str) -> int:
        m = re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+|\d+)u?", text)
        if not m:
            raise ValueError(f"{name} not found in led_status.h")
        return int(m.group(1), 0)

    return LedConfig(hold_magic=define("LED_HOLD_MAGIC"), hold_ms=define("LED_HOLD_MS"),
                     op_release=define("LED_HOLD_RELEASE"), op_set=define("LED_HOLD_SET"), op_raw=define("LED_HOLD_RAW"))


_CFG: LedConfig | None = None


def default_config() -> LedConfig:
    global _CFG
    if _CFG is None:
        _CFG = config()
    return _CFG


def hold_command(cfg: LedConfig, op: int, value: int = 0) -> int:
    """The register 0x54 write of a led-test hold (op: cfg.op_release / op_set / op_raw)."""
    return cfg.hold_magic | (op << 8) | (value & 0xF)


# --------------------------------------------------------------------------------- what the LED shows
def single_seen(reg: int, dark_when_set: bool = False) -> str:
    """Register 0x54 (or ledctl_control) value -> 'on', 'off' or 'gateware default' (override clear: the
    gateware's heartbeat).  dark_when_set: the board profile's polarity is wrong (what :func:`single_infer`
    finds out); False = the profile is right, a set bit lights the LED."""
    if not reg & 1:
        return "gateware default"
    return "on" if bool(reg >> SINGLE_BIT & 1) != dark_when_set else "off"


def single_describe(reg: int) -> str:
    """Register 0x54 value -> one line for people."""
    if not reg & 1:
        return f"gateware default (firmware not driving the LED): heartbeat blink {HEARTBEAT_HZ:.2f} Hz"
    extra = "; led-test hold active" if reg & REG_HOLD else ""
    return f"{single_seen(reg)} (ledctl_control 0x{reg & 0xF:x}{extra})"


# --------------------------------------------------------------------------------- the polarity check
SINGLE_ANSWERS = {"on": "on", "lit": "on", "y": "on", "yes": "on", "1": "on",
                  "off": "off", "o": "off", "dark": "off", "n": "off", "no": "off", "0": "off"}
SINGLE_PROMPT = "Is the LED on or off now? [on/off] "


def single_schedule() -> list[tuple[str, int]]:
    """The two steps: (what the LED must show, raw ledctl_control value) -- the firmware writes a raw value
    through the hold's op 2 as it is."""
    return [("off", 0x1), ("on", 0x1 | 1 << SINGLE_BIT)]


def single_parse_answer(text: str):
    """'on' / 'off' from what somebody typed, or None."""
    return SINGLE_ANSWERS.get(text.strip().lower())


def single_infer(observations) -> list[bool]:
    """observations [(raw value written, 'on' / 'off')] -> the polarities (dark_when_set) that explain all."""
    return [d for d in (False, True) if all(single_seen(raw, d) == ans for raw, ans in observations)]


def single_diagnosis(dark_when_set: bool, board: str = "carrier") -> dict:
    """What to change when the LED's polarity is not the board profile's: the profile's LED active_high
    (glonass/boards.py), then rebuild the gateware -- the firmware does not change (the gateware applies the
    polarity)."""
    if not dark_when_set:
        return {"profile_right": True, "changes": []}
    return {"profile_right": False,
            "changes": [f"glonass/boards.py {board}: leds[0].active_high -> the opposite, measured=True; "
                        f"rebuild the gateware (gateware/litex/soc.py --board {board})"]}
