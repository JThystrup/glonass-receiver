"""The STM32's e-ink status screen (firmware/stm32/src/display.c) drawn on the PC: firmware/stm32/host/display_preview.c
renders sample states into PBM files; this checks they build without warnings, run, and carry ink where the layout
puts it (the header bar, the position lines).

Two flavours: the e-ink breakout (296 x 128, the default build) and the battery + e-paper top board (BMS=1,
-DBMS_BOARD: 264 x 176, a battery in the header and on the bottom line, and the BATTERY LOW screen).  The
drawing only: no panel and no panel driver (src/epd.c) is involved."""
from __future__ import annotations

import subprocess
from pathlib import Path

from glonass import devpaths

STM32 = Path(__file__).resolve().parents[1] / "firmware" / "stm32"
SCREENS = ["fix3d", "tracking_last", "time_only", "no_clock", "fix2d_south_east"]
BMS_LOW = ["bat_low", "bat_low_nofix"]


def read_pbm(path: Path, w: int = 296, h: int = 128) -> list[str]:
    lines = path.read_text().split()
    assert lines[0] == "P1" and lines[1:3] == [str(w), str(h)], lines[:3]
    rows = lines[3:]
    assert len(rows) == h and all(len(r) == w for r in rows)
    return rows


def render(mingw_gcc, out: Path, name: str, defs: list[str]) -> str:
    exe = devpaths.build("stm32", f"{name}.exe")
    exe.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(mingw_gcc), "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
           "-DDISPLAY_RENDER_ONLY", *defs, f"-I{STM32 / 'src'}", f"-I{STM32.parent / 'lib' / 'engine'}",
           f"-I{STM32.parent / 'lib' / 'nav'}", f"-I{STM32.parent / 'gnss'}", "-o", str(exe),
           str(STM32 / "host" / "display_preview.c"), str(STM32 / "src" / "display.c"), str(STM32 / "src" / "epd_font.c")]
    r = subprocess.run(cmd, capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run([str(exe), str(out)], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0 and "PASS" in r.stdout, r.stdout + r.stderr
    return r.stdout


def ink(rows: list[str], y0: int, y1: int, x0: int = 0, x1: int | None = None) -> int:
    return sum(r[x0:x1].count("1") for r in rows[y0:y1])


def test_display_preview(mingw_gcc, tmp_path):
    render(mingw_gcc, tmp_path, "display_preview", [])
    for name in SCREENS:
        rows = read_pbm(tmp_path / f"{name}.pbm")
        header = sum(r[:296].count("1") for r in rows[0:18])
        assert header > 0.8 * 18 * 296, f"{name}: the header bar is black ({header})"
        big = sum(r.count("1") for r in rows[21:77])
        assert big > 1000, f"{name}: the position / NO FIX lines carry ink ({big})"


def test_display_preview_bms(mingw_gcc, tmp_path):
    """The top board's screens (BMS=1): the layout in src/display.c's BMS_BOARD block."""
    out = render(mingw_gcc, tmp_path, "display_preview_bms", ["-DBMS_BOARD"])
    assert "7 screens" in out, out
    w, h = 264, 176
    screens = {name: read_pbm(tmp_path / f"{name}.pbm", w, h) for name in SCREENS + BMS_LOW}
    for name, rows in screens.items():
        header = ink(rows, 0, 18)
        assert header > 0.75 * 18 * w, f"{name}: the header bar is black ({header})"
        icon_white = sum(r[90:114].count("0") for r in rows[3:15])
        assert icon_white >= 50, f"{name}: the battery outline in the header ({icon_white})"
        assert ink(rows, 20, 76) > 1000, f"{name}: the position / NO FIX lines carry ink"
        assert rows[77] == "1" * w, f"{name}: the rule under the position"
    for name in SCREENS:
        rows = screens[name]
        assert rows[153] == "1" * w, f"{name}: the rule above the battery line"
        assert ink(rows, 158, 172) > 150, f"{name}: the battery line carries ink"
        assert ink(rows, 110, 150) < 0.4 * 40 * w, f"{name}: no BATTERY LOW band"
    # the battery's charge fills the icon: 100 % (time_only) more than 35 % (fix2d) more than the absent gauge
    fill = {n: sum(r[92:110].count("0") for r in screens[n][5:13]) for n in ("time_only", "fix2d_south_east", "no_clock")}
    assert fill["time_only"] > fill["fix2d_south_east"] > fill["no_clock"], fill
    for name in BMS_LOW:
        rows = screens[name]
        band = ink(rows, 110, h)
        assert band > 0.75 * (h - 110) * w, f"{name}: the BATTERY LOW band is black ({band})"
        white_text = sum(r.count("0") for r in rows[116:144])
        assert white_text > 800, f"{name}: BATTERY LOW in white in the band ({white_text})"
        assert ink(rows, 94, 108) > 100, f"{name}: the time it was drawn"
    # the same receiver state as fix2d_south_east, only the battery low: the top half matches
    assert screens["bat_low"][20:94] == screens["fix2d_south_east"][20:94]
