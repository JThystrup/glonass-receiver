"""The e-ink status screens as PNG pictures, drawn by the firmware's own display code on the PC.

Builds firmware/stm32/host/display_preview.c the way tests/test_stm32_display.py does, runs it, and turns each
PBM it writes into a PNG: twice the panel's 296 x 128 pixels, with a thin grey frame so a white screen shows on
a white page.  Needs the host C compiler (glonass/devpaths.py, MINGW_GCC_DIR) and Pillow.

    .venv/Scripts/python firmware/stm32/tools/display_png.py <out dir>     # every sample screen
    .venv/Scripts/python firmware/stm32/tools/display_png.py --docs        # the three in docs/guides/status-display.md
"""
from __future__ import annotations

import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image, ImageOps

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))
from glonass import devpaths  # noqa: E402

STM32 = REPO / "firmware" / "stm32"
SCALE = 2
# sample state of display_preview.c -> the picture docs/guides/status-display.md shows
DOCS = {"fix3d": "status-display-fix3d.png", "tracking_last": "status-display-tracking.png",
        "no_clock": "status-display-no-clock.png"}


def render(work: Path) -> dict[str, Image.Image]:
    """Build and run the preview in ``work``; return one image per sample state."""
    gcc = devpaths.mingw_gcc_bin() / "x86_64-w64-mingw32-gcc.exe"
    exe = work / "display_preview.exe"
    cmd = [str(gcc), "-std=gnu11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-parameter",
           "-DDISPLAY_RENDER_ONLY", f"-I{STM32 / 'src'}", f"-I{STM32.parent / 'lib' / 'engine'}",
           f"-I{STM32.parent / 'lib' / 'nav'}", f"-I{STM32.parent / 'gnss'}", "-o", str(exe),
           str(STM32 / "host" / "display_preview.c"), str(STM32 / "src" / "display.c"), str(STM32 / "src" / "epd_font.c")]
    subprocess.run(cmd, check=True)
    pbm = work / "pbm"
    pbm.mkdir(exist_ok=True)
    subprocess.run([str(exe), str(pbm)], check=True, timeout=60)
    out = {}
    for f in sorted(pbm.glob("*.pbm")):
        tok = f.read_text().split()
        if tok[0] != "P1" or tok[1:3] != ["296", "128"]:
            raise SystemExit(f"display_png: {f.name} is not a 296 x 128 PBM")
        im = Image.new("L", (296, 128), 255)
        im.putdata([0 if c == "1" else 255 for row in tok[3:] for c in row])
        im = im.resize((296 * SCALE, 128 * SCALE), Image.NEAREST)
        out[f.stem] = ImageOps.expand(im, border=2, fill=150)
    return out


def main(argv: list[str]) -> int:
    if len(argv) != 1 or (argv[0].startswith("-") and argv[0] != "--docs"):
        print(__doc__)
        return 2
    with tempfile.TemporaryDirectory(prefix="display_png_") as tmp:
        screens = render(Path(tmp))
    if argv[0] == "--docs":
        for state, name in DOCS.items():
            screens[state].save(REPO / "docs" / "img" / name, optimize=True)
            print(f"docs/img/{name}")
    else:
        out = Path(argv[0])
        out.mkdir(parents=True, exist_ok=True)
        for state, im in screens.items():
            im.save(out / f"{state}.png", optimize=True)
            print(out / f"{state}.png")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
