"""3D renders of both antenna boards, marked up for ASSEMBLY.md (and the assembly slides).

Run from tools/:  python assembly_renders.py
Renders with KiCad 10's kicad-cli into a temporary folder, then writes
../img/{patch_sky,patch_trim,patch_ground,lna_parts,lna_bare,lna_chain}.png.
Board coordinates are KiCad mm (board 60..140 both ways). A bottom render is mirrored left-right.
"""
import os
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
KICAD = os.path.join(HERE, "..", "kicad")
OUT = os.path.join(HERE, "..", "img")
CLI = r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
os.makedirs(OUT, exist_ok=True)
R = tempfile.mkdtemp(prefix="antenna_renders_")
for name, board, side, size in (("lna_F", "glonass_lna", "top", 2000), ("lna_B", "glonass_lna", "bottom", 2000),
                                ("patch_F", "patch_board", "top", 2000), ("patch_B", "patch_board", "bottom", 2000),
                                ("lna_F_hi", "glonass_lna", "top", 4800)):
    subprocess.run([CLI, "pcb", "render", "-o", os.path.join(R, name + ".png"), "--side", side, "-w", str(size),
                    "-h", str(size), "--quality", "high", "--background", "transparent",
                    os.path.join(KICAD, board + ".kicad_pcb")], check=True, capture_output=True)

CARD = (251, 250, 247)
INK = (22, 32, 42)
GOLD = (224, 165, 38)
WHITE = (251, 250, 247)
BLUE = (42, 120, 214)
ORANGE = (235, 104, 52)
F_BOLD = "C:/Windows/Fonts/segoeuib.ttf"
F_REG = "C:/Windows/Fonts/segoeui.ttf"


def font(size, bold=False):
    return ImageFont.truetype(F_BOLD if bold else F_REG, size)


class Board:
    """A render on the card colour, with mm -> px."""

    def __init__(self, name, size, mirrored=False, crop_mm=None, pad=0):
        im = Image.open(os.path.join(R, name + ".png")).convert("RGBA")
        a = im.getchannel("A").point(lambda v: 0 if v < 60 else v)
        im.putalpha(a)
        bb = a.point(lambda v: 255 if v > 250 else 0).getbbox()
        self.s = (bb[2] - bb[0]) / 80.0
        self.x0, self.y0 = bb[0], bb[1]
        self.mirrored = mirrored
        if crop_mm:
            (u0, v0), (u1, v1) = crop_mm
            box = tuple(int(round(p)) for p in (*self.px(u0, v0), *self.px(u1, v1)))
            im = im.crop(box)
            self.x0 -= box[0]
            self.y0 -= box[1]
        k = size / max(im.size)
        if k < 1:
            im = im.resize((round(im.size[0] * k), round(im.size[1] * k)), Image.LANCZOS)
            self.s *= k
            self.x0 *= k
            self.y0 *= k
        bg = Image.new("RGBA", (im.size[0] + 2 * pad, im.size[1] + 2 * pad), CARD + (255,))
        bg.alpha_composite(im, (pad, pad))
        self.x0 += pad
        self.y0 += pad
        self.im = bg
        self.d = ImageDraw.Draw(self.im)

    def px(self, x, y):
        u = (140 - x + 60) if self.mirrored else x
        return self.x0 + (u - 60) * self.s, self.y0 + (y - 60) * self.s

    def callout(self, x, y, text, dx, dy, r=34):
        """A marker offset by (dx, dy) mm from the point, with a leader and a ring round the point."""
        cx, cy = self.px(x, y)
        mx, my = self.px(x + dx, y + dy)
        self.d.line([(cx, cy), (mx, my)], fill=INK, width=5)
        self.d.ellipse([cx - 22, cy - 22, cx + 22, cy + 22], outline=INK, width=6)
        self.marker(mx, my, text, r=r, at_px=True)

    def marker(self, x, y, text, r=34, fill=GOLD, at_px=False):
        cx, cy = (x, y) if at_px else self.px(x, y)
        self.d.ellipse([cx - r - 4, cy - r - 4, cx + r + 4, cy + r + 4], fill=INK)
        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=fill)
        f = font(int(r * 1.15), bold=True)
        self.d.text((cx, cy + 1), text, fill=INK, font=f, anchor="mm")
        return cx, cy

    def ring(self, x, y, r_mm, width=6, color=GOLD):
        cx, cy = self.px(x, y)
        r = r_mm * self.s
        self.d.ellipse([cx - r, cy - r, cx + r, cy + r], outline=INK, width=width + 4)
        self.d.ellipse([cx - r + 2, cy - r + 2, cx + r - 2, cy + r - 2], outline=color, width=width)

    def tag(self, x, y, text, tx, ty, size=36, at_px=False):
        """A label box at (tx, ty) px (its centre), with a leader to the point (x, y) mm."""
        cx, cy = (x, y) if at_px else self.px(x, y)
        f = font(size, bold=True)
        l, t, r_, b = self.d.textbbox((tx, ty), text, font=f, anchor="mm")
        self.d.line([(tx, ty), (cx, cy)], fill=INK, width=4)
        self.d.ellipse([cx - 7, cy - 7, cx + 7, cy + 7], fill=INK, outline=WHITE, width=2)
        self.d.rounded_rectangle([l - 14, t - 9, r_ + 14, b + 9], radius=10, fill=WHITE, outline=INK, width=3)
        self.d.text((tx, ty), text, fill=INK, font=f, anchor="mm")

    def edge(self, x0, y0, x1, y1, color, width=12):
        p0, p1 = self.px(x0, y0), self.px(x1, y1)
        self.d.line([p0, p1], fill=INK, width=width + 6)
        self.d.line([p0, p1], fill=color, width=width)

    def save(self, name):
        self.im.convert("RGB").save(os.path.join(OUT, name + ".png"), optimize=True)
        print(name, self.im.size)


P0, P1 = 100 - 23.925, 100 + 23.925          # patch edges
X_HOLE, Y_HOLE, CUT = (92.65, 100), (100, 107.35), (68, 132)

# patch board, sky side: which hole is which
b = Board("patch_F", 1200)
b.callout(*X_HOLE, "X", -7.0, -6.0)
b.callout(*Y_HOLE, "Y", -6.5, 6.5)
b.callout(100, 100, "1", 6.5, -6.0)
b.marker(68, 132, "2")
b.marker(126, 70.5, "3", r=30)
b.save("patch_sky")

# patch board, sky side: the edges to trim
b = Board("patch_F", 1200)
b.edge(P0 - 0.7, P0, P0 - 0.7, P1, BLUE)
b.edge(P1 + 0.7, P0, P1 + 0.7, P1, BLUE)
b.edge(P0, P0 - 0.7, P1, P0 - 0.7, ORANGE)
b.edge(P0, P1 + 0.7, P1, P1 + 0.7, ORANGE)
y = 88
p0, p1 = b.px(P0 + 0.5, y), b.px(P1 - 0.5, y)
b.d.line([p0, p1], fill=INK, width=4)
for p, s in ((p0, 1), (p1, -1)):
    b.d.polygon([p, (p[0] + s * 26, p[1] - 11), (p[0] + s * 26, p[1] + 11)], fill=INK)
b.d.text(((p0[0] + p1[0]) / 2, p0[1] - 30), "47.85 mm", fill=INK, font=font(44, True), anchor="mm")
b.marker(*X_HOLE, "X", r=26)
b.marker(*Y_HOLE, "Y", r=26)
b.save("patch_trim")

# patch board, ground side (mirrored): bare rings, bands, cut-out
b = Board("patch_B", 1200, mirrored=True)
for h in (X_HOLE, Y_HOLE):
    b.ring(*h, 6.5, width=5, color=GOLD)
b.marker(X_HOLE[0] - 8.5, X_HOLE[1] - 5.5, "1")
b.marker(115, 72, "2")
b.marker(*CUT, "3")
b.marker(66 + 0, 66 + 0, "4", r=28)
b.save("patch_ground")

# LNA board, parts side
b = Board("lna_F", 1200)
x0, y0 = b.px(104.0, 102.8)
x1, y1 = b.px(134.5, 114.6)
for i in range(0, int(x1 - x0), 22):
    b.d.line([(x0 + i, y0), (min(x0 + i + 12, x1), y0)], fill=INK, width=4)
    b.d.line([(x0 + i, y1), (min(x0 + i + 12, x1), y1)], fill=INK, width=4)
for i in range(0, int(y1 - y0), 22):
    b.d.line([(x0, y0 + i), (x0, min(y0 + i + 12, y1))], fill=INK, width=4)
    b.d.line([(x1, y0 + i), (x1, min(y0 + i + 12, y1))], fill=INK, width=4)
b.marker(107.35 + 5.5, 100 - 5.0, "1")
b.marker(100 - 5.5, 107.35 + 5.0, "2")
b.marker(119, 117.5, "3")
b.marker(133.5, 125.0, "4")
b.save("lna_parts")

# LNA board, bare-copper side (mirrored)
b = Board("lna_B", 1200, mirrored=True)
for h in ((107.35, 100), (100, 107.35)):
    b.ring(*h, 6.5, width=5)
b.marker(100 - 8.0, 100 - 6.0, "1")
b.marker(75, 120, "2")
b.marker(132 + 0.0, 132 - 7.0, "3")
b.save("lna_bare")

# close-up of the chain, parts side
b = Board("lna_F_hi", 2400, crop_mm=((97.5, 97.0), (135.5, 115.5)), pad=0)
T1, T2 = 70, 270          # label rows above the chain, px from the top
row = [("J1  X FEED", 107.35, 100.0, None, 40), ("C1", 110.16, 107.24, 0, T1), ("L1", 112.01, 107.24, 0, T2),
       ("U1", 113.96, 107.24, 0, T1), ("FL1", 117.16, 106.84, 0, T2), ("L2", 119.11, 106.59, 0, T1),
       ("U2", 121.06, 106.59, 0, T2), ("C4", 122.91, 106.19, 0, T1), ("L3", 127.91, 107.03, 0, T2)]
for text, x, y, dx, ty in row:
    cx, cy = b.px(x, y)
    if dx is None:
        b.tag(x, y, text, cx - 330, cy - 70)
    else:
        b.tag(x, y, text, cx + dx, ty)
H, W = b.im.size[1], b.im.size[0]
b.tag(100, 107.35, "J3  Y FEED", b.px(100, 107.35)[0] + 40, H - 70)
b.tag(107.35, 107.35, "HY1", b.px(107.35, 107.35)[0] - 150, b.px(107.35, 107.35)[1] - 110)
b.tag(107.24, 110.06, "R3", b.px(107.24, 110.06)[0] + 10, H - 150)
b.tag(129.05, 112.24, "U3", b.px(129.05, 112.24)[0] - 150, H - 80)
b.tag(132.31, 111.64, "C7", W - 70, b.px(132.31, 111.64)[1] - 120)
p5 = b.px(129.05 + 1.1375, 112.24 - 0.95)
p1 = b.px(129.05 - 1.1375, 112.24 - 0.95)
b.marker(p5[0] + 80, p5[1] - 95, "5", r=30, fill=WHITE, at_px=True)
b.d.line([(p5[0] + 80, p5[1] - 95 + 34), p5], fill=INK, width=4)
b.d.ellipse([p5[0] - 9, p5[1] - 9, p5[0] + 9, p5[1] + 9], fill=GOLD, outline=INK, width=3)
b.marker(p1[0] - 90, p1[1] - 95, "1", r=30, fill=WHITE, at_px=True)
b.d.line([(p1[0] - 90, p1[1] - 95 + 34), p1], fill=INK, width=4)
b.save("lna_chain")
