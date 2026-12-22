"""Diagrams and the expected-S11 chart for ASSEMBLY.md (and the assembly slides).

Run from tools/:  python assembly_figures.py
Writes ../img/{stack,jig,pigtail,power,s11}.png. The chart reads ../sim/runs/nominal/patch.s2p
(the openEMS run). Labels use Segoe UI from C:/Windows/Fonts.
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle, Polygon, Circle, FancyArrowPatch
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
S2P = os.path.join(HERE, "..", "sim", "runs", "nominal", "patch.s2p")
OUT = os.path.join(HERE, "..", "img")
os.makedirs(OUT, exist_ok=True)

for f in ("segoeui.ttf", "segoeuib.ttf"):
    font_manager.fontManager.addfont("C:/Windows/Fonts/" + f)
plt.rcParams["font.family"] = "Segoe UI"
plt.rcParams["font.size"] = 13

# deck palette
INK = "#16202A"
BODY = "#45505A"
MUTED = "#7A848C"
PAPER = "#F5F3EE"
CARD = "#FBFAF7"
GOLD = "#E0A526"      # accent marks
ENIG = "#D9A633"      # copper with ENIG finish
COPPER = "#C46F2D"    # bare copper rod
SOLDER = "#A9ADB3"
STEEL = "#8A9099"
ROGERS = "#EDE5CF"
ROGERS_EDGE = "#B9AD8E"
FR4 = "#C9CFA0"
FR4_EDGE = "#97A06C"
MASK = "#3E7A48"
PART = "#2E3238"
BLOCK = "#C5CAD1"


def canvas(w=12.4, h=5.0, xlim=(-5, 150), ylim=(0, 62)):
    fig = plt.figure(figsize=(w, h), dpi=200)
    fig.patch.set_facecolor(CARD)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_facecolor(CARD)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def rect(ax, x0, y0, x1, y1, fc, ec="none", lw=0.0, z=2):
    ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z))


def poly(ax, pts, fc, ec="none", lw=0.0, z=3):
    ax.add_patch(Polygon(pts, closed=True, facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z))


def label(ax, text, pt, txt, ha="left", va="center", bold=False, color=INK):
    """Text at txt with a hairline leader to pt and a small dot there."""
    ax.annotate(text, xy=pt, xytext=txt, ha=ha, va=va, color=color, zorder=20,
                fontweight="bold" if bold else "normal",
                arrowprops=dict(arrowstyle="-", color=BODY, lw=1.0, shrinkA=4, shrinkB=0))
    ax.add_patch(Circle(pt, 0.55, facecolor=INK, edgecolor=CARD, linewidth=1.2, zorder=21))


def note(ax, text, xy, ha="left", va="center", color=MUTED, size=12, style="italic"):
    ax.text(*xy, text, ha=ha, va=va, color=color, fontsize=size, style=style, zorder=20)


def segs(x0, x1, gaps):
    """Pieces of [x0, x1] with the (a, b) gaps cut out."""
    out, cur = [], x0
    for a, b in sorted(gaps):
        if a > cur:
            out.append((cur, a))
        cur = max(cur, b)
    if cur < x1:
        out.append((cur, x1))
    return out


# ------------------------------------------------------------------ 1. the stack, in section
def stack():
    fig, ax = canvas()
    X0, X1 = 4, 96
    ROD = 40.0
    CUT = (80.0, 91.0)
    J2X = 85.5
    # patch board: substrate 34..40, patch on top 40..40.8, ground below 33.2..34
    for a, b in segs(X0, X1, [CUT]):
        rect(ax, a, 34, b, 40, ROGERS, ROGERS_EDGE, 0.8)
    rect(ax, 24, 40, 70, 40.8, ENIG, z=3)
    for a, b in segs(X0, X1, [CUT, (ROD - 2.15, ROD + 2.15)]):
        rect(ax, a, 33.2, b, 34, ENIG, z=3)
    # LNA board: ground on its upper (B) face 32.4..33.2, FR4 26.4..32.4, F copper 25.6..26.4
    for a, b in segs(X0, X1, [(ROD - 2.55, ROD + 2.55)]):
        rect(ax, a, 32.4, b, 33.2, ENIG, z=3)
    rect(ax, X0, 26.4, X1, 32.4, FR4, FR4_EDGE, 0.8)
    for y in (28.4, 30.4):     # inner ground layers
        for a, b in segs(X0, X1, [(ROD - 2.15, ROD + 2.15), (J2X - 3.6, J2X + 3.6)]):
            rect(ax, a, y - 0.15, b, y + 0.15, "#B08A3A", z=3)
    rect(ax, ROD - 1.15, 25.6, ROD + 1.15, 26.4, ENIG, z=3)           # J1 pad
    for x0, w in ((47, 2.4), (51.5, 2.4), (56, 2.4), (61, 4.2)):       # parts, facing down
        rect(ax, x0, 25.6, x0 + w, 26.4, ENIG, z=3)
        rect(ax, x0 + 0.2, 24.0 if w > 3 else 24.6, x0 + w - 0.2, 25.6, PART, z=4)
    # plated hole walls and the rod
    for x in (ROD - 0.78, ROD + 0.63):
        rect(ax, x, 25.6, x + 0.15, 40.8, ENIG, z=4)
    rect(ax, ROD - 0.65, 22.6, ROD + 0.65, 40.8, COPPER, z=5)
    poly(ax, [(ROD - 1.5, 40.8), (ROD - 0.65, 41.5), (ROD + 0.65, 41.5), (ROD + 1.5, 40.8)], SOLDER, z=6)
    poly(ax, [(ROD - 1.15, 25.6), (ROD - 0.65, 23.4), (ROD + 0.65, 23.4), (ROD + 1.15, 25.6)], SOLDER, z=6)
    # J2: flange and body below the LNA board, five pins up into the cut-out
    rect(ax, J2X - 3.2, 23.6, J2X + 3.2, 25.6, "#C9B98A", "#8C7C4E", 0.8, z=4)
    rect(ax, J2X - 2.2, 8.0, J2X + 2.2, 23.6, "#D8C894", "#8C7C4E", 0.8, z=4)
    for i in range(9):
        y = 9.0 + i * 1.5
        ax.plot([J2X - 2.2, J2X + 2.2], [y, y + 0.6], color="#8C7C4E", lw=0.6, zorder=5)
    for x in (J2X - 2.54, J2X, J2X + 2.54):
        rect(ax, x - 0.45, 25.6, x + 0.45, 38.4, "#B9A774", "#7F7045", 0.5, z=5)
        poly(ax, [(x - 1.2, 33.2), (x - 0.45, 34.4), (x + 0.45, 34.4), (x + 1.2, 33.2)], SOLDER, z=6)
    # screw: head on the patch side, nut under the LNA board
    rect(ax, 7.5, 18.5, 10.5, 44.0, STEEL, "#5F656D", 0.6, z=7)
    poly(ax, [(5.8, 40.8), (5.8, 42.6), (7.0, 44.0), (11.0, 44.0), (12.2, 42.6), (12.2, 40.8)], STEEL, "#5F656D", 0.8, z=8)
    rect(ax, 5.2, 22.4, 12.8, 25.6, "#9AA0A8", "#5F656D", 0.8, z=8)
    label(ax, "M3 × 8 screw, head on the patch side", (9, 44), (-3, 52))
    label(ax, "Patch (ENIG), facing the sky ↑", (64, 40.8), (54, 51), bold=True)
    label(ax, "Rod end flush with the patch, soldered", (ROD, 41.4), (30, 59.5))
    label(ax, "Patch board: RO4350B, 1.6 mm", (72, 37), (100, 52))
    label(ax, "J2's five pins: 1.4 mm or less,\ninside the 11 mm cut-out", (J2X + 2.54, 38.0), (100, 43))
    label(ax, "Ground faces together; the mask keeps\nthe copper 10–40 µm apart", (93.5, 33.2), (100, 35.5))
    label(ax, "LNA board: FR4, 4 layers, 1.6 mm", (72, 29.4), (100, 29))
    label(ax, "Rod soldered to the J1 / J3 pad", (ROD, 24.0), (20, 12))
    label(ax, "Parts face down", (57.2, 24.8), (52, 4))
    label(ax, "Nut (or a leg)", (12.8, 24.0), (16, 4))
    label(ax, "J2 (SMA) points down", (J2X + 2.2, 14), (100, 14))
    note(ax, "Section, not to scale: the screw, a rod and J2 sit at different places on the board.", (149, 1.5), ha="right")
    fig.savefig(os.path.join(OUT, "stack.png"), facecolor=CARD)
    plt.close(fig)


# ------------------------------------------------------------------ 2. the rods dropped in, patch side down
def jig():
    fig, ax = canvas()
    # bench and block
    ax.plot([-2, 100], [8, 8], color=BODY, lw=1.4, zorder=2)
    for x in np.arange(-1, 100, 3):
        ax.plot([x, x - 2], [8, 6], color=MUTED, lw=0.8, zorder=1)
    rect(ax, 25, 8, 75, 18, BLOCK, "#8D949C", 0.8)
    ax.text(50, 13, "Flat block, about 50 mm", ha="center", va="center", color=INK, zorder=20)
    CUT = (76.5, 87.5)
    # patch board, patch side down: patch 18..18.8, substrate 18.8..24.8, ground 24.8..25.6
    rect(ax, 26.1, 18, 73.9, 18.8, ENIG, z=3)
    for a, b in segs(10, 90, [CUT]):
        rect(ax, a, 18.8, b, 24.8, ROGERS, ROGERS_EDGE, 0.8)
        rect(ax, a, 24.8, b, 25.6, ENIG, z=3)
    # LNA board on top: ground 25.6..26.4, FR4 26.4..32.4, F copper 32.4..33.2, parts above
    rect(ax, 10, 25.6, 90, 26.4, ENIG, z=3)
    rect(ax, 10, 26.4, 90, 32.4, FR4, FR4_EDGE, 0.8)
    for x0, w in ((47, 2.4), (52, 2.4), (57, 2.4), (62, 4.2)):
        rect(ax, x0, 32.4, x0 + w, 33.2, ENIG, z=3)
        rect(ax, x0 + 0.2, 33.2, x0 + w - 0.2, 34.6 if w > 3 else 34.0, PART, z=4)
    # J2 up, its pins down into the cut-out
    J2X = 82.0
    rect(ax, J2X - 3.2, 33.2, J2X + 3.2, 35.2, "#C9B98A", "#8C7C4E", 0.8, z=4)
    rect(ax, J2X - 2.2, 35.2, J2X + 2.2, 50, "#D8C894", "#8C7C4E", 0.8, z=4)
    for x in (J2X - 2.54, J2X, J2X + 2.54):
        rect(ax, x - 0.45, 21.0, x + 0.45, 33.2, "#B9A774", "#7F7045", 0.5, z=5)
    # screw at the left corner: head below, hanging past the block; nut on top
    rect(ax, 14.5, 15.8, 17.5, 37.5, STEEL, "#5F656D", 0.6, z=7)
    poly(ax, [(12.8, 18.0), (12.8, 16.2), (14.0, 15.0), (18.0, 15.0), (19.2, 16.2), (19.2, 18.0)], STEEL, "#5F656D", 0.8, z=8)
    rect(ax, 12.2, 33.2, 19.8, 36.4, "#9AA0A8", "#5F656D", 0.8, z=8)
    # rod X in place, resting on the block; rod Y on its way down
    RX, RY = 42.65, 50.0
    for x in (RX, RY):
        for w in (x - 0.78, x + 0.63):
            rect(ax, w, 18.8, w + 0.15, 33.2, ENIG, z=4)
    rect(ax, RX - 0.65, 18.0, RX + 0.65, 36.2, COPPER, z=5)
    rect(ax, RY - 0.65, 41.0, RY + 0.65, 59.2, COPPER, z=5)
    ax.add_patch(FancyArrowPatch((RY + 3.2, 58), (RY + 3.2, 40), arrowstyle="-|>", mutation_scale=16, color=INK, lw=1.4, zorder=9))

    label(ax, "Drop each rod in from above", (RY + 3.2, 50), (58, 56))
    label(ax, "Solder here first: the J1 / J3 pad", (RX, 36.0), (-3, 47))
    label(ax, "The rod rests on the block, so its end\nis flush with the patch", (RX, 18.4), (100, 22))
    label(ax, "Patch side down on the block", (66, 18.4), (100, 13))
    label(ax, "Screw heads hang past the block's edge", (16, 15.2), (-3, 2), ha="left")
    label(ax, "LNA board on top, parts up", (72, 29.4), (100, 38))
    label(ax, "J2 points up", (J2X + 2.2, 46), (100, 50))
    note(ax, "Side view, not to scale; the other two screws are hidden behind.", (149, 59.5), ha="right")
    fig.savefig(os.path.join(OUT, "jig.png"), facecolor=CARD)
    plt.close(fig)


# ------------------------------------------------------------------ 3. a pigtail on the bare patch
def pigtail():
    fig, ax = canvas(h=4.03, ylim=(0, 50))
    H = 50.0
    # patch board alone, sky side up: ground 25.2..26, substrate 26..32, patch 32..32.8
    rect(ax, 10, 26, 90, 32, ROGERS, ROGERS_EDGE, 0.8)
    rect(ax, 26, 32, 74, 32.8, ENIG, z=3)
    for a, b in segs(10, 90, [(H - 2.15, H + 2.15)]):
        rect(ax, a, 25.2, b, 26, ENIG, z=3)
    # solder mask under the ground, open over the bare ring (3.0..6.5 mm) and the antipad
    for a, b in segs(10, 90, [(H - 6.5, H + 6.5)]):
        rect(ax, a, 24.6, b, 25.2, MASK, z=3)
    rect(ax, H - 3.0, 24.6, H + 3.0, 25.2, MASK, z=3)
    rect(ax, H - 2.15, 24.6, H + 2.15, 25.2, CARD, z=3)
    for w in (H - 0.78, H + 0.63):
        rect(ax, w, 25.2, w + 0.15, 32.8, ENIG, z=4)
    # coax from below: jacket, braid strands fanned to the ring, dielectric, centre wire
    rect(ax, H - 1.25, 0, H + 1.25, 16, "#3A3F46", z=4)
    for side in (-1, 1):
        for k in range(5):
            x_end = H + side * (3.4 + 0.6 * k)
            ax.plot([H + side * 1.0, x_end], [16, 24.6], color="#9CA3AB", lw=1.1, zorder=5)
        poly(ax, [(H + side * 3.2, 24.6), (H + side * 3.4, 23.8), (H + side * 6.1, 23.8), (H + side * 6.3, 24.6)], SOLDER, z=6)
    rect(ax, H - 0.76, 16, H + 0.76, 24.6, "#F2F2EE", "#B8BCC2", 0.6, z=6)
    rect(ax, H - 0.25, 24.6, H + 0.25, 33.6, "#C9CCD1", z=7)
    poly(ax, [(H - 1.4, 32.8), (H - 0.4, 33.8), (H + 0.4, 33.8), (H + 1.4, 32.8)], SOLDER, z=8)
    ax.add_patch(FancyArrowPatch((H, 6), (H, -0.5), arrowstyle="-|>", mutation_scale=14, color=INK, lw=1.2, zorder=9))

    label(ax, "Centre wire through the feed hole,\nsoldered to the patch", (H, 33.6), (58, 46))
    label(ax, "Patch, sky side up", (32, 32.8), (14, 44))
    label(ax, "Bare ring round the hole (3.0–6.5 mm)", (H + 4.6, 25.0), (100, 31))
    label(ax, "Braid strands soldered to the ring, short", (H + 5.4, 24.0), (100, 22))
    label(ax, "Dielectric (2 mm) up against the board", (H + 0.76, 20), (100, 14))
    label(ax, "To the VNA (SMA plug)", (H + 1.25, 4), (100, 4))
    label(ax, "Solder mask", (24, 24.9), (10, 14))
    note(ax, "Section through one feed hole, not to scale.", (-3, 48.5), ha="left")
    fig.savefig(os.path.join(OUT, "pigtail.png"), facecolor=CARD)
    plt.close(fig)


# ------------------------------------------------------------------ 4. the current check
def power():
    fig, ax = canvas(w=12.4, h=4.4, xlim=(-5, 150), ylim=(0, 55))
    lw = 2.0

    def wire(xs, ys):
        ax.plot(xs, ys, color=INK, lw=lw, zorder=3, solid_capstyle="round")

    # 2 x AA
    for i, y in enumerate((30, 22)):
        ax.plot([4, 16], [y + 2.5, y + 2.5], color=INK, lw=2.6, zorder=4)
        ax.plot([7, 13], [y - 0.5, y - 0.5], color=INK, lw=5, zorder=4)
    ax.text(18, 33, "+", fontsize=16, fontweight="bold", color=INK, va="center")
    ax.text(20, 24, "2 × AA, 3 V", ha="left", va="center", color=INK)
    wire([10, 10, 30], [32.5, 44, 44])
    wire([10, 10, 112], [21.5, 10, 10])
    # 100 ohm
    rect(ax, 30, 41.5, 42, 46.5, CARD, INK, lw, z=4)
    ax.text(36, 50, "100 Ω", ha="center", va="center", color=INK)
    wire([42, 52], [44, 44])
    # ammeter
    ax.add_patch(Circle((57, 44), 5, facecolor=CARD, edgecolor=INK, lw=lw, zorder=4))
    ax.text(57, 44, "mA", ha="center", va="center", fontweight="bold", color=INK, zorder=5)
    ax.text(57, 52, "about 7.3 mA", ha="center", va="center", color=INK)
    # pigtail to J2
    wire([62, 82], [44, 44])
    ax.plot([82, 92], [44, 44], color="#3A3F46", lw=6, zorder=3, solid_capstyle="butt")
    ax.text(87, 48.5, "pigtail", ha="center", va="center", color=MUTED, style="italic", fontsize=12)
    # LNA board block
    rect(ax, 92, 6, 146, 50, "#DDE3C8", FR4_EDGE, 1.2, z=2)
    ax.text(119, 46.5, "LNA board, on its own", ha="center", va="center", color=INK, fontweight="bold")
    ax.add_patch(Circle((99, 44), 2.2, facecolor=ENIG, edgecolor=INK, lw=1.2, zorder=4))
    ax.text(99, 39.5, "J2 centre: +", ha="left", va="center", color=INK, fontsize=12)
    ax.add_patch(Circle((112, 10), 1.6, facecolor=ENIG, edgecolor=INK, lw=1.2, zorder=4))
    ax.text(114.5, 13.5, "J2 shell: −", ha="left", va="center", color=INK, fontsize=12)
    # voltmeter U3 pin 5 to shell
    ax.add_patch(Circle((133, 30), 1.6, facecolor=ENIG, edgecolor=INK, lw=1.2, zorder=4))
    ax.text(131, 34.5, "U3 pin 5", ha="center", va="center", color=INK, fontsize=12)
    wire([133, 133], [28.4, 24])
    ax.add_patch(Circle((133, 19), 5, facecolor=CARD, edgecolor=INK, lw=lw, zorder=4))
    ax.text(133, 19, "V", ha="center", va="center", fontweight="bold", color=INK, zorder=5)
    wire([133, 133, 113.6], [14, 10, 10])
    ax.text(126.5, 19, "1.80 V", ha="right", va="center", color=INK)
    note(ax, "A bench supply at 3.0 V with a 20 mA limit replaces the cells and the resistor.", (149, 1.5), ha="right")
    fig.savefig(os.path.join(OUT, "power.png"), facecolor=CARD)
    plt.close(fig)


# ------------------------------------------------------------------ 5. expected |S11| of a bare probe
def s11():
    rows = [l.split() for l in open(S2P) if l.strip() and l[0] not in "!#"]
    a = np.array(rows, float)
    f = a[:, 0] / 1e6
    S11 = a[:, 1] + 1j * a[:, 2]
    S21 = a[:, 3] + 1j * a[:, 4]
    S12 = a[:, 5] + 1j * a[:, 6]
    S22 = a[:, 7] + 1j * a[:, 8]
    G = S11 + S12 * S21 / (1 - S22)              # other probe open
    Z = 50 * (1 + G) / (1 - G) + 1j * 2 * np.pi * f * 1e6 * 0.5e-9
    G2 = (Z - 50) / (Z + 50)
    d1, d2 = 20 * np.log10(np.abs(G)), 20 * np.log10(np.abs(G2))

    BLUE, ORANGE = "#2a78d6", "#eb6834"
    GRID = "#E4E1D9"
    fig = plt.figure(figsize=(9.6, 5.0), dpi=200)
    fig.patch.set_facecolor(CARD)
    ax = fig.add_axes([0.10, 0.14, 0.87, 0.72])
    ax.set_facecolor(CARD)
    ax.axvspan(1597.55, 1605.89, color="#ECE8DE", zorder=0, lw=0)
    ax.text(1601.72, 1.2, "GLONASS L1 band", ha="center", va="top", color=BODY, fontsize=13)
    ax.axhline(-10, color=MUTED, lw=1.2, zorder=1)
    ax.text(1571, -9.8, "−10 dB", color=BODY, fontsize=13, va="bottom")
    ax.vlines(1602, -26, -1.6, color=INK, lw=1.2, zorder=1)
    ax.text(1601.4, -24.2, "Dip below 1602 MHz:\ntrim (+6.5 MHz per 0.1 mm off every edge)", ha="right", va="bottom", color=INK, fontsize=13)
    ax.plot(f, d1, color=BLUE, lw=2.4, zorder=3, solid_capstyle="round")
    ax.plot(f, d2, color=ORANGE, lw=2.4, zorder=3, solid_capstyle="round")
    i1, i2 = np.argmin(d1), np.argmin(d2)
    for i, d, c in ((i1, d1, BLUE), (i2, d2, ORANGE)):
        ax.plot(f[i], d[i], "o", ms=9, mfc=c, mec=CARD, mew=2, zorder=4)
    ax.annotate(f"{f[i1]:.1f} MHz, {d1[i1]:.1f} dB".replace("-", "−"), (f[i1], d1[i1]), (1609, -22.6), color=INK, fontsize=13,
                arrowprops=dict(arrowstyle="-", color=BODY, lw=1.0, shrinkA=2, shrinkB=6))
    ax.annotate(f"{f[i2]:.1f} MHz, {d2[i2]:.1f} dB".replace("-", "−"), (f[i2], d2[i2]), (1611, -18.6), color=INK, fontsize=13,
                arrowprops=dict(arrowstyle="-", color=BODY, lw=1.0, shrinkA=2, shrinkB=6))
    ax.set_xlim(1570, 1640)
    ax.set_ylim(-26, 1.5)
    ax.set_xticks(range(1570, 1641, 10))
    ax.set_yticks(range(-25, 1, 5))
    ax.set_yticklabels([("−" if v < 0 else "") + str(abs(v)) for v in range(-25, 1, 5)])
    ax.grid(True, color=GRID, lw=1.0, zorder=0)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.tick_params(colors=BODY, labelsize=13, length=0)
    ax.set_xlabel("Frequency (MHz)", color=BODY, fontsize=13)
    ax.set_ylabel("|S11| at one probe (dB)", color=BODY, fontsize=13)
    # legend: short line keys, text in ink
    from matplotlib.lines import Line2D
    for x0, c, t in ((0.10, BLUE, "openEMS model of the bare patch"),
                     (0.47, ORANGE, "the same, plus a 0.5 nH pigtail joint")):
        fig.add_artist(Line2D([x0, x0 + 0.03], [0.93, 0.93], color=c, lw=3, solid_capstyle="round"))
        fig.text(x0 + 0.04, 0.93, t, color=INK, fontsize=13, va="center")
    fig.savefig(os.path.join(OUT, "s11.png"), facecolor=CARD)
    plt.close(fig)
    return f[i1], d1[i1], f[i2], d2[i2]


stack()
jig()
pigtail()
power()
print("s11 dips:", s11())
