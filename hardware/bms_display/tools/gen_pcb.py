#!/usr/bin/env python3
"""Build (place, not route) the battery + e-paper top board with KiCad 10's pcbnew.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_pcb.py

68 x 62 mm, 4 layers (JLC04161H-7628 stack-up kept from the seed board): F.Cu (display side: GND pour and the
hand-routed power runs), In1.Cu signals with a GND fill, In2.Cu solid GND (next to B.Cu, where every part sits),
B.Cu (all parts). Coordinates are the carrier's own (glonass_carrier.kicad_pcb), so the outline and the four M2.5
holes line up with carrier H1-H4 and J2 lands pin for pin on carrier J6.

The board file is loaded, emptied and rebuilt in place, which keeps its stack-up and project settings (KiCad's
Python API cannot write a stack-up). Nets come from KiCad's own netlist export of glonass_bms.kicad_sch.
route.py routes it afterwards (Freerouting, headless) and adds the pours.

Mechanics this placement respects (see ../SPEC.md):
  * Stack: M2.5 x 12 mm standoffs (the J6 header body is 2.54 mm and the socket 8.5 mm: 11.04 mm mated, so the
    pins sit 0.96 mm short of fully home). Underside of this board 12.04 mm above the carrier.
  * RF module under the board: x 50-90, y 55.5-95.5, its back 9.1 mm up -> only parts <= 1.0 mm high there
    (0402 / 0603, QFN, DFN, TSOT, SC-70, SOT-563). Checked by the MODULE_ZONE table below. Its M2 screw heads
    (carrier HM1-HM4) reach 10.7 mm: no parts within 2.2 mm of them.
  * The module's edge SMA (module J101 -> carrier (70, 58)): flange x 65.2-74.8, y 53.6-60.3, top 11.08 mm above
    the carrier, barrel on to y 42.8. No parts (exposed copper) in x 64-76, y 50-61 (SMA_ZONE).
  * Standoffs: H1 sits 2.0 mm from the module edge, so H1 takes a round spacer of 3.8 mm or less; H2-H4 take
    5 mm hex. No parts within 2.0 mm (H1) / 3.0 mm (H2-H4) of the hole centres.
  * Panel (GDEY027T91, 70.42 x 45.8 mm) glued on the top side, x 48.79-119.21, y 58.5-104.3: no through-hole
    pin may come up inside it. Its FPC is dog-legged: the neck leaves the glass at y 75.6-90.0, the wide middle
    spans y 66.0-90.0 and only the 12.5 mm tip (y 66.0-78.5) enters J4. Wrapped round the right edge, the wide
    part lies on the bottom from the edge back to about x 110, the tip runs on into J4: footprint keep-outs for
    both (FPC_TIP, FPC_WIDE). SW1 sits below the FPC (y 92-101).
  * Top-side through-hole pins: USB-C legs and JST pins along the top edge (y < 58), socket J2 along the bottom
    edge (y > 105), all outside the panel.
  * Screw heads, washers and standoffs sit on bare laminate: no copper (tracks, vias, pours) within 3.3 mm of the
    hole centres on F.Cu and B.Cu (a scratched mask cannot short a rail to a screw).

Also on the board: ESD protection at the USB-C receptacle (D5 on VBUS, U7 on CC1 /
CC2), C25 at L1's input, the FB1 / C26 filter at J2 pin 2, U3 / U4 turned so their supply capacitors sit at their
supply pins, C2 at U3's input, test points (TP1-TP13 on the bottom over the module, labelled; TP14 / TP15 on the top
strip for probing a stacked board), silk designators on the main parts, the battery polarity and LiPo warning
outside the panel, switch positions, copyright / date / S/N / QA marks, 0.15 mm silk strokes, In1 track keep-outs
under L1 / L2 and a 3D body for J1.
"""
import os, sys, json, math, subprocess, tempfile
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sexpr import parse, find, find1

KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
PCB = os.path.join(KDIR, "glonass_bms.kicad_pcb")
SCH = os.path.join(KDIR, "glonass_bms.kicad_sch")
SYSFP = os.environ.get("KICAD10_FOOTPRINT_DIR", r"C:\Program Files\KiCad\10.0\share\kicad\footprints")
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
MM = pcbnew.FromMM

X0, Y0, X1, Y1, RC = 50.0, 50.0, 118.0, 112.0, 2.0        # carrier outline, corner radius 2
HOLES = [(53.5, 53.5), (114.5, 53.5), (53.5, 108.5), (114.5, 108.5)]
PANEL = (84.0 - 70.42 / 2, 58.5, 84.0 + 70.42 / 2, 58.5 + 45.8)
FPC_Y = (PANEL[1] + 7.54, PANEL[1] + 7.54 + 12.5)          # 66.04 .. 78.54
J4_AT = (101.35, (FPC_Y[0] + FPC_Y[1]) / 2)                 # pad-row centre; cable entry 5.0 mm further right
MODULE_ZONE = (50.0, 55.5, 90.0, 95.5)
LOW_PARTS = ("R_0402", "C_0402", "R_0603", "C_0603", "QFN", "DFN", "TSOT", "SOT-323", "SOT-563", "SOT-363",
             "SOT-553", "LED_LiteOn", "Fiducial", "TestPoint")
SMA_ZONE = (64.0, 50.0, 76.0, 61.0)                          # module J101 flange + barrel, plus margin
SCREW_HEADS = [(53.5, 59.0), (86.5, 59.0), (53.5, 92.0), (86.5, 92.0)]   # carrier HM1-HM4 = module M2 screws
SCREW_R = 2.2
STANDOFF_R = {0: 2.0, 1: 3.0, 2: 3.0, 3: 3.0}               # H1: round spacer <= 3.8 mm; H2-H4: 5 mm hex
FPC_TIP = (J4_AT[0] + 5.6, FPC_Y[0] - 0.6, X1, FPC_Y[1] + 0.6)   # the tip running into J4
FPC_WIDE = (109.5, FPC_Y[0] - 0.6, X1, 91.0)                 # neck + wide middle of the dog-legged FPC

# ref: (x, y, rotation before the flip). Every part sits on the bottom side.
PLACE = {
    # top edge: USB-C, battery; the charge LED left of the SMA (between J3 and H2 there is no room)
    "J1": (96.5, 53.2, 180),
    "J3": (104.6, 56.5, 180),
    "D1": (59.0, 51.2, 0), "R11": (59.0, 53.5, 90),
    # charger, right of the SMA. U1 (turned 180) seen from the bottom: IN at the lower right with C1 below it (VBUS
    # arrives on B.Cu from J1), OUT on the right with C3 (VSYS vias to F.Cu), BAT on the left with C4 (VBAT vias to
    # F.Cu), TMR / ISET below (R26 / R8), EN / PGOOD on top. The EN inverter Q1 and the pull-ups sit below, over
    # the module (all low parts).
    "U1": (81.0, 54.2, 180), "C3": (84.0, 54.2, 90), "C4": (77.8, 54.2, 90), "C1": (82.0, 57.95, 270),
    "R26": (80.5, 57.6, 90), "R8": (79.3, 57.6, 90), "R7": (83.6, 60.2, 90),
    "Q1": (77.6, 62.6, 0), "R5": (80.0, 62.4, 90), "R6": (81.2, 62.4, 90), "R10": (82.4, 62.4, 90),
    # temperature sense: on the board, away from U1, the boost and L1 (over the module: 0402 only)
    "R9": (60.5, 64.0, 0),
    # battery switches under the battery connector: Q4 (the + lead, reverse-polarity protection)
    # right under J3 pin 1, drain up to the pin, source under the F.Cu VBAT run; Q2 (the minus lead, turned 270: S1 /
    # D / S2 on top) under J3 pin 2; Q5 beside it. The DW01A group (U2, C5 / R12 at its supply pins, R13) is right
    # below H2, the detector Q6 with R30 / R31 above U2, R29 under Q5 (on the RP_G run from Q5 to Q4)
    "Q4": (102.6, 60.75, 180), "Q2": (106.45, 60.8, 270), "Q5": (110.1, 60.8, 270), "R29": (109.2, 63.5, 0),
    "U2": (114.1, 61.0, 180), "C5": (116.95, 61.5, 270), "R12": (116.95, 59.2, 270), "R13": (116.95, 63.6, 270),
    "Q6": (113.9, 57.85, 0), "R30": (111.75, 57.8, 90), "R31": (116.5, 57.4, 0), "R32": (111.0, 56.0, 0),
    # USB-C CC network, under the receptacle
    "R1": (91.4, 59.7, 0), "R2": (91.4, 61.3, 0), "R3": (94.0, 59.7, 0), "R4": (94.0, 61.3, 0),
    "R27": (86.9, 56.0, 180),                                  # CC_SUM pull-up: its VSYS end beside C3's VSYS vias
    # USB-C protection: U7 (CC1 / CC2 ESD) right under the receptacle's CC pins, between the Rd / averaging
    # resistors and D5 (VBUS TVS), which sits below the A9 / B4 VBUS pads at the end of a VBUS stub
    "U7": (96.9, 60.5, 90), "D5": (99.3, 61.0, 270),
    # e-paper: FPC connector, panel capacitors beside its pads, booster left of them (D2 next to Q3 / C14)
    "J4": (J4_AT[0], J4_AT[1], 90),
    "C21": (97.6, 64.2, 0), "C20": (97.6, 65.8, 0), "C19": (97.6, 67.4, 0), "C13": (97.6, 69.0, 0),
    "C18": (97.6, 70.6, 0), "C17": (97.6, 72.2, 0), "C16": (97.6, 73.8, 0), "C15": (97.6, 75.6, 0),
    "D3": (91.7, 66.0, 90), "D4": (94.4, 66.0, 90), "D2": (91.7, 71.2, 90), "C14": (94.4, 71.2, 90),
    "Q3": (92.0, 75.6, 0), "R24": (94.9, 75.4, 90), "R23": (94.9, 77.9, 0),          # R23 across, clear of L2
    "L2": (93.0, 81.7, 0), "C12": (97.6, 79.0, 90),
    # 5 V boost (right side, away from the module, left of the FPC). U5 seen from the top: pins 6 VOUT / 5 SW / 4 GND
    # on the left column, 1 FB / 2 EN / 3 VIN on the right. L1's SW pad sits straight left of pin 5, C10 / C11 just
    # above pins 6 and 4 (the hot loop SW -> VOUT -> Cout -> GND), C9 beside pin 3. Checked in main().
    "L1": (98.6, 88.6, 180), "U5": (104.4, 88.6, 0), "C9": (107.2, 90.2, 270),
    "C10": (102.8, 85.4, 0), "C11": (102.8, 83.4, 180), "R21": (105.9, 86.4, 180), "C24": (105.9, 85.35, 180),
    "R22": (107.6, 87.1, 90),
    "C25": (95.0, 88.6, 90),                                   # at L1's input pad: the inductor's ripple current
    # C11 is turned so its +5 V pad faces U6. Ideal diode after the boost output capacitors, its output capacitor, then the +5V_SW run to J2 pin 2
    "U6": (99.3, 83.0, 0), "C23": (96.6, 83.3, 270),
    # 5 V filter at the carrier connector: +5V_OUT (F.Cu run) -> FB1 -> +5V_SW -> C26 -> J2 pin 2
    "FB1": (62.6, 104.15, 0), "C26": (59.87, 103.2, 90),
    # power switch on the right edge, below the FPC
    "SW1": (116.15, 96.5, 90),
    # low-battery cut-off and current flag. U3 turned 180 (the bottom-side flip mirrors its pin columns): VDD (pin 5)
    # and CC_SUM (pin 4) on the right with C7 / C2 beside them, UV_SENSE / BOOST_EN (pins 3 / 1) on the left
    # towards R17-R20
    "U3": (105.6, 95.8, 180), "C7": (108.35, 95.8, 270), "C2": (108.35, 93.6, 90),
    "R17": (101.0, 94.9, 90), "R18": (99.4, 94.9, 90), "R19": (101.0, 97.4, 90), "R20": (102.6, 97.4, 90),
    "C8": (99.4, 97.4, 90),
    # fuel gauge and pull-ups next to the carrier connector's MCU pins. U4 turned 180: VDD (pins 2 / 3) on the left
    # beside C6, I2C (pins 7 / 8) and ALRT (pin 5) on the right towards R14-R16 / R28
    "U4": (101.0, 101.6, 180), "C6": (98.4, 101.6, 270), "R14": (104.2, 101.0, 90), "R15": (105.8, 101.0, 90),
    "R16": (107.4, 101.0, 90), "R25": (95.8, 102.6, 90), "C22": (92.6, 102.4, 90), "R28": (102.4, 99.3, 180),
    # carrier connector: pad n on carrier J6 pin n (pin 1 at 59.87, 109.5)
    "J2": (59.87, 109.5, 270),
    # test points: bottom, over the module (flat pads), two labelled columns; TP14 / TP15 on the top strip
    "TP1": (74.0, 66.0, 0), "TP2": (74.0, 69.81, 0), "TP3": (74.0, 73.62, 0), "TP10": (74.0, 77.43, 0),
    "TP11": (74.0, 81.24, 0), "TP8": (74.0, 85.05, 0), "TP12": (74.0, 88.86, 0),
    "TP9": (87.5, 66.0, 0), "TP4": (87.5, 69.81, 0), "TP5": (87.5, 73.62, 0), "TP6": (87.5, 77.43, 0),
    "TP7": (87.5, 81.24, 0), "TP13": (87.5, 85.05, 0),
    "TP14": (89.0, 54.2, 0), "TP15": (89.0, 51.5, 0),          # VSYS on its F.Cu run, GND
}
TOP_REFS = ("TP14", "TP15")                                    # the only parts on the top side (bare pads)
# silk labels of the test points: the net, beside the pad (bottom labels read from below)
TP_LABEL = {"TP1": "VBUS", "TP2": "VSYS", "TP3": "VBAT", "TP4": "BOOST_OUT", "TP5": "+5V_OUT", "TP6": "BOOST_EN",
            "TP7": "UV_SENSE", "TP8": "TS", "TP9": "CC_SUM", "TP10": "EN1", "TP11": "EN2", "TP12": "GND",
            "TP13": "GND", "TP14": "VSYS", "TP15": "GND"}
FIDUCIALS = [(57.0, 102.0), (110.6, 103.2), (58.0, 69.0)]
# designators on the bottom silk (1.0 mm): connectors, switch, LEDs, ICs, transistors, inductors, protection;
# the passives' designators are on the assembly drawing (B.Fab, 0.8 mm)
SILK_REFS = ("J1", "J2", "J3", "J4", "SW1", "D1", "U1", "U2", "U3", "U4", "U5", "U6", "U7", "Q1", "Q2", "Q3",
             "Q5", "Q6", "L1", "L2", "D5", "FB1")           # Q4: no free silk spot between J3, D5, J4 and Q2 (B.Fab only)
REF_AT = {"J4": (102.4, 81.5, 90), "D1": (62.0, 51.4, 0), "D5": (100.3, 64.05, 0), "Q2": (107.25, 63.65, 0)}


def V(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def mm(v):
    return (round(pcbnew.ToMM(v.x), 4), round(pcbnew.ToMM(v.y), 4))


# ---------------------------------------------------------------- netlist from the schematic
def read_netlist():
    tmp = tempfile.mkdtemp()
    out = os.path.join(tmp, "bms.net")
    subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out, SCH], check=True,
                   capture_output=True)
    root = parse(open(out, encoding="utf-8").read())[0]
    comps = {}
    for c in find(find1(root, "components"), "comp"):
        ref = str(find1(c, "ref")[1])
        fields = {str(find1(f, "name")[1]): (str(f[2]) if len(f) > 2 else "") for f in find(find1(c, "fields"), "field")}
        comps[ref] = dict(value=str(find1(c, "value")[1]), footprint=str(find1(c, "footprint")[1]), fields=fields,
                          uuid=str(find1(c, "tstamps")[1]))
    pins = {}
    for n in find(find1(root, "nets"), "net"):
        name = str(find1(n, "name")[1])
        for x in find(n, "node"):
            pins[(str(find1(x, "ref")[1]), str(find1(x, "pin")[1]))] = name
    return comps, pins


# ---------------------------------------------------------------- board helpers
def load_fp(fpid):
    lib, name = fpid.split(":")
    path = os.path.join(KDIR, "glonass_bms.pretty") if lib == "glonass_bms" else os.path.join(SYSFP, lib + ".pretty")
    fp = pcbnew.FootprintLoad(path, name)
    assert fp is not None, fpid
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def items(getter):
    try:
        return list(getter())
    except TypeError:
        return []


_KEEP = []


def strip(board):
    doomed = [board.GetArea(i) for i in range(board.GetAreaCount())]
    for getter in (board.GetDrawings, board.GetTracks, board.GetFootprints):
        doomed += items(getter)
    for it in doomed:
        board.Remove(it)
    _KEEP.extend(doomed)


def seg(board, layer, a, b, w=0.1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(*a)); s.SetEnd(V(*b)); s.SetLayer(layer); s.SetWidth(MM(w))
    board.Add(s)


def arc(board, layer, start, mid, end, w=0.1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_ARC)
    s.SetArcGeometry(V(*start), V(*mid), V(*end)); s.SetLayer(layer); s.SetWidth(MM(w))
    board.Add(s)


def outline(board):
    r, k = RC, RC * (1 - math.sqrt(0.5))
    E = pcbnew.Edge_Cuts
    seg(board, E, (X0 + r, Y0), (X1 - r, Y0)); seg(board, E, (X1, Y0 + r), (X1, Y1 - r))
    seg(board, E, (X1 - r, Y1), (X0 + r, Y1)); seg(board, E, (X0, Y1 - r), (X0, Y0 + r))
    arc(board, E, (X1 - r, Y0), (X1 - k, Y0 + k), (X1, Y0 + r))
    arc(board, E, (X1, Y1 - r), (X1 - k, Y1 - k), (X1 - r, Y1))
    arc(board, E, (X0 + r, Y1), (X0 + k, Y1 - k), (X0, Y1 - r))
    arc(board, E, (X0, Y0 + r), (X0 + k, Y0 + k), (X0 + r, Y0))


def rect(board, layer, x0, y0, x1, y1, w=0.12, filled=False):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V(x0, y0)); s.SetEnd(V(x1, y1))
    s.SetLayer(layer); s.SetWidth(MM(w)); s.SetFilled(filled)
    board.Add(s)


def text(board, s, x, y, size=1.2, layer=pcbnew.F_SilkS, mirror=False, thick=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(layer)
    t.SetTextSize(V(size, size)); t.SetTextThickness(MM(thick or max(0.15, size * 0.15)))
    if mirror:
        t.SetMirrored(True)
    board.Add(t)


def keepout(board, layer, x0, y0, x1, y1, name, tracks=False, vias=False, footprints=True, pours=False):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    z.SetLayer(layer)
    z.SetZoneName(name)
    z.SetDoNotAllowFootprints(footprints)
    z.SetDoNotAllowTracks(tracks)
    z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowZoneFills(pours)
    o = z.Outline(); o.NewOutline()
    for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
        o.Append(MM(x), MM(y))
    board.Add(z)


def keepout_circle(board, layers, cx, cy, r, name, n=32):
    """No tracks, vias or pours inside a circle (parts and pads allowed) on the given copper layers. The polygon goes
    round the circle (its flats at r): one drawn on it would let the pours come to r cos(pi / n), 3.284 mm for 3.3 mm."""
    r = r / math.cos(math.pi / n)
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    for layer in layers:
        ls.AddLayer(layer)
    z.SetLayerSet(ls)
    z.SetZoneName(name)
    z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True); z.SetDoNotAllowZoneFills(True)
    z.SetDoNotAllowFootprints(False); z.SetDoNotAllowPads(False)
    o = z.Outline(); o.NewOutline()
    for i in range(n):
        a = 2 * math.pi * i / n
        o.Append(MM(cx + r * math.cos(a)), MM(cy + r * math.sin(a)))
    board.Add(z)


def text_at(board, s, x, y, layer=pcbnew.F_SilkS, anchor="left", mirror=False, size=1.0):
    """Silk text placed by its measured outline: anchor 'left' / 'right' puts that edge of the text at x."""
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s); t.SetLayer(layer); t.SetTextSize(V(size, size)); t.SetTextThickness(MM(0.15))
    t.SetMirrored(mirror)
    t.SetPosition(V(x, y))
    board.Add(t)
    bb = t.GetBoundingBox()
    x0, x1 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetRight())
    t.Move(V((x - x0) if anchor == "left" else (x - x1), 0))
    bb = t.GetBoundingBox()
    return pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetRight())


def place_silk_refs(board, fps):
    """Bottom-silk designators of SILK_REFS (not in REF_AT): the first spot around the part whose text box keeps
    0.15 mm from every bottom pad and 0.1 mm from all other bottom silk, inside the outline. SILK_DEBUG=1 prints what
    blocks the candidates of a designator that finds no spot (then give it a REF_AT entry)."""
    def box(item, grow=0.0):
        bb = item.GetBoundingBox()
        return (pcbnew.ToMM(bb.GetX()) - grow, pcbnew.ToMM(bb.GetY()) - grow,
                pcbnew.ToMM(bb.GetRight()) + grow, pcbnew.ToMM(bb.GetBottom()) + grow)
    hit = lambda a, c: a[0] < c[2] and a[2] > c[0] and a[1] < c[3] and a[3] > c[1]
    pads = [box(p, 0.15) for fp in board.GetFootprints() for p in fp.Pads() if p.IsOnLayer(pcbnew.B_Cu)]
    silk = []
    for fp in board.GetFootprints():
        movable = fp.GetReference() in SILK_REFS and fp.GetReference() not in REF_AT   # placed below, one by one
        for g in list(fp.GraphicalItems()) + ([] if movable else [fp.Reference()]):
            if g.GetLayer() == pcbnew.B_SilkS and (g.GetClass() == "PCB_SHAPE" or g.IsVisible()):
                silk.append((fp.GetReference(), g, box(g, 0.1)))
    for d in board.GetDrawings():
        if d.GetLayer() == pcbnew.B_SilkS:
            silk.append(("", d, box(d, 0.1)))
    missed = []
    for ref in SILK_REFS:
        if ref in REF_AT:
            continue
        fp = fps[ref]
        r = fp.Reference()
        cb = fp.GetCourtyard(pcbnew.B_CrtYd).BBox()
        x0, y0, x1, y1 = (pcbnew.ToMM(cb.GetX()), pcbnew.ToMM(cb.GetY()), pcbnew.ToMM(cb.GetRight()),
                          pcbnew.ToMM(cb.GetBottom()))
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        r.SetTextAngleDegrees(0); r.SetPosition(V(cx, cy))
        w = box(r)[2] - box(r)[0]
        h = 1.3                                 # 1.0 mm glyphs + 0.15 mm strokes (KiCad's box adds line spacing)
        cands = []
        for gap in (0.05, 0.35, 0.7, 1.1):
            for d in (0, -0.6, 0.6, -1.2, 1.2, -1.8, 1.8):
                cands += [(cx + d, y0 - h / 2 - gap, 0), (cx + d, y1 + h / 2 + gap, 0),
                          (x0 - w / 2 - gap - 0.1, cy + d, 0), (x1 + w / 2 + gap + 0.1, cy + d, 0),
                          (x0 - h / 2 - gap, cy + d, 90), (x1 + h / 2 + gap, cy + d, 90)]
        others = [s for s in silk if not (s[0] == ref and s[1].GetClass() == "PCB_FIELD")]
        for x, y, a in cands:
            tb = (x - w / 2, y - h / 2, x + w / 2, y + h / 2) if a == 0 else (x - h / 2, y - w / 2, x + h / 2, y + w / 2)
            if not (X0 + 0.1 < tb[0] and tb[2] < X1 - 0.1 and Y0 + 0.1 < tb[1] and tb[3] < Y1 - 0.1):
                continue
            if any(hit(tb, q) for q in pads) or any(hit(tb, s[2]) for s in others):
                continue
            r.SetTextAngleDegrees(a); r.SetPosition(V(x, y))
            silk.append((ref, r, box(r, 0.1)))
            break
        else:
            missed.append(ref)
            if os.environ.get("SILK_DEBUG"):
                for x, y, a in cands[:24]:
                    tb = (x - w / 2, y - h / 2, x + w / 2, y + h / 2) if a == 0 else (x - h / 2, y - w / 2, x + h / 2, y + w / 2)
                    why = [s[0] + ":" + s[1].GetClass() for s in others if hit(tb, s[2])][:3]
                    why += ["pad%d" % i for i, q in enumerate(pads) if hit(tb, q)][:2]
                    print("  %s cand (%.2f, %.2f, %d): %s" % (ref, x, y, a, why))
    if missed:
        print("designators left at the part's centre (no free spot): %s" % missed)


def rules(board):
    bds = board.GetDesignSettings()
    bds.m_MinClearance = MM(0.15)
    bds.m_TrackMinWidth = MM(0.1)            # Freerouting necks pin exits to 0.1 mm; JLCPCB 4-layer minimum is 0.09
    bds.m_ViasMinSize = MM(0.45)
    bds.m_MinThroughDrill = MM(0.2)
    bds.m_HoleToHoleMin = MM(0.25)
    bds.m_HoleClearance = MM(0.2)
    bds.m_CopperEdgeClearance = MM(0.3)
    bds.m_SolderMaskExpansion = 0
    bds.m_SolderMaskMinWidth = 0
    bds.m_MinSilkTextHeight = MM(1.0)           # JLCPCB: 1.0 mm characters, 0.15 mm strokes
    bds.m_MinSilkTextThickness = MM(0.15)
    ns = bds.m_NetSettings
    dflt = ns.GetDefaultNetclass()
    dflt.SetClearance(MM(0.15)); dflt.SetTrackWidth(MM(0.2)); dflt.SetViaDiameter(MM(0.5)); dflt.SetViaDrill(MM(0.25))
    pwr = ns.GetNetClassByName("PWR")
    assert pwr.GetName() == "PWR", "netclass PWR missing from the .kicad_pro"
    # 0.4 mm still enters the 0.5 mm-pitch pins of U1 (QFN) and U5 (SOT-563) with 0.15 mm to the neighbours
    pwr.SetClearance(MM(0.15)); pwr.SetTrackWidth(MM(0.4)); pwr.SetViaDiameter(MM(0.6)); pwr.SetViaDrill(MM(0.3))
    # the two long supply runs (VSYS charger -> boost, +5V_SW boost -> J2 pin 2): 0.6 mm, necked at the pins
    wide = ns.GetNetClassByName("PWR_WIDE")
    assert wide.GetName() == "PWR_WIDE", "netclass PWR_WIDE missing from the .kicad_pro"
    wide.SetClearance(MM(0.15)); wide.SetTrackWidth(MM(0.6)); wide.SetViaDiameter(MM(0.6)); wide.SetViaDrill(MM(0.3))
    m = ns.GetNetclasses()                   # the antenna seed board's RF class is not used here
    if m.has_key("RF_50R_GCPW"):
        m.erase("RF_50R_GCPW"); ns.SetNetclasses(m)
    ns.ClearNetclassPatternAssignments()
    # the supply runs themselves are hand-routed by route.py (1.0-1.5 mm on F.Cu, with via groups); what
    # Freerouting adds on these nets are low-current branches (pull-ups, sense lines, U3, SW1), 0.4 mm
    for pat in ("VBUS", "VBAT", "VSYS", "+5V_SW", "/+5V_OUT", "/BAT_P", "/BAT_N", "/BOOST_SW", "/BOOST_OUT", "GND"):
        ns.SetNetclassPatternAssignment(pat, "PWR")


def main():
    comps, pins = read_netlist()
    assert set(comps) == set(PLACE), sorted(set(comps) ^ set(PLACE))
    b = pcbnew.LoadBoard(PCB)
    strip(b)
    rules(b)
    n = {}
    for name in set(pins.values()):
        ni = b.FindNet(name)
        if ni is None:
            ni = pcbnew.NETINFO_ITEM(b, name); b.Add(ni)
        n[name] = ni
    outline(b)
    fps = {}
    for ref, c in comps.items():
        x, y, rot = PLACE[ref]
        fp = load_fp(c["footprint"])
        fp.SetReference(ref); fp.SetValue(c["value"])
        b.Add(fp)
        fp.SetPosition(V(x, y))
        fp.SetOrientationDegrees(rot)
        if ref not in TOP_REFS:
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
        fp.SetSheetname("Root"); fp.SetSheetfile("glonass_bms.kicad_sch")
        for k in ("Datasheet", "Description", "MFR", "MPN", "LCSC"):
            if k in c["fields"]:
                fp.SetField(k, c["fields"][k])
                f = fp.GetField(k); f.SetVisible(False); f.SetLayer(pcbnew.B_Fab)
        fp.Value().SetVisible(False)
        r = fp.Reference(); r.SetTextSize(V(1.0, 1.0)); r.SetTextThickness(MM(0.15))   # JLCPCB minimum 1.0 / 0.15
        fab = [g for g in fp.GraphicalItems() if g.GetClass() == "PCB_TEXT" and g.GetText() == "${REFERENCE}"
               and g.GetLayer() in (pcbnew.F_Fab, pcbnew.B_Fab)]
        if not fab:                             # the project's own footprints carry no assembly-layer designator
            g = pcbnew.PCB_TEXT(fp); g.SetText("${REFERENCE}")
            g.SetLayer(pcbnew.F_Fab if ref in TOP_REFS else pcbnew.B_Fab); g.SetMirrored(ref not in TOP_REFS)
            g.SetPosition(fp.GetPosition()); fp.Add(g); fab = [g]
        for g in fab:                           # one designator per part on the assembly drawing: 0.8 mm
            g.SetTextSize(V(0.8, 0.8)); g.SetTextThickness(MM(0.12)); g.SetPosition(fp.GetPosition())
            g.SetTextAngleDegrees(0)
        for g in fp.GraphicalItems():           # JLCPCB: silk strokes 0.15 mm or more (KiCad's library uses 0.12)
            if g.GetClass() == "PCB_SHAPE" and g.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS) and \
                    g.GetWidth() < MM(0.15):
                g.SetWidth(MM(0.15))
        if ref not in SILK_REFS:
            r.SetVisible(False)                 # on the assembly drawing only (its B.Fab copy)
        else:
            for g in fab:                       # the silk designator stands in for it there
                g.SetVisible(False)
            if ref in REF_AT:
                rx, ry, ra = REF_AT[ref]
                r.SetPosition(V(rx, ry)); r.SetTextAngleDegrees(ra)
        if ref.startswith("TP"):                # bare pads: not in the BOM or the placement file (as in the schematic)
            fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        for p in fp.Pads():
            net = pins.get((ref, p.GetNumber()))
            if net:
                p.SetNet(n[net])
        fps[ref] = fp
    for i, (x, y) in enumerate(HOLES):
        h = load_fp("MountingHole:MountingHole_2.7mm_M2.5")
        h.SetReference("H%d" % (i + 1)); h.SetValue("M2.5"); h.Reference().SetVisible(False)
        h.SetAttributes(h.GetAttributes() | pcbnew.FP_BOARD_ONLY)
        b.Add(h); h.SetPosition(V(x, y))
    for i, (x, y) in enumerate(FIDUCIALS):
        f = load_fp("Fiducial:Fiducial_1mm_Mask2mm")
        f.SetReference("FID%d" % (i + 1)); f.SetValue("Fiducial"); f.Reference().SetVisible(False)
        f.SetAttributes(f.GetAttributes() | pcbnew.FP_BOARD_ONLY)
        b.Add(f); f.SetPosition(V(x, y)); f.Flip(f.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)

    # ---- geometry the mechanics rely on
    def pad(ref, num):
        ps = [p for p in fps[ref].Pads() if p.GetNumber() == num]
        assert ps, (ref, num)
        return mm(ps[0].GetPosition())
    carrier_j6 = lambda k: (59.87 + ((k - 1) // 2) * 2.54, 109.5 if k % 2 else 106.96)
    for k in range(1, 41):
        q, e = pad("J2", str(k)), carrier_j6(k)
        assert abs(q[0] - e[0]) < 1e-3 and abs(q[1] - e[1]) < 1e-3, ("J2 pad", k, q, e)
    p1, p24 = pad("J4", "1"), pad("J4", "24")
    assert abs(p1[1] - (FPC_Y[1] - 0.5)) < 1e-3 and abs(p24[1] - (FPC_Y[0] + 0.5)) < 1e-3, ("J4 pads", p1, p24)
    tabs = [mm(p.GetPosition()) for p in fps["J4"].Pads() if p.GetNumber() == ""]
    assert all(t[0] > p1[0] for t in tabs), "J4: cable entry must face the right edge"
    sw, l1sw, vo, c10p = pad("U5", "5"), pad("L1", "2"), pad("U5", "6"), pad("C10", "1")
    assert l1sw[0] < sw[0] and abs(l1sw[1] - sw[1]) < 0.01, ("L1 SW pad must face U5 pin 5", l1sw, sw)
    assert c10p[1] < vo[1] and abs(c10p[0] - vo[0]) < 0.5, ("C10 +5V pad must sit above U5 pin 6", c10p, vo)
    # the bottom-side flip mirrors pin columns: check that each decoupling capacitor faces the pins it serves
    def near(ref_pin, cap, maxd):
        (px, py), (cx, cy) = pad(*ref_pin), pad(cap, "1")
        d = math.hypot(px - cx, py - cy)
        assert d < maxd, ("%s pad 1 is %.2f mm from %s.%s" % (cap, d, ref_pin[0], ref_pin[1]))
    near(("U1", "10"), "C3", 2.6)            # VSYS / OUT
    near(("U1", "2"), "C4", 2.6)             # VBAT / BAT
    near(("U1", "13"), "C1", 2.0)            # VBUS / IN
    near(("U6", "1"), "C11", 3.6)            # BOOST_OUT / ideal diode VIN
    near(("U6", "6"), "C23", 2.6)            # +5V_SW / ideal diode VOUT
    near(("U5", "3"), "C9", 2.6)             # VSYS / boost VIN
    near(("U3", "5"), "C7", 2.2)             # VSYS / U3 VDD
    near(("U3", "4"), "C2", 2.2)             # CC_SUM filter at the comparator input
    near(("U4", "3"), "C6", 2.2)             # VBAT / U4 VDD
    near(("L1", "1"), "C25", 2.6)            # VSYS / L1 input
    near(("J2", "2"), "C26", 3.0)            # +5V_SW at the carrier connector
    (fx, fy), (dx, dy) = pad("FB1", "2"), pad("C26", "1")
    assert math.hypot(fx - dx, fy - dy) < 2.5, ("FB1 pad 2 must sit beside C26 pad 1", (fx, fy), (dx, dy))
    (kx, ky), (ax, ay) = pad("D5", "1"), pad("J1", "A9")
    assert abs(kx - ax) < 0.5 and ky > ay, ("D5's cathode must sit below J1's VBUS pads", (kx, ky), (ax, ay))
    a1 = pad("J1", "A1")
    assert a1[1] > PLACE["J1"][1], "J1: receptacle opening must face the top edge"
    assert pad("J3", "2")[0] > pad("J3", "1")[0]
    for ref, fp in fps.items():
        if ref in TOP_REFS:                  # bare top pads: outside the panel, clear of the screw heads (r 3.2)
            q = mm(fp.GetPosition())
            assert not fp.IsFlipped() and q[1] < PANEL[1] - 1.0, (ref, q)
            assert all(math.hypot(q[0] - hx, q[1] - hy) > 4.0 for hx, hy in HOLES), ref
            continue
        if not fp.IsFlipped():
            raise AssertionError(ref + " not on the bottom side")
        bb = fp.GetCourtyard(pcbnew.B_CrtYd).BBox()
        x0, y0 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY())
        x1, y1 = pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom())
        inside = x0 < MODULE_ZONE[2] and x1 > MODULE_ZONE[0] and y0 < MODULE_ZONE[3] and y1 > MODULE_ZONE[1]
        fpname = fp.GetFPID().GetLibItemName().wx_str() if hasattr(fp.GetFPID().GetLibItemName(), "wx_str") else str(fp.GetFPID().GetLibItemName())
        if inside and not any(k in fpname for k in LOW_PARTS):
            raise AssertionError("%s (%s) is too tall for the area over the RF module" % (ref, fpname))
        hit = lambda z: x0 < z[2] and x1 > z[0] and y0 < z[3] and y1 > z[1]
        for name, z in (("the module's SMA", SMA_ZONE), ("the FPC tip", FPC_TIP), ("the wide FPC", FPC_WIDE)):
            if hit(z):
                raise AssertionError("%s courtyard (%.2f, %.2f)-(%.2f, %.2f) is over %s" % (ref, x0, y0, x1, y1, name))
        def box_dist(cx, cy):
            return math.hypot(max(x0 - cx, 0, cx - x1), max(y0 - cy, 0, cy - y1))
        for cx, cy in SCREW_HEADS:
            if box_dist(cx, cy) < SCREW_R:
                raise AssertionError("%s is over the module screw head at (%.1f, %.1f)" % (ref, cx, cy))
        for i, (cx, cy) in enumerate(HOLES):
            if box_dist(cx, cy) < STANDOFF_R[i]:
                raise AssertionError("%s is within %.1f mm of the H%d standoff" % (ref, STANDOFF_R[i], i + 1))
        # through-hole pins may not come up under the panel
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
                q = mm(p.GetPosition())
                if PANEL[0] < q[0] < PANEL[2] and PANEL[1] - 0.9 < q[1] < PANEL[3] + 0.9:
                    raise AssertionError("%s pad %s at %s is under the panel" % (ref, p.GetNumber(), q))

    # ---- keep-outs, documentation layers
    keepout(b, pcbnew.B_Cu, *FPC_TIP, "FPC tip (no parts)")
    keepout(b, pcbnew.B_Cu, *FPC_WIDE, "FPC neck and wide part (no parts)")
    keepout(b, pcbnew.B_Cu, *SMA_ZONE, "RF module SMA below (no parts)")
    # screw heads / washers (top) and standoffs (bottom) sit on bare laminate: no copper within r 3.3 on the outside
    for i, (x, y) in enumerate(HOLES):
        keepout_circle(b, (pcbnew.F_Cu, pcbnew.B_Cu), x, y, 3.3, "H%d screw / standoff (no copper)" % (i + 1))
    # no In1 tracks under the two inductors (CC_SUM and other sense lines kept out of their field)
    for ref in ("L1", "L2"):
        cb = fps[ref].GetCourtyard(pcbnew.B_CrtYd).BBox()
        z = pcbnew.ZONE(b)
        z.SetIsRuleArea(True); z.SetLayer(pcbnew.In1_Cu); z.SetZoneName(ref + " field (no In1 tracks)")
        z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(False); z.SetDoNotAllowZoneFills(False)
        z.SetDoNotAllowFootprints(False); z.SetDoNotAllowPads(False)
        o = z.Outline(); o.NewOutline()
        for xx, yy in ((cb.GetX(), cb.GetY()), (cb.GetRight(), cb.GetY()), (cb.GetRight(), cb.GetBottom()),
                       (cb.GetX(), cb.GetBottom())):
            o.Append(xx, yy)
        b.Add(z)
    # no tracks or vias within 0.45 mm of the outline: Freerouting does not take KiCad's 0.3 mm copper-to-edge rule
    for i, (x0, y0, x1, y1) in enumerate(((X0, Y0, X1, Y0 + 0.45), (X0, Y1 - 0.45, X1, Y1),
                                          (X0, Y0, X0 + 0.45, Y1), (X1 - 0.45, Y0, X1, Y1))):
        z = pcbnew.ZONE(b)
        z.SetIsRuleArea(True)
        ls = pcbnew.LSET()
        for layer in (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu):
            ls.AddLayer(layer)
        z.SetLayerSet(ls)
        z.SetZoneName("edge band %d" % i)
        z.SetDoNotAllowTracks(True); z.SetDoNotAllowVias(True)
        z.SetDoNotAllowFootprints(False); z.SetDoNotAllowPads(False); z.SetDoNotAllowZoneFills(False)
        o = z.Outline(); o.NewOutline()
        for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
            o.Append(MM(x), MM(y))
        b.Add(z)
    fps["U1"].SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)   # thermal-pad vias: solid, not spokes
    for p in fps["J1"].Pads():                                       # USB-C shell legs: solid, not starved spokes
        if p.GetNumber() == "SH":
            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    for p in fps["Q2"].Pads():                                       # the cell switch's ground: solid pour
        if p.GetNumber() == "3":
            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    rect(b, pcbnew.B_Fab, *MODULE_ZONE, w=0.1)
    text(b, "RF MODULE BELOW: PARTS <= 1.0 MM", 70.0, 93.6, 0.8, pcbnew.B_Fab, mirror=True)
    rect(b, pcbnew.B_Fab, *SMA_ZONE, w=0.1)
    text(b, "SMA", 70.0, 56.0, 1.0, pcbnew.B_Fab, mirror=True)
    for cx, cy in SCREW_HEADS:
        s = pcbnew.PCB_SHAPE(b); s.SetShape(pcbnew.SHAPE_T_CIRCLE); s.SetCenter(V(cx, cy))
        s.SetEnd(V(cx + SCREW_R, cy)); s.SetLayer(pcbnew.B_Fab); s.SetWidth(MM(0.1)); b.Add(s)
    tb = b.GetTitleBlock()
    tb.SetTitle("GLONASS carrier - battery + e-paper top board"); tb.SetRevision("A"); tb.SetDate("2026-11-23")
    tb.SetCompany("jthystrup")
    # top side: panel placement marks (corners, inside the board) and labels outside the panel
    px0, py0, px1, py1 = PANEL
    bx0, bx1 = max(px0, X0 + 0.6), min(px1, X1 - 0.6)
    for (cx, sx) in ((bx0, 1), (bx1, -1)):
        for (cy, sy) in ((py0, 1), (py1, -1)):
            seg(b, pcbnew.F_SilkS, (cx, cy), (cx + sx * 4, cy), 0.15)
            seg(b, pcbnew.F_SilkS, (cx, cy), (cx, cy + sy * 4), 0.15)
    # top strip (y 50.5-58.3, outside the panel): name / rev, copyright, the cell warning, date + S/N + QA boxes
    text(b, "CHG", 59.0, 51.3, 1.0)
    text_at(b, "GLONASS TOP BOARD REV A", 61.2, 51.3)
    text_at(b, "(C) 2026 GLONASS L1 PROJECT", 57.4, 53.1)
    text_at(b, "1S LI-PO ONLY, CHECK POLARITY", 57.4, 54.9)
    xe = text_at(b, "2026-11-23", 57.4, 56.7)[1]
    xe = text_at(b, "S/N", xe + 1.2, 56.7)[1]
    rect(b, pcbnew.F_SilkS, xe + 0.4, 55.95, xe + 7.4, 57.45, w=0.15)
    xe = text_at(b, "QA", xe + 8.6, 56.7)[1]
    rect(b, pcbnew.F_SilkS, xe + 0.4, 55.95, xe + 3.9, 57.45, w=0.15)
    assert xe + 3.9 < 87.9, "top strip marks run into TP14 / TP15"
    text(b, "E-PAPER GDEY027T91 HERE (FPC RIGHT)", 84.0, 81.4, 1.2, pcbnew.F_SilkS)
    text(b, "USB-C", 96.5, 57.2, 1.0)
    # battery polarity beside J3's pins on the top strip, outside the panel (the bottom keeps J3's pin-1 mark; the
    # housing outline leaves no room there)
    jx1, jy1 = pad("J3", "1"); jx2, jy2 = pad("J3", "2")
    text(b, "+", jx1 - 1.85, jy1, 1.0)
    text(b, "-", jx2 + 1.85, jy2, 1.0)
    text(b, "CARRIER J6", 84.0, 105.4, 1.0)
    text(b, "12 MM STANDOFFS; H1: ROUND <= 3.8 MM", 75.0, 100.5, 1.0, pcbnew.B_SilkS, mirror=True)
    text(b, "POWER", 114.8, 103.0, 1.0, pcbnew.B_SilkS, mirror=True)
    # SW1 (MSK12C02, maker's drawing): knob towards pin 3 joins pins 2-3 = on; pin 3 is the end towards J2
    s1, s3 = pad("SW1", "1"), pad("SW1", "3")
    assert s3[1] > s1[1], "SW1: pin 3 (on) expected at the J2 end"
    text(b, "ON", 110.9, s3[1] + 0.9, 1.0, pcbnew.B_SilkS, mirror=True)
    text(b, "OFF", 110.9, s1[1] - 0.7, 1.0, pcbnew.B_SilkS, mirror=True)
    # test point labels: bottom ones read from below (left of the pad in top view), top ones left of the pad
    for ref, net in TP_LABEL.items():
        q = pad(ref, "1")
        top = ref in TOP_REFS
        text_at(b, net, q[0] - (1.1 if top else 0.9), q[1], pcbnew.F_SilkS if top else pcbnew.B_SilkS,
                anchor="right", mirror=not top)
    place_silk_refs(b, fps)
    ok = pcbnew.SaveBoard(PCB, b)
    assert ok, "SaveBoard failed"
    print("placed:", len(fps), "parts; saved", PCB)


if __name__ == "__main__":
    main()
