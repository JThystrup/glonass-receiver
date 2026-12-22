#!/usr/bin/env python3
"""Build the two boards of the GLONASS L1 active antenna with KiCad 10's pcbnew.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_pcb.py            both boards
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_pcb.py lna|patch  one board

  patch_board.kicad_pcb  80 x 80 mm, RO4350B 1.524 mm 2-layer: RHCP patch on F.Cu, solid GND on B.Cu
  glonass_lna.kicad_pcb  80 x 80 mm, FR4 4-layer 1.6 mm (JLC04161H-7628): LNA chain on F.Cu,
                         GND on In1 / In2 / B.Cu, VDD as a trace on In2. Bolts flat to the back of the
                         patch board (B.Cu to B.Cu) with 3x M3 at three corners (the SMA takes the fourth); two
                         1.3 mm probe rods (X and Y feeds) pass through both boards.
  Why 80 mm and not 100 mm: openEMS puts it 0.16 dB down in zenith gain and 0.4 dB up at 10 deg elevation, with a
  back lobe ~4 dB stronger (../sim/runs/sweep_gnd_*, gnd100_a47.88).

Each board file is loaded, emptied and rebuilt in place, which keeps its stackup and project settings
(KiCad's Python API cannot write a stackup). Nets come from KiCad's own netlist export of
glonass_lna.kicad_sch, so the board matches the schematic by construction.

Coordinates: both boards centred at (100, 100). The LNA board is drawn from its own top, i.e. from
BELOW the antenna, so x is mirrored between the boards: the patch's X feed at (100 - d, 100) (patch top view)
lands at (100 + d, 100) here, its Y feed at (100, 100 + d) stays at (100, 100 + d), and the SMA at (132, 132)
here sits under the clearance hole at (68, 132) on the patch board. That hole lies on the patch diagonal that
maps the X feed onto the Y feed, so both patch modes see the same ground plane, and its edge stays 5.9 mm from
the patch corner and 2.5 mm from the board edges.
"""
import os, sys, json, math, subprocess, tempfile
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sexpr import parse, find, find1

KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
SYSFP = os.environ.get("KICAD10_FOOTPRINT_DIR", r"C:\Program Files\KiCad\10.0\share\kicad\footprints")
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
MM = pcbnew.FromMM
CX, CY = 100.0, 100.0
BOARD = 80.0
HOLE = BOARD / 2 - 6.0            # M3 holes at the corners, +-34 mm (pad edge 2.5 mm from the board edge)
SMA_X, SMA_Y = CX + 32.0, CY + 32.0   # LNA-board coordinates; the patch board mirrors x
SMA_CORNER = (1, 1)               # the corner the SMA takes (LNA board): no M3 hole there
RF_COL = SMA_X + 3.5              # RF_OUT runs down this column, right of the LDO block, then jogs into the SMA's

dual = json.load(open(os.path.join(HERE, "..", "sim", "dual_feed_design.json")))
FEED_D = round(dual["d"] * 1e3, 2)
XF = (CX + FEED_D, CY)                # X-feed probe on the LNA board (patch -x)
YF = (CX, CY + FEED_D)                # Y-feed probe (patch -y)
HYB = (CX + FEED_D, CY + FEED_D)      # C1517 hybrid on the diagonal between them, output row facing the probes
HYB_ROT = 225
C1517_PADS = {1: (0.65, -0.495), 2: (0.0, -0.495), 3: (-0.65, -0.495), 4: (-0.65, 0.495), 5: (0.0, 0.495), 6: (0.65, 0.495)}


def rot(x, y, deg):
    """KiCad footprint rotation (counter-clockwise on screen, y down)."""
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (x * c + y * s_, -x * s_ + y * c)


HP = {n: (HYB[0] + rot(*xy, HYB_ROT)[0], HYB[1] + rot(*xy, HYB_ROT)[1]) for n, xy in C1517_PADS.items()}
CHAIN_Y = HP[3][1]                    # the LNA chain runs right from the hybrid's input pad (pin 3)
FX2 = HP[3][0] + 2.0 - 2.55           # chain origin (the old probe position): C1 sits 2 mm right of pin 3
RF_Y = CHAIN_Y - 1.05                 # U2 output / C4 / RF_OUT
TX = FX2 + 15.3 + 5.0                 # bias-tee tap on RF_OUT, 5 mm after C4
# bare-copper bonding bands on B.Cu (B.Mask openings), stopping 5 mm short of the edges. Two areas keep their mask
# because they carry non-ground copper on B.Cu: [84,135] x [84,116] (the probe barrels and every VDD via of the
# chain and the LDO) and [125,140] x [125,140] (the SMA centre pin). Exposed, those would touch the patch board's
# bare ground.
E0, E1 = CX - BOARD / 2 + 5, CX + BOARD / 2 - 5
SMA_BOX = SMA_X - 7.0
LNA_BANDS = [(E0, E0, E1, 84), (E0, 84, 84, E1), (84, 116, SMA_BOX, E1), (SMA_BOX, 116, E1, SMA_BOX)]
PATCH_BANDS = [(2 * CX - x1, y0, 2 * CX - x0, y1) for (x0, y0, x1, y1) in LNA_BANDS]
# bare ground ring round each probe on both B sides (inside: the probe pads and antipads stay under mask), so the
# two ground planes meet right at each feed, the same way for X and Y
PROBE_RING = (3.0, 6.5)


def V(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def mm(v):
    return (round(pcbnew.ToMM(v.x), 4), round(pcbnew.ToMM(v.y), 4))


# ---------------------------------------------------------------- netlist from the schematic
def read_netlist():
    tmp = tempfile.mkdtemp()
    out = os.path.join(tmp, "lna.net")
    subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", out,
                    os.path.join(KDIR, "glonass_lna.kicad_sch")], check=True, capture_output=True)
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
    path = os.path.join(KDIR, "glonass.pretty") if lib == "glonass" else os.path.join(SYSFP, lib + ".pretty")
    fp = pcbnew.FootprintLoad(path, name)
    assert fp is not None, fpid
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


def items(getter):
    """KiCad 10 returns an unwrapped (non-iterable) container when a board has none of an item kind."""
    try:
        return list(getter())
    except TypeError:
        return []


def strip(board):
    # collect everything before removing anything: in KiCad 10 a container accessor called after a
    # Remove() crashes the process (zones by index: board.Zones() is the first to go)
    doomed = [board.GetArea(i) for i in range(board.GetAreaCount())]
    for getter in (board.GetDrawings, board.GetTracks, board.GetFootprints):
        doomed += items(getter)
    for it in doomed:
        board.Remove(it)
    # keep the removed wrappers alive: letting Python collect them ("no destructor found") breaks the
    # SWIG type table and later calls return bare SwigPyObjects
    _KEEP.extend(doomed)


_KEEP = []


def outline(board):
    x0, y0, x1, y1 = CX - BOARD / 2, CY - BOARD / 2, CX + BOARD / 2, CY + BOARD / 2
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V(x0, y0)); s.SetEnd(V(x1, y1))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.1))
    board.Add(s)


def edge_circle(board, x, y, d):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_CIRCLE)
    s.SetCenter(V(x, y)); s.SetEnd(V(x + d / 2, y))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.1))
    board.Add(s)


def rect(board, layer, x0, y0, x1, y1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V(x0, y0)); s.SetEnd(V(x1, y1))
    s.SetLayer(layer); s.SetFilled(True); s.SetWidth(0)
    board.Add(s)


def ring(board, layer, x, y, r0, r1):
    """Annulus r0..r1 on a layer (on a mask layer: a ring-shaped opening)."""
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_CIRCLE)
    s.SetCenter(V(x, y)); s.SetEnd(V(x + (r0 + r1) / 2, y))
    s.SetLayer(layer); s.SetFilled(False); s.SetWidth(MM(r1 - r0))
    board.Add(s)


def zone(board, layer, net, clearance, margin=0.5, name=""):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    z.SetZoneName(name or ("GND_" + board.GetLayerName(layer)))
    z.SetLocalClearance(MM(clearance))
    z.SetMinThickness(MM(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)
    z.SetThermalReliefGap(MM(0.3))
    z.SetThermalReliefSpokeWidth(MM(0.4))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    o = z.Outline(); o.NewOutline()
    x0, y0, x1, y1 = CX - BOARD / 2 + margin, CY - BOARD / 2 + margin, CX + BOARD / 2 - margin, CY + BOARD / 2 - margin
    for x, y in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
        o.Append(MM(x), MM(y))
    board.Add(z)
    return z


def text(board, s, x, y, size=1.5, layer=pcbnew.F_SilkS, mirror=False):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(layer)
    t.SetTextSize(V(size, size)); t.SetTextThickness(MM(max(0.15, size * 0.15)))
    if mirror:
        t.SetMirrored(True)
    board.Add(t)


def mount_holes(board, gnd, mirror=False):
    """M3 holes at the corners the SMA leaves free, numbered alike on both boards (mirror: the patch board)."""
    out = []
    corners = [c for c in [(-1, -1), (1, -1), (-1, 1), (1, 1)] if c != SMA_CORNER]
    for i, (sx, sy) in enumerate(corners):
        fp = load_fp("MountingHole:MountingHole_3.2mm_M3_Pad_Via")
        fp.SetReference(f"H{i + 1}"); fp.SetValue("M3")
        fp.Reference().SetVisible(False)
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_BOARD_ONLY)
        board.Add(fp)
        x = CX + sx * HOLE
        fp.SetPosition(V(2 * CX - x if mirror else x, CY + sy * HOLE))
        for p in fp.Pads():
            p.SetNet(gnd)
        out.append(fp)
    return out


def nets_for(board, names):
    out = {}
    for n in sorted(names):
        ni = pcbnew.NETINFO_ITEM(board, n)
        board.Add(ni)
        out[n] = ni
    return out


def rules(board, patterns):
    bds = board.GetDesignSettings()
    bds.m_MinClearance = MM(0.1)
    bds.m_TrackMinWidth = MM(0.1)
    bds.m_ViasMinSize = MM(0.45)
    bds.m_MinThroughDrill = MM(0.25)
    bds.m_HoleToHoleMin = MM(0.25)
    bds.m_HoleClearance = MM(0.2)
    bds.m_CopperEdgeClearance = MM(0.3)
    bds.m_SolderMaskExpansion = 0
    bds.m_SolderMaskMinWidth = 0
    bds.m_AllowSoldermaskBridgesInFPs = False
    ns = bds.m_NetSettings
    dflt = ns.GetDefaultNetclass()
    dflt.SetClearance(MM(0.15)); dflt.SetTrackWidth(MM(0.25)); dflt.SetViaDiameter(MM(0.6)); dflt.SetViaDrill(MM(0.3))
    # RF clearance 0.15 = the BGA725L6's own pad gap; the 0.3 mm GCPW gap comes from the F.Cu pour's clearance
    for name, (cl, w) in {"RF_50R_GCPW": (0.15, 0.30), "PWR": (0.15, 0.3)}.items():
        nc = ns.GetNetClassByName(name)
        assert nc.GetName() == name, "netclass %s missing from the .kicad_pro" % name
        nc.SetClearance(MM(cl)); nc.SetTrackWidth(MM(w)); nc.SetViaDiameter(MM(0.6)); nc.SetViaDrill(MM(0.3))
    ns.ClearNetclassPatternAssignments()
    for pat, cls in patterns:
        ns.SetNetclassPatternAssignment(pat, cls)


class Builder:
    def __init__(self, board, nets):
        self.b = board
        self.n = nets
        self.fp = {}
        self.vias = []        # (x, y, r)
        self.segs = []        # (x0, y0, x1, y1, half width, layer)
        self.last_net = None

    def place(self, ref, fpid, x, y, rot, value, comp=None):
        fp = load_fp(fpid)
        fp.SetReference(ref); fp.SetValue(value)
        self.b.Add(fp)
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(V(x, y))
        if comp is not None:
            fp.SetPath(pcbnew.KIID_PATH("/" + comp["uuid"]))
            fp.SetSheetname("Root")
            fp.SetSheetfile("glonass_lna.kicad_sch")
            for k in ("Datasheet", "Description", "MFR", "MPN", "LCSC"):
                if k in comp["fields"]:
                    fp.SetField(k, comp["fields"][k])
                    f = fp.GetField(k)
                    f.SetVisible(False); f.SetLayer(pcbnew.F_Fab)
        self.fp[ref] = fp
        return fp

    def pad(self, name):
        ref, num = name.split(".")
        ps = [p for p in self.fp[ref].Pads() if p.GetNumber() == num]
        assert len(ps) >= 1, name
        return mm(ps[0].GetPosition())

    def pt(self, p):
        return self.pad(p) if isinstance(p, str) else p

    def net_of(self, p):
        ref, num = p.split(".")
        return [q for q in self.fp[ref].Pads() if q.GetNumber() == num][0].GetNet()

    def track(self, pts, w, net=None, layer=pcbnew.F_Cu):
        if net is None:      # from a pad on the path, else the previous call's net (chained segments)
            net = next((self.net_of(p) for p in pts if isinstance(p, str)), None) or self.last_net
        elif isinstance(net, str):
            net = self.n[net]
        self.last_net = net
        xy = [self.pt(p) for p in pts]
        for a, c in zip(xy, xy[1:]):
            if a == c:
                continue
            t = pcbnew.PCB_TRACK(self.b)
            t.SetStart(V(*a)); t.SetEnd(V(*c)); t.SetWidth(MM(w)); t.SetLayer(layer); t.SetNet(net)
            self.b.Add(t)
            self.segs.append((a[0], a[1], c[0], c[1], w / 2, layer))
        return xy

    def via(self, net, x, y, d=0.5, drill=0.3):
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(V(x, y))
        v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetWidth(MM(d))
        v.SetDrill(MM(drill))
        v.SetNet(self.n[net] if isinstance(net, str) else net)
        self.b.Add(v)
        self.vias.append((x, y, d / 2))


# ---------------------------------------------------------------- obstacle model for stitching / fence vias
def seg_dist(px, py, x0, y0, x1, y1):
    dx, dy = x1 - x0, y1 - y0
    L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((px - x0) * dx + (py - y0) * dy) / L2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def free_for_via(bld, x, y, r, gap=0.2, keep_pads=0.25, edge=1.2, skip=()):
    if not (CX - BOARD / 2 + edge <= x <= CX + BOARD / 2 - edge and CY - BOARD / 2 + edge <= y <= CY + BOARD / 2 - edge):
        return False
    for ref, fp in bld.fp.items():
        cy = fp.GetCourtyard(pcbnew.F_CrtYd)
        if cy.OutlineCount() and ref not in skip:
            bb = cy.BBox()
            x0, y0 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY())
            if x0 - r <= x <= x0 + pcbnew.ToMM(bb.GetWidth()) + r and y0 - r <= y <= y0 + pcbnew.ToMM(bb.GetHeight()) + r:
                return False
        for p in fp.Pads():
            bb = p.GetBoundingBox()
            x0, y0 = pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY())
            x1, y1 = x0 + pcbnew.ToMM(bb.GetWidth()), y0 + pcbnew.ToMM(bb.GetHeight())
            m = r + keep_pads + pcbnew.ToMM(p.GetLocalClearance() or 0)
            if x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m:
                return False
    for (vx, vy, vr) in bld.vias:
        if math.hypot(x - vx, y - vy) < vr + r + 0.45:
            return False
    for (x0, y0, x1, y1, hw, layer) in bld.segs:
        if seg_dist(x, y, x0, y0, x1, y1) < hw + r + gap:
            return False
    return True


# ===================================================================== patch board
PATCH_DRU = """(version 1)
# ANT1 pad 2 is a static-bleed via at the patch centre, net-tied to the patch (pad 1). KiCad's net tie covers the
# copper-to-copper overlap but not the hole-clearance check between the patch copper and the via's hole.
(rule "ANT1 centre short (net tie)"
  (constraint hole_clearance (min 0mm))
  (condition "A.memberOfFootprint('ANT1') && B.memberOfFootprint('ANT1')"))
"""


def patch_board():
    path = os.path.join(KDIR, "patch_board.kicad_pcb")
    # written before LoadBoard so the board loads (and fills) with the rule in place
    open(os.path.join(KDIR, "patch_board.kicad_dru"), "w", encoding="utf-8", newline="\n").write(PATCH_DRU)
    b = pcbnew.LoadBoard(path)
    strip(b)
    rules(b, [("FEED", "RF_50R_GCPW")])
    n = {}
    for name in ("GND", "FEED"):
        ni = b.FindNet(name)
        if ni is None:
            ni = pcbnew.NETINFO_ITEM(b, name); b.Add(ni)
        n[name] = ni
    outline(b)
    ant = load_fp("glonass:GLONASS_Patch_RHCP")
    ant.SetReference("ANT1")          # value stays the footprint's "GLONASS L1 RHCP a=.. c=.. d=.." silk line
    b.Add(ant)
    ant.SetPosition(V(CX, CY))
    for p in ant.Pads():
        p.SetNet(n["GND"] if p.GetNumber() == "2" else n["FEED"])     # pad 2: static-bleed via at the centre
    mount_holes(b, n["GND"], mirror=True)
    # routed clearance hole for the SMA legs of the LNA board (leg pads reach 4.7 mm from the SMA axis)
    edge_circle(b, 2 * CX - SMA_X, SMA_Y, 11.0)
    zone(b, pcbnew.B_Cu, n["GND"], 0.3)
    # bare-copper bonding bands, mirror image of the LNA board's (the feeds and the SMA hole stay under mask)
    for (x0, y0, x1, y1) in PATCH_BANDS:
        rect(b, pcbnew.B_Mask, x0, y0, x1, y1)
    for (x, y) in (XF, YF):
        ring(b, pcbnew.B_Mask, 2 * CX - x, y, *PROBE_RING)
    text(b, "GLONASS L1 RHCP  1601.7 MHz  -  SKY SIDE", CX, CY - BOARD / 2 + 4, 1.4)
    text(b, "RO4350B 1.52 mm  ENIG  no mask on the patch", CX, CY + BOARD / 2 - 4, 1.0)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    ok = pcbnew.SaveBoard(path, b)
    assert ok, "SaveBoard failed: " + path
    print("patch board saved:", path)


# ===================================================================== LNA board
# LNA-board top-view placement (mm, degrees). See the module docstring for the mirror convention.
PLACE = {
    "J1": (XF[0], XF[1], 0),
    "J3": (YF[0], YF[1], 0),
    "HY1": (HYB[0], HYB[1], HYB_ROT),
    "R3": (HP[1][0], HP[1][1] + 1.9, 270),          # isolated-port termination, straight below pin 1
    "C1": (FX2 + 2.55, CHAIN_Y, 0),
    "L1": (FX2 + 4.4, CHAIN_Y, 0),
    "U1": (FX2 + 6.35, CHAIN_Y, 0),
    "R1": (FX2 + 5.35, CHAIN_Y + 2.1, 90),
    "C8": (FX2 + 7.3, CHAIN_Y + 1.8, 270),
    "C2": (FX2 + 8.4, CHAIN_Y + 1.8, 270),
    "FL1": (FX2 + 9.55, CHAIN_Y - 0.4, 0),
    "L2": (FX2 + 11.5, CHAIN_Y - 0.65, 0),
    "U2": (FX2 + 13.45, CHAIN_Y - 0.65, 0),
    "R2": (FX2 + 12.45, CHAIN_Y + 1.45, 90),
    "C9": (FX2 + 14.4, CHAIN_Y + 1.15, 270),
    "C3": (FX2 + 15.5, CHAIN_Y + 1.15, 270),
    "C4": (FX2 + 15.3, RF_Y, 0),
    "L3": (TX, RF_Y + 0.835, 270),
    "C5": (TX - 1.5, RF_Y + 2.2, 180),
    "C6": (TX - 1.5, RF_Y + 3.65, 180),
    "U3": (TX + 1.137, RF_Y + 6.05, 0),
    "C7": (TX + 4.4, RF_Y + 5.45, 0),
    "J2": (SMA_X, SMA_Y, 0),
    "D1": (SMA_X + 0.325, SMA_Y - 5.2, 0),           # ESD diode on the RF line just above J2's courtyard
}
# the SMA centre pin passes all four layers: 1 mm clearance on the inner layers and B.Cu (instead of the pours'
# 0.25 mm) keeps the launch from loading the 50 ohm line with ~0.5 pF
LNA_DRU = """(version 1)
(rule "J2 centre pin launch, inner layers"
  (layer inner)
  (condition "A.Reference == 'J2' && A.NetName == '/RF_OUT'")
  (constraint clearance (min 1.0mm)))
(rule "J2 centre pin launch, B.Cu"
  (layer "B.Cu")
  (condition "A.Reference == 'J2' && A.NetName == '/RF_OUT'")
  (constraint clearance (min 1.0mm)))
"""
RF_PATTERNS = ["/FEED_X", "/FEED_Y", "/HYB_IN", "/HYB_ISO", "/LNA1_IN", "/LNA1_AI", "/LNA1_OUT", "/SAW_OUT",
               "/LNA2_AI", "/LNA2_OUT", "/RF_OUT"]


def lna_board():
    path = os.path.join(KDIR, "glonass_lna.kicad_pcb")
    open(os.path.join(KDIR, "glonass_lna.kicad_dru"), "w", encoding="utf-8", newline=chr(10)).write(LNA_DRU)
    comps, pins = read_netlist()
    b = pcbnew.LoadBoard(path)
    strip(b)
    rules(b, [(p, "RF_50R_GCPW") for p in RF_PATTERNS] + [("VDD", "PWR"), ("/VBIAS", "PWR")])
    names = set(pins.values()) | {"GND"}
    n = {}
    for name in names:
        ni = b.FindNet(name)
        if ni is None:
            ni = pcbnew.NETINFO_ITEM(b, name); b.Add(ni)
        n[name] = ni
    bld = Builder(b, n)
    outline(b)
    for ref, c in comps.items():
        x, y, r = PLACE[ref]
        fp = bld.place(ref, c["footprint"], x, y, r, c["value"], c)
        for p in fp.Pads():
            net = pins.get((ref, p.GetNumber()))
            if net:
                p.SetNet(n[net])
        # dense RF parts: no silk reference (the library's ${REFERENCE} text on F.Fab labels the assembly
        # drawing); values hidden everywhere
        fp.Value().SetVisible(False)
        if ref not in ("J1", "J3", "J2", "U3"):
            fp.Reference().SetLayer(pcbnew.F_Fab)
            fp.Reference().SetVisible(False)
    J2, U3 = bld.fp["J2"], bld.fp["U3"]
    J2.Reference().SetPosition(V(SMA_X, SMA_Y + 5.5))
    U3.Reference().SetPosition(V(PLACE["U3"][0], PLACE["U3"][1] + 3.0))
    bld.fp["J1"].Reference().SetPosition(V(XF[0], XF[1] - 3.6))
    bld.fp["J3"].Reference().SetPosition(V(YF[0] - 3.6, YF[1]))
    for h in mount_holes(b, n["GND"]):
        bld.fp[h.GetReference()] = h
    lo, hi = CX - HOLE, CX + HOLE     # three fiducials, 6.5 mm along the edge from a corner hole each
    for i, (x, y) in enumerate([(lo + 6.5, lo), (hi, lo + 6.5), (lo, hi - 6.5)]):
        f = load_fp("Fiducial:Fiducial_1mm_Mask2mm")
        f.SetReference(f"FID{i + 1}"); f.SetValue("Fiducial"); f.Reference().SetVisible(False)
        f.SetAttributes(f.GetAttributes() | pcbnew.FP_BOARD_ONLY)
        b.Add(f); f.SetPosition(V(x, y))
        bld.fp[f"FID{i + 1}"] = f

    # pad geometry this layout relies on (rotation sense, pad order)
    P = bld.pad
    assert P("R1.2")[1] < P("R1.1")[1] and P("R2.2")[1] < P("R2.1")[1], "R1/R2: PON pad must be on top"
    assert P("C8.1")[1] < P("C8.2")[1] and P("C9.1")[1] < P("C9.2")[1], "C8/C9: VDD pad must be on top"
    assert P("L3.1")[1] < P("L3.2")[1] and P("C5.1")[0] > P("C5.2")[0], "L3 / C5 orientation"
    assert abs(P("D1.1")[0] - SMA_X) < 1e-6 and P("D1.2")[0] > P("D1.1")[0], "D1: RF pad on the RF line, GND right"
    assert abs(P("U1.5")[1] - CHAIN_Y) < 1e-3 and abs(P("U1.3")[1] - P("FL1.1")[1]) < 1e-6
    assert abs(P("FL1.4")[1] - P("U2.5")[1]) < 1e-6 and abs(P("U2.3")[1] - RF_Y) < 1e-3
    for n_, xy in HP.items():                       # hybrid pads where the geometry above expects them
        q = P("HY1.%d" % n_)
        assert math.hypot(q[0] - xy[0], q[1] - xy[1]) < 1e-3, ("HY1 pad", n_, q, xy)
    assert P("HY1.4")[1] < HYB[1] and P("HY1.6")[0] < HYB[0], "HY1: coupled port toward the X feed, direct toward Y"
    assert abs(P("R3.1")[0] - HP[1][0]) < 1e-3 and P("R3.1")[1] < P("R3.2")[1], "R3: termination pad on top"

    T = bld.track
    # RF width: GCPW 0.30 / 0.30 mm on 0.2104 mm 7628 (er 4.4), 35 um copper = 51.4-51.9 ohm with solder mask by
    # 2D field solve (../sim/gcpw_fd2d.py), 50.2 ohm by Wadell's formula (conductor-backed
    # CPW with the thickness correction); necked to 0.2 mm into the 0.25 mm pads of U1 / U2 / FL1
    W, N = 0.30, 0.2
    WH = 0.32                         # hybrid ports: 49.8 ohm GCPW (field solve), as the C1517's 50 ohm ports want
    u1, u2 = P("U1.5"), P("U2.5")
    # ---- probes and hybrid: coupled port (pin 4, leads by 90 deg) up to the X feed, direct port (pin 6) left to
    #      the Y feed. The two lines are mirror images about the hybrid's diagonal, so their lengths are equal.
    h4, h6 = P("HY1.4"), P("HY1.6")
    T(["HY1.4", (HYB[0], h4[1] - (h4[0] - HYB[0])), "J1.1"], WH)
    T(["HY1.6", (h6[0] - (h6[1] - HYB[1]), HYB[1]), "J3.1"], WH)
    T(["HY1.3", "C1.1"], WH)                       # input port straight into the DC block
    T(["HY1.1", "R3.1"], 0.25)                      # isolated port into the 49.9 ohm termination
    r3g = P("R3.2")
    T(["R3.2", (r3g[0], r3g[1] + 0.6)], 0.25); bld.via("GND", r3g[0], r3g[1] + 0.6)
    for pin, sx in (("HY1.5", -1), ("HY1.2", 1)):  # middle ground pads: a via each, 0.6 mm out along the diagonal
        q = P(pin)                                 # (TTM's land pattern puts a plated hole right at each ground pad)
        g = (q[0] + 0.6 / math.sqrt(2) * sx, q[1] + 0.6 / math.sqrt(2) * sx)
        T([pin, g], 0.25); bld.via("GND", *g)
    # ---- signal chain
    T(["C1.2", "L1.1"], W)
    T(["L1.2", (u1[0] - 0.45, u1[1])], W); T([(u1[0] - 0.45, u1[1]), "U1.5"], N)
    a = P("U1.3"); f1 = P("FL1.1")
    T(["U1.3", (a[0] + 1.0, a[1])], N); T([(a[0] + 1.0, a[1]), (f1[0] - 0.45, f1[1])], W); T([(f1[0] - 0.45, f1[1]), "FL1.1"], N)
    f4 = P("FL1.4")
    T(["FL1.4", (f4[0] + 0.4, f4[1])], N); T([(f4[0] + 0.4, f4[1]), "L2.1"], W)
    T(["L2.2", (u2[0] - 0.45, u2[1])], W); T([(u2[0] - 0.45, u2[1]), "U2.5"], N)
    a2 = P("U2.3")
    T(["U2.3", "C4.1"], N)            # 1.2 mm at 0.2 mm: keeps clear of the VCC escape below it
    tap = (P("L3.1")[0], RF_Y)
    T(["C4.2", tap], W)
    # over to RF_COL (right of U3 / C7), down, a 45-degree jog into the SMA column above D1, down into J2
    jog = P("D1.1")[1] - 4.8 - (RF_COL - SMA_X)
    T([tap, (RF_COL - 1.5, RF_Y), (RF_COL, RF_Y + 1.5), (RF_COL, jog), (SMA_X, jog + RF_COL - SMA_X), "D1.1", "J2.1"], W)
    T([tap, "L3.1"], W)
    d1g = P("D1.2")
    T(["D1.2", (d1g[0] + 0.6, d1g[1])], 0.25); bld.via("GND", d1g[0] + 0.6, d1g[1])
    # ---- each LNA: VCC escapes right then down into the 22 pF, 1 uF beside it, VDD via to the In2 trunk;
    #      PON down-left to its 0-ohm; GND pins straight to vias (GNDRF up, GND down)
    vdd_vias = []
    for (u, r, cs, cb, gx) in (("U1", "R1", "C8", "C2", 0.0), ("U2", "R2", "C9", "C3", 0.0)):
        vcc = P(u + ".2"); pon = P(u + ".6"); g1 = P(u + ".1"); g4 = P(u + ".4")
        cst = P(cs + ".1")
        T([u + ".2", (vcc[0] + 0.35, vcc[1]), (cst[0], vcc[1] + 0.4), cs + ".1"], N)
        T([cs + ".1", cb + ".1"], 0.25)
        cbt = P(cb + ".1")
        vv = (cbt[0] + 0.6, cbt[1] - 0.55) if u == "U1" else (cbt[0] + 0.7, cbt[1] - 0.17)
        T([cb + ".1", vv], 0.25); bld.via("VDD", *vv); vdd_vias.append(vv)
        rp = P(r + ".2")
        T([u + ".6", (pon[0], pon[1] + 0.2), (rp[0], rp[1] - 0.19), r + ".2"], N)
        rv = P(r + ".1")
        vr = (rv[0], rv[1] + 0.64)
        T([r + ".1", vr], 0.25); bld.via("VDD", *vr); vdd_vias.append(vr)
        T([u + ".1", (g1[0], g1[1] + 0.65)], 0.25); bld.via("GND", g1[0], g1[1] + 0.65)
        T([u + ".4", (g4[0], g4[1] - 0.65)], 0.25); bld.via("GND", g4[0], g4[1] - 0.65)
        bld.via("GND", g4[0] - 0.55, g4[1] - 0.4)
        for c in (cs, cb):
            cg = P(c + ".2")
            T([c + ".2", (cg[0], cg[1] + 0.62)], 0.25); bld.via("GND", cg[0], cg[1] + 0.62)
    # ---- SAW grounds: pin 5 up to a via, pins 2 and 3 down to a shared via
    f5, f2, f3 = P("FL1.5"), P("FL1.2"), P("FL1.3")
    T(["FL1.5", (f5[0], f5[1] - 0.6)], 0.18); bld.via("GND", f5[0], f5[1] - 0.6)
    mid = ((f2[0] + f3[0]) / 2, f2[1] + 0.6)
    T(["FL1.2", (f2[0], f2[1] + 0.35), mid], 0.18); T(["FL1.3", (f3[0], f3[1] + 0.35), mid], 0.18)
    bld.via("GND", mid[0], mid[1] + 0.15)
    # ---- bias tee and LDO
    l2 = P("L3.2"); uin = P("U3.1"); c6 = P("C6.1")
    T(["L3.2", (l2[0], c6[1]), (l2[0], uin[1])], 0.3)      # split where C6 tees in
    T(["C5.1", "L3.2"], 0.3)
    T([(l2[0], c6[1]), "C6.1"], 0.3)
    en = P("U3.3")
    T(["U3.3", (en[0] + 1.0, en[1]), (uin[0] + 1.0, uin[1]), "U3.1"], 0.25)
    for c in ("C5", "C6"):
        cg = P(c + ".2"); T([c + ".2", (cg[0] - 0.62, cg[1])], 0.3); bld.via("GND", cg[0] - 0.62, cg[1])
    ug = P("U3.2"); T(["U3.2", (ug[0] - 1.1, ug[1])], 0.3); bld.via("GND", ug[0] - 1.1, ug[1])
    T(["U3.5", "C7.1"], 0.3)
    uo = P("U3.5"); vo = (uo[0] + 0.03, uo[1] - 0.8)
    T(["U3.5", vo], 0.3); bld.via("VDD", *vo); vdd_vias.append(vo)
    c7g = P("C7.2"); T(["C7.2", (c7g[0] + 0.62, c7g[1])], 0.3); bld.via("GND", c7g[0] + 0.62, c7g[1])
    # ---- VDD trunk on In2: one run under the chain, a spur up to each VDD via
    ytr = CHAIN_Y + 3.9
    xs = sorted(v[0] for v in vdd_vias)
    T([(xs[0], ytr), (xs[-1], ytr)], 0.3, net="VDD", layer=pcbnew.In2_Cu)
    for (x, y) in vdd_vias:
        if abs(y - ytr) > 1e-6:
            T([(x, y), (x, ytr)], 0.3, net="VDD", layer=pcbnew.In2_Cu)

    # ---- ground vias: probe ring, fence along every RF trace, then a 5 mm stitching grid
    for (pc, ref) in ((XF, "J1"), (YF, "J3")):
        for k in range(12):
            ang = 2 * math.pi * k / 12
            x, y = pc[0] + 3.4 * math.cos(ang), pc[1] + 3.4 * math.sin(ang)
            if free_for_via(bld, x, y, 0.3, skip=(ref,)):
                bld.via("GND", x, y, 0.6, 0.3)
    rf = [s for s in bld.segs if s[5] == pcbnew.F_Cu and s[4] >= W / 2 - 1e-6]
    for (x0, y0, x1, y1, hw, _) in rf:
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1.0:
            continue
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        k = int(L // 1.6)
        for i in range(k + 1):
            t = (L - k * 1.6) / 2 + i * 1.6
            for side in (-1, 1):
                x = x0 + ux * t - uy * 0.9 * side
                y = y0 + uy * t + ux * 0.9 * side
                if free_for_via(bld, x, y, 0.3):
                    bld.via("GND", x, y, 0.6, 0.3)
    gx = CX - BOARD / 2 + 2.5
    while gx < CX + BOARD / 2 - 2:
        gy = CY - BOARD / 2 + 2.5
        while gy < CY + BOARD / 2 - 2:
            if free_for_via(bld, gx, gy, 0.3, gap=0.3):
                bld.via("GND", gx, gy, 0.6, 0.3)
            gy += 5.0
        gx += 5.0

    # ---- pours: ground everywhere; the F.Cu pour forms the GCPW side grounds (0.3 mm gap)
    zone(b, pcbnew.F_Cu, n["GND"], 0.3)
    for layer in (pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu):
        zone(b, layer, n["GND"], 0.25)
    # ---- open the B.Cu mask in bands so the two grounds bond (the probes and the SMA stay under mask)
    for (x0, y0, x1, y1) in LNA_BANDS:
        rect(b, pcbnew.B_Mask, x0, y0, x1, y1)
    for (x, y) in (XF, YF):
        ring(b, pcbnew.B_Mask, x, y, *PROBE_RING)
    text(b, "GLONASS L1 LNA  rev A", CX + 15, CY + 24, 1.5)
    text(b, "viewed from below the antenna", CX + 15, CY + 27, 1.0)
    text(b, "X FEED", XF[0] + 4.8, XF[1], 1.0)
    text(b, "Y FEED", YF[0], YF[1] + 4.0, 1.0)
    text(b, "RF OUT / DC IN", SMA_X - 13.0, SMA_Y, 1.0)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    ok = pcbnew.SaveBoard(path, b)
    assert ok, "SaveBoard failed: " + path
    print("LNA board saved:", path, "| vias", len(bld.vias), "| track segments", len(bld.segs))
    json.dump([[round(v, 4) if isinstance(v, float) else v for v in s[:5]] + [b.GetLayerName(s[5])] for s in bld.segs],
              open(os.path.join(tempfile.gettempdir(), "glonass_lna_segs.json"), "w"))


if __name__ == "__main__":
    what = sys.argv[1:] or ["patch", "lna"]
    if len(what) > 1:
        # one board per process (KiCad's Python API does not survive a second LoadBoard)
        rc = 0
        for w in what:
            rc |= subprocess.call([sys.executable, __file__, w])
        sys.exit(rc)
    {"patch": patch_board, "lna": lna_board}[what[0]]()
