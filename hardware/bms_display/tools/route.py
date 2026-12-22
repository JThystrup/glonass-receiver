#!/usr/bin/env python3
"""Route the placed top board: GND plane, Freerouting (headless), pours.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" route.py all        (or: plane | dsn | freeroute | import | check | fixvias)

  plane      In2.Cu (next to B.Cu, where every part sits) becomes one solid GND zone; hand routes: the boost hot
             loop and feedback, the ideal diode, VBUS on B.Cu (with the TVS D5 on a stub), VSYS / VBAT / +5V_OUT as
             wide F.Cu runs with via groups, FB1 -> C26 -> J2 pin 2 (+5V_SW), C25 to L1's input, C7 / C2 to U3,
             the e-paper booster's switch node on B.Cu (to L2, D2 and C14), the cell's + lead through the
             reverse-polarity switch Q4 (BAT_P) and its minus lead to Q2, the detector node (Q6, R32, R30, Q5's gate),
             the DW01A's VSS to Q2 pin 1 (R29 and R31 join it), VBAT on In1 to Q5 / R30 / R12, J1's ground pads onto
             its shell legs; then a GND via beside every other ground pad, its copper 0.3 mm from every hole and slot (two or three at the power grounds; exit code 4 if one falls short)
  dsn        Specctra export to ../kicad/route/glonass_bms.dsn, In2.Cu marked as a plane
  freeroute  Freerouting 2.5 JAR on a Java 25 runtime, headless -> glonass_bms.ses. Set FREEROUTING_JAR to the JAR and
             FREEROUTING_JAVA to the java executable (default: the java on the PATH). The native freerouting-cli.exe
             2.5.0 crashes in its board-snapshot code (GraalVM serialization) and then hangs: do not use it.
  import     SES import, GND stitching vias over the RF module (a 7 mm grid wherever all four layers are free),
             then GND pours on F.Cu / In1.Cu / B.Cu, refill, save
  check      exit code 3 while anything is unconnected; "all" then restores the pre-routed board and routes once more
The F.Cu runs do not cross: VSYS leaves C3 to the right and runs between J1's legs (y 54.2) to x 110.4 (3.7 mm of
bare board around the H2 screw), down the right side and back left at y 91.6 to L1 (a branch to C9); VBAT runs below
it at y 58.2 from C4 to three vias above Q4's source, short of J3's pins (Q5, R30 and R12 get VBAT on In1); +5V_OUT runs from
C23 left to x 90.6, down, and along y 103.6 to two vias at FB1,
whose other side feeds C26 and J2 pin 2 on B.Cu.
Each step runs in its own process: KiCad's Python API does not survive a second LoadBoard.
"""
import os, sys, subprocess, shutil, time
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
PCB = os.path.join(KDIR, "glonass_bms.kicad_pcb")
RDIR = os.path.join(KDIR, "route")
DSN = os.path.join(RDIR, "glonass_bms.dsn")
SES = os.path.join(RDIR, "glonass_bms.ses")
PRE = os.path.join(RDIR, "glonass_bms_prerouted.kicad_pcb.bak")   # the board after step_plane, for retries
FR_JAR = os.environ.get("FREEROUTING_JAR")              # needed by the freeroute step only
JAVA = os.environ.get("FREEROUTING_JAVA", "java")
MM = pcbnew.FromMM
X0, Y0, X1, Y1 = 50.0, 50.0, 118.0, 112.0


def zone(board, layer, net, clearance, name, margin=0.3, priority=0):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    z.SetZoneName(name)
    z.SetLocalClearance(MM(clearance))
    z.SetMinThickness(MM(0.2))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(MM(0.25))
    z.SetThermalReliefSpokeWidth(MM(0.35))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetAssignedPriority(priority)
    o = z.Outline(); o.NewOutline()
    for x, y in [(X0 + margin, Y0 + margin), (X1 - margin, Y0 + margin), (X1 - margin, Y1 - margin), (X0 + margin, Y1 - margin)]:
        o.Append(MM(x), MM(y))
    board.Add(z)
    return z


def zones_by_name(board):
    return {board.GetArea(i).GetZoneName(): board.GetArea(i) for i in range(board.GetAreaCount())}


def save(board):
    ok = pcbnew.SaveBoard(PCB, board)
    assert ok, "SaveBoard failed"


FPC_KEEPOUT = (106.9, 65.4, 118.0, 79.2)          # the FPC tip lies on the bottom here (gen_pcb.py keep-out)
# ground pads that get more than one fan-out via (power returns): the boost, the ideal diode, the charger caps, the
# cell switch, the new filter / input caps and the VBUS TVS. Q2 pin 3 (the cell current) and U5 pin 4 (the boost's
# switch return) get hand-placed vias in preroute() (three and two, plus a fan-out via where one fits), and so does
# C1 pin 2 (two: the F.Cu VBAT run above it leaves the fan-out one spot); U6 pin 2 is tied to C10's ground pad (two
# vias) by a track.
EXTRA_GND_VIAS = {("C9", "2"): 2, ("C10", "2"): 2, ("C11", "2"): 2, ("C23", "2"): 2,
                  ("C3", "2"): 2, ("C4", "2"): 2, ("C25", "2"): 2, ("C26", "2"): 2, ("D5", "2"): 2}


def bbox(item):
    bb = item.GetBoundingBox()
    return (pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()))


def dist_pt_box(x, y, b):
    dx = max(b[0] - x, 0, x - b[2]); dy = max(b[1] - y, 0, y - b[3])
    return (dx * dx + dy * dy) ** 0.5


def dist_seg_box(a, c, b, n=12):
    return min(dist_pt_box(a[0] + (c[0] - a[0]) * i / n, a[1] + (c[1] - a[1]) * i / n, b) for i in range(n + 1))


def fanout_gnd(b):
    """A GND via beside every bottom-side SMD ground pad, joined by a short track: the ground is then connected
    before Freerouting runs, so In2.Cu can be handed to it as a pure plane layer."""
    gnd = b.FindNet("GND")
    pads = [p for fp in b.GetFootprints() for p in fp.Pads()]
    others = [(bbox(p), p) for p in pads if p.GetNetCode() != gnd.GetNetCode()]
    # ground pads of other parts: a via 0.2 mm from one breaks the mask web there and wicks its solder;
    # keep the via's copper 0.15 mm (the clearance rule) from them, its hole 0.275 mm
    same = [(bbox(p), p.GetParentFootprint().GetReference()) for p in pads
            if p.GetNetCode() == gnd.GetNetCode() and p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]
    # every hole as its centre line + radius (a round hole has a zero-length line): a slot is a capsule. Taking a slot
    # as a circle of its width at its centre puts vias 0.115 mm from J1's shell slots, under JLCPCB's 0.20 mm;
    # KiCad's DRC does not measure holes to slots, check_holes.py does
    holes = []
    for p in pads:
        if p.GetDrillSize().x > 0:
            hs = p.GetEffectiveHoleShape()
            s = hs.GetSeg()
            holes.append(((pcbnew.ToMM(s.A.x), pcbnew.ToMM(s.A.y)), (pcbnew.ToMM(s.B.x), pcbnew.ToMM(s.B.y)),
                          pcbnew.ToMM(hs.GetWidth()) / 2))
    holes += [((x, y), (x, y), 1.35) for x, y in ((53.5, 53.5), (114.5, 53.5), (53.5, 108.5), (114.5, 108.5))]
    for t in b.GetTracks():                          # the hand-routed power vias
        if t.GetClass() == "PCB_VIA":
            c = (pcbnew.ToMM(t.GetPosition().x), pcbnew.ToMM(t.GetPosition().y))
            holes.append((c, c, pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) / 2))
    vias, made, failed, short = [], 0, [], []
    VR, TW = 0.25, 0.25                              # via 0.5 / 0.25 mm, track 0.25 mm
    tracks = []                                      # other-net copper already there (the hand routes), any layer
    for t in b.GetTracks():
        if t.GetClass() == "PCB_TRACK" and t.GetNetCode() != gnd.GetNetCode():
            s, e = t.GetStart(), t.GetEnd()
            tracks.append(((pcbnew.ToMM(s.x), pcbnew.ToMM(s.y)), (pcbnew.ToMM(e.x), pcbnew.ToMM(e.y)),
                           pcbnew.ToMM(t.GetWidth()) / 2, t.GetLayer()))

    def seg_d(p, a, c):
        dx, dy = c[0] - a[0], c[1] - a[1]
        L2 = dx * dx + dy * dy
        u = 0 if L2 == 0 else max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
        return ((p[0] - a[0] - u * dx) ** 2 + (p[1] - a[1] - u * dy) ** 2) ** 0.5

    def clear_of_tracks(a, c, r, layer=None):
        """layer None: a via (all layers); else only tracks on that layer (the fan-out track is on B.Cu)."""
        for i in range(13):
            p = (a[0] + (c[0] - a[0]) * i / 12, a[1] + (c[1] - a[1]) * i / 12)
            for s, e, hw, ly in tracks:
                if (layer is None or ly == layer) and seg_d(p, s, e) < hw + r + 0.16:
                    return False
        return True
    # sorted: KiCad's footprint order is not stable between runs, and the via sites (so Freerouting's result) depend on it
    for fp in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
        for p in sorted(fp.Pads(), key=lambda q: (q.GetNumber(), pcbnew.ToMM(q.GetPosition().x), pcbnew.ToMM(q.GetPosition().y))):
            if p.GetNetCode() != gnd.GetNetCode() or p.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            if fp.GetReference() == "U1" and p.GetNumber() == "17":
                continue                             # exposed pad: its own thermal vias reach the plane
            if fp.GetReference() == "J1":
                continue                             # ground pads: tied to the shell legs beside them in preroute()
            pb = bbox(p)
            cx, cy = (pb[0] + pb[2]) / 2, (pb[1] + pb[3]) / 2
            w, h = pb[2] - pb[0], pb[3] - pb[1]
            dirs = [(1, 0), (-1, 0), (0, 1), (0, -1)] if w >= h else [(0, 1), (0, -1), (1, 0), (-1, 0)]
            dirs += [(0.7071, 0.7071), (-0.7071, 0.7071), (0.7071, -0.7071), (-0.7071, -0.7071)]
            want = EXTRA_GND_VIAS.get((fp.GetReference(), p.GetNumber()), 1)
            sites = []
            for k in range(0, 12):
                gap = 0.45 + 0.12 * k                # via centre beyond the pad edge
                for dx, dy in dirs:
                    ex = w / 2 * abs(dx) + h / 2 * abs(dy)
                    vx, vy = cx + dx * (ex + gap), cy + dy * (ex + gap)
                    if not (X0 + 0.8 < vx < X1 - 0.8 and Y0 + 0.8 < vy < Y1 - 0.8):
                        continue
                    if FPC_KEEPOUT[0] - 0.5 < vx < FPC_KEEPOUT[2] and FPC_KEEPOUT[1] - 0.5 < vy < FPC_KEEPOUT[3] + 0.5:
                        continue
                    dbg = os.environ.get("FANOUT_DEBUG") == "%s.%s" % (fp.GetReference(), p.GetNumber())
                    if any(dist_pt_box(vx, vy, ob) < VR + 0.2 for ob, _ in others):
                        if dbg: print("  (%.2f,%.2f) pad" % (vx, vy), [q.GetParentFootprint().GetReference() + '.' + q.GetNumber() for ob, q in others if dist_pt_box(vx, vy, ob) < VR + 0.2])
                        continue
                    if any(dist_seg_box((cx, cy), (vx, vy), ob) < TW / 2 + 0.16 for ob, _ in others):
                        continue
                    if any(dist_pt_box(vx, vy, ob) < VR + 0.15 for ob, r in same if r != fp.GetReference()):
                        if dbg: print("  (%.2f,%.2f) ground pad of another part" % (vx, vy))
                        continue
                    if any(seg_d((vx, vy), ha, hb) < VR + hr + 0.3 for ha, hb, hr in holes):
                        if dbg: print("  (%.2f,%.2f) hole" % (vx, vy))
                        continue
                    if any(((vx - ux) ** 2 + (vy - uy) ** 2) ** 0.5 < 0.85 for ux, uy in vias + sites):
                        continue
                    if not clear_of_tracks((vx, vy), (vx, vy), VR) or not clear_of_tracks((cx, cy), (vx, vy), TW / 2, pcbnew.B_Cu):
                        if dbg: print("  (%.2f,%.2f) track" % (vx, vy))
                        continue
                    if any(dist_seg_box((cx, cy), (vx, vy), (sx - VR - 0.15, sy - VR - 0.15, sx + VR + 0.15, sy + VR + 0.15)) < TW / 2
                           for sx, sy in sites):
                        continue                     # a second via's track may not run over the first via
                    sites.append((vx, vy))
                    if len(sites) == want:
                        break
                if len(sites) == want:
                    break
            if len(sites) < want and want > 1:
                short.append("%s.%s (%d of %d)" % (fp.GetReference(), p.GetNumber(), len(sites), want))
            if not sites:
                failed.append("%s.%s" % (fp.GetReference(), p.GetNumber()))
                continue
            if len(sites) < want:
                failed.append("%s.%s (%d of %d)" % (fp.GetReference(), p.GetNumber(), len(sites), want))
            for vx, vy in sites:
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(pcbnew.VECTOR2I(MM(vx), MM(vy))); v.SetViaType(pcbnew.VIATYPE_THROUGH)
                v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetWidth(MM(0.5)); v.SetDrill(MM(0.25)); v.SetNet(gnd)
                b.Add(v)
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(pcbnew.VECTOR2I(MM(cx), MM(cy))); t.SetEnd(pcbnew.VECTOR2I(MM(vx), MM(vy)))
                t.SetWidth(MM(TW)); t.SetLayer(pcbnew.B_Cu); t.SetNet(gnd)
                b.Add(t)
                vias.append((vx, vy)); holes.append(((vx, vy), (vx, vy), 0.125))
                made += 1
    return made, failed, short


def pad_xy(b, ref, num):
    p = [q for q in b.FindFootprintByReference(ref).Pads() if q.GetNumber() == num][0]
    return pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y), p.GetNet()


def T(b, pts, w, net, layer=None):
    """Locked track through the given points (mm)."""
    for a, c in zip(pts, pts[1:]):
        if abs(a[0] - c[0]) < 1e-6 and abs(a[1] - c[1]) < 1e-6:
            continue
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(pcbnew.VECTOR2I(MM(a[0]), MM(a[1]))); t.SetEnd(pcbnew.VECTOR2I(MM(c[0]), MM(c[1])))
        t.SetWidth(MM(w)); t.SetLayer(pcbnew.B_Cu if layer is None else layer); t.SetNet(net); t.SetLocked(True)
        b.Add(t)


def VIA(b, x, y, net, d=0.6, drill=0.3):
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y))); v.SetViaType(pcbnew.VIATYPE_THROUGH)
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetWidth(MM(d)); v.SetDrill(MM(drill)); v.SetNet(net)
    v.SetLocked(True)
    b.Add(v)


def preroute(b):
    """The power paths by hand, locked so Freerouting keeps them (coordinates come from the placed pads; the asserts
    catch a placement change that would make a route run through something)."""
    F = pcbnew.F_Cu
    # ---- boost hot loop: SW from U5 pin 5 straight to L1 (0.3 mm out of the 0.5 mm-pitch pin, then 0.8 mm); VOUT
    # from pin 6 up to C10, on to C11 (turned, +5 V pad on the left) and to the ideal diode U6
    sx, sy, swn = pad_xy(b, "U5", "5")
    lx, ly, _ = pad_xy(b, "L1", "2")
    assert abs(ly - sy) < 0.01 and lx < sx
    T(b, [(sx, sy), (sx - 1.0, sy)], 0.3, swn)
    T(b, [(sx - 1.0, sy), (lx, ly)], 0.8, swn)
    vx, vy, von = pad_xy(b, "U5", "6")
    c10x, c10y, _ = pad_xy(b, "C10", "1")
    c11x, c11y, _ = pad_xy(b, "C11", "1")
    ux, uy, _ = pad_xy(b, "U6", "1")
    assert c11x < c10x and ux < c11x and uy < c11y, "C11 / U6 placement changed"
    T(b, [(vx, vy), (vx, vy - 0.6)], 0.3, von)
    T(b, [(vx, vy - 0.6), (c10x, vy - 1.4), (c10x, c10y), (c11x, c11y)], 0.6, von)
    T(b, [(c11x, c11y), (c11x, uy)], 0.6, von)
    T(b, [(c11x, uy), (ux, uy)], 0.4, von)
    # feedback: C10 (+5 V) -> C24 / R21 -> FB node -> U5 pin 1, R22 from the node to ground (fan-out via)
    r1x, r1y, _ = pad_xy(b, "R21", "1")
    r2x, r2y, fbn = pad_xy(b, "R21", "2")
    f1x, f1y, _ = pad_xy(b, "C24", "1")
    f2x, f2y, _ = pad_xy(b, "C24", "2")
    fx, fy, _ = pad_xy(b, "U5", "1")
    gx, gy, _ = pad_xy(b, "R22", "1")
    assert r1x < r2x and abs(gy - fy) < 0.6 and gx > r2x, ("R21 / R22 orientation", (r1x, r2x), (gx, gy), (fx, fy))
    assert abs(f1x - r1x) < 0.1 and abs(f2x - r2x) < 0.1 and f1y < r1y, "C24 must sit right above R21"
    T(b, [(c10x, c10y), (f1x, c10y), (f1x, f1y)], 0.3, von)
    T(b, [(f1x, f1y), (r1x, r1y)], 0.3, von)
    T(b, [(f2x, f2y), (r2x, r2y)], 0.25, fbn)
    T(b, [(r2x, r2y), (r2x, gy), (r2x, fy), (fx, fy)], 0.2, fbn)
    T(b, [(r2x, gy), (gx, gy)], 0.2, fbn)
    # boost input: U5 pin 3 to C9
    ix, iy, vsys = pad_xy(b, "U5", "3")
    c9x, c9y, _ = pad_xy(b, "C9", "1")
    T(b, [(ix, iy), (ix + 0.6, iy)], 0.25, vsys)                 # 0.25 mm beside the EN pin
    T(b, [(ix + 0.6, iy), (c9x, c9y)], 0.4, vsys)
    # U6's ground pin has no room for a via of its own (VIN / CE beside it, C11 to the right): straight to C10's
    # ground pad, which has two
    gx6, gy6, gnd = pad_xy(b, "U6", "2")
    g10x, g10y, _ = pad_xy(b, "C10", "2")
    T(b, [(gx6, gy6), (gx6 + 0.9, gy6), (gx6 + 0.9, g10y), (g10x, g10y)], 0.2, gnd)
    # ---- ideal diode output: U6 pin 6 -> C23 -> two vias -> +5V_OUT on F.Cu -> two vias -> FB1 -> +5V_SW -> C26 ->
    # carrier J6 pin 2 (B.Cu)
    ox, oy, p5 = pad_xy(b, "U6", "6")
    c23x, c23y, _ = pad_xy(b, "C23", "1")
    assert abs(c23y - oy) < 0.05 and c23x < ox
    T(b, [(ox, oy), (c23x, c23y)], 0.6, p5)
    vy5 = c23y - 1.05
    for x in (c23x - 0.4, c23x + 0.4):
        VIA(b, x, vy5, p5)
    T(b, [(c23x, c23y), (c23x, vy5)], 0.8, p5)
    T(b, [(c23x - 0.4, vy5), (c23x + 0.4, vy5)], 0.8, p5)
    jx, jy, jn = pad_xy(b, "J2", "2")
    f1x, f1y, f1n = pad_xy(b, "FB1", "1")
    f2x, f2y, f2n = pad_xy(b, "FB1", "2")
    k1x, k1y, _ = pad_xy(b, "C26", "1")
    assert jn.GetNetname() == "+5V_SW" and abs(jx - 59.87) < 0.01 and f1n.GetNetCode() == p5.GetNetCode()
    assert f2n.GetNetCode() == jn.GetNetCode() and abs(f1y - f2y) < 0.01 and f1x > f2x > k1x and abs(k1x - jx) < 0.01
    xd, yrun = 90.6, 103.6
    fv = [(f1x + 1.9, f1y), (f1x + 2.7, f1y)]                   # the +5V_OUT run comes down to FB1 here
    for x, y in fv:
        VIA(b, x, y, p5)
    T(b, [(c23x, vy5), (xd + 0.6, vy5), (xd, vy5 + 0.6), (xd, yrun - 0.6), (xd - 0.6, yrun),
          (fv[1][0] + 0.55, yrun), fv[1], fv[0]], 1.2, p5, F)
    T(b, [fv[1], fv[0], (f1x, f1y)], 1.0, p5)
    T(b, [(f2x, f2y), (k1x, k1y), (jx, jy)], 1.2, jn)
    # ---- J1's ground pads (A1 / B12 and A12 / B1) at 45 degrees onto the centre line of the rear shell leg beside
    # each: the legs' plated slots are GND and join all four ground layers. A fan-out via has no legal spot there
    # (JLCPCB wants 0.20 mm from a via's hole to a slot), so fanout_gnd skips these pads
    legs = []
    for q in b.FindFootprintByReference("J1").Pads():
        if q.GetDrillSize().x > 0 and q.GetNetname() == "GND":
            seg = q.GetEffectiveHoleShape().GetSeg()
            legs.append(((pcbnew.ToMM(seg.A.x), pcbnew.ToMM(seg.A.y)), (pcbnew.ToMM(seg.B.x), pcbnew.ToMM(seg.B.y))))
    for num in ("A1", "A12"):                        # B12 / B1 are the same pads
        jgx, jgy, jgnd = pad_xy(b, "J1", num)
        (lgx, lgy0), (_, lgy1) = min((g for g in legs if abs(g[0][0] - g[1][0]) < 1e-6),
                                     key=lambda g: abs(g[0][0] - jgx) + abs((g[0][1] + g[1][1]) / 2 - jgy))
        jey = jgy - abs(jgx - lgx)
        assert jgnd.GetNetname() == "GND" and min(lgy0, lgy1) <= jey <= max(lgy0, lgy1), ("J1 placement changed", num)
        T(b, [(jgx, jgy), (lgx, jey)], 0.25, jgnd)
    # ---- VBUS on B.Cu: both J1 VBUS pads -> along y 58.5 (below the receptacle's pad row and its shell legs) -> C1 ->
    # U1 pin 13 (IN)
    a4x, a4y, vbus = pad_xy(b, "J1", "A4")
    a9x, a9y, _ = pad_xy(b, "J1", "A9")
    c1x, c1y, _ = pad_xy(b, "C1", "1")
    inx, iny, _ = pad_xy(b, "U1", "13")
    yb = 58.7
    T(b, [(a9x, a9y), (a9x, yb)], 0.6, vbus)
    T(b, [(a4x, a4y), (a4x, yb)], 0.6, vbus)
    T(b, [(a9x, yb), (c1x + 1.3, yb), (c1x + 1.3, c1y), (c1x, c1y)], 0.8, vbus)
    kx, ky, _ = pad_xy(b, "D5", "1")                             # the TVS's cathode, right below the A9 / B4 pads
    assert ky > yb and abs(kx - a9x) < 0.5
    T(b, [(a9x, yb), (kx, ky)], 0.6, vbus)
    # C1 to IN 0.6 mm, 0.4 mm up to U1's pad row (0.175 mm to the TMR pad), 0.25 mm into the 0.25 mm pin
    T(b, [(c1x, c1y), (inx, c1y - 0.5)], 0.6, vbus)
    T(b, [(inx, c1y - 0.5), (inx, iny + 0.41)], 0.4, vbus)
    T(b, [(inx, iny + 0.41), (inx, iny)], 0.25, vbus)
    # C1's ground: two vias below the pad, clear of the F.Cu VBAT run (y 57.6-58.8) and of R7 / R26
    g1x, g1y, gnd1 = pad_xy(b, "C1", "2")
    for x, y in ((g1x - 0.75, g1y + 0.82), (g1x + 0.45, g1y + 1.02)):
        T(b, [(g1x, g1y), (x, y)], 0.3, gnd1)
        VIA(b, x, y, gnd1, 0.5, 0.25)
    r7x, r7y, _ = pad_xy(b, "R7", "2")                          # the ILIM resistor's ground shares the second one
    assert abs(r7x - g1x - 1.6) < 0.2 and abs(r7y - g1y - 0.96) < 0.2, ("R7 / C1 placement changed", r7x, r7y)
    T(b, [(r7x, r7y), (g1x + 0.45, g1y + 1.02)], 0.25, gnd1)
    # ---- VSYS: U1 OUT pins 10 / 11 -> C3 pad 1 -> three vias -> F.Cu: right between J1's legs (y 54.2), down the
    # right side (x 110.4, clear of the H2 screw keep-out), a branch to C9 (two vias), back left at y 91.6 to L1 pad 1
    # (two vias)
    o10x, o10y, _ = pad_xy(b, "U1", "10")
    o11x, o11y, _ = pad_xy(b, "U1", "11")
    c3x, c3y, _ = pad_xy(b, "C3", "1")
    assert abs(o10x - o11x) < 0.01 and c3x > o10x and c3y > o11y
    T(b, [(o10x, o10y), (o10x + 0.3, o10y), (o10x + 0.3, o11y)], 0.25, vsys)
    T(b, [(o11x, o11y), (c3x, o11y), (c3x, c3y)], 0.4, vsys)          # 0.175 mm to the ILIM pad
    vs = [(c3x + 1.15, c3y), (c3x + 1.95, c3y), (c3x + 1.55, c3y + 0.75)]
    for x, y in vs:
        VIA(b, x, y, vsys)
    T(b, [(c3x, c3y), vs[1]], 0.8, vsys)
    T(b, [vs[0], vs[2], vs[1]], 0.6, vsys)
    l1x, l1y, _ = pad_xy(b, "L1", "1")
    xr, yt, yl = 110.4, 54.2, 91.6                  # yl clear of U3 / C2 / C7 (their ground vias)
    cv = [(c9x + 1.35, c9y), (c9x + 1.35, c9y - 0.8)]
    lv = [(l1x, l1y + 2.4), (l1x - 0.8, l1y + 2.4)]
    for x, y in cv + lv:
        VIA(b, x, y, vsys)
    T(b, [vs[1], (vs[1][0] + 0.78, yt), (xr - 0.6, yt), (xr, yt + 0.6), (xr, yl - 0.6), (xr - 0.6, yl),
          (lv[0][0] + 0.6, yl), lv[0]], 1.2, vsys, F)
    T(b, [lv[0], lv[1]], 1.2, vsys, F)
    T(b, [(xr, c9y), cv[0], cv[1]], 1.0, vsys, F)
    T(b, [(c9x, c9y), cv[0], cv[1]], 0.6, vsys)
    T(b, [(l1x, l1y), lv[0], lv[1]], 0.8, vsys)
    # C25 right at L1's input pad (the inductor's ripple current stays off the long VSYS run)
    c25x, c25y, _ = pad_xy(b, "C25", "1")
    assert c25x < l1x and abs(c25y - l1y) < 1.6
    T(b, [(c25x, c25y), (l1x, c25y)], 0.8, vsys)
    # ---- VBAT: U1 BAT pins 2 / 3 -> C4 pad 1 (the stub runs above the TS pin) -> three vias -> F.Cu at y 58.2 east
    # to three vias on the run right above Q4's source (the cell's + comes in through the reverse-polarity switch Q4).
    # The run stops there, 0.84 mm short of J3 pin 1's pad
    b2x, b2y, vbat = pad_xy(b, "U1", "2")
    b3x, b3y, _ = pad_xy(b, "U1", "3")
    c4x, c4y, _ = pad_xy(b, "C4", "1")
    assert abs(b2x - b3x) < 0.01 and c4x < b2x and c4y > b2y
    T(b, [(b3x, b3y), (b3x - 0.25, b3y), (b3x - 0.25, b2y)], 0.25, vbat)
    T(b, [(b2x, b2y), (c4x + 0.45, b2y)], 0.4, vbat)                 # 0.175 mm to the TS pad
    vb = [(c4x, c4y + 1.0), (c4x - 0.8, c4y + 1.0), (c4x - 1.6, c4y + 1.0)]
    for x, y in vb:
        VIA(b, x, y, vbat)
    T(b, [(c4x, c4y), vb[0], vb[2]], 0.8, vbat)
    sx4, sy4, sn4 = pad_xy(b, "Q4", "2")
    dx4, dy4, batp = pad_xy(b, "Q4", "3")
    j1x, j1y, jn1 = pad_xy(b, "J3", "1")
    assert sn4.GetNetCode() == vbat.GetNetCode() and jn1.GetNetCode() == batp.GetNetCode() and dx4 > sx4 and \
        sy4 < dy4 < j1y + 5.0, ("Q4 placement changed", (sx4, sy4), (dx4, dy4))
    yv = 58.2
    qv = [(sx4 - 0.8, yv), (sx4, yv), (sx4 + 0.8, yv)]               # on the run, above Q4's source pad
    for x, y in qv:
        VIA(b, x, y, vbat)
    T(b, [vb[1], (vb[1][0] + 1.6, yv), qv[2]], 1.2, vbat, F)
    T(b, [qv[0], qv[2]], 0.8, vbat)
    T(b, [qv[1], (sx4, sy4)], 1.0, vbat)
    # Q5's source, R30 and R12 (the DW01A's supply resistor) take VBAT on In1 from the last of those vias, under J3's
    # pins (0.68 mm from their inner pads): a via below R30 feeds R30 and Q5 on B.Cu, a via beside R12 feeds R12. Not
    # an F.Cu run on east past J3's pads: 0.225 mm from them on the side J3 is soldered, a bridge to pin 2 would short
    # the cell around Q2. Not a B.Cu feed above Q5 either: it walls in Q5's gate
    s5x, s5y, _ = pad_xy(b, "Q5", "2")
    r1x_, r1y_, rn1 = pad_xy(b, "R30", "1")
    r12x, r12y, r12n = pad_xy(b, "R12", "1")
    assert rn1.GetNetCode() == vbat.GetNetCode() and r12n.GetNetCode() == vbat.GetNetCode() and r1x_ > s5x and \
        s5y > r1y_ + 1.0 and r12x > r1x_ + 4.0 and abs(r12y - yv) < 1.0 and abs(r1y_ - yv) < 0.5, \
        "Q5 / R30 / R12 placement changed"
    v5 = (r1x_, r1y_ + 0.69)                                         # below R30's VBAT pad, right of Q5's source
    rv = (r12x - 0.95, r12y)
    for x, y in (v5, rv):
        VIA(b, x, y, vbat, 0.5, 0.25)
    T(b, [qv[2], (r1x_, yv), v5], 0.3, vbat, pcbnew.In1_Cu)
    T(b, [(r1x_, yv), (rv[0] - (rv[1] - yv), yv), rv], 0.3, vbat, pcbnew.In1_Cu)
    T(b, [v5, (r1x_, r1y_)], 0.3, vbat)
    T(b, [v5, (s5x + 0.15, s5y - 0.45)], 0.3, vbat)
    T(b, [rv, (r12x, r12y)], 0.3, vbat)
    # ---- the reversed-cell detector by hand: Q6's drain through R32 to Q5's gate and R30, so Freerouting
    # cannot run that node out along J3 pin 1
    dqx, dqy, dqn = pad_xy(b, "Q6", "3")
    p1x, p1y, p1n = pad_xy(b, "R32", "1")
    p2x, p2y, rdn = pad_xy(b, "R32", "2")
    r2x_, r2y_, r2n = pad_xy(b, "R30", "2")
    g5x, g5y, g5n = pad_xy(b, "Q5", "1")
    assert p1n.GetNetCode() == dqn.GetNetCode() and g5n.GetNetCode() == rdn.GetNetCode() == r2n.GetNetCode() and \
        g5x < p2x < p1x < r2x_ < dqx and p1y < r2y_ < g5y and abs(dqy - r2y_ - 0.56) < 0.2, \
        "R32 / R30 / Q6 / Q5 placement changed"
    T(b, [(dqx, dqy), (dqx, dqy - 0.9), (dqx - 0.45, dqy - 1.35), (p1x, dqy - 1.35), (p1x, p1y)], 0.2, dqn)
    T(b, [(p2x, p2y), (p2x, r2y_), (r2x_, r2y_)], 0.2, rdn)
    T(b, [(p2x, r2y_), (p2x, 58.4), (g5x, 58.4 + (p2x - g5x)), (g5x, g5y)], 0.2, rdn)
    # ---- BAT_P: Q4's drain straight up to J3 pin 1, 1.0 mm (the cell current)
    T(b, [(dx4 + 0.36, dy4), (dx4 + 0.36, 57.95), (j1x, 57.95 - (j1x - dx4 - 0.36)), (j1x, j1y)], 1.0, batp)
    # ---- U1 PGOOD (top-row pin, boxed in by C3 / C4 and the EN / VSS escapes): a stub up to a via at the top
    # strip; Freerouting joins R10 and J2 pin 33 to it on the inner layers
    pgx, pgy, pgn = pad_xy(b, "U1", "7")
    T(b, [(pgx, pgy), (pgx, 51.0)], 0.15, pgn)
    VIA(b, pgx, 51.0, pgn, 0.5, 0.25)
    # ---- the EN pull-ups R5 / R6 to VBUS (south of the charger, boxed in by R7 / R10): joined, then east and up to
    # the VBUS run at y 58.7
    r5x, r5y, _ = pad_xy(b, "R5", "1")
    r6x, r6y, _ = pad_xy(b, "R6", "1")
    assert abs(r5y - r6y) < 0.01 and r6x > r5x
    T(b, [(r5x, r5y), (r6x, r6y), (r6x, r6y + 0.8), (c1x + 2.6, r6y + 0.8), (c1x + 2.6, yb)], 0.25, vbus)
    # ---- SW1 pin 3 (VSYS) to the VSYS run on F.Cu (a via beside the pin)
    s3x, s3y, _ = pad_xy(b, "SW1", "3")
    VIA(b, s3x - 1.45, s3y, vsys, 0.5, 0.25)
    T(b, [(s3x, s3y), (s3x - 1.45, s3y)], 0.4, vsys)
    T(b, [(s3x - 1.45, s3y), (s3x - 1.45, yl + 0.6), (xr, yl - 0.4)], 0.4, vsys, F)
    # ---- the cell's minus lead: J3 pin 2 -> Q2 pin 1 (S1; Q2 turned 270, S1 / D / S2 on its top row), 0.8 mm. The
    # DW01A's VSS (U2 pin 6) has its own track to Q2 pin 1, on In1, so its over-current sense sees only the switches
    # (a rerun of Freerouting could have tapped J3 pin 2 instead: about 5 % of the 150 mV threshold), and a short one to C5
    n2x, n2y, batn = pad_xy(b, "J3", "2")
    q1x, q1y, qn1 = pad_xy(b, "Q2", "1")
    assert qn1.GetNetCode() == batn.GetNetCode() and q1x < n2x and q1y > n2y + 2.5, ("Q2 placement changed", q1x, q1y)
    T(b, [(n2x, n2y), (n2x, 57.5), (q1x, 57.5 + (n2x - q1x)), (q1x, q1y)], 0.8, batn)
    u6x, u6y, un6 = pad_xy(b, "U2", "6")
    c52x, c52y, cn52 = pad_xy(b, "C5", "2")
    assert un6.GetNetCode() == batn.GetNetCode() == cn52.GetNetCode() and c52x > u6x and abs(c52y - u6y) < 0.1 and \
        u6x > q1x + 8.0, "U2 / C5 placement changed"
    kv1, kv2 = (u6x, u6y + 1.0), (q1x - 0.48, q1y + 1.04)          # below U2 pin 6; left of Q2 pin 1, clear of BAT_P
    # R29 and R31, the reversed-cell circuit's two resistors to the cell's minus, join that track too (they carry no
    # current in normal use); with the VSS track in place Freerouting found no way to them. R29 through a via above
    # its pad (the track passes right over it), R31 through a via above its pad and down In1 to the via below U2 pin 6
    # (east of R12 / C5 a B.Cu track would cross the 0.45 mm edge band)
    r29x, r29y, r29n = pad_xy(b, "R29", "2")
    r31x, r31y, r31n = pad_xy(b, "R31", "1")
    assert r29n.GetNetCode() == r31n.GetNetCode() == batn.GetNetCode() and kv2[0] < r29x < kv1[0] and \
        0.4 < r29y - kv1[1] < 0.8 and r31x > kv1[0] + 1.0 and r31y < kv1[1] - 4.0, "R29 / R31 placement changed"
    w29 = (r29x, kv1[1] - 0.33)                                      # 0.31 mm above R29's pad
    w31 = (r31x, r31y - 0.78)                                        # above R31's pad, clear of H2's keep-out
    for x, y in (kv1, kv2, w29, w31):
        VIA(b, x, y, batn, 0.5, 0.25)
    T(b, [(u6x, u6y), kv1], 0.25, batn)
    T(b, [kv1, (r29x, kv1[1]), (kv2[0], kv1[1]), kv2], 0.25, batn, pcbnew.In1_Cu)
    T(b, [kv2, (q1x, q1y + 0.5)], 0.25, batn)
    T(b, [(u6x, u6y), (c52x, c52y)], 0.25, batn)
    T(b, [w29, (r29x, kv1[1])], 0.25, batn, pcbnew.In1_Cu)
    T(b, [w29, (r29x, r29y)], 0.25, batn)
    T(b, [w31, (r31x, r31y)], 0.25, batn)
    T(b, [w31, (r31x, kv1[1] - (r31x - kv1[0])), kv1], 0.25, batn, pcbnew.In1_Cu)
    # ---- two power grounds that need more than one via each (Q2 pin 3 carries the cell current, U5 pin 4 is the
    # boost's switch return): two more vias each, placed from the pads. Q2's: two under its body (between its pad
    # rows, 0.22 mm from them) and one right of pin 3
    gq, gqy, gnd = pad_xy(b, "Q2", "3")
    qa, qb, qc = (gq, gqy + 1.14), (gq - 0.95, gqy + 1.14), (gq + 0.95, gqy - 0.16)
    T(b, [(gq, gqy), qa], 0.4, gnd)
    T(b, [qa, qb], 0.4, gnd)
    T(b, [(gq, gqy), qc], 0.4, gnd)
    gu, guy, _ = pad_xy(b, "U5", "4")
    ua, ub = (gu - 1.1, guy + 0.4), (gu - 1.1, guy + 1.25)
    T(b, [(gu, guy), ua, ub], 0.3, gnd)
    for x, y in (qa, qb, qc, ua, ub):
        VIA(b, x, y, gnd, 0.5, 0.25)
    # ---- U3's supply and comparator input to their capacitors beside it (C7 on VDD, C2 on CC_SUM): short direct
    # tracks between the pin columns (Freerouting left the 0.6 mm VDD hop open on some runs)
    t5x, t5y, vsys3 = pad_xy(b, "U3", "5")
    t4x, t4y, ccs = pad_xy(b, "U3", "4")
    c7x, c7y, _ = pad_xy(b, "C7", "1")
    c2x, c2y, _ = pad_xy(b, "C2", "1")
    assert c7x > t5x and abs(c7y - t5y) < 0.8 and c2x > t4x and abs(c2y - t4y) < 1.0, "U3 / C7 / C2 placement changed"
    T(b, [(c7x, c7y), (t5x, t5y)], 0.3, vsys3)
    T(b, [(c2x, c2y), (t4x, t4y)], 0.2, ccs)
    # ---- e-paper booster switch node: Q3 drain straight down to L2 on B.Cu (it used to hop to In1 and back)
    qx, qy, swe = pad_xy(b, "Q3", "3")
    l2x, l2y, _ = pad_xy(b, "L2", "2")
    assert swe.GetNetname() == "/EPD_SW" and abs(l2x - qx) < 0.6 and l2y > qy
    T(b, [(qx, qy), (qx, l2y - 1.3), (l2x, l2y)], 0.5, swe)
    # and on to C14 and D2 by hand (Freerouting can loop the branch out over the RF module, x < 90, which makes the
    # node 24 mm long): 45 degrees up to C14 pin 1, then 45
    # degrees on to D2 pin 2, past D2's other pad
    d2x, d2y, dn2 = pad_xy(b, "D2", "2")
    c14x, c14y, cn14 = pad_xy(b, "C14", "1")
    k = c14y - d2y
    assert dn2.GetNetCode() == swe.GetNetCode() == cn14.GetNetCode() and d2y < qy - 5 and c14x > qx + 2 and \
        c14y < qy and abs((c14x - d2x) - k) < 0.2, "Q3 / D2 / C14 placement changed"
    T(b, [(qx, qy), (qx, qy - 0.16), (qx + 0.46, qy - 0.62), (c14x, c14y)], 0.3, swe)
    T(b, [(c14x, c14y), (d2x + k, c14y), (d2x, d2y)], 0.3, swe)


def step_plane():
    b = pcbnew.LoadBoard(PCB)
    have = zones_by_name(b)
    if "GND_In2" not in have:
        zone(b, pcbnew.In2_Cu, b.FindNet("GND"), 0.25, "GND_In2")
    preroute(b)
    # MAX17048: CTG, GND and QSTRT are all ground; join them to the exposed pad under the package so the ones with
    # no room for a fan-out via of their own are still solidly grounded
    ex, ey, gndn = pad_xy(b, "U4", "9")
    for num in ("1", "4", "6"):
        px, py, _ = pad_xy(b, "U4", num)
        # straight in along the pin's own row to the pad's centre line, then along it into the exposed pad (never
        # along the pin column, which would cross the VBAT pins 2 / 3)
        for a, c in (((px, py), (ex, py)), ((ex, py), (ex, ey))):
            if a == c:
                continue
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(pcbnew.VECTOR2I(MM(a[0]), MM(a[1]))); t.SetEnd(pcbnew.VECTOR2I(MM(c[0]), MM(c[1])))
            t.SetWidth(MM(0.15)); t.SetLayer(pcbnew.B_Cu); t.SetNet(gndn); t.SetLocked(True)
            b.Add(t)
    made, failed, short = fanout_gnd(b)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    save(b)
    os.makedirs(RDIR, exist_ok=True)
    shutil.copyfile(PCB, PRE)
    print("plane: In2.Cu GND zone filled; %d GND fan-out vias; short of sites: %s" % (made, failed or "none"))
    if short:
        print("plane: power grounds short of their vias: %s" % short)
        sys.exit(4)


def step_dsn():
    os.makedirs(RDIR, exist_ok=True)
    b = pcbnew.LoadBoard(PCB)
    ok = pcbnew.ExportSpecctraDSN(b, DSN)
    assert ok and os.path.exists(DSN), "DSN export failed"
    # In2.Cu is the solid GND plane (next to B.Cu, where every part sits). Every GND pad already has its fan-out via
    # (step_plane), so the layer can be marked "power": Freerouting then routes nothing on it. (Left as "signal" it put
    # 470 mm of tracks on the plane layer; a wire_keepout blocked all vias; an autoroute_settings block stopped the
    # DSN parser.)
    s = open(DSN, encoding="utf-8").read()
    s2 = s.replace("(layer In2.Cu\n      (type signal)", "(layer In2.Cu\n      (type power)")
    assert s2 != s, "In2.Cu layer entry not found in the DSN"
    open(DSN, "w", encoding="utf-8").write(s2)
    print("dsn:", DSN, os.path.getsize(DSN), "bytes; In2.Cu marked as a power layer")


def step_freeroute(passes=30):
    assert FR_JAR and os.path.exists(FR_JAR), "set FREEROUTING_JAR to the Freerouting 2.5 JAR"
    if os.path.exists(SES):
        os.replace(SES, SES + ".prev")
    t = time.time()
    r = subprocess.run([JAVA, "-Djava.awt.headless=true", "-jar", FR_JAR, "--gui.enabled=false", "-de", DSN, "-do", SES,
                        "--router.autorouter.max_passes=%d" % passes], capture_output=True, text=True, timeout=1800)
    open(os.path.join(RDIR, "freerouting.log"), "w", encoding="utf-8").write(r.stdout + "\n" + r.stderr)
    tail = [l for l in (r.stdout + r.stderr).splitlines() if l.strip()][-12:]
    print("\n".join(tail))
    assert os.path.exists(SES), "Freerouting wrote no SES (rc %d)" % r.returncode
    print("freeroute: %.0f s, rc %d" % (time.time() - t, r.returncode))


def fix_vias(b):
    """The SES import gives every via the drill of its net's class (PWR: 0.3 mm), so the 0.5 mm fan-out vias come
    back as 0.5 / 0.3 (a 0.1 mm ring). Put them back to 0.5 / 0.25 (0.125 mm ring; JLCPCB 4-layer: 0.45 / 0.2)."""
    n = 0
    for t in b.GetTracks():
        if t.GetClass() == "PCB_VIA" and abs(pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) - 0.5) < 0.01:
            n += pcbnew.ToMM(t.GetDrill()) > 0.26
            t.SetDrill(MM(0.25))             # always: the importer's drill can read 0.25 and still be saved as 0.3
    return n


def step_check():
    """Exit code 3 when the routed board still has unconnected items (Freerouting is not deterministic)."""
    b = pcbnew.LoadBoard(PCB)
    b.BuildConnectivity()
    n = b.GetConnectivity().GetUnconnectedCount(False)
    print("check: %d unconnected" % n)
    sys.exit(3 if n else 0)


def step_fixvias():
    b = pcbnew.LoadBoard(PCB)
    n = fix_vias(b)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    save(b)
    print("fixvias: %d vias back to 0.5 / 0.25 mm" % n)


def stitch_gnd(b, region=(51.5, 63.0, 89.5, 106.5), pitch=7.0):
    """GND vias over the RF module (nothing else joins the four ground layers in x 50-90, y 65-107): one per 7 mm
    cell, at the first spot near the cell centre that keeps 0.3 mm from every other-net track and pad on any layer,
    clear of the screw / standoff keep-outs, the module's screw heads and the fiducials."""
    gnd = b.FindNet("GND")
    tracks, vias = [], []
    for tr in b.GetTracks():
        if tr.GetClass() == "PCB_VIA":
            vias.append((pcbnew.ToMM(tr.GetPosition().x), pcbnew.ToMM(tr.GetPosition().y),
                         pcbnew.ToMM(tr.GetWidth(pcbnew.F_Cu)) / 2))
        elif tr.GetNetCode() != gnd.GetNetCode():
            s, e = tr.GetStart(), tr.GetEnd()
            tracks.append(((pcbnew.ToMM(s.x), pcbnew.ToMM(s.y)), (pcbnew.ToMM(e.x), pcbnew.ToMM(e.y)),
                           pcbnew.ToMM(tr.GetWidth()) / 2))
    pads = []                                        # bounding boxes, so a slotted pad's whole hole is inside its box
    for fp in b.GetFootprints():
        big = fp.GetReference().startswith("FID")
        for q in fp.Pads():
            pads.append((bbox(q), 1.2 if big else (0.3 if q.GetNetCode() != gnd.GetNetCode() else 0.2)))
    avoid = [(x, y, 3.3 + 0.6) for x, y in ((53.5, 53.5), (114.5, 53.5), (53.5, 108.5), (114.5, 108.5))]
    avoid += [(x, y, 2.5) for x, y in ((53.5, 59.0), (86.5, 59.0), (53.5, 92.0), (86.5, 92.0))]   # module screws

    def seg_d(pt, a, c):
        dx, dy = c[0] - a[0], c[1] - a[1]
        L2 = dx * dx + dy * dy
        u = 0 if L2 == 0 else max(0, min(1, ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / L2))
        return ((pt[0] - a[0] - u * dx) ** 2 + (pt[1] - a[1] - u * dy) ** 2) ** 0.5

    VR = 0.25
    made = []
    nx = int((region[2] - region[0]) // pitch) + 1
    ny = int((region[3] - region[1]) // pitch) + 1
    for i in range(nx):
        for j in range(ny):
            cx, cy = region[0] + (i + 0.5) * pitch, region[1] + (j + 0.5) * pitch
            if cx > region[2] or cy > region[3]:
                continue
            spots = [(cx, cy)] + [(cx + dx, cy + dy) for r in (0.8, 1.6, 2.4) for dx, dy in
                                  ((r, 0), (-r, 0), (0, r), (0, -r), (r, r), (-r, r), (r, -r), (-r, -r))]
            for vx, vy in spots:
                if not (region[0] <= vx <= region[2] and region[1] <= vy <= region[3]):
                    continue
                if any(((vx - x) ** 2 + (vy - y) ** 2) ** 0.5 < r for x, y, r in avoid):
                    continue
                if any(dist_pt_box(vx, vy, ob) < VR + m for ob, m in pads):
                    continue
                if any(seg_d((vx, vy), a, c) < hw + VR + 0.3 for a, c, hw in tracks):
                    continue
                if any(((vx - x) ** 2 + (vy - y) ** 2) ** 0.5 < VR + r + 0.4 for x, y, r in vias + made):
                    continue
                made.append((vx, vy, VR))
                v = pcbnew.PCB_VIA(b)
                v.SetPosition(pcbnew.VECTOR2I(MM(vx), MM(vy))); v.SetViaType(pcbnew.VIATYPE_THROUGH)
                v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu); v.SetWidth(MM(0.5)); v.SetDrill(MM(0.25)); v.SetNet(gnd)
                b.Add(v)
                break
    return len(made)


def step_import():
    b = pcbnew.LoadBoard(PCB)
    ok = pcbnew.ImportSpecctraSES(b, SES)
    assert ok, "SES import failed"
    nfix = fix_vias(b)
    nst = stitch_gnd(b)
    have = zones_by_name(b)
    gnd = b.FindNet("GND")
    for layer, name in ((pcbnew.F_Cu, "GND_F"), (pcbnew.In1_Cu, "GND_In1"), (pcbnew.B_Cu, "GND_B")):
        if name not in have:
            zone(b, layer, gnd, 0.25, name)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    save(b)
    ntr = len([t for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"])
    nvia = len([t for t in b.GetTracks() if t.GetClass() == "PCB_VIA"])
    print("import: %d track segments, %d vias (%d drills back to 0.25 mm, %d GND stitching vias over the module), "
          "pours filled" % (ntr, nvia, nfix, nst))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what == "all":
        rc = subprocess.call([sys.executable, __file__, "plane"])
        if rc:
            sys.exit(rc)
        tries = 2                            # a second attempt in case Freerouting differs on the same input
        for attempt in range(1, tries + 1):
            for w in ("dsn", "freeroute", "import", "check"):
                rc = subprocess.call([sys.executable, __file__, w])
                if rc:
                    break
            if rc == 0:
                print("route: complete on attempt %d" % attempt)
                sys.exit(0)
            if rc != 3:
                sys.exit(rc)
            if attempt < tries:
                shutil.copyfile(PRE, PCB)    # back to the pre-routed board and route again
        print("route: still unconnected after %d attempts (the last result is kept)" % tries)
        sys.exit(3)
    {"plane": step_plane, "dsn": step_dsn, "freeroute": step_freeroute, "import": step_import,
     "fixvias": step_fixvias, "check": step_check}[what]()
