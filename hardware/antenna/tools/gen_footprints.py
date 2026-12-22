#!/usr/bin/env python3
"""Project footprints, written through KiCad's own pcbnew serializer (KiCad 10).

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_footprints.py

  Infineon_PG-TSLP-6-2  BGA725L6 land pattern from the data sheet (rev 3.0, Figure 6, TSLP-6-2-FP V01):
                        0.25 x 0.25 mm pads, 0.4 x 0.4 mm grid, NSMD (here one 0.3 mm opening per pad,
                        which keeps the ground pour out of the openings), 0.25 mm stencil apertures
                        (here 0.22 mm squares, same area).
                        Pin 1 bottom-right in the top view, numbered counter-clockwise.
  FeedProbe_1.3mm       plated hole for the 1.3 mm probe rod on the LNA board (1.5 mm drill: JLCPCB's
                        -0.08 mm hole tolerance still clears the rod), large clearance = antipad.
  GLONASS_Patch_RHCP    the dual-feed square patch, geometry from ../sim/dual_feed_design.json: two feed holes
                        90 degrees apart and a grounded static-bleed via at the centre.
  TTM_C1517J5003AHF     0805 90-degree hybrid that feeds the two probes, from the TTM land pattern.
  Littelfuse_DFN1006-2  0402 DFN land for the SP0402B-ULC-01ETG ESD diode, from the Littelfuse drawing.
"""
import os, json
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, "..", "kicad", "glonass.pretty")
MM = pcbnew.FromMM


def V(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def new_fp(name, descr, attrs):
    fp = pcbnew.FOOTPRINT(None)
    fp.SetFPID(pcbnew.LIB_ID("glonass", name))
    fp.SetLibDescription(descr)
    fp.SetAttributes(attrs)
    return fp


def field_text(field, text, x, y, layer, size, thick):
    field.SetText(text)
    field.SetPosition(V(x, y))
    field.SetLayer(layer)
    field.SetTextSize(V(size, size))
    field.SetTextThickness(MM(thick))


def shape(fp, kind, layer, a, b, width=0.05, filled=False):
    s = pcbnew.PCB_SHAPE(fp)
    s.SetShape(kind)
    if kind == pcbnew.SHAPE_T_CIRCLE:
        s.SetCenter(V(*a)); s.SetEnd(V(*b))
    else:
        s.SetStart(V(*a)); s.SetEnd(V(*b))
    s.SetLayer(layer)
    s.SetWidth(MM(width))
    s.SetFilled(filled)
    fp.Add(s)


def text(fp, s, x, y, layer, size, thick):
    t = pcbnew.PCB_TEXT(fp)
    t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(layer)
    t.SetTextSize(V(size, size)); t.SetTextThickness(MM(thick))
    fp.Add(t)


def layerset(*layers):
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    return ls


def save(fp):
    os.makedirs(LIB, exist_ok=True)
    pcbnew.FootprintSave(LIB, fp)
    print("wrote", fp.GetFPID().GetLibItemName())


# ---------------------------------------------------------------- Infineon PG-TSLP-6-2 (BGA725L6)
def tslp_6_2():
    fp = new_fp("Infineon_PG-TSLP-6-2",
                "Infineon PG-TSLP-6-2, 0.7 x 1.1 mm, 0.4 mm pitch, NSMD. Land pattern TSLP-6-2-FP V01 "
                "(BGA725L6 data sheet rev 3.0, Figure 6); mask opened 0.025 mm per pad (0.1 mm webs)", pcbnew.FP_SMD)
    field_text(fp.Reference(), "REF**", 0, -1.25, pcbnew.F_SilkS, 0.6, 0.1)
    field_text(fp.Value(), "PG-TSLP-6-2", 0, 1.3, pcbnew.F_Fab, 0.4, 0.06)
    text(fp, "${REFERENCE}", 0, 0, pcbnew.F_Fab, 0.25, 0.04)
    # top view, KiCad y down: pin 1 bottom-right, 2 right-middle, 3 top-right, 4 top-left, 5 left-middle, 6 bottom-left
    pos = {1: (0.2, 0.4), 2: (0.2, 0.0), 3: (0.2, -0.4), 4: (-0.2, -0.4), 5: (-0.2, 0.0), 6: (-0.2, 0.4)}
    for n, (x, y) in pos.items():
        p = pcbnew.PAD(fp)
        p.SetNumber(str(n))
        p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetShape(pcbnew.PAD_SHAPE_RECT)
        p.SetSize(V(0.25, 0.25))
        p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask, pcbnew.F_Paste))
        p.SetLocalSolderPasteMargin(MM(-0.015))
        p.SetLocalSolderMaskMargin(MM(0.025))      # NSMD: 0.3 mm openings, 0.1 mm mask webs
        fp.Add(p)
        p.SetFPRelativePosition(V(x, y))
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_Fab, (-0.35, -0.55), (0.35, 0.55), width=0.05)
    shape(fp, pcbnew.SHAPE_T_SEGMENT, pcbnew.F_Fab, (0.15, 0.55), (0.35, 0.35), width=0.05)      # pin-1 corner
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_CrtYd, (-0.6, -0.8), (0.6, 0.8), width=0.05)
    # pin-1 dot, 0.3 mm filled (JLCPCB prints silk from 0.15 mm), right of pin 1 and clear of the neighbours' pads
    shape(fp, pcbnew.SHAPE_T_CIRCLE, pcbnew.F_SilkS, (0.6, 0.55), (0.75, 0.55), width=0.0, filled=True)
    save(fp)


# ---------------------------------------------------------------- probe feed on the LNA board
def feed_probe():
    fp = new_fp("FeedProbe_1.3mm",
                "Patch probe feed: 1.3 mm rod in a 1.5 mm plated hole, soldered on the component side. "
                "1.4 mm clearance makes the ground antipad (4.3 mm on the inner layers).",
                pcbnew.FP_THROUGH_HOLE | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    field_text(fp.Reference(), "REF**", 0, -3.0, pcbnew.F_SilkS, 1.0, 0.15)
    field_text(fp.Value(), "FEED", 0, 3.0, pcbnew.F_Fab, 0.6, 0.1)
    p = pcbnew.PAD(fp)
    p.SetNumber("1")
    p.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
    p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    p.SetSize(V(2.3, 2.3))
    p.SetDrillSize(V(1.5, 1.5))
    ls = pcbnew.LSET.AllCuMask()
    ls.AddLayer(pcbnew.F_Mask)          # B side faces the patch-board ground: keep it under mask
    p.SetLayerSet(ls)
    p.SetUnconnectedLayerMode(pcbnew.UNCONNECTED_LAYER_MODE_REMOVE_EXCEPT_START_AND_END)
    p.SetLocalClearance(MM(1.4))
    p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_NONE)
    fp.Add(p)
    shape(fp, pcbnew.SHAPE_T_CIRCLE, pcbnew.F_CrtYd, (0, 0), (1.45, 0), width=0.05)
    shape(fp, pcbnew.SHAPE_T_CIRCLE, pcbnew.F_Fab, (0, 0), (0.65, 0), width=0.05)
    save(fp)


# ---------------------------------------------------------------- RHCP dual-feed square patch
def patch():
    dual = json.load(open(os.path.join(HERE, "..", "sim", "dual_feed_design.json")))
    a = round(dual["a"] * 1e3, 2); d = round(dual["d"] * 1e3, 2)
    s = a / 2
    fp = new_fp("GLONASS_Patch_RHCP",
                f"Dual-feed square patch, GLONASS L1 1601.7 MHz, RO4350B 1.524 mm. a={a} mm, feeds {d} mm from centre: "
                f"X feed at (-d, 0), Y feed at (0, +d) in this (top) view, fed through a 90-degree hybrid for RHCP. "
                f"Grounded static-bleed via at the centre", pcbnew.FP_SMD | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
    field_text(fp.Reference(), "REF**", 0, -s - 3, pcbnew.F_SilkS, 1.5, 0.2)
    field_text(fp.Value(), f"GLONASS L1 RHCP dual feed a={a} d={d}", 0, s + 3.5, pcbnew.F_SilkS, 1.2, 0.15)
    text(fp, "side a -0.2 mm (0.1 mm off every edge) = +6.5 MHz", 0, s + 5.5, pcbnew.F_SilkS, 1.0, 0.15)
    poly = pcbnew.VECTOR_VECTOR2I()
    for x, y in [(-s, -s), (s, -s), (s, s), (-s, s)]:
        poly.append(V(x + d, y))                       # pad-relative: the custom pad is anchored on the X feed
    p = pcbnew.PAD(fp)
    p.SetNumber("1")
    p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    p.SetShape(pcbnew.PAD_SHAPE_CUSTOM)
    p.SetAnchorPadShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_CIRCLE)
    p.SetSize(V(1.9, 1.9))
    p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask))
    p.AddPrimitivePoly(pcbnew.F_Cu, poly, 0, True)
    p.SetLocalSolderMaskMargin(MM(0.5))   # mask opened 0.5 mm past the copper: registration never puts mask on
                                          # the radiating edges, and an edge trim stays in bare copper
    fp.Add(p)
    p.SetFPRelativePosition(V(-d, 0))
    # both feed holes belong to the patch copper (pad 1); each gets its own antipad in the ground plane
    for (x, y) in ((-d, 0), (0, d)):
        h = pcbnew.PAD(fp)
        h.SetNumber("1")
        h.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        h.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        h.SetSize(V(2.3, 2.3))
        h.SetDrillSize(V(1.5, 1.5))
        ls = pcbnew.LSET.AllCuMask()
        ls.AddLayer(pcbnew.F_Mask)
        h.SetLayerSet(ls)
        h.SetUnconnectedLayerMode(pcbnew.UNCONNECTED_LAYER_MODE_REMOVE_EXCEPT_START_AND_END)
        h.SetLocalClearance(MM(1.0))
        h.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_NONE)
        fp.Add(h)
        h.SetFPRelativePosition(V(x, y))
    # static bleed: a plated via at the patch centre to the ground plane. The centre is a field null of both
    # linear modes (TM10 and TM01), so it leaves the radiating modes alone and DC-grounds the patch. Pad 2 takes
    # the board's GND net; the net tie lets the patch (pad 1) and the via share copper.
    g = pcbnew.PAD(fp)
    g.SetNumber("2")
    g.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
    g.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    g.SetSize(V(1.0, 1.0))
    g.SetDrillSize(V(0.5, 0.5))
    ls = pcbnew.LSET.AllCuMask()
    ls.AddLayer(pcbnew.F_Mask)
    g.SetLayerSet(ls)
    g.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    fp.Add(g)
    g.SetFPRelativePosition(V(0, 0))
    fp.AddNetTiePadGroup("1, 2")
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_CrtYd, (-s - 1, -s - 1), (s + 1, s + 1), width=0.05)
    save(fp)
    return a, d


# ---------------------------------------------------------------- TTM C1517J5003AHF 0805 90-degree hybrid
def c1517():
    fp = new_fp("TTM_C1517J5003AHF",
                "TTM (Anaren) Xinger C1517J5003AHF, 0805 3 dB 90-degree hybrid, 1500-1700 MHz. Land pattern from the "
                "data sheet (rev F, p.5): 0.35 x 0.33 mm pads, 0.65 mm pitch, 0.99 mm row pitch, 0.05 mm mask clearance. "
                "Top view: pin 1 top-right, 3 top-left, 4 bottom-left, 6 bottom-right, 2 / 5 ground", pcbnew.FP_SMD)
    field_text(fp.Reference(), "REF**", 0, -1.4, pcbnew.F_SilkS, 0.5, 0.08)
    field_text(fp.Value(), "C1517J5003AHF", 0, 1.4, pcbnew.F_Fab, 0.3, 0.05)
    text(fp, "${REFERENCE}", 0, 0, pcbnew.F_Fab, 0.3, 0.05)
    # top view (KiCad y down), from the bottom-view outline mirrored left-right
    pos = {1: (0.65, -0.495), 2: (0.0, -0.495), 3: (-0.65, -0.495), 4: (-0.65, 0.495), 5: (0.0, 0.495), 6: (0.65, 0.495)}
    for n, (x, y) in pos.items():
        p = pcbnew.PAD(fp)
        p.SetNumber(str(n))
        p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetShape(pcbnew.PAD_SHAPE_RECT)
        p.SetSize(V(0.35, 0.33))
        p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask, pcbnew.F_Paste))
        p.SetLocalSolderMaskMargin(MM(0.05))
        fp.Add(p)
        p.SetFPRelativePosition(V(x, y))
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_Fab, (-1.02, -0.645), (1.02, 0.645), width=0.05)
    shape(fp, pcbnew.SHAPE_T_CIRCLE, pcbnew.F_Fab, (0.75, 0.0), (0.85, 0.0), width=0.05)        # orientation marker
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_CrtYd, (-1.27, -0.9), (1.27, 0.9), width=0.05)
    shape(fp, pcbnew.SHAPE_T_CIRCLE, pcbnew.F_SilkS, (1.25, -0.85), (1.40, -0.85), width=0.0, filled=True)  # pin 1, 0.3 mm
    save(fp)


# ---------------------------------------------------------------- Littelfuse 0402 DFN (SP0402B-ULC-01ETG)
def dfn1006_2():
    fp = new_fp("Littelfuse_DFN1006-2",
                "Littelfuse 0402 DFN (1.0 x 0.6 mm), e.g. SP0402B-ULC-01ETG. Soldering pattern from the Ultra Low "
                "Capacitance Discrete TVS Series data sheet (rev 08/22/19, p.4): 0.35 x 0.60 mm pads, 1.00 mm overall",
                pcbnew.FP_SMD)
    field_text(fp.Reference(), "REF**", 0, -0.9, pcbnew.F_SilkS, 0.5, 0.08)
    field_text(fp.Value(), "DFN1006-2", 0, 0.9, pcbnew.F_Fab, 0.3, 0.05)
    text(fp, "${REFERENCE}", 0, 0, pcbnew.F_Fab, 0.2, 0.03)
    for n, x in (("1", -0.325), ("2", 0.325)):
        p = pcbnew.PAD(fp)
        p.SetNumber(n)
        p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        p.SetShape(pcbnew.PAD_SHAPE_RECT)
        p.SetSize(V(0.35, 0.60))
        p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask, pcbnew.F_Paste))
        fp.Add(p)
        p.SetFPRelativePosition(V(x, 0))
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_Fab, (-0.5, -0.3), (0.5, 0.3), width=0.05)
    shape(fp, pcbnew.SHAPE_T_RECT, pcbnew.F_CrtYd, (-0.7, -0.5), (0.7, 0.5), width=0.05)
    save(fp)


if __name__ == "__main__":
    tslp_6_2()
    feed_probe()
    dfn1006_2()
    c1517()
    print("patch a d =", patch())
