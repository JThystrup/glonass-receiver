#!/usr/bin/env python3
"""Project footprints for the battery + e-paper top board, written through KiCad's own pcbnew serializer.

    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" gen_footprints.py

  BXCONN_FC-05B24P21H20     24-pin 0.5 mm FPC connector, back-flip, contacts on both faces (BXCONN drawing
                            FC-05BNP21H20, LCSC C23398820). Land pattern from the drawing: 0.30 x 1.50 mm pads
                            (pitch 0.50), two 1.50 x 2.50 mm tabs whose outer edge is 2.45 mm beyond the end pad
                            centres and whose far edge is 5.10 mm from the pad tips. The cable enters on the side
                            away from the pads (top in this view). Pad 1 is the left end.
  SW_SPDT_SHOUHAN_MSK12C02  right-angle SMD slide switch (SHOU HAN MSK12C02, LCSC C431540): three signal pads
                            (3 / 2 / 1 at x = -2.25 / -0.75 / +2.25 mm), four tabs, two 0.85 mm holes 3 mm apart for
                            the locating pegs. The knob sticks out of the body edge at -y, 2.85 mm from the hole line.
                            The maker's mounting drawing (Shouhan MSK12C02 spec, page 1, read 2026-11-21) puts the
                            0.6 x 1.3 mm signal pads 1.3-2.6 mm from the hole line and the 1.05 x 0.7 mm tabs at
                            (+-3.675, +-1.1); JLCPCB's own footprint (EasyEDA) has the signal pads 2.25 mm out and
                            1.2 x 0.7 mm tabs at (+-3.6, +-1.15). The pads cover both: signal pads 0.6 x 1.6 mm centred
                            2.1 mm from the hole line, tabs 1.2 x 0.75 mm centred (+-3.6, +-1.125). The maker's circuit
                            diagram: with the knob toward pin 3 the slider joins pins 3 and 2 (here: ON).
  LED_LiteOn_LTST-S270KRKT  side-looking LED (Lite-On data sheet, "Suggest Soldering Pad Dimensions"): two
                            1.1 x 1.1 mm pads, 0.9 mm gap. Pad 1 = cathode; the lens faces -y.
  VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_AxisVias   KiCad's VQFN-16 3 x 3 (BQ24074RGT), with the four 0.2 mm
                            thermal vias moved onto the exposed pad's axes (+-0.59 mm) and four 0.6 mm paste windows
                            in the quadrants (51 % of the pad), so no paste sits over a via hole. KiCad's own
                            ..._ThermalVias version puts each via under a paste window, where solder wicks away.
  USB_C_Receptacle_HRO_TYPE-C-31-M-12   KiCad's footprint for the HRO receptacle (J1) with a 3D body that exists
                            (KiCad 10.0.4 ships no STEP for it) and the silk at the open end trimmed: the receptacle
                            front overhangs this board's top edge by about 0.5 mm, so the library's front silk line
                            (0.7 mm outside the edge) is dropped and the side lines end at y 2.9, 0.3 mm inside it.
  PinSocket_2x20_P2.54mm_Vertical_Drill1.1mm   KiCad's 2 x 20 socket (J2) with 1.1 mm holes (KiCad: 1.0), as in
                            JLCPCB's own footprint for the part (C5124634, read 2026-11-21): a hole can come out
                            0.08 mm small, and a 0.64 mm square tail is 0.9 mm across the corners.
  JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal_Drill0.85mm   KiCad's S2B-PH-K (J3) with 0.85 mm holes (KiCad: 0.75) as
                            in JLCPCB's footprint (C173752: 0.85 mm holes, 1.4-1.5 mm pads); pads 1.4 x 1.75 mm.
Origins: FPC connector at the pad row centre, switch at the centre of the two holes, LED at the pad centre.
3D models: simple boxes from gen_3dmodels.py (kicad/3dmodels/); the VQFN uses KiCad's WQFN-16 model (the VQFN-16 STEP
is missing from KiCad 10.0.4).
"""
import os
import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.abspath(os.path.join(HERE, "..", "kicad", "glonass_bms.pretty"))
MM = pcbnew.FromMM
_KEEP = []          # items removed from a footprint: keep them referenced (KiCad 10 SWIG breaks when they are collected)


def V(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


def layerset(*layers):
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    return ls


def new_fp(name, descr, attrs, ref_xy, val_xy):
    fp = pcbnew.FOOTPRINT(None)
    fp.SetFPID(pcbnew.LIB_ID("glonass_bms", name))
    fp.SetLibDescription(descr)
    fp.SetAttributes(attrs)
    for field, text, (x, y), layer in ((fp.Reference(), "REF**", ref_xy, pcbnew.F_SilkS),
                                       (fp.Value(), name, val_xy, pcbnew.F_Fab)):
        field.SetText(text); field.SetPosition(V(x, y)); field.SetLayer(layer)
        field.SetTextSize(V(0.8, 0.8)); field.SetTextThickness(MM(0.12))
    t = pcbnew.PCB_TEXT(fp)
    t.SetText("${REFERENCE}"); t.SetPosition(V(0, 0)); t.SetLayer(pcbnew.F_Fab)
    t.SetTextSize(V(0.5, 0.5)); t.SetTextThickness(MM(0.08))
    fp.Add(t)
    return fp


def line(fp, layer, a, b, w=0.15):            # 0.15 mm: JLCPCB's minimum silk stroke
    s = pcbnew.PCB_SHAPE(fp)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(*a)); s.SetEnd(V(*b)); s.SetLayer(layer); s.SetWidth(MM(w))
    fp.Add(s)


def rect(fp, layer, a, b, w=0.05):
    s = pcbnew.PCB_SHAPE(fp)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V(*a)); s.SetEnd(V(*b)); s.SetLayer(layer); s.SetWidth(MM(w)); s.SetFilled(False)
    fp.Add(s)


def smd(fp, num, x, y, w, h, shape=pcbnew.PAD_SHAPE_ROUNDRECT):
    p = pcbnew.PAD(fp)
    p.SetNumber(num)
    p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    p.SetShape(shape)
    if shape == pcbnew.PAD_SHAPE_ROUNDRECT:
        p.SetRoundRectRadiusRatio(0.25)
    p.SetSize(V(w, h))
    p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask, pcbnew.F_Paste))
    fp.Add(p)
    p.SetFPRelativePosition(V(x, y))
    return p


def npth(fp, x, y, d):
    p = pcbnew.PAD(fp)
    p.SetNumber("")
    p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
    p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
    p.SetSize(V(d, d)); p.SetDrillSize(V(d, d))
    p.SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.B_Cu, pcbnew.F_Mask, pcbnew.B_Mask))
    fp.Add(p)
    p.SetFPRelativePosition(V(x, y))


def model(fp, path):
    m = pcbnew.FP_3DMODEL()
    m.m_Filename = path
    fp.Add3DModel(m)


def save(fp):
    os.makedirs(LIB, exist_ok=True)
    # the path guess fails on an empty .pretty folder, so ask for the KiCad s-expression plugin directly
    pcbnew.PCB_IO_MGR.FindPlugin(pcbnew.PCB_IO_MGR.KICAD_SEXP).FootprintSave(LIB, fp)
    print("wrote", fp.GetFPID().GetLibItemName())


def fpc24():
    n, pitch = 24, 0.5
    half = (n - 1) * pitch / 2                         # 5.75: end pad centres
    fp = new_fp("BXCONN_FC-05B24P21H20",
                "BXCONN FC-05B24P21H20, 24-pin 0.5 mm FPC connector, back-flip, contacts on both faces, 2.0 mm "
                "high. Land pattern from drawing FC-05BNP21H20. Cable enters at -y (away from the pads).",
                pcbnew.FP_SMD, (0, 2.0), (0, -6.2))
    for i in range(n):
        smd(fp, str(i + 1), -half + i * pitch, 0.0, 0.30, 1.50, pcbnew.PAD_SHAPE_RECT)
    tab_x = half + 2.45 - 0.75                         # 7.45
    tab_y = 0.75 - 5.10 + 1.25                         # -3.10
    for sx in (-1, 1):
        smd(fp, "", sx * tab_x, tab_y, 1.50, 2.50)
    c = (n + 7) * pitch / 2 + 0.02                     # housing half width 7.77 (dimension C = 15.54)
    rect(fp, pcbnew.F_Fab, (-c, -5.0), (c, 0.0), 0.1)
    rect(fp, pcbnew.F_CrtYd, (-8.5, -5.4), (8.5, 1.05), 0.05)
    line(fp, pcbnew.F_Fab, (-6.3, -5.0), (6.3, -5.0), 0.2)          # cable entry face
    # silk: housing ends clear of the tabs, pin-1 mark beside pad 1
    for sx in (-1, 1):
        line(fp, pcbnew.F_SilkS, (sx * 7.9, -1.6), (sx * 7.9, -0.3))
        line(fp, pcbnew.F_SilkS, (sx * 7.9, -5.1), (sx * 7.9, -4.6))
    line(fp, pcbnew.F_SilkS, (-6.9, -5.1), (6.9, -5.1))
    line(fp, pcbnew.F_SilkS, (-half - 0.45, 0.9), (-half - 0.45, 0.4), 0.15)
    model(fp, "${KIPRJMOD}/3dmodels/BXCONN_FC-05B24P21H20_body.step")
    save(fp)


def msk12c02():
    fp = new_fp("SW_SPDT_SHOUHAN_MSK12C02",
                "SHOU HAN MSK12C02 right-angle SMD slide switch, SPDT (2 = common). Land pattern from the "
                "maker's drawing and JLCPCB's footprint (pads cover both). Knob at -y, 2.85 mm from the hole line, "
                "1.6 mm travel.",
                pcbnew.FP_SMD, (0, 3.6), (0, -4.2))
    for num, x in (("1", 2.25), ("2", -0.75), ("3", -2.25)):
        smd(fp, num, x, 2.1, 0.6, 1.6)
    for sx in (-1, 1):
        for sy in (-1, 1):
            smd(fp, "", sx * 3.6, sy * 1.125, 1.2, 0.75)
        npth(fp, sx * 1.5, 0.0, 0.85)
    rect(fp, pcbnew.F_Fab, (-4.0, -1.4), (4.0, 1.4), 0.1)
    rect(fp, pcbnew.F_Fab, (-1.45, -2.85), (-0.15, -1.4), 0.1)       # knob, position 3-2
    rect(fp, pcbnew.F_CrtYd, (-4.45, -3.1), (4.45, 3.15), 0.05)
    line(fp, pcbnew.F_SilkS, (-2.95, -1.5), (2.95, -1.5))
    line(fp, pcbnew.F_SilkS, (-4.1, -0.5), (-4.1, 0.5))
    line(fp, pcbnew.F_SilkS, (4.1, -0.5), (4.1, 0.5))
    model(fp, "${KIPRJMOD}/3dmodels/SW_SPDT_SHOUHAN_MSK12C02_body.step")
    save(fp)


def ltst_s270():
    fp = new_fp("LED_LiteOn_LTST-S270KRKT",
                "Lite-On LTST-S270KRKT side-looking LED, 1.65 x 0.68 x 0.6 mm body; pads from the data sheet "
                "(1.1 x 1.1 mm, 0.9 mm gap). Pad 1 cathode, lens faces -y.",
                pcbnew.FP_SMD, (0, 1.6), (0, -1.6))
    smd(fp, "1", -1.0, 0.0, 1.1, 1.1)
    smd(fp, "2", 1.0, 0.0, 1.1, 1.1)
    rect(fp, pcbnew.F_Fab, (-0.825, -0.34), (0.825, 0.34), 0.1)
    rect(fp, pcbnew.F_Fab, (-0.6, -0.81), (0.6, -0.34), 0.1)        # lens
    rect(fp, pcbnew.F_CrtYd, (-1.8, -1.05), (1.8, 0.8), 0.05)
    line(fp, pcbnew.F_SilkS, (-1.75, -0.7), (-1.75, 0.7), 0.15)      # cathode side
    model(fp, "${KIPRJMOD}/3dmodels/LED_LiteOn_LTST-S270KRKT_body.step")
    save(fp)


def vqfn16_axis_vias():
    sysfp = os.environ.get("KICAD10_FOOTPRINT_DIR", os.path.join("C:" + os.sep, "Program Files", "KiCad", "10.0", "share", "kicad", "footprints"))
    fp = pcbnew.FootprintLoad(os.path.join(sysfp, "Package_DFN_QFN.pretty"), "VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm")
    assert fp is not None
    name = "VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_AxisVias"
    fp.SetFPID(pcbnew.LIB_ID("glonass_bms", name))
    fp.SetLibDescription("VQFN-16 3 x 3 mm, 0.5 mm pitch, 1.68 mm exposed pad (TI RGT), with four 0.2 mm thermal vias on "
                         "the pad's axes and the paste in four 0.6 mm quadrant windows clear of the vias")
    fp.Value().SetText(name)
    ep = [p for p in fp.Pads() if p.GetNumber() == "17"]
    assert len(ep) == 1, "expected one exposed pad"
    ep[0].SetLayerSet(layerset(pcbnew.F_Cu, pcbnew.F_Mask))      # copper and mask only: paste comes from the windows
    for p in [p for p in fp.Pads() if p.GetNumber() == "" and p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD]:
        _KEEP.append(p); fp.Remove(p)                           # KiCad's own paste windows
    for sx in (-1, 1):
        for sy in (-1, 1):
            a = pcbnew.PAD(fp)
            a.SetNumber(""); a.SetAttribute(pcbnew.PAD_ATTRIB_SMD); a.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT)
            a.SetRoundRectRadiusRatio(0.25); a.SetSize(V(0.6, 0.6)); a.SetLayerSet(layerset(pcbnew.F_Paste))
            fp.Add(a); a.SetFPRelativePosition(V(sx * 0.5, sy * 0.5))
    for x, y in ((0.59, 0.0), (-0.59, 0.0), (0.0, 0.59), (0.0, -0.59)):
        v = pcbnew.PAD(fp)
        v.SetNumber("17"); v.SetAttribute(pcbnew.PAD_ATTRIB_PTH); v.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        v.SetSize(V(0.5, 0.5)); v.SetDrillSize(V(0.2, 0.2)); v.SetLayerSet(pcbnew.LSET.AllCuMask())
        fp.Add(v); v.SetFPRelativePosition(V(x, y))
    fp.Models().clear()
    model(fp, "${KICAD10_3DMODEL_DIR}/Package_DFN_QFN.3dshapes/WQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm.step")
    save(fp)


def usb_c_hro():
    sysfp = os.environ.get("KICAD10_FOOTPRINT_DIR", os.path.join("C:" + os.sep, "Program Files", "KiCad", "10.0", "share", "kicad", "footprints"))
    name = "USB_C_Receptacle_HRO_TYPE-C-31-M-12"
    fp = pcbnew.FootprintLoad(os.path.join(sysfp, "Connector_USB.pretty"), name)
    assert fp is not None
    fp.SetFPID(pcbnew.LIB_ID("glonass_bms", name))
    fp.SetLibDescription(fp.GetLibDescription() + " (project copy: own 3D body, silk trimmed at the open end)")
    yfront, ycut = 3.9, 2.9                    # library silk: front line at y 3.9, side lines from y 2 to 3.9
    fp.Models().clear()
    model(fp, "${KIPRJMOD}/3dmodels/USB_C_HRO_TYPE-C-31-M-12_body.step")
    n = 0
    for g in list(fp.GraphicalItems()):
        if g.GetClass() != "PCB_SHAPE" or g.GetLayer() != pcbnew.F_SilkS:
            continue
        s, e = g.GetStart(), g.GetEnd()
        if abs(pcbnew.ToMM(s.y) - yfront) < 1e-3 and abs(pcbnew.ToMM(e.y) - yfront) < 1e-3:
            _KEEP.append(g); fp.Remove(g); n += 1
        elif abs(pcbnew.ToMM(e.y) - yfront) < 1e-3:
            g.SetEnd(pcbnew.VECTOR2I(e.x, MM(ycut))); n += 1
        elif abs(pcbnew.ToMM(s.y) - yfront) < 1e-3:
            g.SetStart(pcbnew.VECTOR2I(s.x, MM(ycut))); n += 1
    assert n == 3, "HRO silk changed in the library (%d lines touched)" % n
    save(fp)


def redrill(lib, name, newname, drill, pad_size=None, note=""):
    sysfp = os.environ.get("KICAD10_FOOTPRINT_DIR", os.path.join("C:" + os.sep, "Program Files", "KiCad", "10.0", "share", "kicad", "footprints"))
    fp = pcbnew.FootprintLoad(os.path.join(sysfp, lib + ".pretty"), name)
    assert fp is not None, name
    fp.SetFPID(pcbnew.LIB_ID("glonass_bms", newname))
    fp.SetLibDescription(fp.GetLibDescription() + " (project copy: " + note + ")")
    fp.Value().SetText(newname)
    n = 0
    for p in fp.Pads():
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH:
            p.SetDrillSize(V(drill, drill)); n += 1
            if pad_size:
                p.SetSize(V(*pad_size))
    assert n, name
    save(fp)


if __name__ == "__main__":
    usb_c_hro()
    redrill("Connector_PinSocket_2.54mm", "PinSocket_2x20_P2.54mm_Vertical", "PinSocket_2x20_P2.54mm_Vertical_Drill1.1mm",
            1.1, note="1.1 mm holes as in JLCPCB's footprint for C5124634")
    redrill("Connector_JST", "JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal",
            "JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal_Drill0.85mm", 0.85, (1.4, 1.75),
            note="0.85 mm holes, 1.4 x 1.75 mm pads as in JLCPCB's footprint for C173752")
    fpc24()
    msk12c02()
    ltst_s270()
    vqfn16_axis_vias()
