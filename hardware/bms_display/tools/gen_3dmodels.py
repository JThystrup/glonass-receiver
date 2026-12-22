#!/usr/bin/env python3
"""Simple 3D body models (STEP) for the parts whose KiCad footprint has no model in KiCad 10.0.4.

    "C:\\Program Files\\FreeCAD 1.1\\bin\\python.exe" gen_3dmodels.py      writes ../kicad/3dmodels/*.step

Boxes at the makers' outline sizes, in KiCad footprint coordinates (x right, y up = -y of the footprint, z up from the
board), good enough for enclosure and stack clearance checks, not for rendering:
  USB_C_HRO_TYPE-C-31-M-12_body     8.94 x 7.30 x 3.26 mm (KiCad footprint's F.Fab outline; height from the HRO drawing)
  BXCONN_FC-05B24P21H20_body        15.54 x 5.0 x 2.0 mm ("H20" = 2.0 mm high), cable entry at footprint -y
  SW_SPDT_SHOUHAN_MSK12C02_body     8.0 x 2.8 x 1.4 mm body + 1.3 x 1.45 x 1.0 mm knob at -y, drawn in the pin-3 (ON) position
  LED_LiteOn_LTST-S270KRKT_body     1.65 x 0.68 x 0.60 mm body + 1.2 x 0.47 mm lens at -y (Lite-On drawing)
"""
import os, sys
sys.path.append(r"C:\Program Files\FreeCAD 1.1\lib")
sys.path.append(r"C:\Program Files\FreeCAD 1.1\bin")
import FreeCAD, Part

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "kicad", "3dmodels"))


def box(x0, y0, x1, y1, z0, z1):
    """A box between footprint coordinates (x, y down) and heights z; returned in model coordinates (y up)."""
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, FreeCAD.Vector(x0, -y1, z0))


def write(name, shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    path = os.path.join(OUT, name + ".step")
    s.exportStep(path)
    print("wrote", path, "volume %.2f mm3" % s.Volume)


def main():
    os.makedirs(OUT, exist_ok=True)
    write("USB_C_HRO_TYPE-C-31-M-12_body", [box(-4.47, -3.65, 4.47, 3.65, 0.0, 3.26)])
    c = 7.77                                     # housing half width (gen_footprints.py, drawing dimension C)
    write("BXCONN_FC-05B24P21H20_body", [box(-c, -5.0, c, 0.0, 0.0, 2.0)])
    write("SW_SPDT_SHOUHAN_MSK12C02_body", [box(-4.0, -1.4, 4.0, 1.4, 0.0, 1.4),
                                            box(-1.45, -2.85, -0.15, -1.4, 0.2, 1.2)])
    write("LED_LiteOn_LTST-S270KRKT_body", [box(-0.825, -0.34, 0.825, 0.34, 0.0, 0.6),
                                            box(-0.6, -0.81, 0.6, -0.34, 0.0, 0.6)])


main()
