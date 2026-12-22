#!/usr/bin/env python3
"""Generate the LNA-board schematic (KiCad 10) for the GLONASS L1 active antenna.

    python gen_schematic.py          (any Python 3; reads the KiCad 10 symbol libraries)

Writes ../kicad/glonass_lna.kicad_sch. The project symbols (BGA725L6, SAW_1109_5) live in
../kicad/glonass.kicad_sym and are copied into the sheet's symbol cache unchanged. The sheet is
drawn wired: signal left to right along one row, supplies above, bias tee and LDO lower right.
PARTS below is the bill of materials; gen_pcb.py takes the nets from KiCad's own netlist export.
"""
import os, sys, uuid, copy
sys.path.insert(0, os.path.dirname(__file__))
from sexpr import parse, dump, find, find1, Q

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "kicad")
SYSLIB = os.environ.get("KICAD10_SYMBOL_DIR", r"C:\Program Files\KiCad\10.0\share\kicad\symbols")
PROJLIB = os.path.join(OUT, "glonass.kicad_sym")
PROJ = "glonass_lna"
ROOT = "7b0c5a52-2f0e-4c5e-9a39-3f6f1d1c0a01"      # fixed root uuid: stable instance paths across runs

FP_C = "Capacitor_SMD:C_0402_1005Metric"
FP_R = "Resistor_SMD:R_0402_1005Metric"
FP_L = "Inductor_SMD:L_0402_1005Metric"
C1U = ("1uF", FP_C, "Murata", "GRM155R61A105KE15D", "C76999")
C22P = ("22pF", FP_C, "Murata", "GRM1555C1H220JA01D", "C76960")
L7N5 = ("7.5nH", FP_L, "Murata", "LQW15AN7N5G00D", "C82918")
R0 = ("0", FP_R, "UNI-ROYAL", "0402WGF0000TCE", "C17168")
LNA = ("BGA725L6", "glonass:Infineon_PG-TSLP-6-2", "Infineon", "BGA725L6E6327FTSA1", "C534168")

# ref: (lib_id, (value, footprint, MFR, MPN, LCSC), (x, y, rot), description)
DX = 10.16                                         # the signal chain starts right of the probes and the hybrid
PARTS = {
    "J1": ("Connector_Generic:Conn_01x01", ("X feed", "glonass:FeedProbe_1.3mm", "-", "1.3 mm brass rod", ""),
           (15.24, 76.2, 180), "Patch X feed: 1.3 mm rod soldered at the patch and at this pad"),
    "J3": ("Connector_Generic:Conn_01x01", ("Y feed", "glonass:FeedProbe_1.3mm", "-", "1.3 mm brass rod", ""),
           (15.24, 86.36, 180), "Patch Y feed: 1.3 mm rod soldered at the patch and at this pad"),
    "HY1": ("glonass:HYBRID_C1517", ("C1517J5003AHF", "glonass:TTM_C1517J5003AHF", "TTM Technologies", "C1517J5003AHF", "C33016543"),
            (38.1, 78.74, 0), "3 dB 90-degree hybrid, 1500-1700 MHz: X feed on the coupled port (leads), Y feed on the direct port"),
    "R3": ("Device:R", ("49.9", FP_R, "UNI-ROYAL", "0402WGF499JTCE", "C25120"), (50.8, 88.9, 0), "Hybrid isolated-port termination"),
    "C1": ("Device:C", ("1nF", FP_C, "Murata", "GRM155R71H102KA01D", "C77018"), (48.26 + DX, 76.2, 90), "DC block (BGA725L6 application circuit)"),
    "L1": ("Device:L", L7N5, (63.5 + DX, 76.2, 90), "Input match"),
    "U1": ("glonass:BGA725L6", LNA, (86.36 + DX, 76.2, 0), "GNSS LNA, 20 dB, NF 0.65 dB"),
    "R1": ("Device:R", R0, (83.82 + DX, 59.69, 0), "PON tied on (or fit a GPIO enable)"),
    "C8": ("Device:C", C22P, (96.52 + DX, 54.61, 0), "RF bypass at U1 VCC"),
    "C2": ("Device:C", C1U, (106.68 + DX, 54.61, 0), "U1 VCC decoupling"),
    "FL1": ("glonass:SAW_1109_5", ("B39162B8813P810", "Filter:Filter_1109-5_1.1x0.9mm", "TDK", "B39162B8813P810", "C2962560"),
            (119.38 + DX, 76.2, 0), "SAW GPS + BeiDou + GLONASS, unbalanced, 1 in / 4 out"),
    "L2": ("Device:L", L7N5, (139.7 + DX, 76.2, 90), "Input match"),
    "U2": ("glonass:BGA725L6", LNA, (162.56 + DX, 76.2, 0), "GNSS LNA, 20 dB, NF 0.65 dB"),
    "R2": ("Device:R", R0, (160.02 + DX, 59.69, 0), "PON tied on"),
    "C9": ("Device:C", C22P, (172.72 + DX, 54.61, 0), "RF bypass at U2 VCC"),
    "C3": ("Device:C", C1U, (182.88 + DX, 54.61, 0), "U2 VCC decoupling"),
    "C4": ("Device:C", C22P, (186.69 + DX, 76.2, 90), "DC block, keeps the coax bias off U2"),
    "D1": ("Device:D_TVS", ("SP0402B-ULC-01ETG", "glonass:Littelfuse_DFN1006-2", "Littelfuse", "SP0402B-ULC-01ETG", "C468904"),
           (213.36 + DX, 80.01, 270), "ESD on the coax port: bidirectional TVS, 0.13 pF max, 7 V working"),
    "J2": ("Connector:Conn_Coaxial", ("SMA", "Connector_Coaxial:SMA_Amphenol_132134_Vertical", "Amphenol", "132134", "C3174425"),
           (241.3 + DX, 76.2, 0), "Vertical SMA jack, RF out and DC in"),
    "L3": ("Device:L", ("47nH", FP_L, "Murata", "LQW15AN47NG00D", "C22334"), (203.2 + DX, 90.17, 0), "Bias-tee choke"),
    "C5": ("Device:C", ("100pF", FP_C, "Murata", "GRM1555C1H101JA01D", "C77177"), (213.36 + DX, 107.95, 0), "RF decoupling at the choke"),
    "C6": ("Device:C", C1U, (226.06 + DX, 107.95, 0), "LDO input"),
    "U3": ("Regulator_Linear:TLV73318PDBV", ("TLV73318PDBV", "Package_TO_SOT_SMD:SOT-23-5", "Texas Instruments", "TLV73318PDBVR", "C882824"),
           (246.38 + DX, 106.68, 0), "1.8 V LDO, regulates from 1.9 V, 5.5 V max"),
    "C7": ("Device:C", C1U, (261.62 + DX, 107.95, 0), "LDO output"),
}
# nets the generator names with a label (the rest get KiCad's automatic names)
RF_NETS = ["FEED_X", "FEED_Y", "HYB_IN", "HYB_ISO", "LNA1_IN", "LNA1_AI", "LNA1_OUT", "SAW_OUT", "LNA2_AI", "LNA2_OUT", "RF_OUT"]
# expected connectivity, checked against kicad-cli's netlist by check_schematic.py
EXPECTED = {
    "FEED_X": ["J1.1", "HY1.4"], "FEED_Y": ["J3.1", "HY1.6"], "HYB_IN": ["HY1.3", "C1.1"], "HYB_ISO": ["HY1.1", "R3.1"],
    "LNA1_IN": ["C1.2", "L1.1"], "LNA1_AI": ["L1.2", "U1.5"],
    "LNA1_OUT": ["U1.3", "FL1.1"], "SAW_OUT": ["FL1.4", "L2.1"], "LNA2_AI": ["L2.2", "U2.5"],
    "LNA2_OUT": ["U2.3", "C4.1"], "RF_OUT": ["C4.2", "J2.1", "L3.1", "D1.1"],
    "VBIAS": ["L3.2", "C5.1", "C6.1", "U3.1", "U3.3"],
    "VDD": ["U3.5", "C7.1", "U1.2", "U2.2", "R1.1", "R2.1", "C2.1", "C3.1", "C8.1", "C9.1"],
    "PON1": ["R1.2", "U1.6"], "PON2": ["R2.2", "U2.6"],
    "GND": ["U1.1", "U1.4", "U2.1", "U2.4", "FL1.2", "FL1.3", "FL1.5", "J2.2", "D1.2", "C2.2", "C3.2",
            "C5.2", "C6.2", "C7.2", "C8.2", "C9.2", "U3.2", "HY1.2", "HY1.5", "R3.2"],
}


_NS = uuid.UUID(ROOT)
_n = [0]


def U(key=None):
    """Deterministic uuids: symbols by reference (the board links to them), everything else by order."""
    if key is None:
        _n[0] += 1
        key = "item:%d" % _n[0]
    return Q(str(uuid.uuid5(_NS, key)))


def font(size=1.27, bold=False):
    f = ["font", ["size", str(size), str(size)]]
    if bold:
        f.append(["bold", "yes"])
    return f


def eff(size=1.27, justify=None, hide=False, bold=False):
    e = ["effects", font(size, bold)]
    if justify:
        e.append(["justify"] + justify.split())
    return e


def prop(name, value, x, y, ang=0, justify=None, hide=False, size=1.27):
    p = ["property", Q(name), Q(value), ["at", f"{x:g}", f"{y:g}", str(ang)]]
    if hide:
        p.append(["hide", "yes"])
    p += [["show_name", "no"], ["do_not_autoplace", "no"], eff(size, justify)]
    return p


# ---------------------------------------------------------------- symbol libraries
_libcache = {}


def load_lib(path):
    if path not in _libcache:
        _libcache[path] = parse(open(path, encoding="utf-8").read())[0]
    return _libcache[path]


def lib_symbol(lib_id):
    lib, name = lib_id.split(":")
    root = load_lib(PROJLIB if lib == "glonass" else os.path.join(SYSLIB, lib + ".kicad_sym"))
    sym = next(copy.deepcopy(s) for s in find(root, "symbol") if s[1] == name)
    ext = find1(sym, "extends")
    if ext is not None:                       # flatten a derived symbol, as KiCad does in a sheet cache
        parent = lib_symbol(f"{lib}:{ext[1]}")
        pname = str(ext[1])
        child = {p[1]: p for p in find(sym, "property")}
        flat = [sym[0], Q(name)]
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == "property":
                flat.append(child.pop(e[1], e))
            elif isinstance(e, list) and e[0] == "symbol":
                sub = copy.deepcopy(e)
                sub[1] = Q(str(sub[1]).replace(pname.split(":")[-1], name, 1))
                flat.append(sub)
            else:
                flat.append(e)
        for p in child.values():
            flat.insert(2, p)
        sym = flat
    return sym


def pins_of(sym):
    out = {}
    for sub in find(sym, "symbol"):
        for p in find(sub, "pin"):
            at = find1(p, "at")
            out[str(find1(p, "number")[1])] = (float(at[1]), float(at[2]))
    return out


def pin_xy(lib_id, num, x, y, rot):
    """Sheet position of a pin: lib y is up, sheet y is down, rotation counter-clockwise on screen."""
    px, py = pins_of(lib_symbol(lib_id))[num]
    vx, vy = px, -py
    r = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[rot]
    c, s = r
    return round(x + vx * c + vy * s, 3), round(y - vx * s + vy * c, 3)


# ---------------------------------------------------------------- sheet builder
class Sheet:
    def __init__(self):
        self.items = []
        self.used = {}
        self.npwr = 0

    def symbol(self, lib_id, ref, value, x, y, rot, fields, pins, in_bom=True, fp=""):
        self.used[lib_id] = True
        s = ["symbol", ["lib_id", Q(lib_id)], ["at", f"{x:g}", f"{y:g}", str(rot)], ["unit", "1"], ["body_style", "1"],
             ["exclude_from_sim", "no"], ["in_bom", "yes" if in_bom else "no"], ["on_board", "yes"],
             ["in_pos_files", "yes"], ["dnp", "no"], ["uuid", U("symbol:" + ref)]]
        s += fields
        for n in pins:
            s.append(["pin", Q(n), ["uuid", U("pin:%s:%s" % (ref, n))]])
        s.append(["instances", ["project", Q(PROJ), ["path", Q("/" + ROOT), ["reference", Q(ref)], ["unit", "1"]]]])
        self.items.append(s)

    def part(self, ref):
        lib_id, (val, fp, mfr, mpn, lcsc), (x, y, rot), descr = PARTS[ref]
        sym = lib_symbol(lib_id)
        vertical2 = lib_id in ("Device:C", "Device:L", "Device:R") and rot == 0
        horizontal2 = lib_id in ("Device:C", "Device:L", "Device:R") and rot == 90
        if horizontal2:
            fr = prop("Reference", ref, x, y - 3.81, 90); fv = prop("Value", val, x, y + 3.81, 90)
        elif vertical2 and lib_id == "Device:R":
            fr = prop("Reference", ref, x - 2.54, y - 1.27, 0, "right"); fv = prop("Value", val, x - 2.54, y + 1.27, 0, "right")
        elif vertical2:
            fr = prop("Reference", ref, x + 2.54, y - 1.27, 0, "left"); fv = prop("Value", val, x + 2.54, y + 1.27, 0, "left")
        elif lib_id == "glonass:BGA725L6":
            fr = prop("Reference", ref, x + 8.89, y + 7.62, 0, "left"); fv = prop("Value", val, x + 8.89, y + 10.16, 0, "left")
        elif lib_id == "glonass:HYBRID_C1517":
            fr = prop("Reference", ref, x, y - 6.35, 0); fv = prop("Value", val, x, y + 19.05, 0)
        elif lib_id == "glonass:SAW_1109_5":
            fr = prop("Reference", ref, x, y - 6.35, 0); fv = prop("Value", val, x, y + 17.78, 0)
        elif lib_id == "Connector_Generic:Conn_01x01":
            fr = prop("Reference", ref, x, y - 3.81, 0); fv = prop("Value", val, x, y + 3.81, 0)
        elif lib_id == "Device:D_TVS":      # rotated 270: field angle 90 reads horizontally (as on the carrier's power sheet)
            fr = prop("Reference", ref, x + 2.54, y - 1.27, 90, "left"); fv = prop("Value", val, x + 2.54, y + 1.27, 90, "left")
        elif lib_id == "Connector:Conn_Coaxial":
            fr = prop("Reference", ref, x, y - 3.81, 0); fv = prop("Value", val, x + 3.81, y + 1.27, 0, "left")
        else:   # regulator: library positions
            fr = prop("Reference", ref, x - 3.81, y - 5.715, 0); fv = prop("Value", val, x, y - 5.715, 0, "left")
        fields = [fr, fv, prop("Footprint", fp, x, y, 0, hide=True), prop("Datasheet", "~", x, y, 0, hide=True),
                  prop("Description", descr, x, y, 0, hide=True), prop("MFR", mfr, x, y, 0, hide=True),
                  prop("MPN", mpn, x, y, 0, hide=True), prop("LCSC", lcsc, x, y, 0, hide=True)]
        self.symbol(lib_id, ref, val, x, y, rot, fields, sorted(pins_of(sym)), fp=fp)

    def power(self, kind, x, y):
        self.npwr += 1
        ref = f"#PWR{self.npwr:02d}" if kind != "PWR_FLAG" else f"#FLG{self.npwr:02d}"
        lib_id = "power:" + kind
        if kind == "GND":
            fields = [prop("Reference", ref, x, y + 6.35, 0, hide=True), prop("Value", "GND", x, y + 3.81, 0, hide=True)]
        elif kind == "VDD":
            fields = [prop("Reference", ref, x, y + 3.81, 0, hide=True), prop("Value", "VDD", x, y - 3.556, 0)]
        else:
            fields = [prop("Reference", ref, x, y - 1.905, 0, hide=True), prop("Value", "PWR_FLAG", x, y - 3.81, 0)]
        fields += [prop("Footprint", "", x, y, 0, hide=True), prop("Datasheet", "", x, y, 0, hide=True),
                   prop("Description", "", x, y, 0, hide=True)]
        self.symbol(lib_id, ref, kind, x, y, 0, fields, ["1"])

    def wire(self, *pts):
        for (a, b), (c, d) in zip(pts, pts[1:]):
            self.items.append(["wire", ["pts", ["xy", f"{a:g}", f"{b:g}"], ["xy", f"{c:g}", f"{d:g}"]],
                               ["stroke", ["width", "0"], ["type", "default"]], ["uuid", U()]])

    def junction(self, x, y):
        self.items.append(["junction", ["at", f"{x:g}", f"{y:g}"], ["diameter", "0"], ["color", "0", "0", "0", "0"], ["uuid", U()]])

    def label(self, name, x, y, ang=0):
        self.items.append(["label", Q(name), ["at", f"{x:g}", f"{y:g}", str(ang)], eff(1.27, "left bottom"), ["uuid", U()]])

    def text(self, s, x, y, size=1.27, bold=False):
        assert '"' not in s and "\n" not in s
        self.items.append(["text", Q(s), ["exclude_from_sim", "no"], ["at", f"{x:g}", f"{y:g}", "0"],
                           eff(size, "left top", bold=bold), ["uuid", U()]])


def P(ref, num):
    lib_id, _, (x, y, rot), _ = PARTS[ref]
    return pin_xy(lib_id, num, x, y, rot)


def build():
    sh = Sheet()
    for ref in PARTS:
        sh.part(ref)
    Y = 76.2
    # ---- signal row
    chain = [("HY1", "3", "C1", "1", "HYB_IN"), ("C1", "2", "L1", "1", "LNA1_IN"), ("L1", "2", "U1", "5", "LNA1_AI"),
             ("U1", "3", "FL1", "1", "LNA1_OUT"), ("FL1", "4", "L2", "1", "SAW_OUT"), ("L2", "2", "U2", "5", "LNA2_AI"),
             ("U2", "3", "C4", "1", "LNA2_OUT"), ("C4", "2", "J2", "1", "RF_OUT")]
    for a, an, b, bn, net in chain:
        pa, pb = P(a, an), P(b, bn)
        assert abs(pa[1] - Y) < 1e-6 and abs(pb[1] - Y) < 1e-6, (a, b, pa, pb)
        sh.wire(pa, pb)
        sh.label(net, pa[0] + 1.27, Y)
    # ---- probes and hybrid: X feed on the coupled port, Y feed on the direct port, isolated port terminated
    j1, hx = P("J1", "1"), P("HY1", "4")
    assert abs(j1[1] - hx[1]) < 1e-6
    sh.wire(j1, hx)
    sh.label("FEED_X", j1[0] + 1.27, j1[1])
    j3, hy = P("J3", "1"), P("HY1", "6")
    xj = hy[0] - 2.54
    sh.wire(j3, (xj, j3[1]), (xj, hy[1]), hy)
    sh.label("FEED_Y", j3[0] + 0.64, j3[1])
    iso, r3t, r3b = P("HY1", "1"), P("R3", "1"), P("R3", "2")
    sh.wire(iso, (r3t[0], iso[1]), r3t)
    sh.label("HYB_ISO", iso[0] + 1.27, iso[1])
    sh.power("GND", *r3b)
    for n in ("2", "5"):
        sh.power("GND", *P("HY1", n))
    # ---- the two LNA stages: PON through R and VCC up to a VDD rail with the bypass caps, grounds down
    for u, r, cs, cb in (("U1", "R1", "C8", "C2"), ("U2", "R2", "C9", "C3")):
        pon, vcc, g1, g4 = P(u, "6"), P(u, "2"), P(u, "1"), P(u, "4")
        rail = 50.8
        rb, rt = P(r, "2"), P(r, "1")
        sh.wire(pon, rb)
        sh.wire(rt, (rt[0], rail))
        sh.wire(vcc, (vcc[0], rail))
        cbx = P(cb, "1")[0]
        sh.wire((rt[0], rail), (cbx, rail))
        for c in (cs, cb):
            top, bot = P(c, "1"), P(c, "2")
            assert abs(top[1] - rail) < 1e-6
            sh.power("GND", *bot)
        sh.junction(vcc[0], rail)
        sh.junction(P(cs, "1")[0], rail)
        sh.power("VDD", rt[0], rail)
        sh.power("GND", *g1)
        sh.power("GND", *g4)
    # ---- SAW grounds joined, one ground symbol
    g = [P("FL1", n) for n in ("2", "3", "5")]
    yb = g[0][1] + 2.54
    for p in g:
        sh.wire(p, (p[0], yb))
    sh.wire((g[0][0], yb), (g[2][0], yb))
    sh.junction(g[1][0], yb)
    sh.power("GND", g[1][0], yb)
    # ---- SMA shield, with the ground PWR_FLAG
    sh_ = P("J2", "2")
    yg = sh_[1] + 5.08
    sh.wire(sh_, (sh_[0], yg))
    sh.power("GND", sh_[0], yg)
    sh.wire((sh_[0], yg), (sh_[0] + 5.08, yg))
    sh.power("PWR_FLAG", sh_[0] + 5.08, yg)
    # ---- bias tee: tap on RF_OUT, choke down to VBIAS
    d1t, d1b = P("D1", "1"), P("D1", "2")      # ESD diode hangs off RF_OUT between the choke tap and J2
    assert abs(d1t[1] - Y) < 1e-6, d1t
    sh.junction(d1t[0], Y)
    sh.power("GND", *d1b)
    l3t, l3b = P("L3", "1"), P("L3", "2")
    sh.wire((l3t[0], Y), l3t)
    sh.junction(l3t[0], Y)
    yv = P("U3", "1")[1]
    sh.wire(l3b, (l3b[0], yv))
    xin = P("U3", "1")[0]
    sh.wire((l3b[0], yv), (xin, yv))
    sh.label("VBIAS", l3b[0] + 2.54, yv)
    for c in ("C5", "C6"):
        top, bot = P(c, "1"), P(c, "2")
        assert abs(top[1] - yv) < 1e-6
        sh.junction(top[0], yv)
        sh.power("GND", *bot)
    en = P("U3", "3")
    xe = xin - 2.54
    sh.wire(en, (xe, en[1]), (xe, yv))
    sh.junction(xe, yv)
    xf = (P("C5", "1")[0] + P("C6", "1")[0]) / 2
    sh.power("PWR_FLAG", xf, yv)
    sh.junction(xf, yv)
    ug = P("U3", "2")
    sh.power("GND", *ug)
    out = P("U3", "5")
    c7t, c7b = P("C7", "1"), P("C7", "2")
    assert abs(c7t[1] - out[1]) < 1e-6
    sh.wire(out, (c7t[0] + 7.62, out[1]))
    sh.junction(c7t[0], out[1])
    sh.power("GND", *c7b)
    sh.power("VDD", c7t[0] + 7.62, out[1])
    # ---- notes (short, present tense)
    sh.text("GLONASS L1 ACTIVE ANTENNA - LNA BOARD", 15.24, 15.24, 2.0, bold=True)
    sh.text("Patch probes J1 (X) and J3 (Y) -> HY1 90-degree hybrid -> C1 / L1 -> U1 BGA725L6 (20 dB, NF 0.65 dB) -> FL1 SAW "
            "-> L2 -> U2 BGA725L6 -> C4 -> J2 SMA.  Gain about 38 dB.", 15.24, 20.32)
    sh.text("Powered over the coax: 1.9-5.5 V on the SMA centre pin (the receiver gives ~2.8 V) -> L3 -> U3 (1.8 V) -> VDD, about 7.3 mA.", 15.24, 24.13)
    sh.text("FL1 is TDK B39162B8813P810: GPS + BeiDou + GLONASS pass bands, 1.2 dB typ in 1597.55-1605.89 MHz, "
            "37 dB min at 1710-1785 MHz.", 15.24, 132.08)
    sh.text("Same footprint and pinout: Murata SAFFB1G56KB0F0A (1.4 dB typ in the GLONASS band).", 15.24, 135.89)
    sh.text("Layout: RF nets are 50 ohm grounded coplanar on L1 over the L2 ground. C8 / C9 sit at the VCC pins, "
            "C2 / C3 next to them.", 15.24, 139.7)
    sh.text("L1 sets the noise match from a 50 ohm source (the hybrid presents about 50 ohm across the band).",
            15.24, 143.51)
    sh.text("HY1 (TTM Xinger) is wired in its configuration 2: pin 3 in, pin 1 isolated (R3), pin 4 coupled, pin 6 direct. "
            "The coupled port leads by 90 degrees,", 15.24, 147.32)
    sh.text("so the X feed (patch -x) leads the Y feed (patch -y) and the patch radiates RHCP. "
            "Swapping J1 and J3 would make it LHCP.", 15.24, 151.13)
    return sh


def write(sh):
    root = Q(ROOT)
    sch = ["kicad_sch", ["version", "20260306"], ["generator", Q("eeschema")], ["generator_version", Q("10.0")],
           ["uuid", root], ["paper", Q("A4")],
           ["title_block", ["title", Q("GLONASS L1 active antenna - LNA board")], ["date", Q("2026-11-11")],
            ["rev", Q("A")], ["company", Q("jthystrup")],
            ["comment", "1", Q("Dual-feed patch -> 90-degree hybrid -> 2x BGA725L6 with a GNSS SAW -> SMA, powered over the coax")],
            ["comment", "2", Q("Board: 4-layer FR4 1.6 mm, JLC04161H-7628; RF GCPW on L1 over L2")]]]
    libsyms = ["lib_symbols"]
    for lid in sorted(sh.used):
        s = lib_symbol(lid)
        s[1] = Q(lid)
        libsyms.append(s)
    sch.append(libsyms)
    sch += sh.items
    sch.append(["sheet_instances", ["path", Q("/"), ["page", Q("1")]]])
    sch.append(["embedded_fonts", "no"])
    path = os.path.join(OUT, PROJ + ".kicad_sch")
    open(path, "w", encoding="utf-8", newline="\n").write(dump(sch) + "\n")
    print("schematic written:", path)


if __name__ == "__main__":
    write(build())
