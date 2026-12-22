#!/usr/bin/env python3
"""JLCPCB manufacturing set for both antenna boards.

    python make_fab.py          writes ../fab_revA/

  fab_revA/<board>/gerber/   copper, paste, silk, mask, edge + job file, PTH / NPTH Excellon + drill maps
  fab_revA/<board>_gerber.zip
  fab_revA/glonass_lna/assembly/  KiCad position file and BOM, converted to JLCPCB's CPL (Designator, Mid X,
                                  Mid Y, Layer, Rotation) and BOM (Comment, Designator, Footprint, LCSC Part #)
  fab_revA/drawings/         board plots, assembly drawing, STEP models
  ../glonass_lna_schematic.pdf   the LNA board's schematic; its BOM and the DRC reports go to ../kicad/
Parts without an LCSC number (probe rod, mounting holes, fiducials) are left out of the assembly files; every
designator in the BOM must appear in the CPL and the reverse (checked).
"""
import os, sys, csv, subprocess, zipfile, glob, shutil, collections

CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
HERE = os.path.dirname(os.path.abspath(__file__))
KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
OUT = os.path.abspath(os.path.join(HERE, "..", "fab_revA"))
# JLCPCB places each part with its own (EasyEDA) footprint, whose 0-degree orientation differs from KiCad's for these
# packages; CPL rotation = KiCad rotation + offset (counter-clockwise). Verified pad by pad with check_jlc_rotation.py
# against JLCPCB's footprints for C534168 / C33016543 / C882824-5.
JLC_ROT_OFFSET = {"Infineon_PG-TSLP-6-2": 90,      # JLCPCB: pad rows horizontal, pin 1 bottom-left; KiCad: pin 1 bottom-right
                  "TTM_C1517J5003AHF": 180,        # JLCPCB: pin 1 bottom-left; ours: pin 1 top-right
                  "SOT-23-5": 180}                 # JLCPCB: pin 1 bottom-right; KiCad: pin 1 top-left
BOARDS = {"patch_board": "F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
          "glonass_lna": "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"}


def run(args):
    r = subprocess.run([CLI] + args, capture_output=True, text=True)
    tail = (r.stdout + r.stderr).strip().splitlines()[-1:] if (r.stdout + r.stderr).strip() else ""
    print(" ".join(args[:3]), "->", r.returncode, tail)
    assert r.returncode == 0, r.stdout + r.stderr
    return r


def board_set(name, layers):
    pcb = os.path.join(KDIR, name + ".kicad_pcb")
    G = os.path.join(OUT, name, "gerber")
    os.makedirs(G)
    run(["pcb", "export", "gerbers", "-o", G + os.sep, "--layers", layers, "--subtract-soldermask", pcb])
    run(["pcb", "export", "drill", "-o", G + os.sep, "--format", "excellon", "--drill-origin", "absolute",
         "--excellon-zeros-format", "decimal", "--excellon-oval-format", "alternate", "--excellon-units", "mm",
         "--excellon-separate-th", "--generate-map", "--map-format", "pdf", pcb])
    z = os.path.join(OUT, name + "_gerber.zip")
    files = sorted(glob.glob(os.path.join(G, "*.g*")) + glob.glob(os.path.join(G, "*.drl")))
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as zf:
        for f in files:
            zf.write(f, os.path.basename(f))
    print("  %s: %d files zipped" % (os.path.basename(z), len(files)))
    D = os.path.join(OUT, "drawings")
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--layers",
         "F.Cu,F.SilkS,F.Mask,Edge.Cuts", "-o", os.path.join(D, name + "_F_side.pdf"), pcb])
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--mirror", "--layers",
         "B.Cu,B.SilkS,B.Mask,Edge.Cuts", "-o", os.path.join(D, name + "_B_side.pdf"), pcb])
    run(["pcb", "export", "step", "--subst-models", "--force", "-o", os.path.join(D, name + ".step"), pcb])


def lna_assembly():
    name = "glonass_lna"
    pcb = os.path.join(KDIR, name + ".kicad_pcb")
    sch = os.path.join(KDIR, name + ".kicad_sch")
    A = os.path.join(OUT, name, "assembly")
    os.makedirs(A)
    pos = os.path.join(A, name + "-pos-kicad.csv")
    run(["pcb", "export", "pos", "-o", pos, "--side", "both", "--format", "csv", "--units", "mm", "--exclude-dnp", pcb])
    kb = os.path.join(A, name + "-bom-kicad.csv")
    run(["sch", "export", "bom", "-o", kb, "--fields", "Value,Reference,Footprint,LCSC,MPN,MFR,${QUANTITY},${DNP}",
         "--labels", "Value,Designator,Footprint,LCSC,MPN,MFR,Qty,DNP", "--group-by", "Value,Footprint,LCSC,MPN",
         "--ref-range-delimiter", "", "--exclude-dnp", sch])
    jbom, fitted, skipped = [], set(), []
    for r in csv.DictReader(open(kb, encoding="utf-8-sig")):
        refs = [x.strip() for x in r["Designator"].replace(" ", ",").split(",") if x.strip()]
        lcsc = (r.get("LCSC") or "").strip()
        if not lcsc:
            skipped.append((r["Value"], refs))
            continue
        jbom.append({"Comment": r["Value"], "Designator": ",".join(refs), "Footprint": r["Footprint"].split(":")[-1],
                     "LCSC Part #": lcsc})
        fitted.update(refs)
    with open(os.path.join(A, name + "-BOM-JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["Comment", "Designator", "Footprint", "LCSC Part #"])
        w.writeheader(); w.writerows(jbom)
    prow = list(csv.DictReader(open(pos, encoding="utf-8-sig")))
    def jlc_rot(r):
        a = (float(r["Rot"]) + JLC_ROT_OFFSET.get(r["Package"], 0)) % 360
        return "%.6f" % (a - 360 if a > 180 else a)
    cpl = [{"Designator": r["Ref"], "Mid X": r["PosX"], "Mid Y": r["PosY"],
            "Layer": "Top" if r["Side"].lower() == "top" else "Bottom", "Rotation": jlc_rot(r)}
           for r in prow if r["Ref"] in fitted]
    print("CPL rotation offsets applied:", {r["Ref"]: JLC_ROT_OFFSET[r["Package"]] for r in prow
                                            if r["Ref"] in fitted and r["Package"] in JLC_ROT_OFFSET})
    with open(os.path.join(A, name + "-CPL-JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        w.writeheader(); w.writerows(cpl)
    missing = sorted(fitted - set(r["Ref"] for r in prow))
    print("JLCPCB BOM: %d lines, %d placements; CPL: %d rows (%s); left out (no LCSC): %s" % (
        len(jbom), len(fitted), len(cpl), dict(collections.Counter(c["Layer"] for c in cpl)),
        "; ".join("%s %s" % (v, ",".join(rs)) for v, rs in skipped)))
    assert not missing, "in BOM but not in the position file: %s" % missing
    D = os.path.join(OUT, "drawings")
    run(["sch", "export", "pdf", "-o", os.path.join(HERE, "..", name + "_schematic.pdf"), sch])
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--layers", "F.Fab,F.SilkS,Edge.Cuts",
         "-o", os.path.join(D, name + "_assembly.pdf"), pcb])


if __name__ == "__main__":
    if os.path.isdir(OUT):
        for sub in ("patch_board", "glonass_lna", "drawings"):
            shutil.rmtree(os.path.join(OUT, sub), ignore_errors=True)
        for z in glob.glob(os.path.join(OUT, "*_gerber.zip")):
            os.remove(z)
    os.makedirs(os.path.join(OUT, "drawings"), exist_ok=True)
    for name, layers in BOARDS.items():
        board_set(name, layers)
    lna_assembly()
    # refresh the reference copies beside the project: full BOM, DRC reports
    run(["sch", "export", "bom", "-o", os.path.join(KDIR, "glonass_lna_bom.csv"), "--fields",
         "Reference,${QUANTITY},Value,Footprint,MFR,MPN,LCSC,Description", "--labels",
         "Refs,Qty,Value,Footprint,MFR,MPN,LCSC,Description", "--group-by", "Value,Footprint,MPN",
         "--ref-range-delimiter", "", os.path.join(KDIR, "glonass_lna.kicad_sch")])
    run(["pcb", "drc", "--schematic-parity", "--severity-all", "-o", os.path.join(KDIR, "glonass_lna_drc.rpt"),
         os.path.join(KDIR, "glonass_lna.kicad_pcb")])
    run(["pcb", "drc", "--severity-all", "-o", os.path.join(KDIR, "patch_board_drc.rpt"),
         os.path.join(KDIR, "patch_board.kicad_pcb")])
