#!/usr/bin/env python3
"""JLCPCB manufacturing set for the battery + e-paper top board.

    python make_fab.py          writes ../fab_revA/

  fab_revA/gerber/            copper (4 layers), paste, silk, mask, edge, PTH / NPTH Excellon + drill maps
  fab_revA/glonass_bms_gerber.zip
  fab_revA/assembly/          JLCPCB BOM (Comment, Designator, Footprint, LCSC Part #) and CPL (Designator, Mid X,
                              Mid Y, Layer, Rotation); every SMD part is on the bottom side
  fab_revA/drawings/          schematic PDF, both board sides, assembly drawing (bottom, mirrored, scaled to the
                              page, pad outlines), FAB_NOTES.md (stack-up, drill table, process notes for a fab that
                              wants a drawing), STEP model (fails if a part's 3D model file is missing)
Test points (TP1-TP15) are bare pads: excluded from the BOM and the CPL (checked).
Hole spacing: the fresh drill files go through check_holes.py (every hole a capsule, so the slots count; JLCPCB's
0.20 mm via and 0.45 mm pad hole-to-hole limits and its slot sizes) before the zip is written. KiCad's DRC does not
measure holes to slots: it passes a via 0.115 mm from one of J1's shell slots.
CPL convention (the one the JLCPCB KiCad plugin by bennymeg uses, documented by KiBot): position = centre of the
part's pads, Y measured upwards from the board origin; bottom-side rotation = 180 - KiCad orientation, plus an
offset per LCSC part where JLCPCB's own (EasyEDA) footprint is drawn turned against KiCad's. The offsets in
JLC_OFFSET were found pad by pad by check_jlc_rotation.py (python check_jlc_rotation.py --offsets) and that check
must pass after every run: offsets guessed from the package type put seven of this board's parts down turned.
Check the parts listed in ORDER_JLCPCB.md in JLCPCB's placement preview before paying.
"""
import os, sys, csv, subprocess, zipfile, glob, shutil, collections, json, re
import check_holes                  # tools/check_holes.py: the hole spacing check KiCad's DRC leaves out (slots)

CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
KPY = os.environ.get("KICAD_PYTHON", os.path.join(os.path.dirname(CLI), "python.exe"))
HERE = os.path.dirname(os.path.abspath(__file__))
KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
OUT = os.path.abspath(os.path.join(HERE, "..", "fab_revA"))
NAME = "glonass_bms"
PCB = os.path.join(KDIR, NAME + ".kicad_pcb")
SCH = os.path.join(KDIR, NAME + ".kicad_sch")
LAYERS = "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts"
# degrees added to (180 - KiCad orientation) per LCSC part, from check_jlc_rotation.py --offsets
JLC_OFFSET = {
    "C173752": 180,     # J3 JST S2B-PH-K-S
    "C23398820": 180,   # J4 BXCONN FC-05B24P21H20
    "C2682616": 270,    # U4 MAX17048 TDFN-8
    "C2868382": 180,    # U3 TLV6700 TSOT-23-6
    "C2869734": 270,    # U6 LM66100 SC-70-6
    "C351410": 270,     # U2 DW01A SOT-23-6 (JLCPCB draws its pin rows horizontal)
    "C431540": 180,     # SW1 MSK12C02
    "C469327": 180,     # Q3 / Q6 Si1308EDL SC-70
    "C15127": 180,      # Q4 / Q5 AO3401A SOT-23
    "C504047": 180,     # Q1 2N7002KW SOT-323
    "C5124634": 90,     # J2 2 x 20 socket (unpolarised: 90 or 270)
    "C908265": 180,     # Q2 FS8205A SOT-23-6
    "C919459": 180,     # U5 TPS61023 SOT-563
}
PROBE = r"""
import pcbnew, sys, json
b = pcbnew.LoadBoard(sys.argv[1])
out = {}
for fp in b.GetFootprints():
    pads = [p for p in fp.Pads() if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH]
    if not pads:
        continue
    xs = [pcbnew.ToMM(p.GetPosition().x) for p in pads]; ys = [pcbnew.ToMM(p.GetPosition().y) for p in pads]
    out[fp.GetReference()] = dict(x=(min(xs) + max(xs)) / 2, y=(min(ys) + max(ys)) / 2, rot=fp.GetOrientationDegrees(),
                                  bottom=fp.IsFlipped(), fp=str(fp.GetFPID().GetLibItemName()),
                                  smd=not (fp.GetAttributes() & pcbnew.FP_THROUGH_HOLE))
print("JSON" + json.dumps(out))
"""


def run(args):
    r = subprocess.run([CLI] + args, capture_output=True, text=True)
    tail = (r.stdout + r.stderr).strip().splitlines()[-1:] if (r.stdout + r.stderr).strip() else ""
    print(" ".join(args[:3]), "->", r.returncode, tail)
    assert r.returncode == 0, r.stdout + r.stderr
    return r


def gerbers():
    G = os.path.join(OUT, "gerber")
    os.makedirs(G)
    run(["pcb", "export", "gerbers", "-o", G + os.sep, "--layers", LAYERS, "--subtract-soldermask", PCB])
    run(["pcb", "export", "drill", "-o", G + os.sep, "--format", "excellon", "--drill-origin", "absolute",
         "--excellon-zeros-format", "decimal", "--excellon-oval-format", "alternate", "--excellon-units", "mm",
         "--excellon-separate-th", "--generate-map", "--map-format", "pdf", PCB])
    # hole spacing with the slots, from the drill files just written: no zip unless it passes
    fails, rep, _ = check_holes.check(G)
    for line in rep[:3]:
        print("  check_holes: " + line)
    assert not fails, "hole spacing (tools/check_holes.py):\n" + "\n".join(fails)
    # the seed board's stack-up says "impedance controlled" (KiCad's Python API cannot change a stack-up); nothing on
    # this board is, so the job file must not ask JLCPCB for it
    for jf in glob.glob(os.path.join(G, "*.gbrjob")):
        job = json.load(open(jf, encoding="utf-8"))
        job.setdefault("GeneralSpecs", {})["ImpedanceControlled"] = False
        with open(jf, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(job, fh, indent=2)
    z = os.path.join(OUT, NAME + "_gerber.zip")
    files = sorted(glob.glob(os.path.join(G, "*.g*")) + glob.glob(os.path.join(G, "*.drl")))
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as zf:
        for f in files:
            zf.write(f, os.path.basename(f))
    print("  %s: %d files zipped" % (os.path.basename(z), len(files)))


def assembly():
    A = os.path.join(OUT, "assembly")
    os.makedirs(A)
    kb = os.path.join(A, NAME + "-bom-kicad.csv")
    run(["sch", "export", "bom", "-o", kb, "--fields", "Value,Reference,Footprint,LCSC,MPN,MFR,${QUANTITY},${DNP}",
         "--labels", "Value,Designator,Footprint,LCSC,MPN,MFR,Qty,DNP", "--group-by", "Value,Footprint,LCSC,MPN",
         "--ref-range-delimiter", "", "--exclude-dnp", SCH])
    r = subprocess.run([KPY, "-c", PROBE, PCB], capture_output=True, text=True)
    parts = json.loads([l for l in r.stdout.splitlines() if l.startswith("JSON")][0][4:])
    jbom, fitted, through, lcsc_of = [], [], [], {}
    for row in csv.DictReader(open(kb, encoding="utf-8-sig")):
        refs = [x.strip() for x in row["Designator"].replace(" ", ",").split(",") if x.strip()]
        lcsc = (row.get("LCSC") or "").strip()
        assert lcsc, "no LCSC number for %s" % refs
        jbom.append({"Comment": row["Value"], "Designator": ",".join(refs),
                     "Footprint": row["Footprint"].split(":")[-1], "LCSC Part #": lcsc})
        fitted += refs
        lcsc_of.update({r: lcsc for r in refs})
    with open(os.path.join(A, NAME + "-BOM-JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["Comment", "Designator", "Footprint", "LCSC Part #"])
        w.writeheader(); w.writerows(jbom)
    cpl, offs = [], {}
    for ref in sorted(fitted, key=lambda s: (re.sub(r"\d", "", s), int(re.sub(r"\D", "", s)))):
        p = parts[ref]
        assert p["bottom"], ref + " expected on the bottom side"
        off = JLC_OFFSET.get(lcsc_of[ref], 0)
        if off:
            offs[ref] = off
        rot = (180.0 - p["rot"] + off) % 360.0
        if not p["smd"]:
            through.append(ref)
        cpl.append({"Designator": ref, "Mid X": "%.4f" % p["x"], "Mid Y": "%.4f" % -p["y"], "Layer": "Bottom",
                    "Rotation": "%.1f" % rot})
    assert not any(r.startswith("TP") for r in fitted), "test points must stay out of the BOM / CPL"
    with open(os.path.join(A, NAME + "-CPL-JLCPCB.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        w.writeheader(); w.writerows(cpl)
    print("JLCPCB BOM: %d lines, %d placements; CPL %d rows, all bottom; rotation offsets %s; through-hole: %s" % (
        len(jbom), len(fitted), len(cpl), offs, through))
    assert len(cpl) == len(fitted)


def drawings():
    D = os.path.join(OUT, "drawings")
    os.makedirs(D)
    run(["sch", "export", "pdf", "-o", os.path.join(D, NAME + "_schematic.pdf"), SCH])
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--layers",
         "F.Cu,F.SilkS,F.Mask,Edge.Cuts", "-o", os.path.join(D, NAME + "_F_side.pdf"), PCB])
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--mirror", "--layers",
         "B.Cu,B.SilkS,B.Mask,Edge.Cuts", "-o", os.path.join(D, NAME + "_B_side.pdf"), PCB])
    # assembly drawing: every designator once (silk for the main parts, B.Fab for the rest), pad outlines, scaled
    # to fill the page
    run(["pcb", "export", "pdf", "--mode-single", "--include-border-title", "--mirror", "--scale", "0",
         "--sketch-pads-on-fab-layers", "--layers", "B.Fab,B.SilkS,Edge.Cuts", "-o",
         os.path.join(D, NAME + "_assembly_bottom.pdf"), PCB])
    r = subprocess.run([CLI, "pcb", "export", "step", "--subst-models", "--force", "-o", os.path.join(D, NAME + ".step"),
                        PCB], capture_output=True, text=True)
    log = r.stdout + r.stderr
    missing = [l.strip() for l in log.splitlines() if re.search(r"could not add|not found|cannot find", l, re.I)]
    print("pcb export step ->", r.returncode, "; missing 3D models:", missing or "none")
    assert r.returncode == 0 and not missing, "STEP export: missing 3D models\n" + "\n".join(missing)
    fab_notes(D)


def drill_table(G):
    """[(file, tool, diameter mm, hits)] from the Excellon files (slots count once)."""
    rows = []
    for f in sorted(glob.glob(os.path.join(G, "*.drl"))):
        tools, cur, hits = {}, None, collections.Counter()
        for line in open(f, encoding="utf-8"):
            line = line.strip()
            m = re.match(r"^T(\d+)C([\d.]+)", line)
            if m:
                tools[m.group(1)] = float(m.group(2))
                continue
            m = re.match(r"^T(\d+)$", line)
            if m:
                cur = m.group(1)
                continue
            if cur and line.startswith(("X", "Y")):
                hits[cur] += 1
        for k in sorted(tools, key=int):
            rows.append((os.path.basename(f), "T" + k, tools[k], hits[k]))
    return rows


def fab_notes(D):
    G = os.path.join(OUT, "gerber")
    job = json.load(open(glob.glob(os.path.join(G, "*.gbrjob"))[0], encoding="utf-8"))
    gs, rules = job.get("GeneralSpecs", {}), job.get("DesignRules", [])
    size = gs.get("Size", {})
    L = ["# Fabrication notes: glonass_bms rev A (battery + e-paper top board)", "",
         "Written by `tools/make_fab.py` from the job file and the drill files. JLCPCB needs only the order form, the",
         "gerber zip and the job file (see `../ORDER_JLCPCB.md`); this page is for a fab that wants a drawing.", "",
         "| Item | Value |", "|---|---|",
         "| Board | 68.0 x 62.0 mm (the job file's %.1f x %.1f includes the 0.1 mm outline stroke), 4 corner radii R2, "
         "outline in `Edge_Cuts.gm1` |" % (size.get("X", 0), size.get("Y", 0)),
         "| Layers | %s copper: F.Cu (L1), In1.Cu (L2, signals + GND fill), In2.Cu (L3, solid GND), B.Cu (L4, all parts) |"
         % gs.get("LayerNumber", 4),
         "| Finished thickness | %.2f mm |" % gs.get("BoardThickness", 1.6),
         "| Copper | outer 1 oz (35 um), inner 0.5 oz (15.2 um) (JLC04161H-7628) |",
         "| Impedance control | none (`ImpedanceControlled: %s` in the job file) |" % gs.get("ImpedanceControlled"),
         "| Material | FR-4, Tg 150 C or more |",
         "| Surface finish | ENIG (0.5 mm pitch QFN / DFN / FPC pads) |",
         "| Solder mask / silk | both sides; vias tented; silk text 1.0 mm / 0.15 mm stroke |",
         "| Plated slots | J1 shell legs (0.6 mm wide) |",
         "| Panel | single board; no V-score (parts overhang the top and right edges) |", ""]
    if rules:
        L += ["| Design rules (job file) | Track to track | Min track |", "|---|---|---|"]
        for r in rules:
            L.append("| %s | %s mm | %s mm |" % (r.get("Layers", ""), r.get("TrackToTrack", ""), r.get("MinLineWidth", "")))
        L.append("")
    L += ["## Stack-up", "", "| Layer | Type | Material | Thickness (mm) | Er |", "|---|---|---|---|---|"]
    for s in job.get("MaterialStackup", []):
        if s.get("Type") in ("Copper", "Dielectric"):
            L.append("| %s | %s | %s | %s | %s |" % (s.get("Name", ""), s.get("Type", ""), s.get("Material", ""),
                                                   s.get("Thickness", ""), s.get("DielectricConstant", "")))
    L += ["", "## Drill table", "", "| File | Tool | Diameter (mm) | Holes |", "|---|---|---|---|"]
    rows = drill_table(G)
    for f, k, d, n in rows:
        L.append("| %s | %s | %.3f | %d |" % (f, k, d, n))
    plated = [d for f, k, d, n in rows if "NPTH" not in f and n]
    L += ["", "Smallest plated hole %.2f mm (U1's thermal vias, 0.15 mm ring); vias 0.5 / 0.25 mm (0.125 mm ring) and "
          "0.6 / 0.3 mm. Tolerances: the fab's standard (JLCPCB: outline +-0.2 mm, plated holes +0.13 / -0.08 mm)." % min(plated), ""]
    _, _, st = check_holes.check(G)
    L += ["Hole spacing, slots included (`tools/check_holes.py`; KiCad's DRC does not measure holes to slots): closest "
          "via pair %.3f mm (JLCPCB minimum 0.20 mm), closest pair of component holes %.3f mm (0.45 mm). J1's plated "
          "slots: %.2f mm wide, at least %.1f times as long as wide (JLCPCB: 0.35 mm on 4 layers, 2 times)."
          % (st["via"], st["pad"], st["slot_width_min"], st["slot_ratio_min"]), ""]
    open(os.path.join(D, "FAB_NOTES.md"), "w", encoding="utf-8", newline="\n").write("\n".join(L))
    print("  FAB_NOTES.md: %d drill tools" % len(rows))


if __name__ == "__main__":
    if os.path.isdir(OUT):
        for sub in ("gerber", "assembly", "drawings"):
            shutil.rmtree(os.path.join(OUT, sub), ignore_errors=True)
        for z in glob.glob(os.path.join(OUT, "*_gerber.zip")):
            os.remove(z)
    os.makedirs(OUT, exist_ok=True)
    gerbers()
    assembly()
    drawings()
    run(["sch", "export", "bom", "-o", os.path.join(KDIR, NAME + "_bom.csv"), "--fields",
         "Reference,${QUANTITY},Value,Footprint,MFR,MPN,LCSC,Description", "--labels",
         "Refs,Qty,Value,Footprint,MFR,MPN,LCSC,Description", "--group-by", "Value,Footprint,MPN",
         "--ref-range-delimiter", "", SCH])
    run(["pcb", "drc", "--schematic-parity", "--severity-all", "-o", os.path.join(KDIR, NAME + "_drc.rpt"), PCB])
