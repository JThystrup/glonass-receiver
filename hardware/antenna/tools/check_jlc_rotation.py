#!/usr/bin/env python3
"""Check the JLCPCB placement file against JLCPCB's own footprints, pad by pad.

    python check_jlc_rotation.py          exit 0 = every placed part lands on its pads with the right pin numbers

JLCPCB places each part with the footprint from its own (EasyEDA) library, turned by the CPL rotation
(counter-clockwise, top view) about the CPL point. Where that library footprint is drawn at a different 0-degree
orientation than KiCad's, KiCad's rotation puts the part on the pads crossways or with pin 1 in the wrong place. This
script fetches each LCSC part's footprint, places it exactly as the CPL says, and compares every pad with the board's
pad of the same number (geometry only for two-pad parts and the SMA, whose pin numbers differ between the libraries).
Footprints are cached in the system temp folder.
"""
import csv, json, math, os, subprocess, sys, tempfile, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
ASM = os.path.join(ROOT, "fab_revA", "glonass_lna", "assembly")
BOARD = os.path.join(ROOT, "kicad", "glonass_lna.kicad_pcb")
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
KPY = os.environ.get("KICAD_PYTHON", os.path.join(os.path.dirname(CLI), "python.exe"))
CACHE = os.path.join(tempfile.gettempdir(), "easyeda_fp_cache")
TOL = 0.15                                   # mm, pin centre to our pad centre
GEOMETRY_ONLY = ("J2",)                      # pin numbers differ between the libraries; symmetric part
HEADERS = {"User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) "
                         "Chrome/130.0 Safari/537.36",
           "Referer": "https://easyeda.com/", "Accept": "application/json, text/javascript, */*; q=0.01"}
PROBE = r"""
import pcbnew, sys, json
b = pcbnew.LoadBoard(sys.argv[1])
out = {}
for fp in b.GetFootprints():
    out[fp.GetReference()] = [[p.GetNumber(), pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)]
                              for p in fp.Pads()]
print("JSON" + json.dumps(out))
"""


def board_pads():
    r = subprocess.run([KPY, "-c", PROBE, BOARD], capture_output=True, text=True)
    line = [l for l in r.stdout.splitlines() if l.startswith("JSON")]
    assert line, r.stdout + r.stderr
    return json.loads(line[0][4:])


def easyeda_pads(code):
    """Pads of JLCPCB's footprint for an LCSC part: [(number, x, y_up)] in mm about the footprint origin."""
    os.makedirs(CACHE, exist_ok=True)
    fn = os.path.join(CACHE, code + ".json")
    if not os.path.exists(fn):
        url = "https://easyeda.com/api/products/%s/components?version=6.4.19.5" % code
        raw = urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=30).read()
        open(fn, "wb").write(raw)
        time.sleep(0.5)
    r = json.load(open(fn, encoding="utf-8"))["result"]
    ds = r["packageDetail"]["dataStr"]
    ox, oy = float(ds["head"]["x"]), float(ds["head"]["y"])
    pads = []
    for s in ds["shape"]:
        f = s.split("~")
        if f[0] == "PAD":                    # EasyEDA units are 10 mil, canvas y points down
            pads.append((f[8], (float(f[2]) - ox) * 0.254, -(float(f[3]) - oy) * 0.254))
    return r["packageDetail"].get("title"), pads


def main():
    lcsc = {}
    for row in csv.DictReader(open(os.path.join(ASM, "glonass_lna-BOM-JLCPCB.csv"), encoding="utf-8")):
        for ref in row["Designator"].split(","):
            lcsc[ref] = row["LCSC Part #"]
    bp = board_pads()
    bad = 0
    for row in csv.DictReader(open(os.path.join(ASM, "glonass_lna-CPL-JLCPCB.csv"), encoding="utf-8")):
        ref, mx, my, rot = row["Designator"], float(row["Mid X"]), float(row["Mid Y"]), float(row["Rotation"])
        pkg, pads = easyeda_pads(lcsc[ref])
        a = math.radians(rot)
        placed = [(n, mx + x * math.cos(a) - y * math.sin(a), my + x * math.sin(a) + y * math.cos(a)) for n, x, y in pads]
        board = [(n, x, -y) for n, x, y in bp[ref]]                 # board y down -> CPL y up
        errs, worst = [], 0.0
        for n, x, y in placed:
            # the pin must land nearest our pad of the same number (any pad for two-pad parts and the SMA), and close
            # to its centre; lands differ a little in pad spacing between the libraries (0402: 0.06-0.08 mm)
            bn, d = min(((bn, math.hypot(x - bx, y - by)) for bn, bx, by in board), key=lambda t: t[1])
            numbered = not (ref in GEOMETRY_ONLY or len(pads) == 2)
            worst = max(worst, d)
            if d > TOL or (numbered and bn != n):
                errs.append("pin %s lands on pad %s (%.2f mm from its centre)" % (n, bn, d))
        status = "ok " if not errs else "BAD"
        bad += bool(errs)
        print("%s %-4s %-9s rot %7.1f  %-42s worst %.2f mm  %s" % (status, ref, lcsc[ref], rot, (pkg or "")[:42], worst,
                                                                "; ".join(errs[:3])))
    print("JLC ROTATION CHECK", "FAILED" if bad else "PASSED", "(%d parts wrong)" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
