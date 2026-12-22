#!/usr/bin/env python3
"""Check the JLCPCB placement file against JLCPCB's own footprints, pad by pad (every part here is on the BOTTOM).

    python check_jlc_rotation.py            exit 0 = every placed part lands on its pads with the right pin numbers
    python check_jlc_rotation.py --offsets  also print the rotation offset each LCSC part needs (for make_fab.py)

JLCPCB places each part with the footprint from its own (EasyEDA) library, turned by the CPL rotation about the CPL
point. For a bottom-side part this script assumes the convention the CPL is written for (the JLCPCB KiCad plugin's,
documented by KiBot): the board is seen from below, flipped left to right, and the footprint (top view) is turned
counter-clockwise by the CPL rotation in that view. In top-view coordinates (y up): pad = C + Mx * Rot(R) * q.
Under the other convention found in the wild (mirror first, then turn in the top view: pad = C + Rot(R) * Mx * q)
a part whose rotation is 90 or 270 comes out turned by 180; those parts are listed so they can be checked in
JLCPCB's placement preview.

A pin passes when it lands on our pad with the same number (inside its copper or within TOL of its centre); a pad
JLCPCB numbers but we leave unnumbered (FPC and switch tabs) or a two-pad passive only has to land on some pad.
"""
import csv, json, math, os, subprocess, sys, tempfile, time, urllib.error, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
ASM = os.path.join(ROOT, "fab_revA", "assembly")
BOARD = os.path.join(ROOT, "kicad", "glonass_bms.kicad_pcb")
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")
KPY = os.environ.get("KICAD_PYTHON", os.path.join(os.path.dirname(CLI), "python.exe"))
CACHE = os.path.join(tempfile.gettempdir(), "easyeda_fp_cache")
TOL = 0.15                                   # mm, pin centre to our pad centre
GEOMETRY_ONLY = ("J1", "J2")                 # J1: combined pin names (A1B12 ...); J2: unpolarised 2 x 20 socket
HEADERS = {"User-Agent": "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) "
                         "Chrome/130.0 Safari/537.36",
           "Referer": "https://easyeda.com/", "Accept": "application/json, text/javascript, */*; q=0.01"}
PROBE = r"""
import pcbnew, sys, json
b = pcbnew.LoadBoard(sys.argv[1])
out = {}
for fp in b.GetFootprints():
    pads = []
    for p in fp.Pads():
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            continue
        bb = p.GetBoundingBox()
        pads.append([p.GetNumber(), pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y),
                     pcbnew.ToMM(bb.GetX()), pcbnew.ToMM(bb.GetY()), pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom())])
    out[fp.GetReference()] = dict(pads=pads, rot=fp.GetOrientationDegrees(), bottom=fp.IsFlipped())
print("JSON" + json.dumps(out))
"""


def board_parts():
    r = subprocess.run([KPY, "-c", PROBE, BOARD], capture_output=True, text=True)
    line = [l for l in r.stdout.splitlines() if l.startswith("JSON")]
    assert line, r.stdout + r.stderr
    return json.loads(line[0][4:])


def easyeda_pads(code):
    """Pads of JLCPCB's footprint for an LCSC part: [(number, x, y_up)] in mm about the footprint origin."""
    os.makedirs(CACHE, exist_ok=True)
    fn = os.path.join(CACHE, code + ".json")
    if not os.path.exists(fn):
        raw = None
        for host in ("easyeda.com", "lceda.cn"):     # easyeda.com rate-limits with 403; lceda.cn serves the same API
            url = "https://%s/api/products/%s/components?version=6.4.19.5" % (host, code)
            try:
                raw = urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=30).read()
                break
            except urllib.error.HTTPError:
                continue
        assert raw, "no footprint for " + code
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


def place(pads, cx, cy, rot, mirror_first=False):
    a = math.radians(rot)
    out = []
    for n, x, y in pads:
        if mirror_first:
            x = -x
        rx, ry = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)
        out.append((n, cx + (rx if mirror_first else -rx), cy + ry))
    return out


def check(ref, placed, board):
    """board: [(number, x, y_up, x0, y0_up, x1, y1_up)]; returns (errors, worst distance)."""
    ours = {p[0] for p in board if p[0]}
    errs, worst = [], 0.0
    for n, x, y in placed:
        def lands(p):
            return p[3] - 0.05 <= x <= p[5] + 0.05 and p[4] - 0.05 <= y <= p[6] + 0.05 or math.hypot(x - p[1], y - p[2]) <= TOL
        numbered = ref not in GEOMETRY_ONLY and not (ref[0] in "RCL" and len(board) == 2) and n in ours
        cands = [p for p in board if (p[0] == n if numbered else True)]
        d = min(math.hypot(x - p[1], y - p[2]) for p in cands)
        worst = max(worst, d)
        if not any(lands(p) for p in cands):
            near = min(board, key=lambda p: math.hypot(x - p[1], y - p[2]))
            errs.append("pin %s lands %.2f mm from pad %s" % (n, math.hypot(x - near[1], y - near[2]), near[0] or "tab"))
    return errs, worst


def main():
    want_offsets = "--offsets" in sys.argv
    lcsc = {}
    for row in csv.DictReader(open(os.path.join(ASM, "glonass_bms-BOM-JLCPCB.csv"), encoding="utf-8")):
        for ref in row["Designator"].split(","):
            lcsc[ref] = row["LCSC Part #"]
    parts = board_parts()
    bad, flip_sensitive, offsets = 0, [], {}
    for row in csv.DictReader(open(os.path.join(ASM, "glonass_bms-CPL-JLCPCB.csv"), encoding="utf-8")):
        ref, mx, my, rot = row["Designator"], float(row["Mid X"]), float(row["Mid Y"]), float(row["Rotation"])
        assert row["Layer"] == "Bottom" and parts[ref]["bottom"], ref
        pkg, pads = easyeda_pads(lcsc[ref])
        # board pads in CPL coordinates (y up); bounding boxes flipped accordingly
        board = [(n, x, -y, x0, -y1, x1, -y0) for n, x, y, x0, y0, x1, y1 in parts[ref]["pads"]]
        errs, worst = check(ref, place(pads, mx, my, rot), board)
        good = [dr for dr in (0, 90, 180, 270) if not check(ref, place(pads, mx, my, rot + dr), board)[0]]
        alt = [dr for dr in (0, 90, 180, 270) if not check(ref, place(pads, mx, my, rot + dr, True), board)[0]]
        if good and alt and 0 in good and 0 not in alt:
            flip_sensitive.append(ref)
        if good:
            base = (180.0 - parts[ref]["rot"]) % 360.0
            offsets.setdefault(lcsc[ref], set()).add(round((rot + good[0] - base) % 360.0))
        status = "ok " if not errs else "BAD"
        bad += bool(errs)
        print("%s %-4s %-9s rot %6.1f %-38s worst %.2f  %s%s" % (status, ref, lcsc[ref], rot, (pkg or "")[:38], worst,
              "; ".join(errs[:2]), ("   passes at +%s" % good) if errs and good else ""))
    print("Parts whose JLCPCB placement turns by 180 under the other bottom-side convention (check them in the "
          "placement preview): %s" % (", ".join(flip_sensitive) or "none"))
    if want_offsets:
        print("offsets needed (LCSC: degrees added to 180 - KiCad orientation):",
              {k: sorted(v) for k, v in sorted(offsets.items()) if v != {0}})
    print("JLC ROTATION CHECK", "FAILED" if bad else "PASSED", "(%d parts wrong)" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
