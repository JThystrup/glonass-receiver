#!/usr/bin/env python3
"""DRC both boards with kicad-cli (the LNA board with schematic parity) and summarise.

    python check_boards.py [report_dir]      exit 0 = no errors, no unconnected items, no parity items
"""
import os, sys, json, math, subprocess, collections, tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")


def drc(board, parity, out):
    args = [CLI, "pcb", "drc", "--severity-all", "--format", "json", "-o", out]
    if parity:
        args.append("--schematic-parity")
    subprocess.run(args + [os.path.join(KDIR, board)], check=True, capture_output=True)
    return json.load(open(out, encoding="utf-8"))


KPY = os.environ.get("KICAD_PYTHON", os.path.join(os.path.dirname(CLI), "python.exe"))
PROBE = r"""
import pcbnew, sys, json
b = pcbnew.LoadBoard(sys.argv[1])
out = {"holes": [], "pads": {}, "circles": []}
for fp in b.GetFootprints():
    for p in fp.Pads():
        if p.GetDrillSize().x > 0:
            q = p.GetPosition()
            out["holes"].append([fp.GetReference(), p.GetNumber(), round(pcbnew.ToMM(q.x), 3), round(pcbnew.ToMM(q.y), 3),
                                 round(pcbnew.ToMM(p.GetDrillSize().x), 3)])
    if fp.GetReference() == "ANT1":       # the patch copper: ANT1's largest pad
        bb = max((p.GetBoundingBox() for p in fp.Pads()), key=lambda r: r.GetWidth() * r.GetHeight())
        out["patch"] = [round(pcbnew.ToMM(v), 3) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())]
for d in b.GetDrawings():
    if d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_CIRCLE:
        c = d.GetCenter()
        out["circles"].append([round(pcbnew.ToMM(c.x), 3), round(pcbnew.ToMM(c.y), 3), round(2 * pcbnew.ToMM(d.GetRadius()), 3)])
    elif d.GetLayer() == pcbnew.Edge_Cuts and d.GetShape() == pcbnew.SHAPE_T_RECT:
        bb = d.GetBoundingBox()
        out["outline"] = [round(pcbnew.ToMM(v), 3) for v in (bb.GetLeft(), bb.GetTop(), bb.GetRight(), bb.GetBottom())]
print("JSON" + json.dumps(out))
"""


def holes(board):
    r = subprocess.run([KPY, "-c", PROBE, os.path.join(KDIR, board)], capture_output=True, text=True)
    line = [l for l in r.stdout.splitlines() if l.startswith("JSON")]
    assert line, r.stdout + r.stderr
    return json.loads(line[0][4:])


def alignment():
    """The LNA board bolts B.Cu to B.Cu under the patch board: x mirrors about 100, y is shared."""
    lna, patch = holes("glonass_lna.kicad_pcb"), holes("patch_board.kicad_pcb")
    bad = []
    feeds = sorted((x, y) for ref, n, x, y, dr in patch["holes"] if ref == "ANT1" and n == "1")
    probes = sorted((200 - x, y) for ref, n, x, y, dr in lna["holes"] if ref in ("J1", "J3"))
    if len(feeds) != 2 or any(abs(a[0] - b[0]) > 0.01 or abs(a[1] - b[1]) > 0.01 for a, b in zip(feeds, probes)):
        bad.append("probe holes %s do not sit under the patch feed holes %s" % (probes, feeds))
    sma = [(x, y) for ref, n, x, y, dr in lna["holes"] if ref == "J2" and n == "1"]
    if not sma or not patch["circles"]:
        bad.append("SMA or its clearance hole missing")
    else:
        sx, sy = 200 - sma[0][0], sma[0][1]
        cx, cy, dia = patch["circles"][0]
        legs = [(200 - x, y) for ref, n, x, y, dr in lna["holes"] if ref == "J2" and n == "2"]
        reach = max(((x - cx) ** 2 + (y - cy) ** 2) ** 0.5 for x, y in legs) + 2.25 / 2
        if abs(sx - cx) > 0.01 or abs(sy - cy) > 0.01 or reach > dia / 2 - 0.25:
            bad.append("SMA at (%.2f, %.2f) vs hole (%.2f, %.2f) dia %.2f, leg pads reach %.2f" % (sx, sy, cx, cy, dia, reach))
        # the cut-out sits next to a patch corner: its edge keeps >= 5 mm from the patch copper (fringing field) and
        # >= 2 mm from the board edge (the RO4350B web)
        px0, py0, px1, py1 = patch["patch"]
        gap_patch = math.hypot(max(px0 - cx, 0, cx - px1), max(py0 - cy, 0, cy - py1)) - dia / 2
        ex0, ey0, ex1, ey1 = patch["outline"]
        gap_edge = min(cx - ex0, ex1 - cx, cy - ey0, ey1 - cy) - dia / 2
        print("  SMA cut-out edge: %.2f mm from the patch copper, %.2f mm from the board edge" % (gap_patch, gap_edge))
        if gap_patch < 5.0 or gap_edge < 2.0:
            bad.append("SMA cut-out too close: %.2f mm to the patch, %.2f mm to the edge" % (gap_patch, gap_edge))
    m_l = sorted((200 - x, y) for ref, n, x, y, dr in lna["holes"] if ref.startswith("H") and dr > 3)
    m_p = sorted((x, y) for ref, n, x, y, dr in patch["holes"] if ref.startswith("H") and dr > 3)
    if m_l != m_p:
        bad.append("M3 holes differ: %s vs %s" % (m_l, m_p))
    print("===== alignment (LNA mirrored onto the patch board)")
    print("  feeds %s, probes %s, SMA hole %s" % (feeds, probes, patch["circles"]))
    for x in bad:
        print("  FAIL", x)
    return len(bad)


def main():
    rdir = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp()
    os.makedirs(rdir, exist_ok=True)
    bad = 0
    for board, parity in (("patch_board.kicad_pcb", False), ("glonass_lna.kicad_pcb", True)):
        d = drc(board, parity, os.path.join(rdir, board.replace(".kicad_pcb", "_drc.json")))
        print("=====", board)
        for key in ("violations", "unconnected_items", "schematic_parity"):
            items = d.get(key, [])
            c = collections.Counter((v["severity"], v["type"]) for v in items)
            print("  %-18s %3d %s" % (key, len(items), dict(c)))
            for v in items:
                print("     %-7s %-24s %s | %s" % (v["severity"], v["type"], v["description"][:70],
                      " ; ".join(i["description"] + " @(%.2f,%.2f)" % (i["pos"]["x"], i["pos"]["y"]) for i in v["items"])[:200]))
            bad += sum(1 for v in items if v["severity"] == "error" or key != "violations")
    bad += alignment()
    print("BOARD CHECK", "FAILED" if bad else "PASSED", "(%d blocking items)" % bad)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
