#!/usr/bin/env python3
"""Hole spacing and slot sizes, read from the Excellon files: the check KiCad's DRC leaves out.

    python check_holes.py [gerber folder or zip]        (default ../fab_revA/glonass_bms_gerber.zip)

KiCad 10's hole-to-hole rule does not measure distances to slotted holes: a GND via 0.115 mm from one of J1's plated
shell slots passes DRC. This reads what the fab gets instead:
  - every hole is a capsule (a round hole is one of zero length); slots are read in both of KiCad's forms (G85, and
    the routed G00 / M15 / G01 / M16 form);
  - each tool is classed by the TA.AperFunction comment KiCad writes above it (ViaDrill, ComponentDrill, ...);
  - the limits are JLCPCB's (PCB capabilities page, read 2026-11-22):
      via hole-to-hole spacing 0.20 mm, for every pair with a via in it;
      pad hole-to-hole spacing 0.45 mm, for every pair of other holes, plated or not;
      plated slots 0.35 mm wide or more on a multilayer board (0.5 mm on two layers), non-plated slots 1.0 mm;
      a slot at least twice as long (end to end) as it is wide.
Exit code 1 and a list on any failure. make_fab.py runs it on every build, before it writes the zip.
"""
import glob, itertools, math, os, re, sys, zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = os.path.normpath(os.path.join(HERE, "..", "fab_revA", "glonass_bms_gerber.zip"))
VIA_GAP = 0.20                  # JLCPCB "Via Hole-to-Hole Spacing"
PAD_GAP = 0.45                  # JLCPCB "Pad Hole-to-Hole Spacing"
SLOT_W_PLATED = {2: 0.50}       # JLCPCB "Min. Plated Slots Width": 2-layer 0.5 mm, multi-layer 0.35 mm
SLOT_W_PLATED_MULTI = 0.35
SLOT_W_NPTH = 1.0               # JLCPCB "Min. Non-Plated Slots"
SLOT_RATIO = 2.0                # "The length of the slot should be at least 2 times of the width."
TOL = 1e-4                      # mm: KiCad writes coordinates to 0.0001 mm


def _coords(part, x, y, name):
    """X / Y in one coordinate group; a missing one keeps its last value (Excellon is modal)."""
    mx, my = re.search(r"X(-?[\d.]+)", part), re.search(r"Y(-?[\d.]+)", part)
    for m in (mx, my):
        if m and "." not in m.group(1):
            raise ValueError("%s: decimal coordinates expected (kicad-cli --excellon-zeros-format decimal)" % name)
    return (float(mx.group(1)) if mx else x, float(my.group(1)) if my else y)


def parse(name, text):
    """(holes, copper layer count) for one Excellon file. A hole is a dict: a / b, the centre line's ends in board
    coordinates (mm, Y down as in KiCad; a == b for a round hole), d (diameter), plated, kind (the tool's
    TA.AperFunction), tool, file."""
    if "METRIC" not in text:
        raise ValueError("%s: only metric Excellon files are read" % name)
    ff = re.search(r"TF\.FileFunction,(Plated|NonPlated),(\d+),(\d+)", text)
    if not ff:
        raise ValueError("%s: no TF.FileFunction line (plated or not, layer span)" % name)
    plated, layers = ff.group(1) == "Plated", max(int(ff.group(2)), int(ff.group(3)))
    tools, kinds, pending, body = {}, {}, None, False
    holes, cur, x, y, routing, down = [], None, 0.0, 0.0, False, False

    def add(a, b):
        if cur is None:
            raise ValueError("%s: a hole before any tool is selected" % name)
        holes.append(dict(a=(a[0], -a[1]), b=(b[0], -b[1]), d=tools[cur], plated=plated, kind=kinds[cur],
                          tool="T" + cur, file=name))

    for raw in text.splitlines():
        s = raw.strip()
        if not s:
            continue
        m = re.match(r"^; #@! TA\.AperFunction,[^,]+,[^,]+,(\w+)", s)
        if m:
            pending = m.group(1)
            continue
        if s.startswith(";"):
            continue
        if not body:                                 # header: tool table
            m = re.match(r"^T(\d+)C([\d.]+)", s)
            if m:
                if pending is None:
                    raise ValueError("%s: tool T%s has no TA.AperFunction comment (via or component drill?)" % (
                        name, m.group(1)))
                tools[m.group(1)], kinds[m.group(1)], pending = float(m.group(2)), pending, None
            elif s in ("%", "M95"):
                body = True
            continue
        m = re.match(r"^T(\d+)$", s)
        if m:
            cur = None if int(m.group(1)) == 0 else m.group(1)
            if cur is not None and cur not in tools:
                raise ValueError("%s: tool T%s is used but not defined" % (name, cur))
            continue
        if "G85" in s:                               # slot, drill-mode form: start G85 end
            p, q = s.split("G85", 1)
            a = _coords(p, x, y, name)
            b = _coords(q, a[0], a[1], name)
            add(a, b)
            x, y = b
        elif s.startswith("G00"):                    # routed slot: move to its start
            x, y = _coords(s[3:], x, y, name)
            routing = True
        elif s == "M15":
            down = True
        elif s == "M16":
            down = False
        elif s.startswith("G01"):
            n = _coords(s[3:], x, y, name)
            if down:
                add((x, y), n)
            x, y = n
        elif s == "G05":
            routing, down = False, False
        elif s[0] in "XY":
            x, y = _coords(s, x, y, name)
            if not routing:
                add((x, y), (x, y))
        elif s in ("G90", "M30", "M17") or s.startswith("FMAT"):
            continue
        else:
            raise ValueError("%s: line not understood: %r" % (name, s))
    return holes, layers


def _pt_seg(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _seg_seg(a, b, c, d):
    """Shortest distance between segments ab and cd (0 when they cross)."""
    d1, d2, d3, d4 = _cross(c, d, a), _cross(c, d, b), _cross(a, b, c), _cross(a, b, d)
    if d1 and d2 and d3 and d4 and (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0):
        return 0.0
    return min(_pt_seg(a, c, d), _pt_seg(b, c, d), _pt_seg(c, a, b), _pt_seg(d, a, b))


def gap(h, k):
    """Edge-to-edge distance between two holes in mm (negative when they overlap)."""
    return _seg_seg(h["a"], h["b"], k["a"], k["b"]) - (h["d"] + k["d"]) / 2


def desc(h):
    what = {"ViaDrill": "via"}.get(h["kind"], "hole" if h["plated"] else "NPTH hole")
    if h["a"] == h["b"]:
        return "%s %.2f at (%.3f, %.3f)" % (what, h["d"], h["a"][0], h["a"][1])
    return "%s slot %.2f x %.2f (%.3f, %.3f)-(%.3f, %.3f)" % (
        "plated" if h["plated"] else "NPTH", h["d"], math.dist(h["a"], h["b"]) + h["d"],
        h["a"][0], h["a"][1], h["b"][0], h["b"][1])


def load(path):
    """[(name, text)] for the .drl files in a folder or a zip."""
    if os.path.isdir(path):
        return [(os.path.basename(f), open(f, encoding="utf-8").read())
                for f in sorted(glob.glob(os.path.join(path, "*.drl")))]
    with zipfile.ZipFile(path) as z:
        return [(n, z.read(n).decode("utf-8")) for n in sorted(z.namelist()) if n.lower().endswith(".drl")]


def check(path):
    """(failures, report lines, stats) for the drill files in path (a folder or a zip)."""
    files = load(path)
    if not files:
        return ["no .drl files in %s" % path], [], {}
    holes, layers = [], 0
    for name, text in files:
        h, n = parse(name, text)
        holes += h
        layers = max(layers, n)
    fails, best = [], {}
    for h, k in itertools.combinations(holes, 2):
        rule, lim = ("via", VIA_GAP) if "ViaDrill" in (h["kind"], k["kind"]) else ("pad", PAD_GAP)
        g = gap(h, k)
        if rule not in best or g < best[rule][0]:
            best[rule] = (g, h, k)
        if g < lim - TOL:
            fails.append("%s hole-to-hole %.3f mm (JLCPCB minimum %.2f): %s <-> %s" % (rule, g, lim, desc(h), desc(k)))
    wmin_plated = SLOT_W_PLATED.get(layers, SLOT_W_PLATED_MULTI)
    slots = [h for h in holes if h["a"] != h["b"]]
    for s in slots:
        length = math.dist(s["a"], s["b"]) + s["d"]
        wmin = wmin_plated if s["plated"] else SLOT_W_NPTH
        if s["d"] < wmin - TOL:
            fails.append("slot width %.2f mm (JLCPCB minimum %.2f): %s" % (s["d"], wmin, desc(s)))
        if length < SLOT_RATIO * s["d"] - TOL:
            fails.append("slot length %.2f mm is under %.0f x its width: %s" % (length, SLOT_RATIO, desc(s)))
    nvia = sum(h["kind"] == "ViaDrill" for h in holes)
    rep = ["holes: %d in %d files (%d vias, %d other holes, %d of them slots), %d copper layers" % (
        len(holes), len(files), nvia, len(holes) - nvia, len(slots), layers)]
    for rule, lim in (("via", VIA_GAP), ("pad", PAD_GAP)):
        if rule in best:
            g, h, k = best[rule]
            rep.append("closest %s pair: %.3f mm (JLCPCB minimum %.2f): %s <-> %s" % (
                "via" if rule == "via" else "component-hole", g, lim, desc(h), desc(k)))
    for s in slots:
        rep.append("slot: %s, %.1f x its width" % (desc(s), (math.dist(s["a"], s["b"]) + s["d"]) / s["d"]))
    stats = {r: best[r][0] for r in best}
    stats.update(holes=len(holes), vias=nvia, slots=len(slots),
                 slot_width_min=min((s["d"] for s in slots), default=None),
                 slot_ratio_min=min(((math.dist(s["a"], s["b"]) + s["d"]) / s["d"] for s in slots), default=None))
    return fails, rep, stats


def main(argv):
    path = argv[1] if len(argv) > 1 else DEFAULT
    fails, rep, _ = check(path)
    print("check_holes: %s" % path)
    for line in rep:
        print("  " + line)
    for f in fails:
        print("  FAIL " + f)
    print("check_holes: %s" % ("FAILED, %d problem(s)" % len(fails) if fails else "PASSED"))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
