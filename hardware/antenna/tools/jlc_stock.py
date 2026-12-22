#!/usr/bin/env python3
"""Read the live JLCPCB stock of every line in the LNA board's assembly BOM.

    python jlc_stock.py [boards]      default 5 boards; writes ../fab_revA/jlcpcb_stock_read_<date>.csv

Orderable quantity is JLCPCB's canPresaleNumber ("Available Order Qty"), not the stock shown. Billed pieces are
max(used + attrition, minimum order). The file sits beside the order notes, outside the folders make_fab.py rewrites.
"""
import csv, json, os, sys, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
FAB = os.path.abspath(os.path.join(HERE, "..", "fab_revA"))
BOM = os.path.join(FAB, "glonass_lna", "assembly", "glonass_lna-BOM-JLCPCB.csv")
URL = "https://cart.jlcpcb.com/shoppingCart/smtGood/getComponentDetail?componentCode="


def fetch(code):
    req = urllib.request.Request(URL + code, headers={"User-Agent": "Mozilla/5.0"})
    for attempt in range(3):
        try:
            with urllib.request.urlopen(req, timeout=40) as r:
                return json.loads(r.read().decode("utf-8", "replace")).get("data") or {}
        except Exception as e:                                   # noqa: BLE001 - retry any network error
            err = e
            time.sleep(3)
    raise RuntimeError("%s: %s" % (code, err))


def main():
    boards = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    rows, short = [], []
    for line in csv.DictReader(open(BOM, encoding="utf-8")):
        code = line["LCSC Part #"]
        d = fetch(code)
        refs = line["Designator"].split(",")
        used = boards * len(refs)
        least, loss = d.get("leastNumber") or 0, d.get("lossNumber") or 0
        orderable = d.get("canPresaleNumber")
        prices = sorted(d.get("prices") or [], key=lambda p: p["startNumber"])
        rows.append({"Designator": line["Designator"], "Comment": line["Comment"], "LCSC": code,
                     "JLC model": d.get("componentModelEn"), "Brand": d.get("componentBrandEn"),
                     "Library": d.get("componentLibraryType"), "Package": d.get("componentSpecificationEn"),
                     "Stock shown": d.get("stockCount"), "Orderable": orderable,
                     "Used": used, "Billed": max(used + loss, least),
                     "Unit price USD": prices[0]["productPrice"] if prices else "",
                     "Read": time.strftime("%Y-%m-%d %H:%M")})
        if not orderable or orderable < max(used + loss, least):
            short.append(code)
        time.sleep(1.0)
    out = os.path.join(FAB, "jlcpcb_stock_read_%s.csv" % time.strftime("%Y-%m-%d"))
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    for r in sorted(rows, key=lambda r: r["Orderable"] or 0):
        print("%-14s %-20s %-9s %-26s %-7s orderable %7s  billed %4d  $%s" % (
            r["Designator"], r["Comment"][:20], r["LCSC"], (r["JLC model"] or "")[:26], r["Library"],
            r["Orderable"], r["Billed"], r["Unit price USD"]))
    print("wrote", out)
    print("SHORT:", short if short else "none")
    return 1 if short else 0


if __name__ == "__main__":
    sys.exit(main())
