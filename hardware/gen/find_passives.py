"""
Pick JLCPCB parts for the generic passives in the design (prefers basic parts, then stock).
Writes jlc_passives.csv: value,package -> LCSC. Review the file; it is the BOM source.
Run with normal Python: python find_passives.py
"""
import csv
import json
import os
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
API = "https://jlcsearch.tscircuit.com"

# (value as in the schematic, package, query)
NEEDED = [
    ("100k", "0603", ("resistors", {"resistance": 100e3})),
    ("68k", "0603", ("resistors", {"resistance": 68e3})),
    ("9.1k", "0603", ("resistors", {"resistance": 9.1e3})),
    ("22k", "0603", ("resistors", {"resistance": 22e3})),
    ("47k", "0603", ("resistors", {"resistance": 47e3})),
    ("27k", "0603", ("resistors", {"resistance": 27e3})),
    ("10k", "0603", ("resistors", {"resistance": 10e3})),
    ("5.1k", "0603", ("resistors", {"resistance": 5.1e3})),
    ("4.7k", "0603", ("resistors", {"resistance": 4.7e3})),
    ("2.2k", "0603", ("resistors", {"resistance": 2.2e3})),
    ("1k", "0603", ("resistors", {"resistance": 1e3})),
    ("0R", "0603", ("resistors", {"resistance": 0})),
    ("510", "0805", ("resistors", {"resistance": 510})),
    ("220", "0603", ("resistors", {"resistance": 220})),
    ("1.2k", "0603", ("resistors", {"resistance": 1.2e3})),
    ("1.8k", "0603", ("resistors", {"resistance": 1.8e3})),
    ("22", "0805", ("resistors", {"resistance": 22})),
    ("100nF", "0603", ("capacitors", {"capacitance": 100e-9, "min_v": 16})),
    ("100nF/50V", "0603", ("capacitors", {"capacitance": 100e-9, "min_v": 50})),
    ("1uF", "0603", ("capacitors", {"capacitance": 1e-6, "min_v": 10})),
    ("10uF", "0805", ("capacitors", {"capacitance": 10e-6, "min_v": 10})),
    ("22uF", "0805", ("capacitors", {"capacitance": 22e-6, "min_v": 6.3})),
    ("22uF/10V", "0805", ("capacitors", {"capacitance": 22e-6, "min_v": 10})),
    ("10uF/50V", "1206", ("capacitors", {"capacitance": 10e-6, "min_v": 50})),
]

# Basic parts the search API does not rank first (checked by LCSC number on 2026-12-15)
KNOWN_BASIC = {
    ("9.1k", "0603"): ("C23260", "0603WAF9101T5E"),
    ("22k", "0603"): ("C31850", "0603WAF2202T5E"),
    ("27k", "0603"): ("C22967", "0603WAF2702T5E"),
    ("2.2k", "0603"): ("C4190", "0603WAF2201T5E"),
    ("10uF/50V", "1206"): ("C13585", "CL31A106KBHNNNE"),
    ("510", "0805"): ("C17734", "0805W8F5100T5E"),
    ("220", "0603"): ("C22962", "0603WAF2200T5E"),
    ("1.2k", "0603"): ("C22765", "0603WAF1201T5E"),
    ("22", "0805"): ("C17561", "0805W8F220JT5E"),
    ("47k", "0603"): ("C25819", "0603WAF4702T5E"),
}


def get(path):
    req = urllib.request.Request(API + path, headers={"User-Agent": "bom-tool/1.0"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def pick(kind, package, q):
    if kind == "resistors":
        rows = get(f"/resistors/list.json?package={package}&resistance={q['resistance']:g}")["resistors"]
        rows = [r for r in rows if abs(r["resistance"] - q["resistance"]) < 1e-6 * max(1, q["resistance"])]
    else:
        rows = get(f"/capacitors/list.json?package={package}&capacitance={q['capacitance']:g}")["capacitors"]
        rows = [r for r in rows if abs(r.get("capacitance_farads", 0) - q["capacitance"]) < 1e-3 * q["capacitance"]
                and (r.get("voltage_rating") or 0) >= q["min_v"]]
    rows = [r for r in rows if r.get("in_stock")]
    rows.sort(key=lambda r: (not r.get("is_basic"), not r.get("is_preferred"), -r.get("stock", 0)))
    return rows[0] if rows else None


def main():
    out = []
    for value, package, (kind, q) in NEEDED:
        if (value, package) in KNOWN_BASIC:
            lcsc, mfr = KNOWN_BASIC[(value, package)]
            print(f"{value:10} {package}  {lcsc:<10} basic     {mfr}")
            out.append((value, package, lcsc, "basic", mfr))
            continue
        r = pick(kind, package, q)
        if r is None:
            print("NOT FOUND", value, package)
            out.append((value, package, "", "", ""))
            continue
        tag = "basic" if r.get("is_basic") else ("preferred" if r.get("is_preferred") else "extended")
        print(f"{value:10} {package}  C{r['lcsc']:<9} {tag:9} {r['mfr']}")
        out.append((value, package, f"C{r['lcsc']}", tag, r["mfr"]))
    with open(os.path.join(HERE, "jlc_passives.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["value", "package", "lcsc", "type", "mfr"])
        w.writerows(out)


if __name__ == "__main__":
    main()
