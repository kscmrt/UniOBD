"""
JLCPCB manufacturing files from the KiCad board:
  jlcpcb/gerbers.zip  - Gerbers + Excellon drill
  jlcpcb/bom.csv      - Comment, Designator, Footprint, LCSC Part #
  jlcpcb/cpl.csv      - Designator, Mid X, Mid Y, Layer, Rotation
Run with normal Python: python export_jlc.py
"""
import csv
import math
import os
import re
import shutil
import subprocess
import sys
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sexpr import find, first, parse  # noqa: E402

KDIR = os.path.join(HERE, "..", "kicad")
OUT = os.path.join(HERE, "..", "jlcpcb")
PCB = os.path.join(KDIR, "obd_adapter.kicad_pcb")
NET = os.path.join(KDIR, "obd_adapter.net")
CLI = "C:/Program Files/KiCad/10.0/bin/kicad-cli.exe"

# Not placed by JLCPCB: hand-soldered OBD pads, solder jumpers (copper only)
NOT_ASSEMBLED = re.compile(r"^(J2|JP\d+)$")


def run(*args):
    subprocess.run([CLI, *args], check=True, stdout=subprocess.DEVNULL)


def gerbers():
    tmp = os.path.join(OUT, "gerbers")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp)
    run("pcb", "export", "gerbers", "--layers",
        "F.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts",
        "--subtract-soldermask", "-o", tmp + "/", PCB)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm",
        "-o", tmp + "/", PCB)
    z = os.path.join(OUT, "gerbers.zip")
    with zipfile.ZipFile(z, "w", zipfile.ZIP_DEFLATED) as f:
        for n in sorted(os.listdir(tmp)):
            f.write(os.path.join(tmp, n), n)
    shutil.rmtree(tmp)
    return z


def passive_map():
    m = {}
    with open(os.path.join(HERE, "jlc_passives.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            m[(r["value"], r["package"])] = r["lcsc"]
    return m


def components():
    root = parse(open(NET, encoding="utf-8").read())
    out = []
    for c in find(first(root, "components"), "comp"):
        props = {}
        for p in find(c, "property"):  # (property (name "LCSC") (value "C123")); dnp has no value
            v = first(p, "value")
            props[first(p, "name")[1]] = v[1] if v else ""
        fp = first(c, "footprint")
        out.append({"ref": first(c, "ref")[1], "value": first(c, "value")[1],
                    "footprint": fp[1] if fp else "", "lcsc": props.get("LCSC", ""),
                    "dnp": "dnp" in props})
    return out


def bom(comps):
    pm = passive_map()
    groups, missing = {}, []
    for c in comps:
        if NOT_ASSEMBLED.match(c["ref"]) or c["dnp"]:
            continue
        lcsc = c["lcsc"]
        if not lcsc:
            pkg = re.search(r"_(0402|0603|0805|1206|1210)_", c["footprint"])
            lcsc = pm.get((c["value"], pkg.group(1) if pkg else ""), "")
        if not lcsc:
            missing.append(c["ref"])
        key = (c["value"], c["footprint"].split(":")[-1], lcsc)
        groups.setdefault(key, []).append(c["ref"])
    path = os.path.join(OUT, "bom.csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (val, fp, lcsc), refs in sorted(groups.items(), key=lambda g: g[1][0]):
            w.writerow([val, ",".join(sorted(refs, key=natural)), fp, lcsc])
    return path, missing, sum(len(r) for r in groups.values())


def natural(s):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


def rotations():
    """JLC footprint orientation per LCSC part (jlc_rotations.csv): rotation to add, and the
    offset from the KiCad origin to JLC's part centre (mm, KiCad footprint frame, y down).
    Measured against the part's JLC/EasyEDA footprint by pad position and pin function."""
    m = {}
    with open(os.path.join(HERE, "jlc_rotations.csv"), encoding="utf-8") as f:
        for r in csv.DictReader(f):
            m[r["lcsc"]] = (float(r["rotation"]), float(r["offset_x"]), float(r["offset_y"]))
    return m


def cpl(comps):
    skip = {c["ref"] for c in comps if NOT_ASSEMBLED.match(c["ref"]) or c["dnp"]}
    lcsc = {c["ref"]: c["lcsc"] for c in comps}
    rot = rotations()
    passive_lcscs = set(passive_map().values())
    missing = sorted({lcsc[c["ref"]] for c in comps if c["ref"] not in skip and lcsc[c["ref"]]
                      and lcsc[c["ref"]] not in rot and lcsc[c["ref"]] not in passive_lcscs})
    if missing:  # a new part: measure its JLC orientation first
        raise SystemExit("no JLC rotation in jlc_rotations.csv for: " + " ".join(missing))
    raw = os.path.join(OUT, "pos_raw.csv")
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "front", "-o", raw, PCB)
    path = os.path.join(OUT, "cpl.csv")
    n = 0
    with open(raw, encoding="utf-8") as fi, open(path, "w", newline="", encoding="utf-8") as fo:
        w = csv.writer(fo)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in csv.DictReader(fi):
            if r["Ref"] in skip:
                continue
            corr, ox, oy = rot.get(lcsc.get(r["Ref"], ""), (0.0, 0.0, 0.0))
            a = math.radians(float(r["Rot"]))
            # pos file is y-up: offset (ox, -oy) turned by the footprint rotation
            x = float(r["PosX"]) + ox * math.cos(a) - (-oy) * math.sin(a)
            y = float(r["PosY"]) + ox * math.sin(a) + (-oy) * math.cos(a)
            angle = (float(r["Rot"]) + corr) % 360
            w.writerow([r["Ref"], f"{x:.4f}mm", f"{y:.4f}mm", "Top", f"{angle:g}"])
            n += 1
    os.remove(raw)
    return path, n


def main():
    os.makedirs(OUT, exist_ok=True)
    comps = components()
    print("gerbers:", gerbers())
    p, missing, count = bom(comps)
    print("bom:", p, count, "parts")
    if missing:
        print("NO LCSC NUMBER:", " ".join(missing))
    p, n = cpl(comps)
    print("cpl:", p, n, "placements")
    if missing:
        sys.exit(1)


if __name__ == "__main__":
    main()
