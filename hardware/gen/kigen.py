"""
Tiny KiCad schematic generator.

Components are described as data (symbol, value, footprint, pin -> net). Each pin
gets a short wire stub ending in a net label (or a power symbol for power nets),
so connectivity is exact without drawing routed wires. Unused pins get a
no-connect flag. The result is a valid .kicad_sch that KiCad's ERC, netlister and
PCB editor accept.
"""
import os
import re
import uuid as _uuid

from sexpr import Str, dump, find, first, parse

KICAD_SYMBOLS = os.environ.get(
    "KICAD_SYMBOL_DIR", "C:/Program Files/KiCad/10.0/share/kicad/symbols")
GRID = 2.54
STUB = 2.54

POWER_SYMBOLS = {"GND": "power:GND", "+3V3": "power:+3V3", "+5V": "power:+5V", "VBUS": "power:VBUS"}


def uid():
    return Str(str(_uuid.uuid4()))


def snap(v):
    return round(round(v / 1.27) * 1.27, 2)


# ---------------------------------------------------------------- library

class SymbolLib:
    def __init__(self):
        self.files = {}
        self.custom = {}
        self.pin_types = {}  # (lib_id, pin name) -> electrical type override

    def override_pin_type(self, lib_id, pin_name, typ):
        self.pin_types[(lib_id, pin_name)] = typ

    def _apply_overrides(self, lib_id, sym):
        for sub in find(sym, "symbol"):
            for p in find(sub, "pin"):
                t = self.pin_types.get((lib_id, first(p, "name")[1]))
                if t:
                    p[1] = t
        return sym

    def write_custom_lib(self, path, lib_name):
        """Save custom symbols as a KiCad symbol library (names without the lib prefix)."""
        syms = []
        for lib_id, s in self.custom.items():
            if lib_id.split(":")[0] != lib_name:
                continue
            s = list(s)
            s[1] = Str(lib_id.split(":")[1])
            syms.append(s)
        doc = ["kicad_symbol_lib", ["version", 20231120], ["generator", Str("obd_gen")]] + syms
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(dump(doc) + "\n")

    def _lib(self, lib):
        if lib not in self.files:
            path = os.path.join(KICAD_SYMBOLS, lib + ".kicad_sym")
            with open(path, encoding="utf-8") as f:
                root = parse(f.read())
            self.files[lib] = {s[1]: s for s in find(root, "symbol")}
        return self.files[lib]

    def get(self, lib_id):
        """Flattened symbol definition named lib_id (e.g. 'Device:R')."""
        if lib_id in self.custom:
            return self.custom[lib_id]
        lib, name = lib_id.split(":", 1)
        syms = self._lib(lib)
        s = syms[name]
        ext = first(s, "extends")
        if ext:
            parent = syms[ext[1]]
            pname = ext[1]
            props = {p[1]: p for p in find(s, "property")}
            out = [x for x in parent if not (isinstance(x, list) and x[0] in ("property", "symbol"))]
            for p in find(parent, "property"):
                out.append(props.pop(p[1], p))
            out.extend(props.values())
            for sub in find(parent, "symbol"):
                sub = list(sub)
                sub[1] = Str(name + sub[1][len(pname):])
                out.append(sub)
            s = out
        s = parse(dump(s))  # deep copy before modification
        s[1] = Str(lib_id)
        return self._apply_overrides(lib_id, s)

    def add_custom(self, lib_id, ref_prefix, left, right, width=15.24, footprint=""):
        """Box symbol: left/right are lists of (number, name, type) top to bottom."""
        rows = max(len(left), len(right))
        h = (rows + 1) * GRID
        top = h / 2
        body = [
            "symbol", Str(lib_id.split(":")[1] + "_0_1"),
            ["rectangle", ["start", -width / 2, top], ["end", width / 2, -top],
             ["stroke", ["width", 0.254], ["type", "default"]], ["fill", ["type", "background"]]],
        ]
        pins = ["symbol", Str(lib_id.split(":")[1] + "_1_1")]
        for side, items in ((-1, left), (1, right)):
            for i, (num, name, typ) in enumerate(items):
                y = snap(top - GRID * (i + 1))
                x = side * (width / 2 + GRID)
                angle = 0 if side < 0 else 180
                pins.append(["pin", typ, "line", ["at", x, y, angle], ["length", GRID],
                             ["name", Str(name), ["effects", ["font", ["size", 1.27, 1.27]]]],
                             ["number", Str(str(num)), ["effects", ["font", ["size", 1.27, 1.27]]]]])
        sym = ["symbol", Str(lib_id), ["pin_names", ["offset", 1.016]],
               ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"],
               prop("Reference", ref_prefix, 0, top + 1.27),
               prop("Value", lib_id.split(":")[1], 0, -top - 1.27),
               prop("Footprint", footprint, 0, 0, hide=True),
               prop("Datasheet", "", 0, 0, hide=True),
               body, pins]
        self.custom[lib_id] = sym


def prop(name, value, x, y, hide=False, angle=0):
    eff = ["effects", ["font", ["size", 1.27, 1.27]]]
    if hide:
        eff.append(["hide", "yes"])
    return ["property", Str(name), Str(value), ["at", x, y, angle], eff]


def symbol_pins(sym, unit):
    """[(number, name, type, x, y, angle, hidden)] for a unit (common pins included)."""
    out = []
    for sub in find(sym, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", sub[1])
        if not m:
            continue
        u, style = int(m.group(1)), int(m.group(2))
        if style > 1 or u not in (0, unit):
            continue
        for p in find(sub, "pin"):
            at = first(p, "at")
            hidden = any(x == "hide" or (isinstance(x, list) and x[:2] == ["hide", "yes"]) for x in p)
            out.append((first(p, "number")[1], first(p, "name")[1], p[1],
                        float(at[1]), float(at[2]), int(float(at[3])) if len(at) > 3 else 0, hidden))
    return out


def units_of(sym):
    us = set()
    for sub in find(sym, "symbol"):
        m = re.search(r"_(\d+)_(\d+)$", sub[1])
        if m and int(m.group(1)) > 0:
            us.add(int(m.group(1)))
    return sorted(us) or [1]


def bbox(sym):
    xs, ys = [0.0], [0.0]
    for u in units_of(sym):
        for (_, _, _, x, y, _, _) in symbol_pins(sym, u):
            xs.append(x)
            ys.append(y)
    return min(xs), max(xs), min(ys), max(ys)


# ---------------------------------------------------------------- schematic

class Part:
    def __init__(self, ref, lib_id, value, nets, footprint=None, lcsc="", dnp=False, block="", mpn=""):
        self.ref, self.lib_id, self.value = ref, lib_id, value
        self.nets = nets  # pin number or pin name -> net
        self.footprint, self.lcsc, self.dnp, self.block, self.mpn = footprint, lcsc, dnp, block, mpn


class Schematic:
    def __init__(self, title, project):
        self.lib = SymbolLib()
        self.title, self.project = title, project
        self.parts = []
        self.items = []
        self.used_libs = {}
        self.root = uid()
        self.pwr_count = 0
        self.flag_nets = []

    def add(self, *parts):
        self.parts.extend(parts)

    def _use(self, lib_id):
        if lib_id not in self.used_libs:
            self.used_libs[lib_id] = self.lib.get(lib_id)
        return self.used_libs[lib_id]

    def _instance(self, lib_id, ref, value, x, y, unit, sym, footprint=None, lcsc="", dnp=False,
                  hide_ref=False, in_bom=True, mpn=""):
        props = {p[1]: p for p in find(sym, "property")}
        fp = footprint if footprint is not None else (props["Footprint"][2] if "Footprint" in props else "")
        x0, x1, y0, y1 = bbox(sym)
        node = ["symbol", ["lib_id", Str(lib_id)], ["at", x, y, 0], ["unit", unit],
                ["exclude_from_sim", "no"], ["in_bom", "yes" if in_bom else "no"], ["on_board", "yes" if in_bom else "no"],
                ["dnp", "yes" if dnp else "no"], ["uuid", uid()],
                prop("Reference", ref, x, y - y1 - 2.54, hide=hide_ref),
                prop("Value", value, x, y - y0 + 2.54),
                prop("Footprint", fp, x, y, hide=True),
                prop("Datasheet", "", x, y, hide=True)]
        if lcsc:
            node.append(prop("LCSC", lcsc, x, y, hide=True))
        if mpn:
            node.append(prop("MPN", mpn, x, y, hide=True))
        for (num, *_rest) in symbol_pins(sym, unit):
            node.append(["pin", Str(num), ["uuid", uid()]])
        node.append(["instances", ["project", Str(self.project),
                                   ["path", Str("/" + self.root), ["reference", Str(ref)], ["unit", unit]]]])
        self.items.append(node)

    def _wire(self, x1, y1, x2, y2):
        self.items.append(["wire", ["pts", ["xy", x1, y1], ["xy", x2, y2]],
                           ["stroke", ["width", 0], ["type", "default"]], ["uuid", uid()]])

    def _net_end(self, net, x, y, out_angle):
        """Attach net at (x, y); out_angle = direction of the stub in schematic degrees."""
        if net in POWER_SYMBOLS:
            self.pwr_count += 1
            sym = self._use(POWER_SYMBOLS[net])
            self._instance(POWER_SYMBOLS[net], f"#PWR{self.pwr_count:03d}", net, x, y, 1, sym,
                           hide_ref=True, in_bom=False)
            return
        # out_angle uses schematic y-down: 90 = stub going down. KiCad label angles are counter-clockwise.
        angle = {0: 0, 180: 180, 90: 270, 270: 90}[out_angle]
        just = {0: "left", 180: "right", 90: "left", 270: "right"}[angle]
        self.items.append(["label", Str(net), ["at", x, y, angle],
                           ["fields_autoplaced", "yes"],
                           ["effects", ["font", ["size", 1.27, 1.27]], ["justify", just, "bottom"]], ["uuid", uid()]])

    def _place_part(self, part, x, y):
        sym = self._use(part.lib_id)
        for unit in units_of(sym):
            ux = x + (units_of(sym).index(unit)) * 15.24
            self._instance(part.lib_id, part.ref, part.value, ux, y, unit, sym, part.footprint, part.lcsc, part.dnp, mpn=part.mpn)
            seen = set()
            for (num, name, typ, px, py, ang, hidden) in symbol_pins(sym, unit):
                net = part.nets.get(num, part.nets.get(name))
                sx, sy = round(ux + px, 2), round(y - py, 2)
                if (sx, sy) in seen:
                    continue  # stacked / hidden duplicate at the same point
                seen.add((sx, sy))
                if net is None:
                    if typ != "no_connect" and not hidden:
                        self.items.append(["no_connect", ["at", sx, sy], ["uuid", uid()]])
                    continue
                # pin angle points from connection into the body; stub goes the other way
                out = {0: 180, 180: 0, 90: 90, 270: 270}[ang % 360]
                dx, dy = {0: (STUB, 0), 180: (-STUB, 0), 90: (0, STUB), 270: (0, -STUB)}[out]
                ex, ey = round(sx + dx, 2), round(sy + dy, 2)
                self._wire(sx, sy, ex, ey)
                self._net_end(net, ex, ey, out)

    def check(self):
        """Every net named in a part maps to an existing pin."""
        errors = []
        for p in self.parts:
            sym = self.lib.get(p.lib_id)
            keys = set()
            for u in units_of(sym):
                for (num, name, *_r) in symbol_pins(sym, u):
                    keys.add(num)
                    keys.add(name)
            for k in p.nets:
                if k not in keys:
                    errors.append(f"{p.ref}: no pin '{k}' in {p.lib_id}")
        return errors

    def power_flags(self, *nets):
        self.flag_nets.extend(nets)

    def layout(self, blocks, width=380.0):
        """Place parts block by block in rows."""
        y = 30.0
        for block in blocks:
            parts = [p for p in self.parts if p.block == block]
            if not parts:
                continue
            self.items.append(["text", Str(block), ["at", 20, y - 8, 0],
                               ["effects", ["font", ["size", 2.5, 2.5], ["bold", "yes"]], ["justify", "left"]],
                               ["uuid", uid()]])
            x = 30.0
            row_h = 0.0
            for p in parts:
                sym = self.lib.get(p.lib_id)
                x0, x1, y0, y1 = bbox(sym)
                n_units = len(units_of(sym))
                w = (x1 - x0) + 2 * STUB + 22 + (n_units - 1) * 15.24
                h = (y1 - y0) + 2 * STUB + 14
                if x + w > width:
                    x = 30.0
                    y += row_h
                    row_h = 0.0
                cx = snap(x - x0 + STUB + 8)
                cy = snap(y + y1 + STUB + 4)
                self._place_part(p, cx, cy)
                x += w
                row_h = max(row_h, h)
            y += row_h + 14
        # power flags in a final row
        x = 30.0
        for i, net in enumerate(self.flag_nets):
            sym = self._use("power:PWR_FLAG")
            fx, fy = snap(x + i * 20), snap(y)
            self._instance("power:PWR_FLAG", f"#FLG{i + 1:02d}", "PWR_FLAG", fx, fy, 1, sym,
                           hide_ref=True, in_bom=False)
            self._wire(fx, fy, fx, fy + STUB)
            self._net_end(net, fx, round(fy + STUB, 2), 90)
        return y + 20

    def write(self, path, paper="A1"):
        doc = ["kicad_sch", ["version", 20231120], ["generator", Str("obd_gen")],
               ["generator_version", Str("1.0")], ["uuid", self.root], ["paper", Str(paper)],
               ["title_block", ["title", Str(self.title)], ["rev", Str("A")]],
               ["lib_symbols"] + list(self.used_libs.values())]
        doc.extend(self.items)
        doc.append(["sheet_instances", ["path", Str("/"), ["page", Str("1")]]])
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(dump(doc) + "\n")
