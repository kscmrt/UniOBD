"""
Build the Rev A.1 PCB from the schematic netlist, using KiCad's pcbnew API.
Run with KiCad's Python:
    "C:/Program Files/KiCad/10.0/bin/python.exe" make_pcb.py place     # place parts, outline, zones
    "C:/Program Files/KiCad/10.0/bin/python.exe" make_pcb.py route     # Freerouting + zone fill
"""
import os
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sexpr import find, first, parse  # noqa: E402

import obd_adapter  # noqa: E402  (parts with their schematic block)

KDIR = os.path.join(HERE, "..", "kicad")
NETLIST = os.path.join(KDIR, "obd_adapter.net")
BOARD = os.path.join(KDIR, "obd_adapter.kicad_pcb")
FPDIR = "C:/Program Files/KiCad/10.0/share/kicad/footprints"
# Official freerouting-cli 2.6.0 Windows build (bundles its own Java runtime)
FREEROUTING = os.path.join(os.environ["USERPROFILE"], "tools", "freerouting", "cli", "freerouting-cli.exe")

OX, OY = 100.0, 100.0  # board origin on the KiCad canvas (mm)
W, H = 76.0, 66.0

mm = pcbnew.FromMM


def P(x, y):
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))


# Explicit 0.50 mm gridded placement for all 109 schematic components: (x, y, rotation) in board coordinates
PLACE = {
    # === LOCKED MECHANICAL / ENCLOSURE ANCHORS ===
    "J2":  (3.0, 14.0, 0),          # OBD pigtail pads, pin 1 top-left
    "U6":  (W - 12.75, 11.5, -90),  # ESP32-WROOM-32E, antenna flush with right edge
    "J1":  (63.0, H - 3.7, 0),      # USB-C, opening at bottom edge
    "SW3": (15.5, 59.0, 90),        # K-line extra pins (2.54mm 4P DIP)
    "SW4": (50.0, 61.0, 0),         # B-CAN NORMAL/TERS DPDT slide switch
    "D20": (44.53, 19.12, 0),       # Status LED aligned to enclosure light pipe
    "SW1": (46.79, 24.84, 0),       # RESET tactile switch aligned to enclosure hole
    "SW2": (54.88, 24.84, 0),       # BOOT tactile switch aligned to enclosure hole

    # === ZONE 1: OBD ESD PROTECTION BARRIER (x=10.0, uniform 4.0 mm vertical pitch) ===
    "D6":  (10.0, 16.5, 0),   # HS-CAN ESD
    "D7":  (10.0, 20.5, 0),   # MS-CAN ESD
    "D8":  (10.0, 24.5, 0),   # FT-CAN ESD
    "D61": (10.0, 28.5, 0),   # J1850 ESD

    # === ZONE 2A: AUTOMOTIVE POWER INPUT -> 500 kHz BUCK -> 3.3V LDO (monotonic Left -> Right) ===
    # Input protection bar (x=11.5, uniform 4.5 mm vertical pitch)
    "F1":  (11.5, 3.0, 0),    # 500mA/60V Polyfuse
    "D1":  (11.5, 7.5, 180),  # SS34 reverse polarity (pad 2 VBAT_F left, pad 1 VBAT_P right)
    "D2":  (11.5, 12.0, 0),   # SMBJ22A TVS (pad 1 VBAT_P left, pad 2 GND right)
    # 500 kHz Buck tight switching loop around U1=(22.0, 7.0, 180):
    # U1 rot=180 puts SW(2)/VIN(3)/GND(1) on right toward L1/C1/C2 and FB(4)/EN(5)/CB(6) on left.
    "U1":  (22.0, 7.0, 180),  # LMR51420XDDCR (500 kHz)
    "C1":  (22.0, 2.0, 0),    # 10uF/50V bulk VIN
    "C2":  (22.0, 4.25, 0),   # 100nF/50V HF VIN
    "C3":  (22.0, 9.75, 0),   # 100nF/50V CB-SW bootstrap
    "R1":  (18.75, 5.25, 90), # 100k EN pull-up
    "R3":  (18.75, 8.75, 90), # 9.1k FB bottom
    "R2":  (16.75, 8.75, 90), # 68k FB top
    "L1":  (28.0, 7.0, 0),    # 10uH SRN6045 (pad 1 SW left -> U1, pad 2 +5V right -> C4/C5)
    "C4":  (33.0, 5.0, 90),   # 22uF/25V +5V buck output
    "C5":  (33.0, 9.0, 90),   # 22uF/25V +5V buck output
    # 3.3V LDO stage (TPS73733DCQR SOT-223-6 with GND thermal tab on top)
    "U2":  (39.0, 5.5, 90),   # TPS73733DCQR
    "C6":  (37.0, 11.25, 0),  # 10uF +5V LDO input
    "C7":  (41.0, 11.25, 0),  # 22uF +3V3 LDO output

    # === ZONE 2B: SLEEP POWER SWITCHES (symmetric twin pairs + D13 Zener) & VBAT ADC DIVIDER ===
    "Q5":  (17.5, 14.5, 0),   # +5V_CAN high-side P-FET
    "Q6":  (21.75, 14.5, 0),  # +5V_CAN N-FET gate driver
    "Q7":  (26.0, 14.5, 0),   # VJ_IN 60V high-side P-FET (SI2309CDS)
    "Q8":  (30.25, 14.5, 0),  # VJ_IN N-FET gate driver
    "R6":  (17.5, 17.5, 0),   # 100k Q5 gate pull-up
    "R9":  (21.75, 17.5, 0),  # 100k BUS_PWR pull-down
    "D13": (26.0, 17.5, 0),   # BZT52C10S 10V gate protection Zener for Q7
    "R7":  (30.0, 17.5, 0),   # 100k Q7 gate pull-up
    "R8":  (33.5, 17.5, 0),   # 47k Q7 divider
    "D5":  (35.5, 14.5, 0),   # BAT54S VBAT_SENSE clamp
    "R4":  (40.5, 13.75, 0),  # 100k VBAT_SENSE top
    "R5":  (40.5, 15.75, 0),  # 22k VBAT_SENSE bottom
    "C8":  (40.5, 17.75, 0),  # 100nF VBAT_SENSE filter

    # === ZONE 3: CAN BUS (U3/U4/U5 rot=180: CANH/L face left toward J2, TXD/RXD face right toward U6) ===
    # Symmetric twin HS-CAN & MS-CAN cells (identical passive offsets dx=+6.0, dy=-2.0/0/+2.0)
    "U3":  (17.0, 23.0, 180), # HS-CAN TJA1051T/3
    "C10": (23.0, 21.0, 0),   # 100nF +5V_CAN
    "C11": (23.0, 23.0, 0),   # 100nF +3V3
    "R10": (23.0, 25.0, 0),   # 10k HS_S silent pull-up
    "U4":  (17.0, 30.0, 180), # MS-CAN TJA1051T/3
    "C13": (23.0, 28.0, 0),   # 100nF +5V_CAN
    "C14": (23.0, 30.0, 0),   # 100nF +3V3
    "R11": (23.0, 32.0, 0),   # 10k MS_S silent pull-up
    # Fault-tolerant B-CAN (U5 + aligned top row + right column)
    "U5":  (31.0, 27.5, 180), # TJA1055T/3
    "C16": (27.0, 21.0, 0),   # 100nF +5V
    "C17": (31.0, 21.0, 0),   # 100nF/50V VBAT_P
    "R12": (35.0, 21.0, 0),   # 2.2k FT_RTH
    "R13": (39.0, 21.0, 0),   # 2.2k FT_RTL
    "R14": (37.5, 24.5, 0),   # 100k FT_STB
    "R15": (37.5, 26.5, 0),   # 100k FT_EN
    "R16": (37.5, 28.5, 0),   # 4.7k FT_RXD pull-up
    "R17": (37.5, 30.5, 0),   # 4.7k FT_ERR pull-up
    "R18": (41.0, 25.5, 90),  # 33k 0805 U5 ~{WAKE} series transient protection

    # === ZONE 4: K-LINE & L-LINE (twin aligned horizontal rows at y=36.0 and y=40.5) ===
    "R32": (10.5, 36.0, 0),   # 510 0805 K pull-up
    "D10": (14.5, 36.0, 0),   # 1N4148WS K blocking
    "Q1":  (19.0, 36.0, 0),   # 2N7002 K driver
    "R30": (23.5, 35.0, 0),   # 1k K gate
    "R31": (23.5, 37.0, 0),   # 100k K gate PD
    "R33": (27.5, 35.0, 0),   # 27k K_RX divider top
    "R34": (27.5, 37.0, 0),   # 10k K_RX divider bottom
    "D11": (31.5, 36.0, 0),   # 1N4148WS K_RX clamp
    # L-line row aligned directly underneath K-line
    "R37": (10.5, 40.5, 0),   # 510 0805 L pull-up
    "D12": (14.5, 40.5, 0),   # 1N4148WS L blocking
    "Q2":  (19.0, 40.5, 0),   # 2N7002 L driver
    "R35": (23.5, 39.5, 0),   # 1k L gate
    "R36": (23.5, 41.5, 0),   # 100k L gate PD

    # === ZONE 5: SAE J1850 PWM/VPW (complete self-contained band y=44.0..50.0) ===
    "U8":  (12.5, 47.0, 0),   # LM317 SOT-223
    "C60": (19.0, 44.5, 0),   # 100nF/50V VJ_IN
    "C61": (19.0, 47.0, 0),   # 10uF VJ
    "R60": (19.0, 49.5, 0),   # 220 ADJ
    "R61": (23.0, 44.5, 0),   # 1.2k ADJ
    "R62": (23.0, 47.0, 0),   # 1.8k ADJ
    "R63": (23.0, 49.5, 0),   # 100k J_VSEL PD
    "Q60": (27.5, 47.0, 0),   # 2N7002 VSEL
    "Q61": (32.5, 45.0, 0),   # MMBT3906 Bus+ PNP
    "Q62": (32.5, 49.0, 0),   # 2N7002 Bus+ pre-driver
    "R64": (37.0, 44.0, 0),   # 10k
    "R65": (37.0, 46.0, 0),   # 2.2k
    "R66": (37.0, 48.0, 0),   # 100k
    "D60": (37.0, 50.0, 0),   # 1N4148WS
    "R67": (41.5, 45.0, 0),   # 22 0805 Bus+
    "R68": (41.5, 48.0, 0),   # 10k Bus+ PD
    "Q63": (46.0, 45.5, 0),   # 2N7002 Bus- driver
    "R69": (46.0, 49.0, 0),   # 100k Bus- gate PD
    "Q64": (50.5, 45.0, 0),   # MMBT3904 Bus+ receiver
    "R70": (50.5, 49.0, 0),   # 22 0805 Bus-
    "R71": (55.0, 44.0, 0),   # 22k receiver divider
    "R72": (55.0, 46.0, 0),   # 10k receiver divider
    "R73": (55.0, 48.0, 0),   # 10k receiver collector PU

    # === ZONE 6: ESP32 SUPPORT COLUMN (aligned x=45.5 beside U6) ===
    "C20": (45.5, 2.5, 0),    # 10uF +3V3
    "C21": (45.5, 5.0, 0),    # 100nF +3V3
    "R40": (45.5, 7.25, 0),   # 10k EN
    "C22": (45.5, 9.5, 0),    # 1uF EN
    "R41": (45.5, 11.75, 0),  # 10k IO0
    "R42": (45.5, 14.0, 0),   # 10k IO15
    "R43": (45.5, 16.25, 0),  # 220 LED (directly above D20)
    "D22": (62.0, 23.5, 0),   # PWR Green LED (KT-0603G)
    "R44": (62.0, 26.0, 0),   # 1k PWR LED resistor
    "D23": (66.0, 23.5, 0),   # LINK Blue LED (KT-0603B)
    "R45": (66.0, 26.0, 0),   # 220 LINK LED resistor

    # === ZONE 7: USB-C & CH340C (vertical symmetry centered on J1 x=63.0) ===
    "D21": (63.0, 54.5, 90),  # USBLC6-2SC6 (straight-through vertical DP/DM)
    "R50": (58.5, 54.5, 90),  # 5.1k CC1 (symmetric left of D21)
    "R51": (67.5, 54.5, 90),  # 5.1k CC2 (symmetric right of D21)
    "C31": (71.0, 54.5, 90),  # 100nF VBUS decoupling
    "D4":  (63.0, 49.0, 0),   # SS34 USB power OR diode
    "U7":  (63.0, 39.5, 0),   # CH340C centered on J1 axis
    "C30": (63.0, 32.5, 0),   # 100nF CH340C VCC
    "Q3":  (57.0, 36.0, 0),   # UMH3N auto-reset
    "JP5": (57.0, 32.5, 0),   # AUTO-RESET solder jumper (bridged)
}

# Bottom-side (B.Cu) production & service test points in one straight axis (y=58.0, pitch=3.5 mm)
TESTPOINTS = [
    ("TP1",  "VBAT", "/VBAT_P",  12.0, 58.0),
    ("TP2",  "+5V",  "+5V",      15.5, 58.0),
    ("TP3",  "+3V3", "+3V3",     19.0, 58.0),
    ("TP4",  "GND",  "GND",      22.5, 58.0),
    ("TP5",  "CANH", "/HS_H",    26.0, 58.0),
    ("TP6",  "CANL", "/HS_L",    29.5, 58.0),
    ("TP7",  "K",    "/K",       33.0, 58.0),
    ("TP8",  "TX",   "/U0TXD",   36.5, 58.0),
    ("TP9",  "RX",   "/U0RXD",   40.0, 58.0),
    ("TP10", "EN",   "/ESP_EN",  43.5, 58.0),
    ("TP11", "BOOT", "/ESP_IO0", 47.0, 58.0),
]

# M2.5 mounting holes for the enclosure (hardware/enclosure), board-only footprints
HOLES = [(3.0, 3.0), (W - 3.0, 39.0), (3.0, H - 3.0), (W - 3.0, H - 3.0)]
HOLE_KEEPOUT = 3.2  # radius kept free of parts (screw head)
FIDUCIALS = [(3.5, 45.0), (3.5, 55.0), (71.5, 48.0)]  # 3 asymmetric top fiducials for PnP
FID_KEEPOUT = 2.0
POWER_NETS = {
    "VBAT_IN", "VBAT_F", "VBAT_P", "VBUS", "+5V", "+5V_CAN", "+3V3",
    "BUCK_SW", "VJ_IN", "VJ", "GND",
}
# Switch panel: kept free of other components (enclosure window + silkscreen table)
PANEL = (8.0, 51.5, 55.5, 65.5)
# ESP32 footprint keepout (15 mm around the antenna) clipped to the board: no copper here
ANTENNA_KEEPOUT = (69.8, 0, W, 35.6)


def read_netlist():
    root = parse(open(NETLIST, encoding="utf-8").read())
    comps = {}
    for c in find(first(root, "components"), "comp"):
        ref = first(c, "ref")[1]
        fp = first(c, "footprint")
        props = {}
        for p in find(c, "property"):
            v = first(p, "value")
            props[first(p, "name")[1]] = v[1] if v else ""
        comps[ref] = {
            "value": first(c, "value")[1],
            "footprint": fp[1] if fp else "",
            "props": props,
        }
    nets = {}
    for n in find(first(root, "nets"), "net"):
        name = first(n, "name")[1]
        for node in find(n, "node"):
            nets[(first(node, "ref")[1], first(node, "pin")[1])] = name
    return comps, nets


def bbox_mm(fp):
    """Courtyard box (falls back to pads) in board coordinates."""
    cy = fp.GetCourtyard(pcbnew.F_CrtYd)
    if cy.OutlineCount():
        b = cy.BBox()
    else:
        b = fp.GetBoundingBox(False, False)
    return (pcbnew.ToMM(b.GetX()) - OX, pcbnew.ToMM(b.GetY()) - OY,
            pcbnew.ToMM(b.GetRight()) - OX, pcbnew.ToMM(b.GetBottom()) - OY)


def overlaps(a, b, gap=0.15):
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1] or b[3] + gap <= a[1])


def setup_rules(board):
    ds = board.GetDesignSettings()
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetTrackWidth(mm(0.25))
    nc.SetClearance(mm(0.15))
    nc.SetViaDiameter(mm(0.6))
    nc.SetViaDrill(mm(0.3))
    ds.SetCopperLayerCount(2)
    ds.m_MinThroughDrill = mm(0.2)       # ESP32 thermal vias; JLCPCB minimum
    ds.m_CopperEdgeClearance = mm(0.3)   # JLCPCB minimum copper to edge
    # KiCad reads board constraints from the project file, not the board
    import json
    pro = BOARD.replace(".kicad_pcb", ".kicad_pro")
    data = json.load(open(pro)) if os.path.exists(pro) else {}
    rules = data.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {})
    rules.update({"min_through_hole_diameter": 0.2, "min_copper_edge_clearance": 0.3,
                  "min_clearance": 0.15, "min_track_width": 0.15, "min_via_diameter": 0.5,
                  "min_hole_clearance": 0.25, "min_hole_to_hole": 0.25})
    ns_json = data.setdefault("net_settings", {})
    classes = [c for c in ns_json.get("classes", []) if c.get("name") != "Power"]
    for c in classes:
        if c.get("name") == "Default":
            c["clearance"] = 0.15
            c["track_width"] = 0.25
    classes.append({
        "bus_width": 12, "clearance": 0.15, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
        "diff_pair_width": 0.2, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
        "name": "Power", "priority": 1, "track_width": 0.5, "tuning_profile": "",
        "via_diameter": 0.6, "via_drill": 0.3, "wire_width": 6,
    })
    ns_json["classes"] = classes
    patterns = []
    for pnet in sorted(POWER_NETS):
        patterns.append({"netclass": "Power", "pattern": pnet})
        if not pnet.startswith("+") and pnet != "GND":
            patterns.append({"netclass": "Power", "pattern": "/" + pnet})
    ns_json["netclass_patterns"] = patterns
    json.dump(data, open(pro, "w"), indent=2)
    with open(BOARD.replace(".kicad_pcb", ".kicad_dru"), "w", newline="\n") as f:
        f.write('(version 1)\n(rule "single thermal spoke ok"\n  (constraint min_resolved_spokes 1))\n'
                # Freerouting necks auto-reset lines down between the UMH3N (SOT-363) pads; JLC makes 0.1 mm
                '(rule "auto-reset neckdown"\n  (condition "A.NetName == \'/RTS\' || A.NetName == \'/DTR\'")\n'
                '  (constraint track_width (min 0.1mm)))\n')


def apply_netclasses(board):
    ns = board.GetDesignSettings().m_NetSettings
    nc = pcbnew.NETCLASS("Power")
    nc.SetTrackWidth(mm(0.5))
    nc.SetClearance(mm(0.15))
    nc.SetViaDiameter(mm(0.6))
    nc.SetViaDrill(mm(0.3))
    ns.SetNetclass("Power", nc)
    for netname in board.GetNetInfo().NetsByName():
        name = str(netname)
        if name.lstrip("/") in POWER_NETS:
            ns.SetNetclassPatternAssignment(name, "Power")
    board.SynchronizeNetsAndNetClasses(False)


def silk_text(board, text, x, y, h=0.9, thick=0.14, justify="center", layer=pcbnew.F_SilkS, angle=0.0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(h * 0.85), mm(h)))
    t.SetTextThickness(mm(thick))
    t.SetPosition(P(x, y))
    if angle:
        t.SetTextAngleDegrees(angle)
    if layer == pcbnew.B_SilkS:
        t.SetMirrored(True)
    if justify == "left":
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    elif justify == "right":
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_RIGHT)
    board.Add(t)
    return t


def silk_line(board, x0, y0, x1, y1, width=0.12, layer=pcbnew.F_SilkS):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(P(x0, y0))
    s.SetEnd(P(x1, y1))
    s.SetLayer(layer)
    s.SetWidth(mm(width))
    board.Add(s)
    return s


def silk_rect(board, x0, y0, x1, y1, width=0.12, layer=pcbnew.F_SilkS):
    silk_line(board, x0, y0, x1, y0, width, layer)
    silk_line(board, x1, y0, x1, y1, width, layer)
    silk_line(board, x1, y1, x0, y1, width, layer)
    silk_line(board, x0, y1, x0, y0, width, layer)


def _text_box_mm(txt_obj):
    bb = txt_obj.GetBoundingBox()
    return (pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY,
            pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY)


def add_labels(board):
    """Unified typography, functional zone frames, OBD pinout, switch table, and B-side info block."""
    silk_boxes = []

    def txt(s, x, y, h=0.9, thick=0.14, justify="center", layer=pcbnew.F_SilkS, angle=0.0):
        t = silk_text(board, s, x, y, h=h, thick=thick, justify=justify, layer=layer, angle=angle)
        if layer == pcbnew.F_SilkS:
            silk_boxes.append(_text_box_mm(t))
        return t

    def line(x0, y0, x1, y1, width=0.12, layer=pcbnew.F_SilkS):
        s = silk_line(board, x0, y0, x1, y1, width=width, layer=layer)
        if layer == pcbnew.F_SilkS:
            silk_boxes.append((min(x0, x1) - width, min(y0, y1) - width, max(x0, x1) + width, max(y0, y1) + width))
        return s

    def rect(x0, y0, x1, y1, width=0.12, layer=pcbnew.F_SilkS):
        line(x0, y0, x1, y0, width, layer)
        line(x1, y0, x1, y1, width, layer)
        line(x1, y1, x0, y1, width, layer)
        line(x0, y1, x0, y0, width, layer)

    # --- 1. SW3 & SW4 Switch Panel (F.SilkS) ---
    rect(23.2, 52.0, 44.5, 64.9, 0.12)
    rect(44.8, 52.0, 55.3, 64.9, 0.12)
    for i, px in enumerate((11.69, 14.23, 16.77, 19.31), start=1):
        txt(str(i), px, 52.8, h=0.9, thick=0.14)
    # Per 2.54-4P TPGT datasheet: slider pushed toward pins 5..8 (top in rot=90) = ON
    txt("ON^", 21.7, 52.8, h=0.8, thick=0.13)
    txt("OFFv", 21.7, 64.6, h=0.8, thick=0.13)
    txt("K-HATTI EK PIN (DEF:OFF)", 23.6, 53.5, h=0.85, thick=0.14, justify="left")
    txt("1:P1  Fiat/Alfa ABS/EPS", 23.6, 56.0, h=0.82, thick=0.13, justify="left")
    txt("2:P3  Fiat (FORD:OFF!)", 23.6, 58.2, h=0.82, thick=0.13, justify="left")
    txt("3:P8  BMW / Fiat", 23.6, 60.4, h=0.82, thick=0.13, justify="left")
    txt("4:P12 Fiat/Alfa", 23.6, 62.6, h=0.82, thick=0.13, justify="left")

    x4, y4 = PLACE["SW4"][:2]
    txt("FIAT B-CAN", x4, 53.4, h=0.9, thick=0.14)
    txt("PIN 1 / 9", x4, 55.1, h=0.85, thick=0.13)
    txt("DEF:NORM", x4, 56.9, h=0.8, thick=0.13)
    txt("< NORM  TERS >", x4, 64.0, h=0.8, thick=0.13)

    # --- 2. OBD J2 Labels & Pin 1 Marker (F.SilkS) ---
    txt("OBD-II", 3.5, 9.8, h=1.2, thick=0.15)
    txt("P1", 1.2, 11.4, h=0.85, thick=0.14)
    # Pin 1 triangle/arrow
    line(0.6, 13.7, 1.2, 14.0, 0.15)
    line(0.6, 14.3, 1.2, 14.0, 0.15)
    line(0.6, 13.7, 0.6, 14.3, 0.15)
    txt("P16:+12V", 4.3, 34.4, h=0.8, thick=0.13)

    # --- 3. Zone Headings & Control / Jumper Labels (F.SilkS) ---
    txt("GUC/BUCK", 28.5, 1.3, h=1.2, thick=0.15)
    txt("CAN BUS", 23.0, 19.5, h=1.0, thick=0.14)
    txt("K/L-LINE", 36.5, 34.5, h=1.2, thick=0.15)
    txt("J1850", 27.5, 43.5, h=1.1, thick=0.14)
    txt("USB-C", 70.8, 58.2, h=0.95, thick=0.14)
    txt("RST", 46.79, 29.4, h=0.9, thick=0.14)
    txt("BOOT", 54.88, 29.4, h=0.9, thick=0.14)
    txt("STS", 44.53, 21.0, h=0.85, thick=0.13)
    txt("PWR", 62.0, 21.6, h=0.85, thick=0.13)
    txt("LINK", 66.0, 21.6, h=0.85, thick=0.13)
    txt("UniOBD Rev B.0", 63.0, 29.5, h=1.2, thick=0.15)

    # Thin functional zone separator lines on F.SilkS (avoiding pads & antenna keepout)
    line(8.2, 18.8, 42.5, 18.8, 0.12)   # Power / CAN divider
    line(8.2, 33.4, 42.5, 33.4, 0.12)   # CAN / K-line divider
    line(8.2, 42.5, 56.5, 42.5, 0.12)   # K-line / J1850 divider
    line(8.2, 51.3, 56.5, 51.3, 0.12)   # J1850 / Switch panel divider

    # --- 4. Bottom-Side (B.SilkS) OBD Pinout Table, Product Tracking & Test Point Labels ---
    # Solder-side OBD-II 16-pin reference table (mirrored so it reads cleanly from bottom)
    silk_rect(board, 8.5, 11.5, 42.0, 34.5, 0.12, layer=pcbnew.B_SilkS)
    silk_text(board, "OBD-II PINOUT (LEHIM YUZEYI)", 25.25, 13.0, h=1.0, thick=0.14, layer=pcbnew.B_SilkS)
    obd_rows = [
        ("1:OBD1  2:J1850+", "9:OBD9   10:J1850-"),
        ("3:MS_H  4:GND",    "11:MS_L  12:OBD12"),
        ("5:GND   6:HS_H",   "13:NC    14:HS_L"),
        ("7:K     8:OBD8",   "15:L     16:+12V"),
    ]
    for idx, (col1, col2) in enumerate(obd_rows):
        yy = 16.0 + idx * 4.5
        silk_text(board, col1, 40.5, yy, h=0.85, thick=0.13, justify="left", layer=pcbnew.B_SilkS)
        silk_text(board, col2, 24.5, yy, h=0.85, thick=0.13, justify="left", layer=pcbnew.B_SilkS)

    # Bottom Product & Production Tracking Block (centered in clear B.SilkS area)
    silk_rect(board, 12.0, 36.5, 55.0, 50.0, 0.14, layer=pcbnew.B_SilkS)
    silk_text(board, "UniOBD - UNIVERSAL OBD-II", 33.5, 38.5, h=1.3, thick=0.15, layer=pcbnew.B_SilkS)
    silk_text(board, "PCB REV: B.0  |  2026-12", 33.5, 41.2, h=0.95, thick=0.14, layer=pcbnew.B_SilkS)
    silk_text(board, "ESP32 + 3xCAN + K/L + J1850 + USB-C", 33.5, 43.8, h=0.85, thick=0.13, layer=pcbnew.B_SilkS)
    silk_text(board, "S/N: [            ]   QC: [   ]", 33.5, 47.2, h=0.9, thick=0.14, layer=pcbnew.B_SilkS)

    # Bottom Test Point Header & Labels (TP1..TP11 at y=58.0)
    silk_text(board, "TEST NOKTALARI (B.Cu)", 29.5, 53.5, h=1.1, thick=0.15, layer=pcbnew.B_SilkS)
    for _, lbl, _, tx, ty in TESTPOINTS:
        silk_text(board, lbl, tx, ty + 2.2, h=0.85, thick=0.13, layer=pcbnew.B_SilkS)

    return silk_boxes


def place_references(board, fps, existing_silk_boxes):
    """Place all F.SilkS component designators cleanly without colliding with pads, holes, or other silk."""
    # Collect F.Cu copper pads (with 0.35 mm clearance), mounting holes, fiducials, and footprint silkscreen
    copper_boxes = []
    fp_silk_boxes = list(existing_silk_boxes)
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.IsOnLayer(pcbnew.F_Cu):
                bb = pad.GetBoundingBox()
                copper_boxes.append((
                    pcbnew.ToMM(bb.GetX()) - OX - 0.35,
                    pcbnew.ToMM(bb.GetY()) - OY - 0.35,
                    pcbnew.ToMM(bb.GetRight()) - OX + 0.35,
                    pcbnew.ToMM(bb.GetBottom()) - OY + 0.35,
                ))
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS:
                gb = g.GetBoundingBox()
                fp_silk_boxes.append((
                    pcbnew.ToMM(gb.GetX()) - OX - 0.12,
                    pcbnew.ToMM(gb.GetY()) - OY - 0.12,
                    pcbnew.ToMM(gb.GetRight()) - OX + 0.12,
                    pcbnew.ToMM(gb.GetBottom()) - OY + 0.12,
                ))
    for hx, hy in HOLES:
        copper_boxes.append((hx - 2.6, hy - 2.6, hx + 2.6, hy + 2.6))
    for fx, fy in FIDUCIALS:
        copper_boxes.append((fx - 1.6, fy - 1.6, fx + 1.6, fy + 1.6))

    placed_text = list(fp_silk_boxes)

    # Place larger/fixed ICs & connectors first, then passives
    ordered = sorted(fps.items(), key=lambda kv: (0 if kv[0][0] in "UJSDFL" else 1, kv[0]))
    for ref, fp in ordered:
        rtxt = fp.Reference()
        rtxt.SetLayer(pcbnew.F_SilkS)
        rtxt.SetVisible(True)
        cx, cy, _ = PLACE[ref]
        cb = bbox_mm(fp)
        if ref == "U6":
            cb = (cx - 12.75, cy - 9.0, cx + 5.25, cy + 9.0)

        # Candidate offsets relative to component center/courtyard (all >= 0.8 mm height per DRC rule)
        candidates = [
            (cx, cb[1] - 0.85, 0.0, 0.8),
            (cx, cb[3] + 0.85, 0.0, 0.8),
            (cb[0] - 0.90, cy, 90.0, 0.8),
            (cb[2] + 0.90, cy, 90.0, 0.8),
            (cx, cb[1] - 1.35, 0.0, 0.8),
            (cx, cb[3] + 1.35, 0.0, 0.8),
            (cb[0] - 1.35, cy, 0.0, 0.8),
            (cb[2] + 1.35, cy, 0.0, 0.8),
            (cb[0] - 1.35, cy, 90.0, 0.8),
            (cb[2] + 1.35, cy, 90.0, 0.8),
        ]
        if ref == "J2":
            candidates = [(6.5, 11.0, 0.0, 0.85)] + candidates
        elif ref == "J1":
            candidates = [(57.0, 62.2, 0.0, 0.85)] + candidates
        elif ref == "U6":
            candidates = [(55.0, 2.2, 0.0, 0.9)] + candidates
        elif ref == "SW3":
            candidates = [(10.2, 52.8, 0.0, 0.85)] + candidates
        elif ref == "SW4":
            candidates = [(50.0, 58.3, 0.0, 0.8), (56.5, 61.0, 90.0, 0.8)] + candidates

        chosen = None
        for tx, ty, ang, sz in candidates:
            rtxt.SetTextSize(pcbnew.VECTOR2I(mm(sz * 0.85), mm(sz)))
            rtxt.SetTextThickness(mm(0.12))
            rtxt.SetTextAngleDegrees(ang)
            rtxt.SetPosition(P(tx, ty))
            tb = _text_box_mm(rtxt)
            if tb[0] < 0.55 or tb[1] < 0.55 or tb[2] > W - 0.55 or tb[3] > H - 0.55:
                continue
            if ref not in ("SW3", "SW4") and overlaps(tb, PANEL, gap=0.0):
                continue
            if any(overlaps(tb, c, gap=0.05) for c in copper_boxes):
                continue
            if any(overlaps(tb, s, gap=0.12) for s in placed_text):
                continue
            chosen = tb
            break

        if chosen is None:
            # Radial search at 0.8 mm height
            for r_step in (1.6, 2.3, 3.0, 3.7, 4.4, 5.1):
                for ddx, ddy, ang in ((0, -r_step, 0), (0, r_step, 0), (-r_step, 0, 90), (r_step, 0, 90),
                                      (-r_step, -r_step, 0), (r_step, -r_step, 0), (-r_step, r_step, 0), (r_step, r_step, 0)):
                    rtxt.SetTextSize(pcbnew.VECTOR2I(mm(0.8 * 0.85), mm(0.8)))
                    rtxt.SetTextThickness(mm(0.12))
                    rtxt.SetTextAngleDegrees(ang)
                    rtxt.SetPosition(P(cx + ddx, cy + ddy))
                    tb = _text_box_mm(rtxt)
                    if tb[0] < 0.55 or tb[1] < 0.55 or tb[2] > W - 0.55 or tb[3] > H - 0.55:
                        continue
                    if ref not in ("SW3", "SW4") and overlaps(tb, PANEL, gap=0.0):
                        continue
                    if any(overlaps(tb, c, gap=0.05) for c in copper_boxes):
                        continue
                    if any(overlaps(tb, s, gap=0.12) for s in placed_text):
                        continue
                    chosen = tb
                    break
                if chosen is not None:
                    break

        if chosen is not None:
            placed_text.append(chosen)
        else:
            rtxt.SetLayer(pcbnew.F_Fab)
            rtxt.SetPosition(P(cx, cy))


def add_outline(board):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(P(0, 0))
    s.SetEnd(P(W, H))
    s.SetLayer(pcbnew.Edge_Cuts)
    s.SetWidth(mm(0.1))
    board.Add(s)


def rect_outline(zone, r):
    o = zone.Outline()
    o.NewOutline()
    for x, y in ((r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])):
        o.Append(mm(OX + x), mm(OY + y))


def rule_area(board, r, allow_fill):
    k = pcbnew.ZONE(board)
    k.SetIsRuleArea(True)
    k.SetLayerSet(pcbnew.LSET.AllCuMask())
    k.SetDoNotAllowTracks(True)
    k.SetDoNotAllowVias(True)
    k.SetDoNotAllowZoneFills(not allow_fill)
    k.SetDoNotAllowPads(False)
    k.SetDoNotAllowFootprints(False)
    rect_outline(k, r)
    board.Add(k)


def add_zones(board, gnd):
    # GND pours are added by route() after routing, so the router connects GND with tracks
    rule_area(board, ANTENNA_KEEPOUT, allow_fill=False)
    for fx, fy in FIDUCIALS:
        rule_area(board, (fx - 1.6, fy - 1.6, fx + 1.6, fy + 1.6), allow_fill=False)
    e = 0.5  # keep router tracks this far from the board edge
    for r in ((0, 0, W, e), (0, H - e, W, H), (0, 0, e, H), (W - e, 0, W, H)):
        rule_area(board, r, allow_fill=True)


def add_pours(board, gnd):
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(gnd)
        z.SetLocalClearance(mm(0.25))
        z.SetMinThickness(mm(0.2))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        rect_outline(z, (0.5, 0.5, W - 0.5, H - 0.5))
        board.Add(z)


def place():
    comps, nets = read_netlist()
    if set(PLACE) != set(comps):
        missing = sorted(set(comps) - set(PLACE))
        extra = sorted(set(PLACE) - set(comps))
        raise SystemExit(f"PLACE mismatch: missing={missing}, extra={extra}")

    board = pcbnew.BOARD()
    setup_rules(board)

    netinfo = {}
    for name in sorted(set(nets.values())):
        n = pcbnew.NETINFO_ITEM(board, name)
        board.Add(n)
        netinfo[name] = n

    parts = {p.ref: p for p in obd_adapter.parts}
    fps = {}
    for ref, c in comps.items():
        lib, name = c["footprint"].split(":")
        fp = pcbnew.FootprintLoad(os.path.join(FPDIR, lib + ".pretty"), name)
        if fp is None:
            raise SystemExit(f"{ref}: footprint {c['footprint']} not found")
        fp.SetFPIDAsString(c["footprint"])
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.Value().SetVisible(False)
        fp.Value().SetLayer(pcbnew.F_Fab)
        fp.Reference().SetTextSize(pcbnew.VECTOR2I(mm(0.8 * 0.85), mm(0.8)))
        fp.Reference().SetTextThickness(mm(0.12))
        fp.Reference().SetLayer(pcbnew.F_SilkS)
        for k in ("LCSC", "MPN"):
            if c["props"].get(k):
                fp.SetField(k, c["props"][k])
        for fld in fp.GetFields():
            if fld.GetName() in ("LCSC", "MPN"):
                fld.SetVisible(False)
                fld.SetLayer(pcbnew.F_Fab)
        if parts[ref].dnp:
            fp.SetDNP(True)
        if ref == "JP5":
            fp.SetExcludedFromBOM(False)
        if ref == "J1":
            m3d = pcbnew.FP_3DMODEL()
            m3d.m_Filename = "${KICAD10_3DMODEL_DIR}/Connector_USB.3dshapes/USB_C_Receptacle_GCT_USB4105-xx-A_16P_TopMnt_Horizontal.step"
            fp.Models().clear()
            fp.Add3DModel(m3d)
        board.Add(fp)
        for pad in fp.Pads():
            net = nets.get((ref, pad.GetNumber()))
            if net in netinfo:
                pad.SetNet(netinfo[net])
        fps[ref] = fp

    apply_netclasses(board)

    # pins in the netlist without a pad = footprint mismatch
    for (ref, pin), net in nets.items():
        if net in netinfo and not any(p.GetNumber() == pin for p in fps[ref].Pads()):
            raise SystemExit(f"{ref} pin {pin} ({net}) has no pad")

    # Apply explicit gridded coordinates & verify zero courtyard overlaps
    boxes = {}
    for ref, (x, y, rot) in PLACE.items():
        fps[ref].SetOrientationDegrees(rot)
        fps[ref].SetPosition(P(x, y))
        if ref == "U6":
            boxes[ref] = (x - 12.75 - 0.2, y - 9.0 - 0.2, W, y + 9.0 + 0.2)
        else:
            boxes[ref] = bbox_mm(fps[ref])

    refs_sorted = sorted(boxes)
    for i in range(len(refs_sorted)):
        for j in range(i + 1, len(refs_sorted)):
            r1, r2 = refs_sorted[i], refs_sorted[j]
            if overlaps(boxes[r1], boxes[r2], gap=0.15):
                raise SystemExit(f"Courtyard overlap: {r1} {boxes[r1]} <-> {r2} {boxes[r2]}")

    for i, (hx, hy) in enumerate(HOLES):
        h = pcbnew.FootprintLoad(os.path.join(FPDIR, "MountingHole.pretty"), "MountingHole_2.7mm_M2.5")
        h.SetReference(f"H{i + 1}")
        h.SetValue("M2.5")
        h.SetAttributes(h.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM
                        | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        h.Reference().SetVisible(False)
        h.SetPosition(P(hx, hy))
        board.Add(h)
    for i, (fx, fy) in enumerate(FIDUCIALS):
        fid = pcbnew.FootprintLoad(os.path.join(FPDIR, "Fiducial.pretty"), "Fiducial_1mm_Mask2mm")
        fid.SetReference(f"FID{i + 1}")
        fid.SetValue("Fiducial")
        fid.SetAttributes(fid.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM
                          | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        fid.Reference().SetVisible(False)
        fid.SetPosition(P(fx, fy))
        board.Add(fid)

    # Add aligned bottom-side test points (board-only footprints)
    for tref, lbl, netname, tx, ty in TESTPOINTS:
        tp = pcbnew.FootprintLoad(os.path.join(FPDIR, "TestPoint.pretty"), "TestPoint_Pad_D1.0mm")
        tp.SetReference(tref)
        tp.SetValue(lbl)
        tp.SetAttributes(tp.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM
                         | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        tp.Reference().SetVisible(False)
        tp.Value().SetVisible(False)
        tp.SetPosition(P(tx, ty))
        for pad in tp.Pads():
            if netname in netinfo:
                pad.SetNet(netinfo[netname])
        board.Add(tp)
        tp.Flip(P(tx, ty), False)

    add_outline(board)
    silk_boxes = add_labels(board)
    place_references(board, fps, silk_boxes)
    add_zones(board, netinfo["GND"])
    board.Save(BOARD)
    print(f"placed {len(fps)} components + {len(TESTPOINTS)} testpoints -> {BOARD}")


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    qx, qy = ax + t * dx, ay + t * dy
    return ((px - qx) ** 2 + (py - qy) ** 2) ** 0.5


def stitch_gnd(board, pitch=3.0):
    """GND vias on a grid wherever they clear everything else; keep only vias that reach
    filled GND copper on both layers."""
    gnd = board.FindNet("GND")
    VIA_R, CLR = 0.3, 0.25
    tracks, vias = [], []
    for t in board.GetTracks():
        a, b = t.GetStart(), t.GetEnd()
        is_via = t.GetClass() == "PCB_VIA"
        width = t.GetWidth(pcbnew.F_Cu) if is_via else t.GetWidth()
        item = (pcbnew.ToMM(a.x) - OX, pcbnew.ToMM(a.y) - OY, pcbnew.ToMM(b.x) - OX, pcbnew.ToMM(b.y) - OY,
                pcbnew.ToMM(width) / 2)
        (vias if is_via else tracks).append(item)
    pads = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            pads.append((pcbnew.ToMM(bb.GetX()) - OX, pcbnew.ToMM(bb.GetY()) - OY,
                         pcbnew.ToMM(bb.GetRight()) - OX, pcbnew.ToMM(bb.GetBottom()) - OY))
    added, new_vias = [], []

    def _can_place_via(vx, vy):
        if not (1.5 <= vx <= W - 1.5 and 1.5 <= vy <= H - 1.5):
            return False
        if ANTENNA_KEEPOUT[0] - 1 <= vx <= ANTENNA_KEEPOUT[2] and ANTENNA_KEEPOUT[1] <= vy <= ANTENNA_KEEPOUT[3] + 1:
            return False
        if any((vx - hx) ** 2 + (vy - hy) ** 2 <= HOLE_KEEPOUT ** 2 for hx, hy in HOLES):
            return False
        if any((vx - fx) ** 2 + (vy - fy) ** 2 <= FID_KEEPOUT ** 2 for fx, fy in FIDUCIALS):
            return False
        if any(_seg_dist(vx, vy, *t[:4]) <= VIA_R + t[4] + CLR for t in tracks):
            return False
        if any(((vx - v[0]) ** 2 + (vy - v[1]) ** 2) ** 0.5 <= 2 * VIA_R + CLR + 0.3 for v in vias + added):
            return False
        if any(p[0] - VIA_R - CLR < vx < p[2] + VIA_R + CLR and p[1] - VIA_R - CLR < vy < p[3] + VIA_R + CLR for p in pads):
            return False
        return True

    def _add_via(vx, vy):
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(P(vx, vy))
        v.SetWidth(mm(0.6))
        v.SetDrill(mm(0.3))
        v.SetNet(gnd)
        board.Add(v)
        new_vias.append(v)
        added.append((vx, vy, vx, vy, 0))

    # Priority GND vias next to ESD devices and U1/U2 thermal/ground pads
    priority_refs = {"D2", "D6", "D7", "D8", "D21", "D61", "U1", "U2"}
    offsets = [(1.2, 0), (-1.2, 0), (0, 1.2), (0, -1.2),
               (1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0),
               (1.6, 0), (-1.6, 0), (0, 1.6), (0, -1.6),
               (2.0, 0), (-2.0, 0), (0, 2.0), (0, -2.0)]
    for fp in board.GetFootprints():
        if fp.GetReference() not in priority_refs:
            continue
        for pad in fp.Pads():
            if pad.GetNetname() != "GND":
                continue
            px = pcbnew.ToMM(pad.GetPosition().x) - OX
            py = pcbnew.ToMM(pad.GetPosition().y) - OY
            placed_for_pad = 0
            for dx, dy in offsets:
                if _can_place_via(px + dx, py + dy):
                    _add_via(px + dx, py + dy)
                    placed_for_pad += 1
                    limit = 4 if fp.GetReference() == "U2" else (2 if fp.GetReference() == "U1" else 1)
                    if placed_for_pad >= limit:
                        break

    y = 2.0
    while y < H - 1.5:
        x = 2.0
        while x < W - 1.5:
            if _can_place_via(x, y):
                _add_via(x, y)
            x += pitch
        y += pitch
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    zones = [z for z in board.Zones() if not z.GetIsRuleArea() and z.GetNetname() == "GND"]
    removed = 0
    for t in new_vias:
        hits = {z.GetLayer() for z in zones if z.HitTestFilledArea(z.GetLayer(), t.GetPosition(), 0)}
        if len(hits) < 2:
            board.Remove(t)
            removed += 1
    # router vias on GND that ended up touching nothing
    ends = set()
    for t in board.GetTracks():
        if t.GetClass() != "PCB_VIA":
            ends.add((t.GetStart().x, t.GetStart().y))
            ends.add((t.GetEnd().x, t.GetEnd().y))
    for t in list(board.GetTracks()):
        if t.GetClass() == "PCB_VIA" and t.GetNetname() == "GND" and t not in new_vias:
            pos = t.GetPosition()
            hits = {z.GetLayer() for z in zones if z.HitTestFilledArea(z.GetLayer(), pos, 0)}
            if not hits and (pos.x, pos.y) not in ends:
                board.Remove(t)
                removed += 1
    filler.Fill(board.Zones())
    print(f"stitching vias: {len(added) - removed} kept, {removed} removed")


def route():
    board = pcbnew.LoadBoard(BOARD)
    # pcbnew's SWIG wrappers break after Remove() or a second LoadBoard() in one process,
    # so the placed board must come without pours: run "place" before every "route".
    if any(not z.GetIsRuleArea() for z in board.Zones()):
        raise SystemExit("board already has pours: run 'make_pcb.py place' first")
    apply_netclasses(board)
    dsn = BOARD.replace(".kicad_pcb", ".dsn")
    ses = BOARD.replace(".kicad_pcb", ".ses")
    if not pcbnew.ExportSpecctraDSN(board, dsn):
        raise SystemExit("DSN export failed")
    cmd = [FREEROUTING, "-de", dsn, "-do", ses, "-mp", "50"]
    if not (len(sys.argv) > 2 and sys.argv[2] == "--reuse-ses" and os.path.exists(ses)):
        print(" ".join(cmd))
        subprocess.run(cmd, check=True)
    if not pcbnew.ImportSpecctraSES(board, ses):
        raise SystemExit("SES import failed")
    add_pours(board, board.FindNet("GND"))
    stitch_gnd(board)
    board.Save(BOARD)
    print("routed ->", BOARD)


if __name__ == "__main__":
    {"place": place, "route": route}[sys.argv[1]]()
