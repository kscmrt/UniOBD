"""
Universal OBD adapter, Rev B schematic. Design notes: hardware/TASARIM.md.
Run: python obd_adapter.py  -> ../kicad/obd_adapter.kicad_sch
"""
import csv
import os
import re
import sys

from kigen import Part, Schematic

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "kicad")

FP_R = "Resistor_SMD:R_0603_1608Metric"
FP_C = "Capacitor_SMD:C_0603_1608Metric"
FP_C0805 = "Capacitor_SMD:C_0805_2012Metric"
FP_C1206 = "Capacitor_SMD:C_1206_3216Metric"
FP_JP_BRIDGED = "Jumper:SolderJumper-2_P1.3mm_Bridged_Pad1.0x1.5mm"

sch = Schematic("Universal OBD Adapter", "obd_adapter")
lib = sch.lib

# ---- custom symbols (pinouts verified against datasheets, see TASARIM.md)
lib.add_custom("obd:LMR51420", "U",
               left=[(3, "VIN", "power_in"), (5, "EN", "input"), (1, "GND", "power_in")],
               right=[(6, "CB", "passive"), (2, "SW", "power_out"), (4, "FB", "input")],
               footprint="Package_TO_SOT_SMD:SOT-23-6")
# CH340C at 3.3 V: V3 is tied to VCC (an input here, not a regulator output)
lib.override_pin_type("Interface_USB:CH340C", "V3", "power_in")
lib.add_custom("obd:TJA1055T-3", "U",
               left=[(2, "TXD", "input"), (3, "RXD", "open_collector"), (4, "~{ERR}", "open_collector"),
                     (5, "~{STB}", "input"), (6, "EN", "input"), (7, "~{WAKE}", "input"), (1, "INH", "output")],
               right=[(14, "BAT", "power_in"), (10, "VCC", "power_in"), (11, "CANH", "bidirectional"),
                      (12, "CANL", "bidirectional"), (8, "RTH", "passive"), (9, "RTL", "passive"),
                      (13, "GND", "power_in")],
               width=17.78, footprint="Package_SO:SOIC-14_3.9x8.7mm_P1.27mm")
# C&K JS202011JCQN slide switch: pole A = 1-2-3, pole B = 4-5-6 (2 and 5 common)
lib.add_custom("obd:SW_DPDT", "SW",
               left=[(2, "A", "passive"), (5, "B", "passive")],
               right=[(1, "A1", "passive"), (3, "A3", "passive"), (4, "B1", "passive"), (6, "B3", "passive")],
               width=10.16, footprint="Button_Switch_SMD:SW_DPDT_CK_JS202011JCQN")
lib.add_custom("obd:PESD1CAN", "D",
               left=[(1, "L1", "passive"), (2, "L2", "passive")],
               right=[(3, "GND", "passive")],
               width=7.62, footprint="Package_TO_SOT_SMD:SOT-323_SC-70")
# TI TPS73733DCQR (SOT-223-6): Pin 1=IN, 2=OUT, 3+Tab=GND, 4=NR (NC), 5=EN (per SBVS067P)
lib.add_custom("obd:TPS73733DCQ", "U",
               left=[(1, "IN", "power_in"), (5, "EN", "input"), (3, "GND", "power_in")],
               right=[(2, "OUT", "power_out"), (4, "NR", "passive")],
               width=15.24, footprint="Package_TO_SOT_SMD:SOT-223-6_TabPin3")

parts = []


def add(*ps):
    parts.extend(ps)


def _load_passives():
    m = {}
    with open(os.path.join(HERE, "jlc_passives.csv"), encoding="utf-8") as f:
        for row in csv.DictReader(f):
            m[(row["value"], row["package"])] = (row["lcsc"], row["mfr"])
    return m


PASSIVES = _load_passives()


def _passive_ids(val, fp, lcsc, mpn):
    m = re.search(r"_(0402|0603|0805|1206|1210)_", fp or "")
    p_lcsc, p_mpn = PASSIVES.get((val, m.group(1) if m else ""), ("", ""))
    return lcsc or p_lcsc, mpn or p_mpn


def R(ref, val, a, b, block, lcsc="", dnp=False, fp=FP_R, mpn=""):
    lcsc, mpn = _passive_ids(val, fp, lcsc, mpn)
    return Part(ref, "Device:R", val, {"1": a, "2": b}, fp, lcsc, dnp, block, mpn=mpn)


def C(ref, val, a, b, block, fp=FP_C, lcsc="", mpn=""):
    lcsc, mpn = _passive_ids(val, fp, lcsc, mpn)
    return Part(ref, "Device:C", val, {"1": a, "2": b}, fp, lcsc, block=block, mpn=mpn)


# ================================================================ power
B = "1. Guc"
add(
    Part("J2", "Connector_Generic:Conn_02x08_Odd_Even", "OBD (pigtail)", {
        "1": "OBD1", "2": "J_BP", "3": "MS_H", "4": "GND", "5": "GND", "6": "HS_H", "7": "K", "8": "OBD8",
        "9": "OBD9", "10": "J_BM", "11": "MS_L", "12": "OBD12", "14": "HS_L", "15": "L", "16": "VBAT_IN"},
        "Connector_PinHeader_2.54mm:PinHeader_2x08_P2.54mm_Vertical", block=B, mpn="PinHeader_2x08_P2.54mm"),
    Part("F1", "Device:Polyfuse", "500mA/60V", {"1": "VBAT_IN", "2": "VBAT_F"},
         "Fuse:Fuse_1812_4532Metric", "C462518", block=B, mpn="SMD1812P050TF/60"),
    Part("D1", "Device:D_Schottky", "SS34", {"A": "VBAT_F", "K": "VBAT_P"}, "Diode_SMD:D_SMA", "C51898099", block=B, mpn="SS34"),
    Part("D2", "Device:D_Zener", "SMBJ22A", {"K": "VBAT_P", "A": "GND"}, "Diode_SMD:D_SMB", "C224015", block=B, mpn="SMBJ22A"),  # Littelfuse; Vc 35.5 V < U1 VIN abs max 38 V
    C("C1", "10uF/50V", "VBAT_P", "GND", B, FP_C1206),
    C("C2", "100nF/50V", "VBAT_P", "GND", B),
    Part("U1", "obd:LMR51420", "LMR51420XDDCR", {"VIN": "VBAT_P", "EN": "BUCK_EN", "GND": "GND",
                                                 "CB": "BUCK_CB", "SW": "BUCK_SW", "FB": "BUCK_FB"},
         None, "C5246146", block=B, mpn="LMR51420XDDCR"),
    R("R1", "100k", "VBAT_P", "BUCK_EN", B),
    C("C3", "100nF/50V", "BUCK_CB", "BUCK_SW", B),
    Part("L1", "Device:L", "10uH", {"1": "BUCK_SW", "2": "+5V"}, "Inductor_SMD:L_Bourns_SRN6045TA", "C476261", block=B, mpn="SRN6045-100M"),
    R("R2", "68k", "+5V", "BUCK_FB", B),
    R("R3", "9.1k", "BUCK_FB", "GND", B),
    C("C4", "22uF/25V", "+5V", "GND", B, FP_C0805),
    C("C5", "22uF/25V", "+5V", "GND", B, FP_C0805),
    Part("D4", "Device:D_Schottky", "SS34", {"A": "VBUS", "K": "+5V"}, "Diode_SMD:D_SMA", "C51898099", block=B, mpn="SS34"),
    # SOT-223-6 1A LDO with thermal tab (Rev B cabin thermal upgrade)
    Part("U2", "obd:TPS73733DCQ", "TPS73733DCQR", {"IN": "+5V", "EN": "+5V", "GND": "GND", "OUT": "+3V3"},
         None, "C31334", block=B, mpn="TPS73733DCQR"),
    C("C6", "10uF", "+5V", "GND", B, FP_C0805),
    C("C7", "22uF", "+3V3", "GND", B, FP_C0805),
    R("R4", "100k", "VBAT_P", "VBAT_SENSE", B),
    R("R5", "22k", "VBAT_SENSE", "GND", B),
    C("C8", "100nF", "VBAT_SENSE", "GND", B),
    Part("D5", "Diode:BAT54S", "BAT54S", {"A": "GND", "K": "+3V3", "COM": "VBAT_SENSE"}, None, "C47546", block=B, mpn="BAT54S"),
    # Bus power for sleep: BUS_PWR (GPIO12, low at boot = strapping-safe) switches
    # +5V_CAN (TJA1051 x2) and the J1850 LM317 input. Off = only ESP32 deep sleep remains.
    R("R9", "100k", "BUS_PWR", "GND", B),
    Part("Q5", "Transistor_FET:AO3401A", "AO3401A", {"S": "+5V", "D": "+5V_CAN", "G": "P5_G"}, None, "C15127", block=B, mpn="AO3401A"),
    R("R6", "100k", "+5V", "P5_G", B),
    Part("Q6", "Transistor_FET:2N7002", "2N7002", {"G": "BUS_PWR", "S": "GND", "D": "P5_G"}, None, "C8545", block=B, mpn="2N7002"),
    Part("Q7", "Transistor_FET:AO3401A", "SI2309CDS", {"S": "VBAT_P", "D": "VJ_IN", "G": "PJ_G"}, None, "C10493", block=B, mpn="SI2309CDS-T1-GE3"),
    Part("D13", "Device:D_Zener", "BZT52C10S", {"K": "VBAT_P", "A": "PJ_G"}, "Diode_SMD:D_SOD-323", "C19077446", block=B, mpn="BZT52C10S"),
    R("R7", "100k", "VBAT_P", "PJ_G", B),  # 10V Zener D13 clamps |Vgs|<=10V at 35.5V TVS; strong turn-on down to 7V crank
    R("R8", "47k", "PJ_G", "PJ_D", B),
    Part("Q8", "Transistor_FET:2N7002", "2N7002", {"G": "BUS_PWR", "S": "GND", "D": "PJ_D"}, None, "C8545", block=B, mpn="2N7002"),
)

# ================================================================ CAN
B = "2. CAN"
for n, (u, d, tx, rx, s, h, l) in enumerate([("U3", "D6", "HS_TXD", "HS_RXD", "HS_S", "HS_H", "HS_L"),
                                             ("U4", "D7", "MS_TXD", "MS_RXD", "MS_S", "MS_H", "MS_L")]):
    add(
        Part(u, "Interface_CAN_LIN:TJA1051T-3", "TJA1051T/3", {
            "TXD": tx, "RXD": rx, "S": s, "VCC": "+5V_CAN", "VIO": "+3V3", "GND": "GND", "CANH": h, "CANL": l},
            None, "C38695", block=B, mpn="TJA1051T/3/1J"),
        C(f"C{10 + 3 * n}", "100nF", "+5V_CAN", "GND", B),
        C(f"C{11 + 3 * n}", "100nF", "+3V3", "GND", B),
        R(f"R{10 + n}", "10k", "+3V3", s, B),  # silent at boot until firmware selects the bus
        Part(d, "obd:PESD1CAN", "PESD1CAN", {"L1": h, "L2": l, "GND": "GND"}, None, "C20627219", block=B, mpn="PESD1CAN-UX"),
    )
add(
    Part("U5", "obd:TJA1055T-3", "TJA1055T/3", {
        "TXD": "FT_TXD", "RXD": "FT_RXD", "~{ERR}": "FT_ERR", "~{STB}": "FT_STB", "EN": "FT_EN",
        "~{WAKE}": "FT_WAKE", "BAT": "VBAT_P", "VCC": "+5V", "CANH": "FT_CANH", "CANL": "FT_CANL",
        "RTH": "FT_RTH", "RTL": "FT_RTL", "GND": "GND"}, None, "C2998207", block=B, mpn="TJA1055T/3/1J"),
    R("R18", "33k", "VBAT_P", "FT_WAKE", B, fp="Resistor_SMD:R_0805_2012Metric"),  # NXP TJA1055T/3 WAKE series transient protection
    C("C16", "100nF", "+5V", "GND", B),
    C("C17", "100nF/50V", "VBAT_P", "GND", B),
    R("R12", "2.2k", "FT_RTH", "FT_CANH", B),
    R("R13", "2.2k", "FT_RTL", "FT_CANL", B),
    R("R14", "100k", "FT_STB", "GND", B),
    R("R15", "100k", "FT_EN", "GND", B),
    R("R16", "4.7k", "+3V3", "FT_RXD", B),  # /3 outputs need a pull-up to the MCU supply
    R("R17", "4.7k", "+3V3", "FT_ERR", B),
    Part("D8", "obd:PESD1CAN", "PESD1CAN", {"L1": "FT_CANH", "L2": "FT_CANL", "GND": "GND"}, None, "C20627219", block=B, mpn="PESD1CAN-UX"),
    # pin order: slider to the 1/4 side = H->1, L->9 (normal); other side = swapped
    Part("SW4", "obd:SW_DPDT", "B-CAN NORMAL/TERS",
         {"A": "FT_CANH", "A1": "OBD1", "A3": "OBD9", "B": "FT_CANL", "B1": "OBD9", "B3": "OBD1"},
         None, "C221665", block=B, mpn="JS202011JCQN"),
)

# ================================================================ K-line
B = "3. K-line"
add(
    Part("Q1", "Transistor_FET:2N7002", "2N7002", {"G": "K_G", "S": "GND", "D": "K"}, None, "C8545", block=B, mpn="2N7002"),
    R("R30", "1k", "K_TX", "K_G", B),
    R("R31", "100k", "K_G", "GND", B),
    Part("D10", "Diode:1N4148WS", "1N4148WS", {"A": "VBAT_P", "K": "K_PU"}, None, "C2128", block=B, mpn="1N4148WS"),
    R("R32", "510", "K_PU", "K", B, fp="Resistor_SMD:R_0805_2012Metric"),
    R("R33", "27k", "K", "K_RX", B),  # K high threshold ~9.2 V (TASARIM.md 6)
    R("R34", "10k", "K_RX", "GND", B),
    Part("D11", "Diode:1N4148WS", "1N4148WS", {"A": "K_RX", "K": "+3V3"}, None, "C2128", block=B, mpn="1N4148WS"),
    Part("Q2", "Transistor_FET:2N7002", "2N7002", {"G": "L_G", "S": "GND", "D": "L"}, None, "C8545", block=B, mpn="2N7002"),
    R("R35", "1k", "L_TX", "L_G", B),
    R("R36", "100k", "L_G", "GND", B),
    Part("D12", "Diode:1N4148WS", "1N4148WS", {"A": "VBAT_P", "K": "L_PU"}, None, "C2128", block=B, mpn="1N4148WS"),
    R("R37", "510", "L_PU", "L", B, fp="Resistor_SMD:R_0805_2012Metric"),
    # K-line to other OBD pins, set by hand per vehicle (no soldering in the field).
    # Switch n joins pin n and pin 9-n: 1 -> OBD1, 2 -> OBD3 (shared with Ford MS-CAN H),
    # 3 -> OBD8 (BMW), 4 -> OBD12. All OFF for normal use.
    Part("SW3", "Switch:SW_DIP_x04", "K PIN 1/3/8/12",
         {"1": "K", "2": "K", "3": "K", "4": "K", "8": "OBD1", "7": "MS_H", "6": "OBD8", "5": "OBD12"},
         "Button_Switch_SMD:SW_DIP_SPSTx04_Slide_9.78x12.34mm_W8.61mm_P2.54mm", "C6331176", block=B, mpn="2.54-4P TPGT"),
)

# ================================================================ ESP32
B = "4. ESP32"
add(
    Part("U6", "RF_Module:ESP32-WROOM-32E", "ESP32-WROOM-32E-N4", {
        "VDD": "+3V3", "GND": "GND", "EN": "ESP_EN",
        "IO0": "ESP_IO0", "TXD0/IO1": "U0TXD", "RXD0/IO3": "U0RXD", "IO2": "LED",
        "IO4": "HS_TXD", "IO34": "HS_RXD", "IO18": "HS_S",
        "IO13": "MS_TXD", "IO35": "MS_RXD", "IO19": "MS_S",
        "IO14": "FT_TXD", "SENSOR_VP": "FT_RXD", "IO27": "FT_EN", "IO26": "FT_STB", "SENSOR_VN": "FT_ERR",
        "IO17": "K_TX", "IO16": "K_RX", "IO25": "L_TX", "IO32": "VBAT_SENSE", "IO15": "ESP_IO15",
        "IO21": "J_TXP", "IO22": "J_TXM", "IO23": "J_VSEL", "IO33": "J_RX",
        "IO12": "BUS_PWR", "IO5": "LED_LINK"},
        None, "C701341", block=B, mpn="ESP32-WROOM-32E-N4"),
    C("C20", "10uF", "+3V3", "GND", B, FP_C0805),
    C("C21", "100nF", "+3V3", "GND", B),
    R("R40", "10k", "+3V3", "ESP_EN", B),
    C("C22", "1uF", "ESP_EN", "GND", B),
    R("R41", "10k", "+3V3", "ESP_IO0", B),
    R("R42", "10k", "ESP_IO15", "GND", B),  # IO15 low at boot: silent ROM log on UART0
    Part("SW1", "Switch:SW_Push", "RESET", {"1": "ESP_EN", "2": "GND"}, "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A", "C318884", block=B, mpn="TS-1187A"),
    Part("SW2", "Switch:SW_Push", "BOOT", {"1": "ESP_IO0", "2": "GND"}, "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A", "C318884", block=B, mpn="TS-1187A"),
    R("R43", "220", "LED", "LED_A", B),
    Part("D20", "Device:LED", "LED", {"A": "LED_A", "K": "GND"}, "LED_SMD:LED_0603_1608Metric", "C2286", block=B, mpn="19-217/GHC-YR1S2/3T"),
    R("R44", "1k", "+5V_CAN", "LED_PWR_A", B),  # ON when awake, 0 uA in deep sleep
    Part("D22", "Device:LED", "PWR_GREEN", {"A": "LED_PWR_A", "K": "GND"}, "LED_SMD:LED_0603_1608Metric", "C12624", block=B, mpn="KT-0603G"),
    Part("D23", "Device:LED", "LINK_BLUE", {"A": "+3V3", "K": "LED_LINK_K"}, "LED_SMD:LED_0603_1608Metric", "C2288", block=B, mpn="KT-0603B"),
    R("R45", "220", "LED_LINK_K", "LED_LINK", B),  # IO5 active-low (high at boot = strapping-safe)
)

# ================================================================ J1850
# SAE J1850 PWM (Ford, pins 2/10, 5 V differential) and VPW (GM, pin 2, ~7 V).
# Bus+ high level from an LM317: 8.1 V (VPW) or 5.3 V (PWM, J_VSEL high); one diode
# drop leaves ~7.3 V / ~4.5 V on the bus. Receiver: Bus+ only, threshold ~2.1 V, inverted.
B = "6. J1850"
add(
    Part("U8", "Regulator_Linear:LM317_SOT-223", "LM317", {"VI": "VJ_IN", "VO": "VJ", "ADJ": "J_ADJ"},
         None, "C347367", block=B, mpn="LM317DCYR"),
    C("C60", "100nF/50V", "VJ_IN", "GND", B),
    C("C61", "10uF", "VJ", "GND", B, FP_C0805),
    R("R60", "220", "VJ", "J_ADJ", B),
    R("R61", "1.2k", "J_ADJ", "GND", B),
    R("R62", "1.8k", "J_ADJ", "J_SEL_D", B),
    Part("Q60", "Transistor_FET:2N7002", "2N7002", {"G": "J_VSEL", "S": "GND", "D": "J_SEL_D"}, None, "C8545", block=B, mpn="2N7002"),
    R("R63", "100k", "J_VSEL", "GND", B),
    # Bus+ driver
    Part("Q61", "Transistor_BJT:MMBT3906", "MMBT3906", {"E": "VJ", "B": "J_PB", "C": "J_PC"}, None, "C2143", block=B, mpn="MMBT3906"),
    R("R64", "10k", "VJ", "J_PB", B),
    R("R65", "2.2k", "J_PB", "J_PBD", B),
    Part("Q62", "Transistor_FET:2N7002", "2N7002", {"G": "J_TXP", "S": "GND", "D": "J_PBD"}, None, "C8545", block=B, mpn="2N7002"),
    R("R66", "100k", "J_TXP", "GND", B),
    Part("D60", "Diode:1N4148WS", "1N4148WS", {"A": "J_PC", "K": "J_PCD"}, None, "C2128", block=B, mpn="1N4148WS"),
    R("R67", "22", "J_PCD", "J_BP", B, fp="Resistor_SMD:R_0805_2012Metric"),
    R("R68", "10k", "J_BP", "GND", B),
    # Bus- driver (PWM only)
    Part("Q63", "Transistor_FET:2N7002", "2N7002", {"G": "J_TXM", "S": "GND", "D": "J_BMD"}, None, "C8545", block=B, mpn="2N7002"),
    R("R69", "100k", "J_TXM", "GND", B),
    R("R70", "22", "J_BMD", "J_BM", B, fp="Resistor_SMD:R_0805_2012Metric"),
    Part("D61", "obd:PESD1CAN", "PESD1CAN", {"L1": "J_BP", "L2": "J_BM", "GND": "GND"}, None, "C20627219", block=B, mpn="PESD1CAN-UX"),
    # receiver
    Part("Q64", "Transistor_BJT:MMBT3904", "MMBT3904", {"B": "J_RB", "E": "GND", "C": "J_RX"}, None, "C20526", block=B, mpn="MMBT3904"),
    R("R71", "22k", "J_BP", "J_RB", B),
    R("R72", "10k", "J_RB", "GND", B),
    R("R73", "10k", "+3V3", "J_RX", B),
)

# ================================================================ USB
B = "5. USB"
add(
    Part("J1", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C", {
        "VBUS": "VBUS", "GND": "GND", "CC1": "CC1", "CC2": "CC2", "D+": "USB_DP", "D-": "USB_DM",
        "SHIELD": "GND"}, "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948", block=B, mpn="TYPE-C-31-M-12"),
    R("R50", "5.1k", "CC1", "GND", B),
    R("R51", "5.1k", "CC2", "GND", B),
    Part("D21", "Power_Protection:USBLC6-2SC6", "USBLC6-2SC6", {
        "I/O1": "USB_DP", "I/O2": "USB_DM", "GND": "GND", "VBUS": "VBUS"}, None, "C2687116", block=B, mpn="USBLC6-2SC6"),
    C("C31", "100nF", "VBUS", "GND", B),
    Part("U7", "Interface_USB:CH340C", "CH340C", {
        "GND": "GND", "VCC": "+3V3", "V3": "+3V3", "UD+": "USB_DP", "UD-": "USB_DM",
        "TXD": "U0RXD", "RXD": "U0TXD", "~{DTR}": "DTR", "~{RTS}": "RTS"}, None, "C84681", block=B, mpn="CH340C"),
    C("C30", "100nF", "+3V3", "GND", B),
    # auto reset (esptool): DTR/RTS -> EN/IO0, cut JP5 to disable
    Part("Q3", "Transistor_BJT:UMH3N", "UMH3N", {
        "B1": "DTR", "E1": "RTS", "C1": "AR_EN", "B2": "RTS", "E2": "DTR", "C2": "ESP_IO0"}, None, "C62892", block=B, mpn="UMH3N"),
    Part("JP5", "Jumper:SolderJumper_2_Bridged", "AUTO-RESET", {"A": "AR_EN", "B": "ESP_EN"}, FP_JP_BRIDGED, block=B, mpn="SolderJumper_2_Bridged"),
)

sch.add(*parts)
sch.power_flags("GND", "VBAT_IN", "VBAT_F", "VBAT_P", "+5V", "VBUS", "+5V_CAN", "VJ_IN")  # last two: switched by Q5 / Q7

if __name__ == "__main__":
    errs = sch.check()
    if errs:
        print("\n".join(errs))
        sys.exit(1)
    os.makedirs(OUT, exist_ok=True)
    sch.layout(["1. Guc", "2. CAN", "3. K-line", "4. ESP32", "5. USB", "6. J1850"])
    path = os.path.join(OUT, "obd_adapter.kicad_sch")
    sch.write(path)
    lib.write_custom_lib(os.path.join(OUT, "obd.kicad_sym"), "obd")
    with open(os.path.join(OUT, "sym-lib-table"), "w", newline="\n") as f:
        f.write('(sym_lib_table\n  (version 7)\n  (lib (name "obd")(type "KiCad")'
                '(uri "${KIPRJMOD}/obd.kicad_sym")(options "")(descr "Universal OBD adapter custom symbols"))\n)\n')
    pro = os.path.join(OUT, "obd_adapter.kicad_pro")
    if not os.path.exists(pro):  # KiCad fills in the rest on first open
        with open(pro, "w", newline="\n") as f:
            f.write('{\n  "meta": {\n    "filename": "obd_adapter.kicad_pro",\n    "version": 1\n  }\n}\n')
    print("wrote", path, len(parts), "parts")
