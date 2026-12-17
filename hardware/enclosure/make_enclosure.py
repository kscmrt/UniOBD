"""
UniOBD enclosure for 3D printing (PLA/PETG), two shells held by 4 x M2.5 screws.

Run with FreeCAD's command line Python:
  "C:/Program Files/FreeCAD 1.0/bin/freecadcmd.exe" make_enclosure.py
Writes kutu_alt.stl (base), kutu_ust.stl (lid) and kutu.step next to this file.

Coordinates: X = board x, Y = 66 - board y (KiCad y points down), Z up.
Board numbers come from hardware/gen/make_pcb.py and the placed PCB.

Assembly: the board sits on 4 standoffs in the base; M2.5 x 10 self-tapping
screws go in from below through the base, the board, into the lid posts.
The OBD cable enters on the left, clamped between the two shells.
"""
import os

import FreeCAD as App
import Part
import Mesh

HERE = os.path.dirname(os.path.abspath(__file__))

# board
BW, BH, BT = 76.0, 66.0, 1.6
HOLES = [(3.0, 3.0), (73.0, 39.0), (3.0, 63.0), (73.0, 63.0)]  # board coordinates

# enclosure
GAP = 0.5        # board to inner wall
WALL = 2.0
FLOOR = 2.0
STANDOFF = 4.0   # space under the board (cable wires soldered from below)
SPLIT_ABOVE = 1.0  # split plane this far above the board top
LID_CLEAR = 7.0  # board top to lid ceiling (tallest part ~5.5 mm: slide switch)
LID_TOP = 2.0
POST_D = 5.5
PILOT_D = 2.2    # M2.5 self-tapping into plastic
CLEAR_D = 2.9    # M2.5 clearance
HEAD_D, HEAD_H = 5.2, 1.6  # screw head recess in the base floor

Z_BOARD = FLOOR + STANDOFF        # board bottom
Z_TOP = Z_BOARD + BT              # board top
Z_SPLIT = Z_TOP + SPLIT_ABOVE
Z_CEIL = Z_TOP + LID_CLEAR
Z_OUT = Z_CEIL + LID_TOP

X0, Y0 = -GAP - WALL, -GAP - WALL
OW, OH = BW + 2 * (GAP + WALL), BH + 2 * (GAP + WALL)


def Y(board_y):
    return BH - board_y


def box(x0, y0, z0, x1, y1, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, App.Vector(x0, y0, z0))


def cyl(x, y, z0, z1, d, axis=App.Vector(0, 0, 1)):
    return Part.makeCylinder(d / 2, z1 - z0, App.Vector(x, y, z0), axis)


def rounded_slot_x(xc, z, w, h, y0, y1):
    """Slot through a wall along Y (front wall): width w in X, height h in Z, round ends."""
    r = h / 2
    s = box(xc - w / 2 + r, y0, z - r, xc + w / 2 - r, y1, z + r)
    for xe in (xc - w / 2 + r, xc + w / 2 - r):
        s = s.fuse(Part.makeCylinder(r, y1 - y0, App.Vector(xe, y0, z), App.Vector(0, 1, 0)))
    return s


# ---- openings
# USB-C (J1 at board x 63, opening on the board's bottom edge = front wall Y < 0)
USB_X, USB_W, USB_H = 63.0, 12.0, 6.2
USB_Z = Z_TOP + 1.6
usb = rounded_slot_x(USB_X, USB_Z, USB_W, USB_H, Y0 - 1, -GAP + 1)

# OBD cable on the left wall, centred on the J2 pads (board y 12..34), on the split plane
CABLE_D = 6.5
CABLE_Y = Y(23.0)
cable = Part.makeCylinder(CABLE_D / 2, WALL + 2, App.Vector(X0 - 1, CABLE_Y, Z_SPLIT), App.Vector(1, 0, 0))

# lid windows: switch panel (SW3 2.54mm DIP, SW4 and their printed labels) + front finger recess
PANEL = (8.0, 51.5, 55.5, 65.5)  # board coordinates (make_pcb.py PANEL)
panel = box(PANEL[0] + 0.5, Y(PANEL[3]), Z_CEIL - 1, PANEL[2] - 0.5, Y(PANEL[1]), Z_OUT + 1)
panel_front = box(PANEL[0] + 0.5, Y0 - 1, Z_SPLIT - 0.1, PANEL[2] - 0.5, Y(PANEL[3]) + 0.5, Z_OUT + 1)
panel = panel.fuse(panel_front)
lid_holes = [
    (44.53, 19.12, 3.0),  # D20 status LED (red)
    (62.0, 23.5, 3.0),    # D22 PWR LED (green)
    (66.0, 23.5, 3.0),    # D23 LINK LED (blue)
    (54.88, 24.84, 2.5),  # SW2 BOOT (press with a pin: wake / flash)
    (46.79, 24.84, 2.5),  # SW1 RESET
]

# ---- base
base = box(X0, Y0, 0, X0 + OW, Y0 + OH, Z_SPLIT)
base = base.cut(box(-GAP, -GAP, FLOOR, BW + GAP, BH + GAP, Z_SPLIT + 1))
for hx, hy in HOLES:
    base = base.fuse(cyl(hx, Y(hy), FLOOR - 0.01, Z_BOARD, POST_D))
for hx, hy in HOLES:
    base = base.cut(cyl(hx, Y(hy), -1, Z_BOARD + 1, CLEAR_D))
    base = base.cut(cyl(hx, Y(hy), -1, HEAD_H, HEAD_D))
base = base.cut(usb).cut(cable)

# ---- lid
lid = box(X0, Y0, Z_SPLIT, X0 + OW, Y0 + OH, Z_OUT)
lid = lid.cut(box(-GAP, -GAP, Z_SPLIT - 1, BW + GAP, BH + GAP, Z_CEIL))
for hx, hy in HOLES:  # posts press the board down; the screws bite here
    post = cyl(hx, Y(hy), Z_TOP, Z_CEIL + 0.01, POST_D)
    lid = lid.fuse(post).cut(cyl(hx, Y(hy), Z_TOP - 1, Z_CEIL - 1.0, PILOT_D))
lid = lid.cut(usb).cut(cable).cut(panel)
for hx, hy, d in lid_holes:
    lid = lid.cut(cyl(hx, Y(hy), Z_CEIL - 1, Z_OUT + 1, d))

base = base.removeSplitter()
lid = lid.removeSplitter()

for shape, name in ((base, "kutu_alt"), (lid, "kutu_ust")):
    if not shape.isValid() or len(shape.Solids) != 1:
        raise SystemExit(f"{name}: invalid shape ({len(shape.Solids)} solids)")
    mesh = Mesh.Mesh(shape.tessellate(0.05))
    mesh.write(os.path.join(HERE, name + ".stl"))
    bb = shape.BoundBox
    print(f"{name}: {bb.XLength:.1f} x {bb.YLength:.1f} x {bb.ZLength:.1f} mm, volume {shape.Volume / 1000:.1f} cm3")

Part.makeCompound([base, lid]).exportStep(os.path.join(HERE, "kutu.step"))
print(f"outer {OW:.1f} x {OH:.1f} x {Z_OUT:.1f} mm; screws M2.5 x 10 self-tapping, 4 pcs")
