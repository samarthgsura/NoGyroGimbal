"""No-Gyro Spacecraft - 3D-printable 2-axis servo gimbal (roll outer, pitch inner).

Printed in PLA/PETG on an FDM printer, 0.2 mm layers. Every part is modelled standing as it prints.
Check: cad model dfm "$ID" --process printing --technology fdm --material pla

Axes (millimetres, Z up, base top at z = 0):
  roll axis  = X through (y=0, z=PIVOT_Z)   driven by the roll servo on the right post
  pitch axis = Y through (x=0, z=PIVOT_Z)   driven by the pitch servo on the ring's front tab
Hardware: 2x MG90S (180 deg) + their one-arm horns (20 mm, 17 mm hub) and screws, 2x M3x12 bolts + washers
(passive pivots), 4x M3x10 bolts + M3 nuts (posts to base), 2x M3x8 (laser holder),
1x 6 mm red 5 V laser diode module (brass, 6 x 13.5 mm typical).
Printer checked against: Anycubic Kobra 2 Neo, 220 x 220 x 250 mm, 0.4 mm nozzle.
Print fit_test first: it checks the horn, the servo case, the M3 holes and the laser bore on your printer.

MG90S numbers below are typical datasheet values: measure your own servo and edit them.
"""
import math

import build123d as bd
from cad import model

# ------------------------------------------------------------------ parameters
PIVOT_Z = model.param("pivot_height", 72.0, min=60, max=100, unit="mm")
CLR = model.param("print_clearance", 0.2, min=0.1, max=0.5, unit="mm")
HORN_STACK = model.param("horn_top_from_servo_tab", 12.0, min=9, max=16, unit="mm")
PLAT_DROP = model.param("plate_top_below_axes", 6.0, min=0, max=25, unit="mm")
LASER_D = model.param("laser_diameter", 6.0, min=5, max=12, unit="mm")
LASER_L = 13.5                        # 6 mm brass laser module length (typical listing: 6 x 13.5 mm)

# MG90S micro servo (typical; measure yours)
SERVO_L, SERVO_W = 22.8, 12.2         # case length and width
SHAFT_FROM_END = 5.9                  # spline axis to the near short end of the case
TAB_SPAN, TAB_PITCH = 32.2, 27.8      # mounting ears: overall length, hole spacing
TAB_T = 2.5                           # ear thickness
CASE_BELOW_TAB, CASE_ABOVE_TAB = 18.0, 4.5
SCREW_PILOT = 1.8                     # pilot for the servo's own M2 self-tapping screws
# one-arm horn from the MG90S bag, as measured by the user: 20 mm end to end, 17 mm round hub
HORN_LEN = model.param("horn_length_end_to_end", 20.0, min=14, max=40, unit="mm")
HORN_HUB_D = model.param("horn_hub_diameter", 17.0, min=6, max=22, unit="mm")
HORN_ARM_W = 6.0                      # arm width (assumed, not measured: the fit test checks it)
HORN_CLR = 0.3                        # pocket clearance all round
SCREW_ACCESS_D = 6.0                  # through hole to reach the horn's centre screw

PLATE_T = 4.0                         # servo mount plates
POCKET_D = 1.6                        # horn pocket depth
M3_CLEAR, M3_TAP = 3.3, 2.8           # free-running hole, self-tapping hole

# The horn's top face seats on the bottom of its pocket, HORN_STACK in from the face the servo
# ears are screwed to, which leaves this free gap between the mount plate and the driven part:
GAP = HORN_STACK - PLATE_T - POCKET_D


# ------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(d, x0, x1, y, z):
    return bd.Pos((x0 + x1) / 2, y, z) * bd.Rot(0, 90, 0) * bd.Cylinder(d / 2, abs(x1 - x0))


def cyl_y(d, y0, y1, x, z):
    return bd.Pos(x, (y0 + y1) / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(d / 2, abs(y1 - y0))


def cyl_z(d, z0, z1, x, y):
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(d / 2, z1 - z0)


def prism(points, direction, thickness):
    """Extrude a closed polygon of 3D points along a unit axis (a triangular rib, a gusset)."""
    face = bd.Face(bd.Wire.make_polygon([bd.Vector(*p) for p in points], close=True))
    return bd.extrude(face, amount=thickness, dir=direction)


def horn_pocket(origin, normal, arm_dir):
    """Keyhole pocket for the one-arm MG90S horn, cut into a face.

    origin: the spline axis on the face; normal: the face's outward normal; arm_dir: which way the
    arm points along the face. The pocket is POCKET_D deep, HORN_CLR bigger than the horn all round,
    with a SCREW_ACCESS_D hole straight through for the horn's centre screw. The two screws that hold
    the part to the horn are drilled on assembly through the horn's own arm holes (horn as template)."""
    pl = bd.Plane(origin=origin, x_dir=arm_dir, z_dir=normal)
    r = HORN_HUB_D / 2 + HORN_CLR
    tip = HORN_LEN - HORN_HUB_D / 2 + HORN_CLR          # spline axis to the arm's tip
    w = HORN_ARM_W + 2 * HORN_CLR
    d0, d1 = -POCKET_D, 0.01
    cut = cyl_z(2 * r, d0, d1, 0, 0) + box(0, tip - w / 2, -w / 2, w / 2, d0, d1) + cyl_z(w, d0, d1, tip - w / 2, 0)
    cut += cyl_z(SCREW_ACCESS_D, -12, 12, 0, 0)
    return bd.Location(pl) * cut


def servo_cutout(along, z, plate_lo, plate_hi, axis):
    """Case opening plus ear screw pilots in a vertical plate.

    `along` is the (min, max) of the case along the plate, measured from the spline axis;
    `axis` names the plate normal ('x' or 'y')."""
    a0, a1 = along
    c = CLR + 0.1
    hole_c = (a0 + a1) / 2
    top, half_w, mid = z + SERVO_W / 2 + c, (a1 - a0) / 2 + c, (a0 + a1) / 2
    if axis == "x":    # plate normal X: case length runs along Y
        cut = box(plate_lo - 1, plate_hi + 1, a0 - c, a1 + c, z - SERVO_W / 2 - c, top)
        cut += prism([(plate_lo - 1, a0 - c, top - 0.01), (plate_lo - 1, a1 + c, top - 0.01),
                      (plate_lo - 1, mid, top + half_w)], (1, 0, 0), plate_hi - plate_lo + 2)
        for s in (-1, 1):
            cut += cyl_x(SCREW_PILOT, plate_lo - 1, plate_hi + 1, hole_c + s * TAB_PITCH / 2, z)
    else:              # plate normal Y: case length runs along X
        cut = box(a0 - c, a1 + c, plate_lo - 1, plate_hi + 1, z - SERVO_W / 2 - c, top)
        cut += prism([(a0 - c, plate_lo - 1, top - 0.01), (a1 + c, plate_lo - 1, top - 0.01),
                      (mid, plate_lo - 1, top + half_w)], (0, 1, 0), plate_hi - plate_lo + 2)
        for s in (-1, 1):
            cut += cyl_y(SCREW_PILOT, plate_lo - 1, plate_hi + 1, hole_c + s * TAB_PITCH / 2, z)
    return cut


# ------------------------------------------------------------------ geometry, assembled coordinates
# roll frame (outer ring) - hangs below the roll axis so the payload sits low and stable
RING_X = 47.0                 # half width over the end tabs
RING_W, RING_T = 6.0, 5.0     # bar width, bar thickness
RING_Z0 = PIVOT_Z - 44.0      # ring underside
YOKE_TAB_Y = 27.0             # outer faces of the yoke tabs (+/-)
RING_FRONT_Y = YOKE_TAB_Y - POCKET_D + HORN_STACK  # front tab outer face (servo ears sit here)
RING_BACK_Y = -(YOKE_TAB_Y + 3.0 + PLATE_T)          # back tab outer face (3 mm of washers inside)

# yoke (inner pitch frame + payload platform) - hangs below the pitch axis
PLAT_X, PLAT_Y, PLAT_T = 32.0, 23.0, 4.0
# The plate's top sits just below both axes, so the moving parts balance on the axes:
# gravity then barely twists the platform, and it still settles level if power is cut.
PLAT_Z0 = PIVOT_Z - PLAT_DROP - PLAT_T

# Laser holder: a separate part screwed to the plate with two M3 screws.
LASER_AT = (-17.0, 0.0)       # holder centre on the plate (left of the IMU, clear of the hub screw)
LASER_HOLE_DX = 10.0          # its two screws, +/- along X from the centre
LASER_BASE = (15.0, 8.0, 4.0) # holder base half-length (X), half-width (Y), thickness

# posts
POST_SERVO_X = RING_X - POCKET_D + HORN_STACK    # right post outer face (servo ears sit here)
POST_PIVOT_X = -(RING_X + 3.0)                     # left post inner face (3 mm of washers)
FOOT_L, FOOT_T = 30.0, 5.0


def ring_geometry():
    z0, z1 = RING_Z0, RING_Z0 + RING_T
    yb, yf = RING_BACK_Y, RING_FRONT_Y
    ring = box(-RING_X, RING_X, yb, yf, z0, z1) - box(-RING_X + RING_W, RING_X - RING_W, yb + RING_W, yf - RING_W, z0 - 1, z1 + 1)
    # right end tab: horn pocket, driven by the roll servo
    rt = box(RING_X - PLATE_T, RING_X, -12, 12, z0, PIVOT_Z + 21)
    # left end tab: M3 self-tapping hole for the passive roll pivot bolt
    lt = box(-RING_X, -RING_X + PLATE_T, -10, 10, z0, PIVOT_Z + 9)
    # front tab: carries the pitch servo, ears on its outer face
    ft = box(-16, 27, yf - PLATE_T, yf, z0, PIVOT_Z + 24)
    # back tab: free-running hole for the passive pitch pivot bolt
    bt = box(-10, 10, yb, yb + PLATE_T, z0, PIVOT_Z + 9)
    body = ring + rt + lt + ft + bt
    # ribs stiffen each tab where it meets the ring (kept outside the payload's swing)
    for y in (-12, 9):
        body += prism([(RING_X - PLATE_T, y, z0), (RING_X - PLATE_T - 7, y, z0), (RING_X - PLATE_T, y, z1 + 16)], (0, 1, 0), 3)
    for y in (-10, 7):
        body += prism([(-RING_X + PLATE_T, y, z0), (-RING_X + PLATE_T + 7, y, z0), (-RING_X + PLATE_T, y, z1 + 16)], (0, 1, 0), 3)
    for x in (-16, 24):
        body += prism([(x, yf - PLATE_T, z0), (x, yf - PLATE_T - 5, z0), (x, yf - PLATE_T, z1 + 14)], (1, 0, 0), 3)
    for x in (-10, 7):
        body += prism([(x, yb + PLATE_T, z0), (x, yb + PLATE_T + 5, z0), (x, yb + PLATE_T, z1 + 14)], (1, 0, 0), 3)
    body -= horn_pocket((RING_X, 0, PIVOT_Z), (1, 0, 0), (0, 0, 1))      # arm points up
    body -= cyl_x(M3_TAP, -RING_X - 1, -RING_X + PLATE_T + 1, 0, PIVOT_Z)
    body -= servo_cutout((-SHAFT_FROM_END, SERVO_L - SHAFT_FROM_END), PIVOT_Z, yf - PLATE_T, yf, "y")
    body -= cyl_y(M3_CLEAR, yb - 1, yb + PLATE_T + 1, 0, PIVOT_Z)
    return body


def yoke_geometry():
    z0, z1 = PLAT_Z0, PLAT_Z0 + PLAT_T
    plat = box(-PLAT_X, PLAT_X, -PLAT_Y, PLAT_Y, z0, z1)
    # front tab is wide and short: the horn lies flat (arms along X), so nothing hangs under the plate
    ft = box(-20, 20, PLAT_Y, YOKE_TAB_Y, z0, PIVOT_Z + 12)   # tall enough for the 17 mm horn hub
    bt = box(-9, 9, -YOKE_TAB_Y, -PLAT_Y, z0, PIVOT_Z + 8)
    body = plat + ft + bt
    rib_h = PIVOT_Z + 6 - z1
    for x in (-20, 17):
        body += prism([(x, PLAT_Y, z1), (x, PLAT_Y - 7, z1), (x, PLAT_Y, z1 + rib_h)], (1, 0, 0), 3)
    for x in (-9, 6):
        body += prism([(x, -PLAT_Y, z1), (x, -PLAT_Y + 7, z1), (x, -PLAT_Y, z1 + rib_h)], (1, 0, 0), 3)
    body -= horn_pocket((0, YOKE_TAB_Y, PIVOT_Z), (0, 1, 0), (-1, 0, 0))  # arm lies flat, toward -X
    body -= cyl_y(M3_TAP, -YOKE_TAB_Y - 1, -PLAT_Y + 1, 0, PIVOT_Z)
    # IMU seat: two M2.5/M3 slots 15.2 mm apart (GY-521/GY-6500 style boards), wire hole beside it
    for y in (-7.6, 7.6):
        body -= box(12, 22, y - 1.6, y + 1.6, z0 - 1, z1 + 1) + cyl_z(3.2, z0 - 1, z1 + 1, 12, y) + cyl_z(3.2, z0 - 1, z1 + 1, 22, y)
    body -= box(25.5, 29.5, -5, 5, z0 - 1, z1 + 1)
    # laser holder: two M3 self-tapping holes
    lx, ly = LASER_AT
    for dx in (-LASER_HOLE_DX, LASER_HOLE_DX):
        body -= cyl_z(M3_TAP, z0 - 1, z1 + 1, lx + dx, ly)
    return body


def _laser_base():
    hx, hy, t = LASER_BASE
    base = box(-hx, hx, -hy, hy, 0, t)
    holes = None
    for dx in (-LASER_HOLE_DX, LASER_HOLE_DX):
        h = cyl_z(M3_CLEAR, -1, t + 1, dx, 0)
        holes = h if holes is None else holes + h
    return base, holes


def laser_up_geometry():
    """Holder that points the laser straight up (ceiling target). Origin = holder centre on the plate top."""
    base, holes = _laser_base()
    t = LASER_BASE[2]
    od, top = LASER_D + 5.0, t + 16.0
    body = base + cyl_z(od, 0, top, 0, 0)
    body -= cyl_z(LASER_D + 0.2, -1, top + 1, 0, 0)          # bore: module pushes in from the top
    body -= box(-1.6, 1.6, 0, LASER_BASE[1] + 1, -0.01, 2.5)  # wire channel out of the bottom
    body -= cyl_x(2.5, 0, od, 0, t + 9)                       # M3 grub screw (or a dab of hot glue)
    return body - holes


def laser_wall_geometry(elev=45.0):
    """Holder that aims the laser up at `elev` degrees toward -Y (a wall behind the gimbal)."""
    base, holes = _laser_base()
    t = LASER_BASE[2]
    od = LASER_D + 5.0
    e = math.radians(elev)
    d = bd.Vector(0, -math.cos(e), math.sin(e))
    a = bd.Vector(0, 3.0, t + 3.5)

    def tube(dia, s0, s1):
        mid = a + d * ((s0 + s1) / 2)
        return bd.Pos(mid.X, mid.Y, mid.Z) * bd.Rot(90 - elev, 0, 0) * bd.Cylinder(dia / 2, s1 - s0)

    body = base + tube(od, -2, 18) + box(-od / 2, od / 2, -3, LASER_BASE[1], 0, t + 5)
    body = body & box(-50, 50, -50, 50, 0, 60)                # nothing below the plate
    body -= tube(LASER_D + 0.2, -14, 26)                      # bore, open at the back for the wires
    g = a + d * 9
    body -= bd.Pos(od / 4, g.Y, g.Z) * bd.Rot(0, 90, 0) * bd.Cylinder(1.25, od / 2 + 1)  # grub screw
    return body - holes


def servo_post_geometry():
    x1 = POST_SERVO_X
    x0 = x1 - PLATE_T
    post = box(x0, x1, -27, 16, 0, PIVOT_Z + 24)
    foot = box(x0, x1 + FOOT_L, -27, 16, 0, FOOT_T)
    body = post + foot
    for y in (-27, 13):
        body += prism([(x1, y, FOOT_T), (x1 + FOOT_L - 4, y, FOOT_T), (x1, y, FOOT_T + 28)], (0, 1, 0), 3)
    # servo case runs toward -Y from the spline (the cable end is at the back)
    body -= servo_cutout((-(SERVO_L - SHAFT_FROM_END), SHAFT_FROM_END), PIVOT_Z, x0, x1, "x")
    for y in (-18, 7):
        body -= box(x1 + 14, x1 + 22, y - 1.7, y + 1.7, -1, FOOT_T + 1)
        body -= cyl_z(3.4, -1, FOOT_T + 1, x1 + 14, y) + cyl_z(3.4, -1, FOOT_T + 1, x1 + 22, y)
    return body


def pivot_post_geometry():
    x1 = POST_PIVOT_X
    x0 = x1 - 5.0
    post = box(x0, x1, -15, 15, 0, PIVOT_Z + 10)
    foot = box(x0 - FOOT_L, x1, -15, 15, 0, FOOT_T)
    body = post + foot
    for y in (-15, 12):
        body += prism([(x0, y, FOOT_T), (x0 - FOOT_L + 4, y, FOOT_T), (x0, y, FOOT_T + 28)], (0, 1, 0), 3)
    body -= cyl_x(M3_CLEAR, x0 - 1, x1 + 1, 0, PIVOT_Z)
    for y in (-7, 7):
        body -= box(x0 - 22, x0 - 14, y - 1.7, y + 1.7, -1, FOOT_T + 1)
        body -= cyl_z(3.4, -1, FOOT_T + 1, x0 - 22, y) + cyl_z(3.4, -1, FOOT_T + 1, x0 - 14, y)
    return body


def base_geometry():
    """190 x 140 x 5 mm plate: M3 holes with nut traps underneath under each post slot."""
    t = 5.0
    body = box(-95, 95, -60, 80, -t, 0)
    xs, xp = POST_SERVO_X + 18, POST_PIVOT_X - 5.0 - 18
    holes = [(xs, -18), (xs, 7), (xp, -7), (xp, 7), (-88, -53), (88, -53), (-88, 73), (88, 73)]
    r_hex = 6.0 / math.sqrt(3)
    for x, y in holes:
        body -= cyl_z(3.4, -t - 1, 1, x, y)
        body -= bd.Pos(x, y, -t - 0.01) * bd.extrude(bd.RegularPolygon(r_hex, 6), amount=2.6)
    # cable pass-through under the gimbal, and a 2 mm deep tray for the electronics at the front
    body -= box(-6, 6, -40, -28, -t - 1, 1)
    body -= box(-80, 80, 48, 74, -2.0, 1)
    return body


def laser_module_45(elev=45.0):
    """The laser module seated in the 45-degree holder, front face flush with the tube's end."""
    e = math.radians(elev)
    d = bd.Vector(0, -math.cos(e), math.sin(e))
    a = bd.Vector(0, 3.0, LASER_BASE[2] + 3.5)
    mid = a + d * (18 - LASER_L / 2)
    return bd.Pos(mid.X, mid.Y, mid.Z) * bd.Rot(90 - elev, 0, 0) * bd.Cylinder(LASER_D / 2, LASER_L)


def fit_test_geometry():
    """A 20-minute print that checks every tight fit the way the real parts print (standing walls).

    Wall (4 mm, like the mount plates), left to right: vertical horn pocket (roll frame style),
    flat horn pocket (pitch yoke style), MG90S case window with its two ear pilots, M3 free hole (3.3),
    M3 self-tapping hole (2.8). Block in front: laser bores LASER_D + 0.1 / 0.2 / 0.3 / 0.4,
    marked with 1 to 4 dots; 0.2 is what the holders use."""
    zc = 25.0
    body = box(0, 178, -2, 16, 0, 3) + box(0, 132, 0, PLATE_T, 0, 46)
    body -= horn_pocket((12, PLATE_T, zc), (0, 1, 0), (0, 0, 1))     # as on the roll frame
    body -= horn_pocket((50, PLATE_T, zc), (0, 1, 0), (-1, 0, 0))    # as on the pitch yoke
    body -= bd.Pos(88, 0, 0) * servo_cutout((-SHAFT_FROM_END, SERVO_L - SHAFT_FROM_END), zc, 0, PLATE_T, "y")
    body -= cyl_y(M3_CLEAR, -1, PLATE_T + 1, 117, zc)
    body -= cyl_y(M3_TAP, -1, PLATE_T + 1, 126, zc)
    body += box(136, 178, 4, 16, 0, 12)
    for i, x in enumerate((141.5, 150.5, 159.5, 168.5)):
        body -= cyl_z(LASER_D + 0.1 * (i + 1), -1, 13, x, 9)
        for k in range(i + 1):
            body -= cyl_z(1.0, 11.4, 13, x - 3 + 2 * k, 14.6)
    return body


def servo_shim(t):
    """Spacer under a servo's mounting ears: moves the servo (and its horn) outward by t mm.

    Use it when the real stack height (ear face to horn top) is taller than horn_top_from_servo_tab
    and the pivot-side washers are used up. Window clears the case; ear screws pass through."""
    c = CLR + 0.1
    L, W = TAB_SPAN + 2.0, SERVO_W + 6.0
    body = box(-L / 2, L / 2, -W / 2, W / 2, 0, t) - box(-SERVO_L / 2 - c, SERVO_L / 2 + c, -SERVO_W / 2 - c, SERVO_W / 2 + c, -1, t + 1)
    for sx in (-1, 1):
        body -= cyl_z(2.4, -1, t + 1, sx * TAB_PITCH / 2, 0)
    return body


def shim_set_geometry():
    """Two sets (one per servo) of 0.5 + 1 + 2 + 2 mm shims: any stack from 0 to 5.5 mm in 0.5 mm steps."""
    out, y = None, 0.0
    for t in (0.5, 1.0, 2.0, 2.0):
        for x in (0.0, TAB_SPAN + 8.0):
            piece = bd.Pos(x, y, 0) * servo_shim(t)
            out = piece if out is None else out + piece
        y += SERVO_W + 10.0
    return out


# ------------------------------------------------------------------ MG90S stand-ins (assembly only)
def servo_dummy(plane, horn_along_z=True):
    """Servo case, ears and top boss; plane origin = spline axis on the ears' top face, z = shaft."""
    case = box(-SHAFT_FROM_END, SERVO_L - SHAFT_FROM_END, -SERVO_W / 2, SERVO_W / 2, -CASE_BELOW_TAB, CASE_ABOVE_TAB)
    ears = box((SERVO_L / 2 - SHAFT_FROM_END) - TAB_SPAN / 2, (SERVO_L / 2 - SHAFT_FROM_END) + TAB_SPAN / 2,
               -SERVO_W / 2, SERVO_W / 2, -TAB_T, 0)
    boss = cyl_z(11.6, CASE_ABOVE_TAB, HORN_STACK - 3.5, 0, 0)
    s = bd.Location(plane) * (case + ears + boss)
    return s


def horn_dummy(plane):
    """One-arm horn: a centre collar over the spline, the 17 mm hub disc and one arm along local +Y."""
    z0, z1 = HORN_STACK - POCKET_D + 0.05, HORN_STACK
    collar = cyl_z(7.0, HORN_STACK - 3.5, z0 + 0.01, 0, 0)
    hub = cyl_z(HORN_HUB_D - 0.2, z0, z1, 0, 0)
    tip = HORN_LEN - HORN_HUB_D / 2 - 0.1
    w = HORN_ARM_W - 0.2
    arm = box(-w / 2, w / 2, 0, tip - w / 2, z0, z1) + cyl_z(w, z0, z1, 0, tip - w / 2)
    return bd.Location(plane) * (collar + hub + arm)


def _label(shape, name, color):
    shape.label, shape.color = name, color
    return shape


def _pla(shape):
    from bd_materials import plastics
    from bd_materials.processes import fdm
    shape.material = plastics.pla(process=fdm(layer_height_mm=0.2))
    return shape


def _on_bed(shape):
    bb = shape.bounding_box()
    return bd.Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * shape


# ------------------------------------------------------------------ printable parts (as they print)
@model
def roll_frame():
    return _pla(_label(_on_bed(ring_geometry()), "roll_frame", "#c9cfd8"))


@model
def pitch_yoke():
    return _pla(_label(_on_bed(yoke_geometry()), "pitch_yoke", "#4a8fe0"))


@model
def laser_mount_up():
    return _pla(_label(_on_bed(laser_up_geometry()), "laser_mount_up", "#e2862b"))


@model
def laser_mount_wall45():
    return _pla(_label(_on_bed(laser_wall_geometry()), "laser_mount_wall45", "#e2862b"))


@model
def fit_test():
    return _pla(_label(_on_bed(fit_test_geometry()), "fit_test", "#7cb342"))


@model
def servo_shims():
    return _pla(_label(_on_bed(shim_set_geometry()), "servo_shims", "#f4c542"))


@model
def servo_post():
    return _pla(_label(_on_bed(servo_post_geometry()), "servo_post", "#9aa4b2"))


@model
def pivot_post():
    return _pla(_label(_on_bed(pivot_post_geometry()), "pivot_post", "#9aa4b2"))


@model
def base_plate():
    return _pla(_label(_on_bed(base_geometry()), "base_plate", "#1f2937"))


# ------------------------------------------------------------------ assembly at a pose
def assembly_at(roll_deg, pitch_deg):
    about = bd.Pos(0, 0, PIVOT_Z)
    back = bd.Pos(0, 0, -PIVOT_Z)
    roll_loc = about * bd.Rot(roll_deg, 0, 0) * back
    yoke_loc = about * bd.Rot(roll_deg, 0, 0) * bd.Rot(0, pitch_deg, 0) * back
    laser_loc = bd.Pos(LASER_AT[0], LASER_AT[1], PLAT_Z0 + PLAT_T)

    roll_plane = bd.Plane(origin=(POST_SERVO_X, 0, PIVOT_Z), x_dir=(0, -1, 0), z_dir=(-1, 0, 0))
    pitch_plane = bd.Plane(origin=(0, RING_FRONT_Y, PIVOT_Z), x_dir=(1, 0, 0), z_dir=(0, -1, 0))
    pitch_horn_plane = bd.Plane(origin=(0, RING_FRONT_Y, PIVOT_Z), x_dir=(0, 0, 1), z_dir=(0, -1, 0))  # arms along X
    parts = [
        _label(base_geometry(), "base_plate", "#1f2937"),
        _label(servo_post_geometry(), "servo_post", "#9aa4b2"),
        _label(pivot_post_geometry(), "pivot_post", "#9aa4b2"),
        _label(servo_dummy(roll_plane), "mg90s_roll", "#1a1c21"),
        _label(roll_loc * ring_geometry(), "roll_frame", "#c9cfd8"),
        _label(roll_loc * horn_dummy(roll_plane), "horn_roll", "#f2f2ee"),
        _label(roll_loc * servo_dummy(pitch_plane), "mg90s_pitch", "#1a1c21"),
        _label(yoke_loc * yoke_geometry(), "pitch_yoke", "#4a8fe0"),
        _label(yoke_loc * horn_dummy(pitch_horn_plane), "horn_pitch", "#f2f2ee"),
        _label(yoke_loc * laser_loc * laser_wall_geometry(), "laser_mount_wall45", "#e2862b"),
        _label(yoke_loc * laser_loc * laser_module_45(), "laser_module", "#b08d3c"),
        _label(yoke_loc * box(10, 31, -8.2, 8.2, PLAT_Z0 + PLAT_T, PLAT_Z0 + PLAT_T + 1.6), "imu_board", "#5b2a86"),
    ]
    return bd.Compound(children=parts, label="gimbal")


@model
def gimbal_assembly():
    return assembly_at(0, 0)


@model
def gimbal_roll30_pitch30():
    return assembly_at(30, 30)


@model
def gimbal_roll_m30_pitch_m30():
    return assembly_at(-30, -30)


@model
def gimbal_roll30_pitch_m30():
    return assembly_at(30, -30)


@model
def gimbal_roll_m30_pitch30():
    return assembly_at(-30, 30)


PARTS = [roll_frame, pitch_yoke, servo_post, pivot_post, base_plate, laser_mount_up, laser_mount_wall45, fit_test, servo_shims]
POSES = [gimbal_assembly, gimbal_roll30_pitch30, gimbal_roll_m30_pitch_m30, gimbal_roll30_pitch_m30, gimbal_roll_m30_pitch30]

if __name__ == "__main__":
    for m in PARTS + POSES:
        m()
