"""No-Gyro Spacecraft - printed pole stand with a tilting ball joint. Adds to the rev B gimbal, changes none of it.

foot (floor) + pole (ball on top) + ball socket (bolts under the base plate's 4 corner holes) + clamp ring.
The ball lets the base be pushed about 30 deg any way: less than the servos' 40 deg, so the platform can always level.
Check: cad model dfm "$ID" --process printing --technology fdm --material pla --build-volume 220,220,250
Same frame as gimbal.py: mm, Z up, base plate top at z = 0, base plate underside at z = -5.
"""
import math

import build123d as bd
from cad import model
from gimbal import M3_CLEAR, M3_TAP, _label, _pla, assembly_at, cyl_x, cyl_y, cyl_z, prism

BALL_HEIGHT = model.param("ball_height_above_floor", 140.0, min=110, max=200, unit="mm")

BALL_R, NECK_R, POLE_R = 20.0, 12.0, 16.0
BALL_CLR = 0.15                     # radial, socket to ball
CX, CY = 0.0, 10.0                  # centre of the base plate's four corner holes
BASE_UNDER = -5.0
HUB_FLOOR = 4.0                     # plastic over the top of the ball
CZ = BASE_UNDER - HUB_FLOOR - BALL_R  # ball centre
HUB_R, BOLT_R = 34.0, 28.0          # socket and ring outside, clamp bolt circle
SPLIT = 0.6                         # socket and ring each stop this short of the equator: 1.2 mm to squeeze
RING_LAT, RING_DEPTH = 22.0, 10.0   # ring grips the ball to this latitude below its equator (deg); ring bottom (mm)
CORNER = (88.0, 63.0)               # corner holes from the centre
ARM_W, ARM_T = 14.0, 8.0
PEG_AT = 94.0                       # rubber-band pegs, radius from the centre
FOOT_T, FOOT_TIP = 10.0, 112.0
COLLAR_R, COLLAR_H, POLE_SEAT = 24.0, 30.0, 6.0

ARM_LEN = math.hypot(*CORNER)
ARM_ANGLES = [math.degrees(math.atan2(sy * CORNER[1], sx * CORNER[0])) for sx in (1, -1) for sy in (1, -1)]
FLOOR = CZ - float(BALL_HEIGHT)


def _arms(thing):
    """A shape drawn along +X from the centre, repeated along the four diagonals."""
    out = None
    for a in ARM_ANGLES:
        s = bd.Rot(0, 0, a) * thing
        out = s if out is None else out + s
    return out


def _bar(length, width, z0, z1):
    return bd.Pos(length / 2, 0, (z0 + z1) / 2) * bd.Box(length, width, z1 - z0) + cyl_z(width, z0, z1, length, 0)


def _peg(z, up):
    """Mushroom peg for a rubber band, standing up (+1) or hanging down (-1) from z."""
    s = cyl_z(6, -1, 8, 0, 0) + bd.Pos(0, 0, 9) * bd.Cone(3, 5, 2) + cyl_z(10, 10, 11.5, 0, 0)
    s = bd.Pos(PEG_AT, 0, 0) * s
    return bd.Pos(0, 0, z) * (s if up > 0 else bd.Rot(180, 0, 0) * s)


def _ball(r, flat):
    """A sphere with its top shaved at z = flat: no sliver triangle at the sphere's pole in the STL."""
    return bd.Sphere(r) - bd.Pos(0, 0, flat + 5) * bd.Box(40, 40, 10)


# all four below: origin at the ball centre, as assembled
def socket_geometry():
    top = BASE_UNDER - CZ                                    # underside of the base plate
    under = top - ARM_T
    body = cyl_z(2 * HUB_R, SPLIT, top, 0, 0)
    arm = _bar(ARM_LEN, ARM_W, under, top)
    arm += prism([(HUB_R - 4, -2.5, under + 1), (HUB_R - 4, -2.5, 6), (78, -2.5, under + 1)], (0, 1, 0), 5)
    arm += _peg(under, -1)
    arm -= cyl_z(3.4, under - 1, top + 1, ARM_LEN, 0)
    arm -= bd.Pos(ARM_LEN, 0, under - 0.01) * bd.extrude(bd.RegularPolygon(6.0 / math.sqrt(3), 6), amount=2.6)
    body += _arms(arm)
    body -= _ball(BALL_R + BALL_CLR, BALL_R + BALL_CLR - 0.1)
    for a in (0, 90, 180, 270):
        cut = cyl_z(3.4, -1, 16, BOLT_R, 0)
        cut += bd.Pos((BOLT_R - 3.2 + HUB_R + 4) / 2, 0, SPLIT + 6 + 1.4) * bd.Box(HUB_R + 4 - BOLT_R + 3.2, 5.8, 2.8)
        body -= bd.Rot(0, 0, a) * cut
    return body


def ring_geometry():
    body = cyl_z(2 * HUB_R, -RING_DEPTH, -SPLIT, 0, 0) - bd.Sphere(BALL_R + BALL_CLR)
    r = (BALL_R + BALL_CLR) * math.cos(math.radians(RING_LAT))
    z = -(BALL_R + BALL_CLR) * math.sin(math.radians(RING_LAT))
    h = RING_DEPTH + z + 1
    body -= bd.Pos(0, 0, z - h / 2) * bd.Cone(r + h, r, h)   # opens out below, for the neck at full tilt
    for a in (0, 90, 180, 270):
        body -= bd.Rot(0, 0, a) * cyl_z(M3_CLEAR, -RING_DEPTH - 1, 0, BOLT_R, 0)
    return body


def pole_geometry():
    bottom = FLOOR - CZ + POLE_SEAT
    body = _ball(BALL_R, BALL_R - 0.1) + cyl_z(2 * NECK_R, -26, -10, 0, 0)
    body += bd.Pos(0, 0, -29) * bd.Cone(POLE_R, NECK_R, 6) + cyl_z(2 * POLE_R, bottom, -32, 0, 0)
    for a in (0, 90, 180, 270):
        body -= bd.Rot(0, 0, a) * cyl_x(M3_TAP, POLE_R - 10, POLE_R + 1, 0, _collar_screw_z())
    return body


def _collar_screw_z():
    return FLOOR - CZ + FOOT_T + COLLAR_H - 10


def foot_geometry():
    z0 = FLOOR - CZ
    leg = _bar(FOOT_TIP, 20, z0, z0 + FOOT_T) + cyl_z(22, z0, z0 + FOOT_T, FOOT_TIP, 0)
    leg += prism([(COLLAR_R - 4, -3, z0 + FOOT_T - 1), (82, -3, z0 + FOOT_T - 1), (COLLAR_R - 4, -3, z0 + FOOT_T + 26)], (0, 1, 0), 6)
    leg += _peg(z0 + FOOT_T, 1)
    leg -= cyl_z(4.5, z0 - 1, z0 + FOOT_T + 1, FOOT_TIP, 0)
    leg -= bd.Pos(FOOT_TIP, 0, z0 + FOOT_T - 1.25) * bd.Cone(2.25, 4.76, 2.51)
    body = cyl_z(2 * COLLAR_R, z0, z0 + FOOT_T + COLLAR_H, 0, 0) + _arms(leg)
    body -= cyl_z(2 * POLE_R + 0.4, z0 + POLE_SEAT, z0 + FOOT_T + COLLAR_H + 1, 0, 0)
    for a in (0, 90, 180, 270):
        body -= bd.Rot(0, 0, a) * cyl_x(M3_CLEAR, POLE_R - 1, COLLAR_R + 1, 0, _collar_screw_z())
    return body


def _bed(shape, flip=False):
    if flip:
        shape = bd.Rot(180, 0, 0) * shape
    bb = shape.bounding_box()
    return bd.Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * shape


@model
def stand_foot():
    return _pla(_label(_bed(foot_geometry()), "stand_foot", "#9aa4b2"))


@model
def stand_pole():
    return _pla(_label(_bed(pole_geometry()), "stand_pole", "#c9cfd8"))


@model
def ball_socket():
    return _pla(_label(_bed(socket_geometry(), flip=True), "ball_socket", "#9aa4b2"))


@model
def clamp_ring():
    return _pla(_label(_bed(ring_geometry(), flip=True), "clamp_ring", "#e2862b"))


def stand_parts():
    at = bd.Pos(CX, CY, CZ)
    fixed = [_label(at * foot_geometry(), "stand_foot", "#9aa4b2"), _label(at * pole_geometry(), "stand_pole", "#c9cfd8")]
    moving = [_label(at * socket_geometry(), "ball_socket", "#9aa4b2"), _label(at * ring_geometry(), "clamp_ring", "#e2862b")]
    return fixed, moving


def stand_assembly_at(tilt, joints=(0, 0)):
    """`tilt` is the Location the base is turned by about the ball; `joints` are the gimbal's roll and pitch."""
    at, back = bd.Pos(CX, CY, CZ), bd.Pos(-CX, -CY, -CZ)
    fixed, moving = stand_parts()
    place = at * tilt * back
    upper = [_label(place * k, k.label, _COLORS[k.label]) for k in moving + list(assembly_at(*joints).children)]
    return bd.Compound(children=fixed + upper, label="gimbal_on_stand")


_COLORS = {"base_plate": "#1f2937", "servo_post": "#9aa4b2", "pivot_post": "#9aa4b2", "mg90s_roll": "#1a1c21",
           "roll_frame": "#c9cfd8", "horn_roll": "#f2f2ee", "mg90s_pitch": "#1a1c21", "pitch_yoke": "#4a8fe0",
           "horn_pitch": "#f2f2ee", "laser_mount_up": "#e2862b", "laser_module": "#b08d3c", "imu_board": "#5b2a86",
           "ball_socket": "#9aa4b2", "clamp_ring": "#e2862b"}


@model
def gimbal_on_stand():
    return stand_assembly_at(bd.Location())


@model
def gimbal_on_stand_pushed():
    """Base pushed 20 deg roll and 15 deg pitch; the joints turned the other way, so the platform is level."""
    return stand_assembly_at(bd.Rot(0, 15, 0) * bd.Rot(20, 0, 0), (-20, -15))


if __name__ == "__main__":
    for m in (stand_foot, stand_pole, ball_socket, clamp_ring, gimbal_on_stand, gimbal_on_stand_pushed):
        m()
