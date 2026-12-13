"""Engineering drawing set for the No-Gyro gimbal: a general arrangement plus one sheet per printed part.

All views are drawn in assembled coordinates (base top at z = 0, roll axis along X and pitch axis
along Y, both at z = PIVOT_Z), so every height reads from the base top.
Run: cad run src/gimbal_drawing.py
"""
from cad.eng_drawing import Sheet, eng_drawing

from gimbal import (SCREW_ACCESS_D, CLR, FOOT_L, FOOT_T, HORN_HUB_D, M3_CLEAR, M3_TAP, PIVOT_Z, PLAT_T, PLAT_X, PLAT_Y,
                    PLAT_Z0, PLATE_T, POST_PIVOT_X, POST_SERVO_X, RING_BACK_Y, RING_FRONT_Y, RING_T, RING_X,
                    RING_Z0, SCREW_PILOT, SERVO_L, SHAFT_FROM_END, TAB_PITCH, YOKE_TAB_Y, assembly_at,
                    base_geometry, pivot_post_geometry, ring_geometry, servo_post_geometry, yoke_geometry,
                    LASER_AT, LASER_BASE, LASER_D, LASER_HOLE_DX, PLAT_DROP, laser_up_geometry, laser_wall_geometry)

Z = float(PIVOT_Z)
MAT = "PLA / PETG, FDM 0.2 mm"
COMMON = [f"MG90S SIZES ARE TYPICAL DATASHEET VALUES: MEASURE YOURS. {float(CLR):g} MM PRINT CLEARANCE BUILT IN.",
          "HEIGHTS ARE FROM THE BASE PLATE TOP FACE (ASSEMBLED POSITION)."]
REV = [("A", "2026-12-08", "FIRST ISSUE, FROM gimbal.py"),
       ("B", "2026-12-08", "PLATE RAISED TO THE AXES; LASER HOLDERS ADDED"),
       ("C", "2026-12-09", "GA: 45 DEG LASER HOLDER; FIT TEST ADDED"),
       ("D", "2026-12-09", "POCKETS FOR ONE-ARM HORN, 20 MM, 17 MM HUB")]


def sheet(title, pn, scale, notes, mat=MAT):
    s = Sheet("A3", scale=scale, title=title, part_number=pn, material=mat, revision="D",
              notes=notes, revisions=REV)
    s.k = scale
    return s


def place(s, shape, fx, fy, gap=32, iso_at=(345, 200), iso_scale=None, iso=True, rgap=None):
    """Third-angle layout placed by hand so every dimension row stays inside the frame:
    front at (fx, fy), top above it, right beside it, isometric top-right."""
    b = shape.bounding_box()
    L, W, H, k = b.size.X * s.k, b.size.Y * s.k, b.size.Z * s.k, s.k
    front = s.view(shape, "front", at=(fx, fy))
    top = s.view(shape, "top", at=(fx, fy + H / 2 + gap + W / 2))
    right = s.view(shape, "right", at=(fx + L / 2 + (rgap or gap) + W / 2, fy))
    if not iso:
        return top, front, right
    sc = iso_scale or k
    r = round(1 / sc, 2)
    lab = f"ISOMETRIC 1:{r:g}" if sc <= 1 else f"ISOMETRIC {sc:g}:1"
    return top, front, right, s.view(shape, "iso", at=iso_at, scale=sc, label=lab)


def ga():
    s = sheet("GIMBAL - GENERAL ARRANGEMENT", "NGS-000", 0.5,
              COMMON + ["ROLL AXIS = X, PITCH AXIS = Y, BOTH AT THE PIVOT HEIGHT.",
                        "HARDWARE: 2x MG90S, 2x M3x12 + 4 WASHERS (PIVOTS), 4x M3x10 + 4 NUTS (POSTS), 2x M3x8 (LASER).",
                        "LASER: 45 DEG HOLDER (NGS-007) + 6 MM 5 V MODULE, AIMED UP AT A WALL BEHIND. NGS-006 (UPRIGHT) IS THE CEILING OPTION."],
              mat="SEE PART SHEETS")
    top, front, right, iso = place(s, assembly_at(0, 0), 115, 130, iso_at=(345, 205), iso_scale=0.35)
    top.overall()
    front.overall()
    xs = POST_SERVO_X
    front.dim((POST_PIVOT_X, 0, 0), (POST_PIVOT_X, 0, Z), text="<> PIVOT HEIGHT")
    front.note("ROLL SERVO (MG90S)", (xs + 4, 0, Z + 6.1))
    front.note("PIVOT POST (NGS-004)", (POST_PIVOT_X - 5, 0, Z + 10), offset=(-12, 30))
    top.note("PITCH SERVO (MG90S)", (0, RING_FRONT_Y + 4, Z), offset=(62, 12))
    iso.note("PLATFORM / IMU (NGS-002)", (PLAT_X, PLAT_Y, PLAT_Z0 + PLAT_T), offset=(-45, 25))
    iso.note("LASER HOLDER 45 DEG (NGS-007)", (LASER_AT[0], 0, PLAT_Z0 + PLAT_T + 20), offset=(-50, 10))
    iso.note("ROLL FRAME (NGS-001)", (-RING_X, RING_BACK_Y, RING_Z0 + RING_T), offset=(-30, -12))
    return s


def roll_frame():
    s = sheet("ROLL FRAME (OUTER RING)", "NGS-001", 1.0,
              COMMON + [f"RIGHT TAB: ONE-ARM HORN POCKET 1.6 DEEP (HUB DIA {float(HORN_HUB_D) + 0.6:g}, ARM UP). DRILL 2 SCREW HOLES THROUGH THE HORN ON ASSEMBLY.",
                        f"FRONT TAB: MG90S OPENING. LEFT TAB: M3 SELF-TAP DIA {float(M3_TAP):g} THRU ON THE ROLL AXIS."])
    top, front, right, iso = place(s, ring_geometry(), 95, 129, gap=30, rgap=88, iso_at=(352, 236), iso_scale=0.6)
    top.overall()
    front.overall()
    yb = RING_BACK_Y
    front.hole((0, yb, Z), float(M3_CLEAR), thru=True, label="PITCH PIVOT", angle=150)
    front.dim((-10, yb, RING_Z0), (-10, yb, Z), text="<> TO PITCH AXIS")
    right.hole((RING_X, 0, Z), SCREW_ACCESS_D, thru=True, label="HORN SCREW ACCESS")
    return s


def pitch_yoke():
    lx = LASER_AT[0]
    s = sheet("PITCH YOKE AND PAYLOAD PLATFORM", "NGS-002", 1.0,
              COMMON + [f"PLATE TOP SITS {float(PLAT_DROP):g} MM BELOW THE AXES, SO THE PAYLOAD BALANCES ON THEM.",
                        "IMU SLOTS SUIT GY-521 / GY-6500 BOARDS, 15.2 MM HOLE SPACING. CHECK YOURS.",
                        "FRONT TAB: ONE-ARM HORN POCKET 1.6 DEEP ON THE OUTER FACE, ARM HORIZONTAL. DRILL 2 SCREW HOLES THROUGH THE HORN.",
                        f"LASER HOLDER HOLES ON THE CENTRE LINE, {lx - LASER_HOLE_DX + PLAT_X:g} AND {lx + LASER_HOLE_DX + PLAT_X:g} MM FROM THE LEFT EDGE."])
    top, front, right, iso = place(s, yoke_geometry(), 110, 130, gap=54, iso_scale=1.0)
    top.overall()
    front.overall()
    z0, z1 = PLAT_Z0, PLAT_Z0 + PLAT_T
    top.hole((lx - LASER_HOLE_DX, 0, z1), float(M3_TAP), thru=True, count=2, label="LASER HOLDER, M3 SELF-TAP")
    top.dim((lx - LASER_HOLE_DX, 0, z1), (lx + LASER_HOLE_DX, 0, z1), offset=-36)
    top.hole((12, 7.6, z1), 3.2, thru=True, count=4, label="IMU SLOT ENDS")
    top.dim((22, -7.6, z1), (22, 7.6, z1))
    top.dim((12, 7.6, z1), (22, 7.6, z1))
    front.hole((0, -YOKE_TAB_Y, Z), float(M3_TAP), thru=True, label="PITCH PIVOT")
    front.dim((-9, -YOKE_TAB_Y, z0), (-9, -YOKE_TAB_Y, Z), text="<> TO PITCH AXIS")
    return s


def laser_up():
    t, top_z, od = LASER_BASE[2], LASER_BASE[2] + 16.0, LASER_D + 5.0
    s = sheet("LASER HOLDER - UPRIGHT (CEILING)", "NGS-006", 2.0,
              [f"FITS A {float(LASER_D):g} MM LASER DIODE MODULE (650 NM, 5 V). MEASURE YOURS; BORE = MODULE + 0.2 MM.",
               "PUSH THE MODULE IN FROM THE TOP; WIRES LEAVE THROUGH THE SLOT UNDER THE BASE.",
               "HOLD IT WITH AN M3 GRUB SCREW IN THE SIDE HOLE, OR A DAB OF HOT GLUE.",
               "SCREWS TO THE PLATE (NGS-002) WITH 2x M3x8. BEAM POINTS STRAIGHT UP."])
    g = laser_up_geometry()
    top, front, right, iso = place(s, g, 110, 130, gap=48, iso_at=(345, 205), iso_scale=2.0)
    top.overall()
    front.overall()
    top.hole((LASER_HOLE_DX, 0, t), float(M3_CLEAR), thru=True, count=2, label="M3")
    top.dim((-LASER_HOLE_DX, 0, t), (LASER_HOLE_DX, 0, t), offset=-26)
    top.hole((0, 0, top_z), LASER_D + 0.2, thru=True, label="LASER BORE", angle=135)
    right.hole((od / 2, 0, t + 9), 2.5, thru=True, label="GRUB SCREW")
    return s


def laser_wall():
    s = sheet("LASER HOLDER - 45 DEG (WALL)", "NGS-007", 2.0,
              [f"FITS A {float(LASER_D):g} MM LASER DIODE MODULE. BORE {float(LASER_D) + 0.2:g} MM, TUBE AXIS 45 DEG UP.",
               "MOUNT WITH THE TUBE LEANING TOWARD THE PASSIVE PITCH PIVOT (-Y); FACE THAT SIDE TO THE WALL.",
               "ROLL ERROR MOVES THE DOT UP/DOWN, PITCH ERROR MOVES IT SIDEWAYS (ABOUT 70 % AS FAR).",
               "SCREWS TO THE PLATE (NGS-002) WITH 2x M3x8. GRUB SCREW OR HOT GLUE HOLDS THE MODULE."])
    g = laser_wall_geometry()
    t = LASER_BASE[2]
    top, front, right, iso = place(s, g, 110, 125, gap=50, iso_at=(345, 205), iso_scale=2.0)
    top.overall()
    front.overall()
    right.overall()
    top.hole((LASER_HOLE_DX, 0, t), float(M3_CLEAR), thru=True, count=2, label="M3")
    top.dim((-LASER_HOLE_DX, 0, t), (LASER_HOLE_DX, 0, t), offset=-40)
    return s


def servo_post():
    s = sheet("SERVO POST (ROLL SERVO, RIGHT)", "NGS-003", 1.0,
              COMMON + ["MG90S PUSHES IN FROM THE OUTSIDE FACE; EARS SCREW TO THE OUTER FACE.",
                        "FOOT SLOTS GIVE ±4 MM ALONG X TO TAKE OUT AXIAL PLAY."])
    top, front, right, iso = place(s, servo_post_geometry(), 110, 144, gap=33, iso_scale=0.6)
    x1 = POST_SERVO_X
    top.overall()
    front.overall()
    hc = (-(SERVO_L - SHAFT_FROM_END) + SHAFT_FROM_END) / 2
    ya, yb = hc - TAB_PITCH / 2, hc + TAB_PITCH / 2
    right.hole((x1, yb, Z), SCREW_PILOT, thru=True, count=2, label="SERVO SCREW PILOT")
    right.dim((x1, ya, Z), (x1, yb, Z))
    right.dim((x1, 16, 0), (x1, 0, Z), text="<> TO ROLL AXIS")
    top.hole((x1 + 14, 7, FOOT_T), 3.4, thru=True, count=4, label="M3 SLOTS, 8 TRAVEL")
    top.dim((x1 + 14, -18, FOOT_T), (x1 + 14, 7, FOOT_T))
    return s


def pivot_post():
    s = sheet("PIVOT POST (PASSIVE ROLL PIVOT, LEFT)", "NGS-004", 1.0,
              COMMON + ["M3x12 BOLT FROM OUTSIDE, WASHERS IN THE 3 MM GAP, THREADS INTO THE ROLL FRAME.",
                        "FOOT SLOTS GIVE ±4 MM ALONG X TO TAKE OUT AXIAL PLAY."])
    top, front, right, iso = place(s, pivot_post_geometry(), 110, 139, gap=33, iso_scale=0.6)
    x1 = POST_PIVOT_X
    x0 = x1 - 5.0
    top.overall()
    front.overall()
    right.hole((x1, 0, Z), float(M3_CLEAR), thru=True, label="ROLL PIVOT")
    right.dim((x1, -15, 0), (x1, 0, Z), text="<> TO ROLL AXIS")
    top.hole((x0 - 22, 7, FOOT_T), 3.4, thru=True, count=4, label="SLOT ENDS, M3")
    top.dim((x0 - 22, -7, FOOT_T), (x0 - 22, 7, FOOT_T))
    top.dim((x0 - 22, 7, FOOT_T), (x0 - 14, 7, FOOT_T))
    return s


def base_plate():
    s = sheet("BASE PLATE", "NGS-005", 0.5,
              COMMON + ["EVERY M3 HOLE HAS A HEX NUT TRAP UNDERNEATH: 6 A/F x 2.6 DEEP.",
                        "ELECTRONICS TRAY 2 DEEP; CABLE SLOT 12 x 12 THRU UNDER THE GIMBAL.",
                        "MDF OR PLYWOOD 5 MM ALSO WORKS (DRILL DIA 3.4, NO NUT TRAPS)."],
              mat="PLA / PETG, OR 5 MM MDF")
    top, front, right = place(s, base_geometry(), 110, 120, iso=False)
    top.overall()
    xs, xp = POST_SERVO_X + 18, POST_PIVOT_X - 5.0 - 18
    top.hole((88, 73, 0), 3.4, thru=True, count=4, label="CORNER")
    top.hole((xs, -18, 0), 3.4, thru=True, count=4, label="POSTS")
    top.dim((-88, -53, 0), (88, -53, 0))
    top.dim((88, -53, 0), (88, 73, 0))
    top.dim((xp, 7, 0), (xs, 7, 0))
    top.dim((-80, 48, 0), (-80, 74, 0))
    top.dim((-80, 74, 0), (80, 74, 0))
    front.overall()
    return s


@eng_drawing(out="../PDF/NoGyro_Gimbal_Drawings.pdf")
def gimbal_drawings():
    return [ga(), roll_frame(), pitch_yoke(), servo_post(), pivot_post(), base_plate(), laser_up(), laser_wall()]


if __name__ == "__main__":
    gimbal_drawings()
