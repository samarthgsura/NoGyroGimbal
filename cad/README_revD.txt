NO-GYRO SPACECRAFT - 3D-PRINTABLE 2-AXIS SERVO GIMBAL
=====================================================

PARTS (STL folder; all are modelled standing in their print orientation, no supports needed)
  01_roll_frame.stl            outer ring, roll axis          94 x 71 x 68 mm
  02_pitch_yoke_platform.stl   inner yoke + payload platform  64 x 54 x 16 mm  (REV B: plate up at the axes)
  06_laser_mount_up_ceiling.stl  laser holder, beam straight up (ceiling target)  30 x 16 x 20 mm
  07_laser_mount_45deg_wall.stl  laser holder, beam 45 deg up toward a wall behind  30 x 22 x 24 mm
     (print ONE of 06 / 07; both screw onto the same two holes)
  v1_hanging_platform/          the old yoke whose plate hung 18 mm below the axes (kept for reference)
  03_servo_post_right.stl      post that holds the roll servo 34 x 43 x 96 mm
  04_pivot_post_left.stl       post with the passive pivot    35 x 30 x 82 mm
  05_base_plate.stl            base (optional: MDF/plywood works too) 190 x 140 x 5 mm
STEP folder: the same parts for editing in other CAD, plus a full assembly reference.
src/gimbal.py: the parametric source (text-to-cad / build123d). Edit numbers, run `cad run src/gimbal.py`.

PRINT SETTINGS (suggested)
  PLA or PETG, 0.4 mm nozzle, 0.2 mm layers, 3 walls, 25-30 % infill, no supports.
  The base plate needs a 200 x 150 mm bed (fits Ender-3 / Bambu A1 / P1S; NOT A1 mini).

HARDWARE
  2x MG90S servos with their double-arm horns and screws
  2x M3 x 12 bolts + 4 washers   (passive roll pivot and passive pitch pivot)
  4x M3 x 10 bolts + 4 M3 nuts   (posts to base; nuts sit in the hex traps under the base)
  2x M3 x 8 screws               (laser holder to the plate; they self-tap into the 2.8 mm holes)
  1x 6 mm laser diode module (650 nm, 5 V), + optional M3 grub screw to hold it

ASSEMBLY ORDER
  1. Screw each horn into its pocket (roll frame right tab, yoke front tab) with the small
     horn screws through the 1.6 mm pilot holes. Do not fit the horns onto the servos yet.
  2. Servos: push the case through the opening from OUTSIDE, ears flat on the plate,
     fix with the servo's own screws (1.8 mm pilots).
  3. Centre both servos at 90 deg (neutral) with the Phase 5 test code FIRST, then press each
     horn (already on its frame) onto its spline with the frame level, and fit the centre screw
     through the 7.8 mm access hole.
  4. Passive pivots: M3 bolt from outside through the free (3.3 mm) hole, washers in the gap,
     threaded into the 2.8 mm hole of the moving part. Snug, not tight: it must turn freely.
  5. Posts to base with M3 bolts; the slots let you slide each post +/-4 mm to remove axial play.
  6. Fit the pitch horn's centre screw BEFORE the laser holder (the holder sits beside that screw's path).
     Then screw the laser holder on with 2x M3x8 and push the laser module into its bore.

BALANCE AND LASER (REV B)
  The plate top sits 6 mm below the axes, so the moving payload (plate + IMU + laser, about 15 g)
  balances about 2 mm BELOW the axes (calculated from the model with estimated part masses):
  gravity hardly twists it, and it still settles level if power is cut.
  Never point the laser along a rotation axis: it would just spin and hide that axis's error.
    06 upright: aim at the ceiling; roll and pitch errors move the dot at right angles.
    07 45 deg:  beam leans toward the passive pitch pivot side; face that side to the wall.
                Roll moves the dot up/down, pitch moves it sideways (about 70 % as far).
  Checked in the model: no part collides at +/-40 deg on both axes, and both beams leave clear.

THINGS TO MEASURE BEFORE PRINTING (assumed MG90S datasheet values; edit gimbal.py if different)
  horn_top_from_servo_tab = 12.0 mm  distance from the ears' top face to the horn's top face
  SHAFT_FROM_END = 5.9 mm            spline axis to the near end of the case
  TAB_PITCH = 27.8 mm                ear hole spacing
  IMU slots are 15.2 mm apart (GY-521 / GY-6500 style); check your board's holes.

==========================================================================================
REV C (2026-12-09): MG90S 180 deg + Anycubic Kobra 2 Neo + 6 mm laser module
==========================================================================================
PRINT FIRST: STL\00_FIT_TEST_print_first.stl  (178 x 18 x 46 mm, ~32 cm3, about 1-1.5 h)
It prints the tight fits exactly the way the real parts print (standing 4 mm walls):
  left -> right on the wall: vertical horn pocket (roll frame), flat horn pocket (pitch yoke),
  MG90S case window + 2 ear pilots, M3 free hole (3.3), M3 self-tap hole (2.8).
  block in front: laser bores 6.1 / 6.2 / 6.3 / 6.4 mm (1 / 2 / 3 / 4 dots). The holders use 6.2.
What to check:
  - The ONE-ARM horn drops into both keyhole pockets flat, with no rocking. Pockets are made for your
    measured horn: 20 mm end to end, 17 mm round hub (+0.3 mm all round). The arm WIDTH was not
    measured: 6.0 mm is assumed. If the arm won't go in, measure it and change HORN_ARM_W in src/gimbal.py.
  - The servo case slides through the window without forcing; the ear screws bite in the pilots.
  - An M3 bolt passes freely through 3.3 and screws firmly into 2.8.
  - The laser module slides into the 2-dot bore (6.2) snugly. If it is loose or won't go in, pick the
    bore that fits and set laser_diameter so that (laser_diameter + 0.2) equals it.
  - Also measure HORN_STACK: from the face the servo ears sit on, to the top of the fitted horn (12.0 assumed).

KOBRA 2 NEO SETTINGS (starting points): PLA, 0.2 mm layers, 4 walls, 40 % gyroid infill,
  elephant-foot compensation on (0.2 mm), no supports needed except a few mm2 of bridging.
  Every part fits the 220 x 220 x 250 mm bed (largest: base plate 190 x 140 x 5 mm).
  cad's FDM check: all parts OK (only small overhang warnings, under 11 mm2 each).

STRENGTH CHECK (fea\ folder; linear static FEA, a first-pass check, not a certification)
  Material: PLA, FDM, conservative across-layer values: E 2300 MPa, yield 25 MPa. Target margin 3.
  Loads: MG90S stall torque 2.2 kg.cm = 216 N.mm against a jammed joint, plus a 5 g bump.
  part            peak stress (away from the idealised supports)   safety factor   max movement
  roll frame      4.8 MPa  (15.8 at the bolt hole, idealised)      ~5 (1.6 at hole) 1.06 mm (tab top)
  pitch yoke      1.3 MPa  (4.8 at the pivot hole, idealised)      5.2             0.06 mm
  servo post      1.0 MPa                                          26              0.01 mm
  pivot post      2.1 MPa  (3 N side push + 2 N down)              12              0.21 mm
  45 deg holder   1.1 MPa  (5 N finger push on the tube)           23              0.01 mm
  Verdict: no redesign needed. The softest point is the roll frame's ring: it twists 0.7 deg at full
  stall torque. In normal running the servo uses under 1 % of stall, so the twist is ~0.01 deg.
  Not covered: impact (dropping it), creep (PLA left warm in a car), fatigue, the horn and gear
  plastic themselves (they are softer than these frames).

REV D (2026-12-09): pockets redrawn for the ONE-ARM MG90S horn (20 mm end to end, 17 mm hub, measured)
  - Roll frame: keyhole pocket, arm pointing UP. Pitch yoke: keyhole pocket, arm flat toward the laser side.
    Yoke front tab made 3 mm taller to fit the 17 mm hub.
  - The 4 pre-made screw pilots are gone (their positions depended on the old two-arm horn). On assembly:
    seat the horn in its pocket, drill 2 x 1.5 mm through two of the horn's arm holes into the part,
    and fix it with the small horn screws from the servo bag. A 6 mm hole gives access to the centre screw.
  - Laser: standard 6 x 13.5 mm red 5 V module in the 45 deg holder (NGS-007).
  - Re-checked: no clashes (exact check, level and +/-30 deg; +/-40 deg by the check script), beam clear,
    balance 2.2 mm below the axes, FDM check OK, strength unchanged (roll frame ~5x, yoke ~19x away from supports).
  PRINT ORDER: 00_FIT_TEST -> check -> 05 base, 03/04 posts, 01 roll frame, 02 yoke, 07 laser holder.

STACK HEIGHT ADJUSTMENT (no reprint needed), added 2026-12-09
  Stack height = from the top face of the servo's mounting ears (the side facing the horn) to the top
  face of the fitted horn. The parts are built for 12.0 mm. Measure yours, then:
  - SHORTER than 12 (down to ~7 mm): add M3 washers on the pivot side of that axis (use M3x16 bolts if
    you add more than 3 mm). The frame slides toward the servo.
  - TALLER, up to 15 mm: remove pivot-side washers (3 mm are fitted as standard). Keep one thin washer.
  - TALLER than 15 mm: also put shims from STL\08_servo_ear_shims_2sets.stl under the servo's ears
    (0.5 + 1 + 2 + 2 mm per servo = any 0-5.5 mm in 0.5 mm steps). Use M2x10 self-tapping screws
    for the ears if the stock screws become too short.
