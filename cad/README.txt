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

ASSEMBLY ORDER (servos go in LAST, from the outside: easiest to line up)
  1. Power each servo on its own and set it to 90 deg (middle). Pull its plug; do not turn its shaft after this.
  2. Screw a two-arm horn into its pocket: one in the roll frame's right tab, one in the yoke's front tab.
     The horn's hub (the side that fits the servo) faces OUTWARD.
  3. Hang the yoke inside the roll frame: M3 x 12 through the frame's back tab, washers in the 3 mm gap, into the
     yoke. Snug, not tight: it must swing freely.
  4. Hold the yoke level and push the pitch servo in through the frame's front tab, from outside, onto its horn.
     Two ear screws. Then the small horn screw, from inside, through the big hole.
  5. Bolt both posts to the base loosely (4x M3 x 10, nuts underneath). Hang the roll frame from the left post
     with an M3 x 12 and washers. Hold it level and push the roll servo in through the right post onto its horn.
     Two ear screws, then the horn screw.
  6. Slide the posts until nothing binds or rattles, then tighten the post bolts. Both axes must swing freely.
  7. Laser holder on top: 2x M3 x 8. Push the laser in. Stick the sensor on.
Then build the pole stand (end of this file).

IF SOMETHING DOES NOT FIT (normal on a first print)
  Hole too tight            run a 3 mm drill or a hot M3 screw through it
  Screw hole stripped       a drop of super glue, let it dry, screw again; or use a longer bolt with a nut
  Servo slot too tight      file the edges a little
  Servo loose               a strip of tape or card round it
  Horn loose in its pocket  hot glue or super glue on the horn arms (never near the servo shaft)
  Horn too big              file the pocket; or glue the horn flat on the face and add 1-2 washers on the pivot side
  Frame too tight/loose     slide the posts (4 mm each way); add or remove washers
  Sensor holes do not match double-sided tape, kept square to the platform edges
  Laser loose or tight      tape round it, or file the hole
  Ball rough or sticky      sand it, then rub on candle wax
  Ball slips                tighten the ring; a strip of rubber or tape inside the socket
  Part warped or cracked    super glue, or reprint just that part
  Stand slides or tips      screw the foot to a board (4 holes) or tape it down - do this anyway, it is light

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
PRINTING AND STRENGTH (checked 2026-12-09 on this rev B design, unchanged)
==========================================================================================
Printer: Anycubic Kobra 2 Neo (220 x 220 x 250 mm, 0.4 mm nozzle). Every part fits; the largest is
  the base plate, 190 x 140 x 5 mm. cad's FDM check: all parts OK (only tiny overhangs, under 11 mm2).
  Settings: PLA, 0.2 mm layers, 4 walls, 40 % gyroid infill, elephant-foot compensation on.
HORN: this design is made for the STRAIGHT TWO-ARM horn from the MG90S bag (assumed 33 mm tip to tip,
  7.4 mm hub). Do NOT use the one-arm horn (20 mm, 17 mm hub): its hub will not fit the pocket.
STACK HEIGHT (servo ear face to horn top, 12 mm assumed): if yours is shorter, add M3 washers on the
  pivot side of that axis; if taller (up to 3 mm), remove pivot-side washers.
Laser: 6 x 13.5 mm red 5 V module in holder 07 (45 deg, wall) or 06 (upright, ceiling).
Strength (linear static FEA, first-pass check; PLA FDM conservative: yield 25 MPa, E 2300 MPa;
  MG90S stall torque 216 N.mm against a jammed joint + 5 g bump):
  roll frame ~5x safety factor away from supports (max movement 1.06 mm at full stall),
  pitch yoke 5.2x, servo post 26x, pivot post 12x, 45 deg laser holder 23x. No redesign needed.


==========================================================================================
POLE STAND (added 2026-12-10; parts 01-07 are unchanged)
==========================================================================================
The whole gimbal stands on a pole with a ball joint, so you can push the base and watch the platform stay level.
  08_stand_foot.stl    four-legged foot                        204 x 152 x 40 mm
  09_stand_pole.stl    pole with the ball on top                40 x 40 x 154 mm
  10_ball_socket.stl   socket, bolts under the base plate      190 x 140 x 23 mm
  11_clamp_ring.stl    ring that holds the ball in the socket   68 x 68 x 9 mm
Total height about 265 mm. Base plate sits 164 mm above the table.

PRINT   PLA, 0.2 mm layers, 4 walls, 25 % infill (09 pole: 40 %). No supports. 09: add an 8 mm brim, it is tall.
BUY     8x M3 x 16 bolts, 4x M3 x 20 bolts, 8x M3 nuts. Optional: 4 rubber bands, 4 wood screws.

ASSEMBLY
  1. Sand the ball lightly until it feels smooth.
  2. Slide the clamp ring (11) up the pole from the BOTTOM end, with its deep rounded (bowl) side facing
     UP toward the ball. The bowl side is the side that printed against the bed.
     Do this before step 3 - the ring does not fit over the ball or over the foot.
  3. Push the pole into the foot until it stops, line up the 4 side holes, and screw in 4x M3 x 16.
     They cut their own thread in the pole: go slowly.
  4. Slide 4 M3 nuts into the side slots of the socket (10). Put the socket on the ball, bring the ring up and
     fit 4x M3 x 20 from below. Leave them loose.
  5. Base plate on the socket: 4x M3 x 16 down through the corner holes, nuts in the pockets under the socket arms.
  6. Tighten the 4 ring screws a little at a time, evenly, until the base STAYS where you put it but still
     moves when you push it. Do not over-tighten.
  7. Leave a loose loop in every cable so nothing pulls on the base.
Optional: hook rubber bands from the pegs under the socket arms to the pegs on the foot and loosen the ring a
little: the base then springs back toward level after a push.
Optional: screw the foot to a board through the 4 holes in its feet.

LIMITS  The base tilts 30 deg any way and stops by itself at 31-32 deg. The servos can correct 40 deg.
        The ball also lets the base twist (yaw); the gimbal cannot correct that.
CHECKED in the model: no clashes at any tilt up to 30 deg (every 15 deg round), all STLs closed, cad's FDM
        printing check OK. NOT checked: a strength (FEA) study of the stand, or a real print. How hard to tighten
        the clamp depends on your print: find it by feel.
