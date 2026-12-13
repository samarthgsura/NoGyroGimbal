// Host-side tests of the hardware-independent STARFORGE modules. Run: tests/run_host_tests.sh
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../../STARFORGE/src/actuators/servo_math.h"
#include "../../STARFORGE/src/control/leveling_ik.h"
#include "../../STARFORGE/src/control/pid.h"
#include "../../STARFORGE/src/control/stabilizer.h"
#include "../../STARFORGE/src/core/rate_timer.h"
#include "../../STARFORGE/src/fusion/attitude_filter.h"
#include "../../STARFORGE/src/sensors/imu_math.h"

using namespace sf;
static int fails = 0, checks = 0;
#define CHECK(cond, ...)                                    \
  do {                                                      \
    ++checks;                                               \
    if (!(cond)) {                                          \
      ++fails;                                              \
      printf("FAIL %s:%d  ", __FILE__, __LINE__);           \
      printf(__VA_ARGS__);                                  \
      printf("\n");                                         \
    }                                                       \
  } while (0)
static bool near(double a, double b, double tol) { return fabs(a - b) <= tol; }
static const double D2R = M_PI / 180.0, R2D = 180.0 / M_PI;

// ---- small rotation helpers (double precision reference) ----
struct M3 { double m[3][3]; };
static M3 mul(const M3& a, const M3& b) {
  M3 r{};
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
  return r;
}
static M3 rx(double d) { double c = cos(d * D2R), s = sin(d * D2R); return M3{{{1, 0, 0}, {0, c, -s}, {0, s, c}}}; }
static M3 ry(double d) { double c = cos(d * D2R), s = sin(d * D2R); return M3{{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}}; }
static void tiltOf(const M3& R, double& roll, double& pitch) {   // world up seen in body axes -> Z-Y-X tilt
  double ux = R.m[2][0], uy = R.m[2][1], uz = R.m[2][2];        // = R^T * (0,0,1)
  roll = atan2(uy, uz) * R2D;
  pitch = atan2(-ux, sqrt(uy * uy + uz * uz)) * R2D;
}

static void testAxisMap() {
  int8_t ok[3] = {1, 2, 3}, flip[3] = {-2, 1, 3}, bad[3] = {1, 1, 3};
  CHECK(validAxisMap(ok) && validAxisMap(flip) && !validAxisMap(bad), "axis map validation");
  Vec3 b; b.x = 1; b.y = 2; b.z = 3;
  Vec3 g = mapAxes(b, flip);
  CHECK(g.x == -2 && g.y == 1 && g.z == 3, "mapAxes flip -> %g %g %g", g.x, g.y, g.z);
}

static void testSixPosition() {
  // synthetic sensor: raw = true * scale + offset
  Vec3 off; off.x = 0.03f; off.y = -0.05f; off.z = 0.08f;
  Vec3 sc; sc.x = 1.02f; sc.y = 0.97f; sc.z = 1.04f;
  SixPositionCal six;
  for (int pos = 0; pos < 6; ++pos) {
    Vec3 truth;
    truth[SixPositionCal::axisOf(pos)] = SixPositionCal::isUp(pos) ? 1.0f : -1.0f;
    Vec3 raw;
    for (int k = 0; k < 3; ++k) raw[k] = truth[k] * sc[k] + off[k];
    CHECK(six.record(pos, raw), "record position %d", pos);
  }
  AccelCal c;
  CHECK(six.solve(c), "solve");
  for (int k = 0; k < 3; ++k) {
    CHECK(near(c.offset[k], off[k], 1e-5), "offset %d %g", k, c.offset[k]);
    CHECK(near(c.scale[k], sc[k], 1e-5), "scale %d %g", k, c.scale[k]);
  }
  SixPositionCal wrong;
  Vec3 sideways; sideways.y = 1.0f;
  CHECK(!wrong.record(0, sideways), "rejects +x when +y carries gravity");
}

static void testFusion() {
  for (double r : {-30.0, -5.0, 0.0, 12.0, 30.0})
    for (double p : {-25.0, 0.0, 7.0, 25.0}) {
      M3 R = mul(ry(p), rx(r));
      Vec3 a; a.x = (float)R.m[2][0]; a.y = (float)R.m[2][1]; a.z = (float)R.m[2][2];
      Attitude t = AttitudeFilter::fromAccel(a);
      CHECK(near(t.roll, r, 1e-3) && near(t.pitch, p, 1e-3), "fromAccel r%g p%g -> %g %g", r, p, t.roll, t.pitch);
    }
  // converges from level to a still 20 deg roll
  AttitudeFilter f; f.setAlpha(0.98f);
  Vec3 level; level.z = 1;
  f.reset(level);
  Vec3 tilted; tilted.y = (float)sin(20 * D2R); tilted.z = (float)cos(20 * D2R);
  Vec3 zero;
  for (int i = 0; i < 1000; ++i) f.update(zero, tilted, 0.005f, true);   // 5 s at 200 Hz
  CHECK(near(f.attitude().roll, 20, 0.05), "converges to 20 roll: %g", f.attitude().roll);
  // gyro-only: 10 deg/s about X for 2 s, accel untrusted
  AttitudeFilter g; g.reset(level);
  Vec3 w; w.x = 10;
  for (int i = 0; i < 400; ++i) g.update(w, level, 0.005f, false);
  CHECK(near(g.attitude().roll, 20, 0.05) && near(g.attitude().pitch, 0, 0.01), "gyro integration: %g %g",
        g.attitude().roll, g.attitude().pitch);
}

static void testLevelingIK() {
  int worstCase = 0; double worst = 0;
  for (double br = -30; br <= 30; br += 5)
    for (double bp = -30; bp <= 30; bp += 5)
      for (double tr : {0.0, 10.0, -10.0})
        for (double tp : {0.0, 8.0, -8.0}) {
          float jr, jp;
          levelingIK((float)br, (float)bp, (float)tr, (float)tp, jr, jp);
          M3 R = mul(mul(mul(ry(bp), rx(br)), rx(jr)), ry(jp));
          double r, p;
          tiltOf(R, r, p);
          double e = fmax(fabs(r - tr), fabs(p - tp));
          if (e > worst) { worst = e; worstCase = (int)(br * 1000 + bp); }
        }
  CHECK(worst < 0.01, "levelingIK worst payload error %.5f deg (case %d)", worst, worstCase);
  float jr, jp;
  levelingIK(20, 0, 0, 0, jr, jp);
  CHECK(near(jr, -20, 1e-3) && near(jp, 0, 1e-3), "pure roll cancels: %g %g", jr, jp);
}

static void testPid() {
  Pid p; p.setGains({0.5f, 0, 0}); p.setOutputLimit(40); p.setIntegralLimit(15);
  CHECK(near(p.update(10, 0, 0.005f), 5, 1e-5), "P only");
  Pid i; i.setGains({0, 2.0f, 0}); i.setOutputLimit(40); i.setIntegralLimit(15);
  for (int k = 0; k < 2000; ++k) i.update(10, 0, 0.005f);
  CHECK(near(i.integral(), 15, 1e-4), "integral clamped at limit: %g", i.integral());
  Pid w; w.setGains({0, 2.0f, 0}); w.setOutputLimit(40); w.setIntegralLimit(15);
  for (int k = 0; k < 200; ++k) w.update(10, 0, 0.005f, true, false);
  CHECK(w.integral() == 0, "no windup while actuator at upper limit: %g", w.integral());
  for (int k = 0; k < 10; ++k) w.update(-10, 0, 0.005f, true, false);
  CHECK(w.integral() < 0, "may unwind away from the limit: %g", w.integral());
  Pid d; d.setGains({0, 0, 0.1f}); d.setOutputLimit(40);
  d.update(0, 0, 0.005f);
  float kick = d.update(20, 0, 0.005f);
  CHECK(kick == 0, "no derivative kick on target step: %g", kick);
}

static void testServoMath() {
  ServoCal c;   // 1000-2000 us over 180 deg, neutral 90
  CHECK(near(servoDegToUs(c, jointToServoDeg(c, 0), 500, 2500), 1500, 1e-3), "neutral -> 1500 us");
  c.dir = -1;
  CHECK(near(jointToServoDeg(c, 10), 80, 1e-4), "dir -1 reverses");
  CHECK(near(jointToServoDeg(c, 90), 50, 1e-4), "joint clamped to -40..40 (90 -> 40 -> servo 50)");
  CHECK(usToDuty(1500, 50, 14) == 1229, "duty 1500 us @50 Hz 14 bit = %u", usToDuty(1500, 50, 14));
  ServoCal wide; wide.minUs = 400; wide.maxUs = 2600;
  CHECK(near(servoDegToUs(wide, 0, 500, 2500), 500, 1e-3), "hard minimum enforced");
  CHECK(!calValid(wide, 500, 2500), "out-of-window calibration invalid");
  CHECK(near(slewToward(0, 10, 30, 0.02f), 0.6, 1e-5), "slew 30 deg/s for 20 ms = 0.6 deg");
}

static void testRateTimer() {
  RateTimer t(200);   // 5000 us
  uint32_t dt = 0; int fired = 0;
  CHECK(!t.due(1000), "first call only starts");
  for (uint32_t now = 1000; now <= 1000 + 1000000; now += 100) if (t.due(now, &dt)) ++fired;
  CHECK(fired == 200, "200 ticks in 1 s: %d", fired);
  CHECK(t.due(1001000 + 60000, &dt) && t.overruns() == 1, "long stall re-synchronises (overruns %u)", t.overruns());
  RateTimer w(1000);
  w.due(0xFFFFF000u);
  int n = 0;
  for (uint32_t k = 1; k <= 10000; ++k) if (w.due(0xFFFFF000u + k)) ++n;   // crosses the 32-bit wrap
  CHECK(n == 10, "works across micros() wrap: %d", n);
}

static void testStabilizer() {
  Stabilizer s; s.configure(40, 15, 0.02f);
  StabInput in; in.baseOk = true; in.payloadOk = true; in.base.roll = 10;
  s.setMode(StabMode::Off);
  CHECK(!s.update(in, 0.005f).drive, "OFF does not drive");
  s.setMode(StabMode::FeedForward);
  StabOutput o = s.update(in, 0.005f);
  CHECK(o.drive && near(o.jointRoll, -10, 1e-3) && near(o.jointPitch, 0, 1e-3), "feed-forward cancels base roll: %g",
        o.jointRoll);
  in.base.roll = 60;
  o = s.update(in, 0.005f);
  CHECK(near(o.jointRoll, -40, 1e-4), "clamped at the joint limit: %g", o.jointRoll);
  in.base.roll = 10;
  in.baseOk = false;
  s.setGains({0.5f, 0, 0}, {0.5f, 0, 0});
  in.payload.roll = 4;
  o = s.update(in, 0.005f);
  CHECK(near(o.jointRoll, -2, 1e-4), "falls back to feedback only: %g", o.jointRoll);
  in.payloadOk = false;
  float held = o.jointRoll;
  o = s.update(in, 0.005f);
  CHECK(o.drive && near(o.jointRoll, held, 1e-6), "both IMUs lost: holds last command");
  s.setMode(StabMode::Feedback);
  in.payloadOk = true; in.payload.roll = 0; in.payload.pitch = 0;
  s.setTarget(5, 0);
  o = s.update(in, 0.005f);
  CHECK(near(o.jointRoll, 2.5, 1e-4), "feedback follows the target: %g", o.jointRoll);
}

int main() {
  testAxisMap();
  testSixPosition();
  testFusion();
  testLevelingIK();
  testPid();
  testServoMath();
  testRateTimer();
  testStabilizer();
  printf("%d checks, %d failed\n", checks, fails);
  return fails ? 1 : 0;
}
