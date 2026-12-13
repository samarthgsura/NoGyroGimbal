#include "leveling_ik.h"

#include <math.h>

namespace sf {

static const float kRad2Deg = 57.29577951f;
static const float kDeg2Rad = 0.01745329252f;

static float wrap180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void levelingIK(float baseRoll, float basePitch, float tRoll, float tPitch, float& jRoll, float& jPitch) {
  float br = baseRoll * kDeg2Rad, bp = basePitch * kDeg2Rad;
  // world "up" expressed in base axes
  float gx = -sinf(bp), gy = sinf(br) * cosf(bp), gz = cosf(br) * cosf(bp);
  // the payload's wanted "up" expressed in payload axes
  float tr = tRoll * kDeg2Rad, tp = tPitch * kDeg2Rad;
  float vx = -sinf(tp), vy = sinf(tr) * cosf(tp), vz = cosf(tr) * cosf(tp);
  float rho = sqrtf(vx * vx + vz * vz), phi = atan2f(vz, vx);
  float delta = acosf(clampf(rho > 1e-6f ? gx / rho : 0.0f, -1.0f, 1.0f));
  float c1 = wrap180((phi - delta) * kRad2Deg), c2 = wrap180((phi + delta) * kRad2Deg);
  float p = fabsf(c1) <= fabsf(c2) ? c1 : c2;   // the smaller of the two pitch solutions
  float pr = p * kDeg2Rad;
  float uy = vy, uz = -vx * sinf(pr) + vz * cosf(pr);
  jRoll = atan2f(uy * gz - uz * gy, uy * gy + uz * gz) * kRad2Deg;
  jPitch = p;
}

}  // namespace sf
