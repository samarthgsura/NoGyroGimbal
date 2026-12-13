#include "attitude_filter.h"

#include <math.h>

namespace sf {

static const float kRad2Deg = 57.29577951f;
static const float kDeg2Rad = 0.01745329252f;

Attitude AttitudeFilter::fromAccel(const Vec3& a) {
  Attitude t;
  t.roll = atan2f(a.y, a.z) * kRad2Deg;
  t.pitch = atan2f(-a.x, sqrtf(a.y * a.y + a.z * a.z)) * kRad2Deg;
  return t;
}

void AttitudeFilter::reset(const Vec3& accel) {
  att_ = fromAccel(accel);
  init_ = true;
}

void AttitudeFilter::update(const Vec3& g, const Vec3& accel, float dt, bool accelTrusted) {
  if (!init_) { reset(accel); return; }
  if (dt <= 0.0f || dt > 0.1f) dt = 0.0f;   // ignore absurd gaps (first sample, long stalls)
  float r = att_.roll * kDeg2Rad, p = att_.pitch * kDeg2Rad;
  float cp = cosf(p);
  if (fabsf(cp) < 0.05f) cp = cp < 0 ? -0.05f : 0.05f;   // keep away from the pitch = 90 deg singularity
  float tp = sinf(p) / cp;
  // body rates -> Euler rates (Z-Y-X)
  float rollDot = g.x + sinf(r) * tp * g.y + cosf(r) * tp * g.z;
  float pitchDot = cosf(r) * g.y - sinf(r) * g.z;
  float rollG = att_.roll + rollDot * dt;
  float pitchG = att_.pitch + pitchDot * dt;
  if (accelTrusted) {
    Attitude acc = fromAccel(accel);
    // blend roll on the shortest way round (roll wraps at +/-180)
    float d = acc.roll - rollG;
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    att_.roll = rollG + (1.0f - alpha_) * d;
    att_.pitch = alpha_ * pitchG + (1.0f - alpha_) * acc.pitch;
  } else {
    att_.roll = rollG;
    att_.pitch = pitchG;
  }
  while (att_.roll > 180.0f) att_.roll -= 360.0f;
  while (att_.roll < -180.0f) att_.roll += 360.0f;
}

}  // namespace sf
