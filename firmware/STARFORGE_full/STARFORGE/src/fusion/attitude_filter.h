// Pitch and roll estimation from one IMU: complementary filter in the Z-Y-X (yaw-pitch-roll)
// sense, the same angle definition the digital twin and the levelling kinematics use.
//   roll  = rotation about the gimbal X axis, pitch = rotation about the gimbal Y axis.
// Pure C++ (host-testable).
#pragma once
#include "../sensors/imu_math.h"

namespace sf {

struct Attitude {
  float roll = 0, pitch = 0;   // degrees
};

class AttitudeFilter {
 public:
  void setAlpha(float a) { alpha_ = a; }
  float alpha() const { return alpha_; }

  // Tilt from gravity alone. Valid while the sensor is not accelerating.
  static Attitude fromAccel(const Vec3& a);

  void reset(const Vec3& accel);          // start from the accelerometer
  // gyro in deg/s, accel in g (both in gimbal axes), dt in s. If accelTrusted is false the
  // update is gyro-only (e.g. during a jolt).
  void update(const Vec3& gyroDps, const Vec3& accelG, float dt, bool accelTrusted);
  const Attitude& attitude() const { return att_; }
  bool initialised() const { return init_; }

 private:
  float alpha_ = 0.98f;
  Attitude att_;
  bool init_ = false;
};

}  // namespace sf
