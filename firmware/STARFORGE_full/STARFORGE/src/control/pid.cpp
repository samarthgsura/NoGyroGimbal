#include "pid.h"

namespace sf {

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void Pid::reset() {
  iTerm_ = 0;
  dFilt_ = 0;
  out_ = 0;
  first_ = true;
}

float Pid::update(float target, float meas, float dt, bool satHigh, bool satLow) {
  if (dt <= 0.0f) return out_;
  float e = target - meas;
  float p = g_.kp * e;

  float dMeas = first_ ? 0.0f : (meas - prevMeas_) / dt;
  prevMeas_ = meas;
  first_ = false;
  float a = tau_ > 0 ? dt / (tau_ + dt) : 1.0f;
  dFilt_ += a * (dMeas - dFilt_);
  float d = -g_.kd * dFilt_;

  float di = g_.ki * e * dt;
  bool pushHigh = di > 0, pushLow = di < 0;
  if (!(pushHigh && satHigh) && !(pushLow && satLow)) iTerm_ = clampf(iTerm_ + di, -iLimit_, iLimit_);
  if (g_.ki == 0) iTerm_ = 0;

  out_ = clampf(p + iTerm_ + d, -outLimit_, outLimit_);
  return out_;
}

}  // namespace sf
