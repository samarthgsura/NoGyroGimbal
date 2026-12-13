// PID controller for one axis. Derivative on the measurement (no kick when the target changes),
// filtered derivative, clamped integral with conditional integration (anti-windup).
// Pure C++ (host-testable).
#pragma once

namespace sf {

struct PidGains {
  float kp = 0, ki = 0, kd = 0;
  bool isZero() const { return kp == 0 && ki == 0 && kd == 0; }
};

class Pid {
 public:
  void setGains(const PidGains& g) { g_ = g; }
  const PidGains& gains() const { return g_; }
  void setIntegralLimit(float l) { iLimit_ = l; }
  void setOutputLimit(float l) { outLimit_ = l; }
  void setDerivativeTau(float t) { tau_ = t; }
  void reset();

  // error = target - measurement. satHigh / satLow: the actuator downstream is already at its
  // upper / lower limit, so the integral must not push further that way.
  float update(float target, float measurement, float dt, bool satHigh = false, bool satLow = false);

  float integral() const { return iTerm_; }
  float lastOutput() const { return out_; }

 private:
  PidGains g_;
  float iLimit_ = 15.0f, outLimit_ = 40.0f, tau_ = 0.02f;
  float iTerm_ = 0, dFilt_ = 0, prevMeas_ = 0, out_ = 0;
  bool first_ = true;
};

}  // namespace sf
