// SG90 output stage on the ESP32-S3 LEDC peripheral (Arduino-ESP32 core 3.x API).
// No position feedback exists: "position" here always means the commanded position.
#pragma once
#include <Arduino.h>

#include "servo_math.h"

namespace sf {

class ServoOutput {
 public:
  ServoOutput(const char* name, int pin) : name_(name), pin_(pin) {}
  void setCal(const ServoCal& c) { cal_ = c; }
  ServoCal& cal() { return cal_; }
  const char* name() const { return name_; }
  int pin() const { return pin_; }

  // Start sending pulses. The servo jumps from wherever it physically is to neutral (it cannot
  // report its position), so arm with the mechanism free to move. Afterwards motion is ramped.
  bool arm(uint32_t nowMs);
  void disarm();             // stop pulses: an SG90 then goes limp
  bool armed() const { return armed_; }

  void setTargetJoint(float jointDeg) { target_ = clampJoint(cal_, jointDeg); }
  float targetJoint() const { return target_; }
  float commandedJoint() const { return current_; }   // after slew limiting
  bool atUpperLimit() const { return current_ >= cal_.jointMaxDeg - 0.01f; }
  bool atLowerLimit() const { return current_ <= cal_.jointMinDeg + 0.01f; }
  float lastPulseUs() const { return lastUs_; }

  void update(uint32_t nowMs, float dt);   // call at SF_SERVO_UPDATE_HZ

 private:
  void write(float jointDeg);
  const char* name_;
  int pin_;
  ServoCal cal_;
  bool armed_ = false;
  float target_ = 0, current_ = 0, lastUs_ = 0;
  uint32_t armedAtMs_ = 0;
};

}  // namespace sf
