#include "servo_output.h"

#include "../config/sf_config.h"

#if !defined(ESP_ARDUINO_VERSION_MAJOR) || ESP_ARDUINO_VERSION_MAJOR < 3
#error "STARFORGE needs the Arduino-ESP32 core 3.x (LEDC API ledcAttach / ledcWrite)."
#endif

namespace sf {

bool ServoOutput::arm(uint32_t nowMs) {
#if !SF_PINS_VERIFIED
  (void)nowMs;
  Serial.printf("# %s servo: refused - SF_PINS_VERIFIED is 0 (see docs/WIRING_PLAN.md)\n", name_);
  return false;
#else
  if (armed_) return true;
  if (pin_ < 0 || !calValid(cal_, SF_SERVO_HARD_MIN_US, SF_SERVO_HARD_MAX_US)) {
    Serial.printf("# %s servo: refused - pin or calibration invalid\n", name_);
    return false;
  }
  if (!ledcAttach(pin_, SF_SERVO_FREQ_HZ, SF_SERVO_RES_BITS)) {
    Serial.printf("# %s servo: LEDC attach failed on GPIO %d\n", name_, pin_);
    return false;
  }
  current_ = 0;   // neutral first, then ramp to the target
  write(current_);
  armed_ = true;
  armedAtMs_ = nowMs;
  Serial.printf("# %s servo: armed on GPIO %d at neutral (%.1f deg servo, %.0f us)\n", name_, pin_,
                cal_.neutralDeg, lastUs_);
  return true;
#endif
}

void ServoOutput::disarm() {
  if (!armed_) return;
  ledcWrite(pin_, 0);
  ledcDetach(pin_);
  pinMode(pin_, OUTPUT);
  digitalWrite(pin_, LOW);
  armed_ = false;
  Serial.printf("# %s servo: disarmed (no pulses)\n", name_);
}

void ServoOutput::write(float jointDeg) {
  float us = servoDegToUs(cal_, jointToServoDeg(cal_, jointDeg), SF_SERVO_HARD_MIN_US, SF_SERVO_HARD_MAX_US);
  lastUs_ = us;
  ledcWrite(pin_, usToDuty(us, SF_SERVO_FREQ_HZ, SF_SERVO_RES_BITS));
}

void ServoOutput::update(uint32_t nowMs, float dt) {
  if (!armed_) return;
  float rate = (nowMs - armedAtMs_ < SF_SERVO_START_RAMP_MS) ? SF_SERVO_START_SLEW_DPS : SF_SERVO_SLEW_DPS;
  current_ = clampJoint(cal_, slewToward(current_, target_, rate, dt));
  write(current_);
}

}  // namespace sf
