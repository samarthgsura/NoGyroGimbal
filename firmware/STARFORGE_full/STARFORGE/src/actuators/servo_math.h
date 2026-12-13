// Joint angle -> servo angle -> pulse width, with limits and slew. Pure C++ (host-testable).
// An SG90 has NO position feedback: everything here is the COMMANDED position only.
#pragma once
#include <stdint.h>

namespace sf {

struct ServoCal {
  float neutralDeg = 90.0f;     // servo angle at joint 0 (sets mechanical trim)
  int8_t dir = 1;               // +1 or -1: which way the servo turns for a positive joint angle
  uint16_t minUs = 1000;        // pulse at servo angle 0
  uint16_t maxUs = 2000;        // pulse at servo angle rangeDeg
  float rangeDeg = 180.0f;      // servo degrees between minUs and maxUs
  float jointMinDeg = -40.0f;   // mechanical joint limits (CAD)
  float jointMaxDeg = 40.0f;
};

inline float clampF(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline float clampJoint(const ServoCal& c, float joint) { return clampF(joint, c.jointMinDeg, c.jointMaxDeg); }

inline float jointToServoDeg(const ServoCal& c, float joint) {
  return clampF(c.neutralDeg + (c.dir >= 0 ? 1.0f : -1.0f) * clampJoint(c, joint), 0.0f, c.rangeDeg);
}

inline float servoDegToUs(const ServoCal& c, float servoDeg, uint16_t hardMinUs, uint16_t hardMaxUs) {
  float us = c.minUs + clampF(servoDeg, 0.0f, c.rangeDeg) / c.rangeDeg * (float)(c.maxUs - c.minUs);
  return clampF(us, hardMinUs, hardMaxUs);
}

inline uint32_t usToDuty(float us, uint32_t freqHz, uint8_t resBits) {
  float periodUs = 1000000.0f / freqHz;
  float full = (float)((1u << resBits) - 1);
  float d = us / periodUs * full + 0.5f;
  return d < 0 ? 0 : (d > full ? (uint32_t)full : (uint32_t)d);
}

// Move `current` toward `target` by at most maxRate * dt.
inline float slewToward(float current, float target, float maxRateDps, float dt) {
  float step = maxRateDps * dt;
  float d = target - current;
  if (d > step) return current + step;
  if (d < -step) return current - step;
  return target;
}

inline bool calValid(const ServoCal& c, uint16_t hardMinUs, uint16_t hardMaxUs) {
  return (c.dir == 1 || c.dir == -1) && c.minUs < c.maxUs && c.minUs >= hardMinUs && c.maxUs <= hardMaxUs &&
         c.rangeDeg > 10.0f && c.rangeDeg <= 270.0f && c.neutralDeg >= 0 && c.neutralDeg <= c.rangeDeg &&
         c.jointMinDeg < 0 && c.jointMaxDeg > 0;
}

}  // namespace sf
