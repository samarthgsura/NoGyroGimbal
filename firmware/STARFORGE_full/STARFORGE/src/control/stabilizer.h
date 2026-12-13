// Two-axis stabiliser: turns the two attitude estimates into joint commands.
//   OFF          controller does not touch the servos
//   NEUTRAL      both joints at 0 (mechanical centre)
//   FEEDBACK     joint = PID(target - payload tilt)                      [payload IMU only]
//   FEEDFORWARD  joint = levelingIK(base tilt, target) + PID(payload)    [both IMUs]
// Fallbacks: FEEDFORWARD without a usable payload IMU runs the feed-forward alone; any mode that
// loses the sensor it needs holds the last command and reports why.
// Pure C++ (host-testable).
#pragma once
#include "../fusion/attitude_filter.h"
#include "pid.h"

namespace sf {

enum class StabMode : unsigned char { Off, Neutral, Feedback, FeedForward };
const char* toString(StabMode m);

struct StabInput {
  Attitude base, payload;
  bool baseOk = false, payloadOk = false;
  bool rollAtMax = false, rollAtMin = false, pitchAtMax = false, pitchAtMin = false;   // servo limits
};

struct StabOutput {
  bool drive = false;           // false: leave the servos alone
  float jointRoll = 0, jointPitch = 0;
  float ffRoll = 0, ffPitch = 0, fbRoll = 0, fbPitch = 0;
  const char* note = "";
};

class Stabilizer {
 public:
  Stabilizer();
  void setMode(StabMode m);
  StabMode mode() const { return mode_; }
  void setTarget(float roll, float pitch) { tRoll_ = roll; tPitch_ = pitch; }
  float targetRoll() const { return tRoll_; }
  float targetPitch() const { return tPitch_; }
  void setGains(const PidGains& roll, const PidGains& pitch) { pidRoll_.setGains(roll); pidPitch_.setGains(pitch); }
  const PidGains& gainsRoll() const { return pidRoll_.gains(); }
  const PidGains& gainsPitch() const { return pidPitch_.gains(); }
  void configure(float jointLimit, float iLimit, float dTau);

  StabOutput update(const StabInput& in, float dt);
  const StabOutput& last() const { return out_; }

 private:
  StabMode mode_ = StabMode::Off;
  Pid pidRoll_, pidPitch_;
  float tRoll_ = 0, tPitch_ = 0, limit_ = 40.0f;
  StabOutput out_;
};

}  // namespace sf
