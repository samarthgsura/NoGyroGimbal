#include "stabilizer.h"

#include <initializer_list>

#include "leveling_ik.h"

namespace sf {

const char* toString(StabMode m) {
  switch (m) {
    case StabMode::Off: return "OFF";
    case StabMode::Neutral: return "NEUTRAL";
    case StabMode::Feedback: return "FEEDBACK";
    case StabMode::FeedForward: return "FEEDFORWARD";
  }
  return "?";
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

Stabilizer::Stabilizer() { configure(40.0f, 15.0f, 0.02f); }

void Stabilizer::configure(float jointLimit, float iLimit, float dTau) {
  limit_ = jointLimit;
  for (Pid* p : {&pidRoll_, &pidPitch_}) {
    p->setOutputLimit(jointLimit);
    p->setIntegralLimit(iLimit);
    p->setDerivativeTau(dTau);
  }
}

void Stabilizer::setMode(StabMode m) {
  if (m != mode_) {
    pidRoll_.reset();
    pidPitch_.reset();
  }
  mode_ = m;
}

StabOutput Stabilizer::update(const StabInput& in, float dt) {
  StabOutput o = out_;   // default: hold the previous command
  o.note = "";
  switch (mode_) {
    case StabMode::Off:
      o.drive = false;
      o.note = "stabiliser off";
      break;

    case StabMode::Neutral:
      o = StabOutput();
      o.drive = true;
      break;

    case StabMode::Feedback:
      o.drive = true;
      o.ffRoll = o.ffPitch = 0;
      if (!in.payloadOk) { pidRoll_.reset(); pidPitch_.reset(); o.note = "payload IMU unusable: holding"; break; }
      o.fbRoll = pidRoll_.update(tRoll_, in.payload.roll, dt, in.rollAtMax, in.rollAtMin);
      o.fbPitch = pidPitch_.update(tPitch_, in.payload.pitch, dt, in.pitchAtMax, in.pitchAtMin);
      o.jointRoll = o.fbRoll;
      o.jointPitch = o.fbPitch;
      break;

    case StabMode::FeedForward:
      o.drive = true;
      if (!in.baseOk) {
        if (in.payloadOk) {   // degrade to feedback only
          o.ffRoll = o.ffPitch = 0;
          o.fbRoll = pidRoll_.update(tRoll_, in.payload.roll, dt, in.rollAtMax, in.rollAtMin);
          o.fbPitch = pidPitch_.update(tPitch_, in.payload.pitch, dt, in.pitchAtMax, in.pitchAtMin);
          o.note = "base IMU unusable: feedback only";
        } else {
          pidRoll_.reset();
          pidPitch_.reset();
          o.note = "both IMUs unusable: holding";
          break;
        }
      } else {
        levelingIK(in.base.roll, in.base.pitch, tRoll_, tPitch_, o.ffRoll, o.ffPitch);
        if (in.payloadOk) {
          o.fbRoll = pidRoll_.update(tRoll_, in.payload.roll, dt, in.rollAtMax, in.rollAtMin);
          o.fbPitch = pidPitch_.update(tPitch_, in.payload.pitch, dt, in.pitchAtMax, in.pitchAtMin);
        } else {
          pidRoll_.reset();
          pidPitch_.reset();
          o.fbRoll = o.fbPitch = 0;
          o.note = "payload IMU unusable: feed-forward only";
        }
      }
      o.jointRoll = o.ffRoll + o.fbRoll;
      o.jointPitch = o.ffPitch + o.fbPitch;
      break;
  }
  o.jointRoll = clampf(o.jointRoll, -limit_, limit_);
  o.jointPitch = clampf(o.jointPitch, -limit_, limit_);
  out_ = o;
  return o;
}

}  // namespace sf
