// Serial console for bring-up, calibration and setup. One command per line.
#include <string.h>

#include "app.h"

namespace sf {

static const char* kPos[6] = {"+x", "-x", "+y", "-y", "+z", "-z"};

ImuChannel* App::imuByName(const char* s) {
  if (!s) return nullptr;
  if (!strcmp(s, "base")) return &imuBase_;
  if (!strcmp(s, "payload")) return &imuPayload_;
  return nullptr;
}

ServoOutput* App::servoByName(const char* s) {
  if (!s) return nullptr;
  if (!strcmp(s, "roll")) return &servoRoll_;
  if (!strcmp(s, "pitch")) return &servoPitch_;
  return nullptr;
}

void App::pollConsole() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line_[lineLen_] = 0;
      if (lineLen_) handleLine(line_);
      lineLen_ = 0;
    } else if (lineLen_ < sizeof(line_) - 1) {
      line_[lineLen_++] = c;
    }
  }
}

void App::printHelp() {
  Serial.println(
      "# STARFORGE console\n"
      "#  help | status | i2cscan | stream on|off\n"
      "#  imu base|payload                    one detailed reading\n"
      "#  cal gyro base|payload               keep the sensor completely still\n"
      "#  cal accel base|payload +x|-x|+y|-y|+z|-z   that board axis pointing straight UP\n"
      "#  cal accel base|payload done|reset   solve the six positions / start again\n"
      "#  cal level base|payload              current tilt becomes zero (mount it level first)\n"
      "#  servo arm|disarm                    (locked until SF_PINS_VERIFIED 1)\n"
      "#  servo roll|pitch <joint deg>        only with stabiliser OFF\n"
      "#  servo roll|pitch neutral <servo deg> | dir 1|-1 | pulse <min us> <max us> <range deg>\n"
      "#  servo roll|pitch limit <min deg> <max deg>\n"
      "#  mode off|neutral|feedback|feedforward\n"
      "#  target <roll deg> <pitch deg>\n"
      "#  gain roll|pitch <kp> <ki> <kd>\n"
      "#  save | load | defaults              flash storage");
}

void App::printImu(ImuChannel& m) {
  const ImuRaw& r = m.raw();
  const ImuSample& s = m.sample();
  const ImuCalibration& c = m.calibration();
  Attitude a = m.attitude();
  Serial.printf("# %s IMU 0x%02X: %s flags 0x%04X  good %lu bad %lu\n", m.name(), m.driver().address(),
                toString(m.health()), m.flags(), (unsigned long)m.goodReads(), (unsigned long)m.badReads());
  Serial.printf("#   raw   a %6d %6d %6d  g %6d %6d %6d  temp %.1f C\n", r.ax, r.ay, r.az, r.gx, r.gy, r.gz,
                m.driver().tempC(r.temp));
  Serial.printf("#   gimbal axes  a %+.3f %+.3f %+.3f g (|a| %.3f)  g %+.2f %+.2f %+.2f dps\n", s.accelG.x, s.accelG.y,
                s.accelG.z, s.accelG.norm(), s.gyroDps.x, s.gyroDps.y, s.gyroDps.z);
  Serial.printf("#   roll %+.2f  pitch %+.2f deg\n", a.roll, a.pitch);
  Serial.printf("#   cal: gyro %s (%+.2f %+.2f %+.2f)  accel %s  level %s (%+.2f %+.2f)\n", c.gyroDone ? "yes" : "NO",
                c.gyroBiasDps.x, c.gyroBiasDps.y, c.gyroBiasDps.z, c.accelDone ? "yes" : "no", c.levelDone ? "yes" : "no",
                c.rollZeroDeg, c.pitchZeroDeg);
}

void App::printStatus() {
  Serial.printf("# uptime %lu ms | loop %lu us (max %lu) | overruns imu %lu ctrl %lu\n", (unsigned long)millis(),
                (unsigned long)lastLoopUs_, (unsigned long)loopMaxUs_, (unsigned long)tImu_.overruns(),
                (unsigned long)tCtrl_.overruns());
  Serial.printf("# pins verified: %s\n", SF_PINS_VERIFIED ? "yes" : "NO (servo output locked)");
  printImu(imuBase_);
  printImu(imuPayload_);
  const StabOutput& o = stab_.last();
  Serial.printf("# stabiliser %s  target %+.1f %+.1f  ff %+.2f %+.2f  fb %+.2f %+.2f  %s\n", toString(stab_.mode()),
                stab_.targetRoll(), stab_.targetPitch(), o.ffRoll, o.ffPitch, o.fbRoll, o.fbPitch, o.note);
  for (ServoOutput* s : {&servoRoll_, &servoPitch_}) {
    const ServoCal& c = s->cal();
    Serial.printf("# %s servo GPIO %d %s  joint cmd %+.2f (target %+.2f)  pulse %.0f us | neutral %.1f dir %d pulse %u-%u us "
                  "range %.0f limits %+.0f..%+.0f\n",
                  s->name(), s->pin(), s->armed() ? "ARMED" : "disarmed", s->commandedJoint(), s->targetJoint(),
                  s->lastPulseUs(), c.neutralDeg, c.dir, c.minUs, c.maxUs, c.rangeDeg, c.jointMinDeg, c.jointMaxDeg);
  }
  Serial.printf("# gains roll %.3f %.3f %.3f | pitch %.3f %.3f %.3f\n", stab_.gainsRoll().kp, stab_.gainsRoll().ki,
                stab_.gainsRoll().kd, stab_.gainsPitch().kp, stab_.gainsPitch().ki, stab_.gainsPitch().kd);
}

void App::cmdCal(char** tok, int n) {
  ImuChannel* m = n >= 3 ? imuByName(tok[2]) : nullptr;
  if (!m) { Serial.println("# usage: cal gyro|accel|level base|payload ..."); return; }
  if (stab_.mode() != StabMode::Off) { Serial.println("# set 'mode off' first"); return; }
  if (m->health() == ImuHealth::Failed || m->health() == ImuHealth::NotStarted) {
    Serial.printf("# %s IMU is not working - fix that first\n", m->name());
    return;
  }
  if (!strcmp(tok[1], "gyro")) {
    Serial.printf("# calibrating %s gyro: keep it completely still...\n", m->name());
    CalResult r = m->calibrateGyro(SF_CAL_SAMPLES, SF_CAL_GYRO_MAX_STD_DPS);
    Serial.printf("# %s: bias %+.3f %+.3f %+.3f dps, noise %.3f dps %s%s\n", r.ok ? "OK" : "FAILED", r.mean.x, r.mean.y,
                  r.mean.z, r.worstStd, r.ok ? "" : "- ", r.reason);
  } else if (!strcmp(tok[1], "accel")) {
    if (n < 4) { Serial.println("# usage: cal accel base|payload +x|-x|+y|-y|+z|-z|done|reset"); return; }
    if (!strcmp(tok[3], "reset")) { m->resetAccelCalibration(); Serial.println("# accel positions cleared"); return; }
    if (!strcmp(tok[3], "done")) {
      bool ok = m->finishAccelCalibration();
      const AccelCal& c = m->calibration().accel;
      if (ok) Serial.printf("# OK: offset %+.4f %+.4f %+.4f g, scale %.4f %.4f %.4f\n", c.offset.x, c.offset.y, c.offset.z,
                            c.scale.x, c.scale.y, c.scale.z);
      else Serial.printf("# FAILED: positions recorded mask 0x%02X (need 0x3F), or results implausible\n",
                         m->accelPositionsDone());
      return;
    }
    int pos = -1;
    for (int i = 0; i < 6; ++i) if (!strcmp(tok[3], kPos[i])) pos = i;
    if (pos < 0) { Serial.println("# position must be +x -x +y -y +z or -z (board axis pointing UP)"); return; }
    Serial.printf("# measuring %s with board %s up: keep it still...\n", m->name(), kPos[pos]);
    CalResult r = m->measureAccelPosition(pos, SF_CAL_SAMPLES / 2, SF_CAL_ACCEL_MAX_STD_G);
    Serial.printf("# %s: mean %+.4f %+.4f %+.4f g, noise %.4f %s%s  (done mask 0x%02X)\n", r.ok ? "OK" : "FAILED",
                  r.mean.x, r.mean.y, r.mean.z, r.worstStd, r.ok ? "" : "- ", r.reason, m->accelPositionsDone());
  } else if (!strcmp(tok[1], "level")) {
    m->calibration().rollZeroDeg = m->calibration().pitchZeroDeg = 0;
    bool ok = m->captureLevel();
    Serial.printf("# %s: %s zero = roll %+.2f pitch %+.2f\n", ok ? "OK" : "FAILED", m->name(), m->calibration().rollZeroDeg,
                  m->calibration().pitchZeroDeg);
  } else {
    Serial.println("# unknown calibration");
  }
  Serial.println("# remember 'save' to keep it");
}

void App::cmdServo(char** tok, int n) {
  if (n < 2) { Serial.println("# usage: see help"); return; }
  if (!strcmp(tok[1], "arm")) {
    bool ok = servoRoll_.arm(millis());
    ok = servoPitch_.arm(millis()) && ok;
    if (!ok) { servoRoll_.disarm(); servoPitch_.disarm(); }
    return;
  }
  if (!strcmp(tok[1], "disarm")) {
    stab_.setMode(StabMode::Off);
    servoRoll_.disarm();
    servoPitch_.disarm();
    return;
  }
  ServoOutput* s = servoByName(tok[1]);
  if (!s || n < 3) { Serial.println("# usage: servo roll|pitch <deg> | neutral | dir | pulse | limit"); return; }
  ServoCal& c = s->cal();
  if (!strcmp(tok[2], "neutral") && n >= 4) {
    c.neutralDeg = clampF(atof(tok[3]), 0, c.rangeDeg);
  } else if (!strcmp(tok[2], "dir") && n >= 4) {
    c.dir = atoi(tok[3]) < 0 ? -1 : 1;
  } else if (!strcmp(tok[2], "pulse") && n >= 6) {
    ServoCal t = c;
    t.minUs = (uint16_t)atoi(tok[3]);
    t.maxUs = (uint16_t)atoi(tok[4]);
    t.rangeDeg = atof(tok[5]);
    if (!calValid(t, SF_SERVO_HARD_MIN_US, SF_SERVO_HARD_MAX_US)) { Serial.println("# rejected: outside the hard limits"); return; }
    c = t;
  } else if (!strcmp(tok[2], "limit") && n >= 5) {
    float lo = atof(tok[3]), hi = atof(tok[4]);
    if (lo >= 0 || hi <= 0 || lo < -SF_JOINT_LIMIT_DEG || hi > SF_JOINT_LIMIT_DEG) {
      Serial.printf("# rejected: limits must be inside -%.0f..+%.0f (CAD clash-free range)\n", SF_JOINT_LIMIT_DEG,
                    SF_JOINT_LIMIT_DEG);
      return;
    }
    c.jointMinDeg = lo;
    c.jointMaxDeg = hi;
  } else {
    if (stab_.mode() != StabMode::Off) { Serial.println("# set 'mode off' before moving a servo by hand"); return; }
    if (!s->armed()) { Serial.println("# servo not armed"); return; }
    s->setTargetJoint(atof(tok[2]));
    Serial.printf("# %s target joint %+.1f deg (ramped)\n", s->name(), s->targetJoint());
    return;
  }
  Serial.printf("# %s servo: neutral %.1f dir %d pulse %u-%u us range %.0f limits %+.0f..%+.0f (not saved)\n", s->name(),
                c.neutralDeg, c.dir, c.minUs, c.maxUs, c.rangeDeg, c.jointMinDeg, c.jointMaxDeg);
}

void App::cmdMode(const char* m) {
  StabMode want;
  if (!strcmp(m, "off")) want = StabMode::Off;
  else if (!strcmp(m, "neutral")) want = StabMode::Neutral;
  else if (!strcmp(m, "feedback")) want = StabMode::Feedback;
  else if (!strcmp(m, "feedforward")) want = StabMode::FeedForward;
  else { Serial.println("# mode off|neutral|feedback|feedforward"); return; }
  if (want != StabMode::Off && !(servoRoll_.armed() && servoPitch_.armed())) {
    Serial.println("# arm the servos first ('servo arm')");
    return;
  }
  if (want == StabMode::Feedback || want == StabMode::FeedForward) {
    if (!imuPayload_.calibration().gyroDone) { Serial.println("# calibrate the payload gyro first"); return; }
    if (want == StabMode::FeedForward && !imuBase_.calibration().gyroDone) {
      Serial.println("# calibrate the base gyro first");
      return;
    }
    if (want == StabMode::Feedback && stab_.gainsRoll().isZero() && stab_.gainsPitch().isZero())
      Serial.println("# warning: all gains are zero - feedback will do nothing (see docs/BRINGUP.md step 10)");
  }
  stab_.setMode(want);
  Serial.printf("# stabiliser %s\n", toString(want));
}

void App::cmdGain(char** tok, int n) {
  if (n < 5) { Serial.println("# usage: gain roll|pitch <kp> <ki> <kd>"); return; }
  PidGains g{(float)atof(tok[2]), (float)atof(tok[3]), (float)atof(tok[4])};
  if (g.kp < 0 || g.ki < 0 || g.kd < 0 || g.kp > 5 || g.ki > 20 || g.kd > 1) {
    Serial.println("# rejected: gains must be positive and kp<=5 ki<=20 kd<=1");
    return;
  }
  if (!strcmp(tok[1], "roll")) stab_.setGains(g, stab_.gainsPitch());
  else if (!strcmp(tok[1], "pitch")) stab_.setGains(stab_.gainsRoll(), g);
  else { Serial.println("# roll or pitch"); return; }
  Serial.printf("# %s gains %.3f %.3f %.3f (not saved)\n", tok[1], g.kp, g.ki, g.kd);
}

void App::handleLine(char* line) {
  char* tok[8];
  int n = 0;
  for (char* t = strtok(line, " \t"); t && n < 8; t = strtok(nullptr, " \t")) tok[n++] = t;
  if (!n) return;
  const char* c = tok[0];
  if (!strcmp(c, "help")) printHelp();
  else if (!strcmp(c, "status")) printStatus();
  else if (!strcmp(c, "i2cscan")) { i2cScan(Wire, "I2C0"); if (bus1Started_) i2cScan(Wire1, "I2C1"); }
  else if (!strcmp(c, "stream")) { streaming_ = n > 1 && !strcmp(tok[1], "on"); Serial.println("# S,t_ms,base_roll,base_pitch,pay_roll,pay_pitch,joint_roll,joint_pitch,base_health,pay_health"); }
  else if (!strcmp(c, "imu")) { ImuChannel* m = n > 1 ? imuByName(tok[1]) : nullptr; if (m) printImu(*m); else Serial.println("# imu base|payload"); }
  else if (!strcmp(c, "cal") && n >= 2) cmdCal(tok, n);
  else if (!strcmp(c, "servo")) cmdServo(tok, n);
  else if (!strcmp(c, "mode") && n >= 2) cmdMode(tok[1]);
  else if (!strcmp(c, "target") && n >= 3) {
    float r = clampF(atof(tok[1]), -SF_TARGET_LIMIT_DEG, SF_TARGET_LIMIT_DEG);
    float p = clampF(atof(tok[2]), -SF_TARGET_LIMIT_DEG, SF_TARGET_LIMIT_DEG);
    stab_.setTarget(r, p);
    Serial.printf("# target roll %+.1f pitch %+.1f\n", r, p);
  }
  else if (!strcmp(c, "gain")) cmdGain(tok, n);
  else if (!strcmp(c, "save")) { collectSettings(); Serial.printf("# save %s\n", saveSettings(settings_) ? "OK" : "FAILED"); }
  else if (!strcmp(c, "load")) { bool ok = loadSettings(settings_); applySettings(); Serial.printf("# load: %s\n", ok ? "OK" : "nothing stored, defaults applied"); }
  else if (!strcmp(c, "defaults")) { stab_.setMode(StabMode::Off); settings_ = defaultSettings(); applySettings(); eraseSettings(); Serial.println("# defaults restored, flash cleared"); }
  else Serial.printf("# unknown command '%s' - type help\n", c);
}

}  // namespace sf
