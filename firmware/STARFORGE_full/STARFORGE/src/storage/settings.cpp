#include "settings.h"

#include <Preferences.h>

#include "../config/sf_config.h"

namespace sf {

static const char* kNs = "starforge";
static const char* kKey = "settings";

static ServoCal servoDefaults(float neutral, int8_t dir) {
  ServoCal c;
  c.neutralDeg = neutral;
  c.dir = dir;
  c.minUs = SF_SERVO_MIN_US;
  c.maxUs = SF_SERVO_MAX_US;
  c.rangeDeg = SF_SERVO_RANGE_DEG;
  c.jointMinDeg = -SF_JOINT_LIMIT_DEG;
  c.jointMaxDeg = SF_JOINT_LIMIT_DEG;
  return c;
}

PersistedSettings defaultSettings() {
  PersistedSettings s;
  s.servoRoll = servoDefaults(SF_ROLL_NEUTRAL_DEG, SF_ROLL_DIR);
  s.servoPitch = servoDefaults(SF_PITCH_NEUTRAL_DEG, SF_PITCH_DIR);
  s.gainsRoll = PidGains{SF_DEFAULT_KP, SF_DEFAULT_KI, SF_DEFAULT_KD};
  s.gainsPitch = s.gainsRoll;
  return s;
}

bool loadSettings(PersistedSettings& out) {
  out = defaultSettings();
  Preferences p;
  if (!p.begin(kNs, true)) return false;
  PersistedSettings tmp;
  size_t n = p.getBytesLength(kKey);
  bool ok = n == sizeof(tmp) && p.getBytes(kKey, &tmp, sizeof(tmp)) == sizeof(tmp);
  p.end();
  PersistedSettings ref;
  if (!ok || tmp.magic != ref.magic || tmp.version != ref.version || tmp.size != ref.size) return false;
  out = tmp;
  return true;
}

bool saveSettings(const PersistedSettings& s) {
  Preferences p;
  if (!p.begin(kNs, false)) return false;
  bool ok = p.putBytes(kKey, &s, sizeof(s)) == sizeof(s);
  p.end();
  return ok;
}

bool eraseSettings() {
  Preferences p;
  if (!p.begin(kNs, false)) return false;
  bool ok = p.clear();
  p.end();
  return ok;
}

}  // namespace sf
