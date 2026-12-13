// Calibration, servo setup and gains kept in flash (ESP32 NVS through Preferences).
#pragma once
#include "../actuators/servo_math.h"
#include "../control/pid.h"
#include "../sensors/imu_channel.h"

namespace sf {

struct PersistedSettings {
  uint32_t magic = 0x53463031;   // "SF01"
  uint16_t version = 1;
  uint16_t size = sizeof(PersistedSettings);
  ImuCalibration imuBase, imuPayload;
  ServoCal servoRoll, servoPitch;
  PidGains gainsRoll, gainsPitch;
};

PersistedSettings defaultSettings();
bool loadSettings(PersistedSettings& out);   // false: nothing valid stored (defaults left in out)
bool saveSettings(const PersistedSettings& s);
bool eraseSettings();

}  // namespace sf
