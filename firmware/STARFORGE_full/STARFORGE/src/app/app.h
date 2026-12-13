// The STARFORGE application: owns every module and runs them at fixed rates.
#pragma once
#include <Arduino.h>
#include <initializer_list>
#include <Wire.h>

#include "../actuators/servo_output.h"
#include "../config/sf_config.h"
#include "../control/stabilizer.h"
#include "../core/rate_timer.h"
#include "../sensors/imu_channel.h"
#include "../storage/settings.h"
#include "../ui/display.h"

namespace sf {

class App {
 public:
  App();
  void setup();
  void loop();

 private:
  // console (console.cpp)
  void pollConsole();
  void handleLine(char* line);
  void printHelp();
  void printStatus();
  void printImu(ImuChannel& imu);
  void cmdCal(char** tok, int n);
  void cmdServo(char** tok, int n);
  void cmdMode(const char* m);
  void cmdGain(char** tok, int n);

  // app.cpp
  void printBanner();
  void i2cScan(TwoWire& bus, const char* name);
  TwoWire* busFor(int index);
  ImuChannel* imuByName(const char* s);
  ServoOutput* servoByName(const char* s);
  void applySettings();
  void collectSettings();
  void streamLine();
  UiSnapshot snapshot() const;

  ImuChannel imuBase_, imuPayload_;
  ServoOutput servoRoll_, servoPitch_;
  Stabilizer stab_;
  DisplayManager ui_;
  PersistedSettings settings_;
  RateTimer tImu_, tCtrl_, tServo_, tUi_, tStream_;
  bool streaming_ = false;
  bool bus1Started_ = false;
  char line_[128];
  uint8_t lineLen_ = 0;
  uint32_t loopMaxUs_ = 0, lastLoopUs_ = 0;
};

}  // namespace sf
