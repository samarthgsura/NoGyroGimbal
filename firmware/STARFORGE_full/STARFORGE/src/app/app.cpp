#include "app.h"

namespace sf {

static const int8_t kBaseMap[3] = SF_IMU_BASE_MAP;
static const int8_t kPayloadMap[3] = SF_IMU_PAYLOAD_MAP;

App::App()
    : imuBase_("base", kBaseMap),
      imuPayload_("payload", kPayloadMap),
      servoRoll_("roll", SF_SERVO_ROLL_PIN),
      servoPitch_("pitch", SF_SERVO_PITCH_PIN),
      tImu_(SF_IMU_HZ),
      tCtrl_(SF_CONTROL_HZ),
      tServo_(SF_SERVO_UPDATE_HZ),
      tUi_(SF_UI_HZ),
      tStream_(10) {}

// I2C bus recovery: 9 clock pulses and a STOP, so a sensor left mid-transfer by a reset lets go of SDA.
static void i2cRecover(int sda, int scl) {
  if (sda < 0 || scl < 0) return;
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  digitalWrite(scl, HIGH);
  for (int i = 0; i < 9; ++i) {
    digitalWrite(scl, LOW); delayMicroseconds(5);
    digitalWrite(scl, HIGH); delayMicroseconds(5);
  }
  pinMode(sda, OUTPUT_OPEN_DRAIN);
  digitalWrite(sda, LOW); delayMicroseconds(5);
  digitalWrite(sda, HIGH); delayMicroseconds(5);   // STOP: SDA rises while SCL is high
  pinMode(sda, INPUT); pinMode(scl, INPUT);
}

TwoWire* App::busFor(int index) {
  if (index == 0) return &Wire;
  if (index == 1 && SF_I2C1_SDA >= 0 && SF_I2C1_SCL >= 0) {
    if (!bus1Started_) { i2cRecover(SF_I2C1_SDA, SF_I2C1_SCL); bus1Started_ = Wire1.begin(SF_I2C1_SDA, SF_I2C1_SCL, SF_I2C1_HZ); }
    return bus1Started_ ? &Wire1 : nullptr;
  }
  return nullptr;
}

void App::printBanner() {
  Serial.println();
  Serial.println("# ===== STARFORGE firmware (foundation build) =====");
  Serial.printf("# chip %s rev %d, %d cores, %lu MHz, flash %lu MB, PSRAM %lu KB\n", ESP.getChipModel(),
                ESP.getChipRevision(), ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz(),
                (unsigned long)(ESP.getFlashChipSize() / (1024 * 1024)), (unsigned long)(ESP.getPsramSize() / 1024));
  Serial.printf("# Arduino-ESP32 core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH);
  Serial.printf("# I2C0 SDA %d SCL %d @ %d Hz | servos roll GPIO %d pitch GPIO %d @ %d Hz\n", SF_I2C0_SDA, SF_I2C0_SCL,
                SF_I2C0_HZ, SF_SERVO_ROLL_PIN, SF_SERVO_PITCH_PIN, SF_SERVO_FREQ_HZ);
#if !SF_PINS_VERIFIED
  Serial.println("# !! PINS NOT VERIFIED: sensors and console run, servo output is LOCKED.");
  Serial.println("# !! Complete docs/WIRING_PLAN.md section 5, then set SF_PINS_VERIFIED 1.");
#endif
  Serial.println("# type 'help' for commands");
}

void App::i2cScan(TwoWire& bus, const char* name) {
  Serial.printf("# I2C scan on %s:", name);
  int found = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      ++found;
    }
  }
  Serial.printf("%s\n", found ? "" : " nothing found (check wiring, power and pull-ups)");
}

void App::applySettings() {
  imuBase_.calibration() = settings_.imuBase;
  imuPayload_.calibration() = settings_.imuPayload;
  servoRoll_.setCal(settings_.servoRoll);
  servoPitch_.setCal(settings_.servoPitch);
  stab_.setGains(settings_.gainsRoll, settings_.gainsPitch);
}

void App::collectSettings() {
  settings_.imuBase = imuBase_.calibration();
  settings_.imuPayload = imuPayload_.calibration();
  settings_.servoRoll = servoRoll_.cal();
  settings_.servoPitch = servoPitch_.cal();
  settings_.gainsRoll = stab_.gainsRoll();
  settings_.gainsPitch = stab_.gainsPitch();
}

void App::setup() {
  Serial.begin(SF_SERIAL_BAUD);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) delay(10);   // native-USB boards: give the port a moment
  printBanner();

  // Servo pins idle LOW: no pulses, so the servos stay limp until "servo arm".
  for (int pin : {SF_SERVO_ROLL_PIN, SF_SERVO_PITCH_PIN}) {
#if SF_PINS_VERIFIED
    if (pin >= 0) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
#else
    (void)pin;   // unverified: leave the pins untouched (input, high impedance)
#endif
  }

  bool stored = loadSettings(settings_);
  Serial.printf("# settings: %s\n", stored ? "loaded from flash" : "defaults (nothing saved yet)");
  applySettings();
  stab_.configure(SF_JOINT_LIMIT_DEG, SF_PID_I_LIMIT_DEG, SF_PID_D_TAU_S);
  stab_.setMode(StabMode::Off);

  i2cRecover(SF_I2C0_SDA, SF_I2C0_SCL);
  if (!Wire.begin(SF_I2C0_SDA, SF_I2C0_SCL, SF_I2C0_HZ)) Serial.println("# I2C0: begin FAILED");
  i2cScan(Wire, "I2C0");
  TwoWire* b = busFor(SF_IMU_BASE_BUS);
  TwoWire* p = busFor(SF_IMU_PAYLOAD_BUS);
  if (b) { imuBase_.attach(b, SF_IMU_BASE_ADDR); imuBase_.begin(SF_IMU_EXPECTED_ID, SF_IMU_ALLOW_UNKNOWN_ID); }
  else Serial.println("# base IMU: its I2C bus is not configured");
  if (p) { imuPayload_.attach(p, SF_IMU_PAYLOAD_ADDR); imuPayload_.begin(SF_IMU_EXPECTED_ID, SF_IMU_ALLOW_UNKNOWN_ID); }
  else Serial.println("# payload IMU: its I2C bus is not configured");
  for (ImuChannel* i : {&imuBase_, &imuPayload_})
    if (!i->calibration().gyroDone) Serial.printf("# %s IMU: gyro not calibrated - run 'cal gyro %s'\n", i->name(), i->name());

  ui_.begin();
  Serial.println("# stabiliser OFF, servos disarmed. Ready.");
}

UiSnapshot App::snapshot() const {
  UiSnapshot s;
  s.uptimeMs = millis();
  s.mode = toString(stab_.mode());
  s.note = stab_.last().note;
  s.baseHealth = toString(imuBase_.health());
  s.payloadHealth = toString(imuPayload_.health());
  Attitude b = imuBase_.attitude(), p = imuPayload_.attitude();
  s.baseRoll = b.roll; s.basePitch = b.pitch; s.payloadRoll = p.roll; s.payloadPitch = p.pitch;
  s.targetRoll = stab_.targetRoll(); s.targetPitch = stab_.targetPitch();
  s.jointRoll = servoRoll_.commandedJoint(); s.jointPitch = servoPitch_.commandedJoint();
  s.servosArmed = servoRoll_.armed() || servoPitch_.armed();
  s.pinsVerified = SF_PINS_VERIFIED;
  return s;
}

void App::streamLine() {
  // CSV for bring-up: t_ms, base roll/pitch, payload roll/pitch, joint cmds, health codes
  Attitude b = imuBase_.attitude(), p = imuPayload_.attitude();
  Serial.printf("S,%lu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%d\n", (unsigned long)millis(), b.roll, b.pitch, p.roll, p.pitch,
                servoRoll_.commandedJoint(), servoPitch_.commandedJoint(), (int)imuBase_.health(),
                (int)imuPayload_.health());
}

void App::loop() {
  uint32_t now = micros();
  uint32_t ms = millis();
  uint32_t dtUs = 0;

  if (tImu_.due(now, &dtUs)) {
    float dt = dtUs * 1e-6f;
    imuBase_.update(ms, dt);
    imuPayload_.update(ms, dt);
  }

  if (tCtrl_.due(now, &dtUs)) {
    StabInput in;
    in.base = imuBase_.attitude();
    in.payload = imuPayload_.attitude();
    in.baseOk = imuBase_.usable() && imuBase_.calibration().gyroDone;
    in.payloadOk = imuPayload_.usable() && imuPayload_.calibration().gyroDone;
    in.rollAtMax = servoRoll_.atUpperLimit(); in.rollAtMin = servoRoll_.atLowerLimit();
    in.pitchAtMax = servoPitch_.atUpperLimit(); in.pitchAtMin = servoPitch_.atLowerLimit();
    StabOutput o = stab_.update(in, dtUs * 1e-6f);
    if (o.drive) {
      servoRoll_.setTargetJoint(o.jointRoll);
      servoPitch_.setTargetJoint(o.jointPitch);
    }
  }

  if (tServo_.due(now, &dtUs)) {
    float dt = dtUs * 1e-6f;
    servoRoll_.update(ms, dt);
    servoPitch_.update(ms, dt);
  }

  if (tUi_.due(now)) {
    ui_.render(snapshot());
    TouchPoint tp;
    ui_.pollTouch(tp);   // no touch actions until the touch controller exists
  }
  if (streaming_ && tStream_.due(now)) streamLine();

  pollConsole();

  uint32_t took = micros() - now;
  if (took > loopMaxUs_) loopMaxUs_ = took;
  lastLoopUs_ = took;
}

}  // namespace sf
