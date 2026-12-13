// =====================================================================================
//  STARFORGE - FEEDBACK-ONLY gimbal (one payload IMU + two MG90S servos)
//  Board : ESP32-S3 (Arduino-ESP32 core 3.x)
//
//  WIRING
//    Payload MPU6050/MPU6500   VCC -> 3V3   GND -> GND   SDA -> GPIO 6    SCL -> GPIO 7
//    Roll  servo (MG90S)       orange -> GPIO 4
//    Pitch servo (MG90S)       orange -> GPIO 5
//    Both servos               red -> EXTERNAL 5 V +    brown -> EXTERNAL 5 V -  (-> ESP32 GND too)
//    NEVER power the servos from the ESP32's 3V3 or 5V pin.
//
//  HOW IT WORKS
//    The payload IMU measures the platform's tilt (complementary filter, 98 % gyro / 2 % accel).
//    A PID per axis moves each servo until the platform reads the target angle (level = 0).
//
//  SERIAL MONITOR (115200 baud, "Newline")
//    (boot)    gyro cal, then CONFIG MODE - servos disarmed, nothing moves by itself
//    config    checklist of every setting       calibrate  one-shot: arm -> zero -> test
//    reset     erase all saved settings
//    stream 1 / stream 0   JSON telemetry at 20 Hz for the SIL simulator (Live hardware mode)
//    arm       servos on, ramp slowly to centre        disarm   servos limp (no pulses)
//    sweep     moves each servo -20/+20 deg and back (NO IMU needed) - checks servo wiring/power
//    test      finds which servo tilts which axis and in which direction (RUN THIS FIRST)
//    zero      current position becomes 0/0 and is SAVED in flash   clearzero  forget it
//    teach     servos limp -> move platform by hand -> save   (holds that angle; saved in flash)
//    jog r 2 / jog p -2   nudge a servo (armed)   level  target back to 0/0
//    run       start feedback stabilisation             stop     hold servos at centre
//    kp X / ki X / kd X    set gains (both axes)        status   print everything
//
//  SAFETY: servos are disarmed at boot, joint angles are limited to +/-40 deg and slew-limited.
//  The default gains are UNTUNED starting values, not measured ones. Tune them on the hardware.
// =====================================================================================
#include <Wire.h>
#include <Preferences.h>
Preferences prefs;
bool zeroSaved = false;
float targetRoll = 0, targetPitch = 0;   // attitude to hold (deg); taught by hand or 0 = level
bool teaching = false;
bool streamJson = false;                 // "stream 1": JSON lines for the SIL digital twin
float lastA[3] = {0, 0, 1}, lastG[3] = {0, 0, 0};

// ---------------- pins and limits ----------------
const int PIN_SDA = 6, PIN_SCL = 7;
const int PIN_SERVO_ROLL = 4, PIN_SERVO_PITCH = 5;
const uint8_t MPU_ADDR = 0x68;           // AD0 low / unconnected

const float SERVO_MIN_US = 500, SERVO_MAX_US = 2400, SERVO_RANGE_DEG = 180;  // MG90S candidate
const float JOINT_LIMIT_DEG = 40;        // frame stops (rev B CAD)
const float SLEW_DEG_PER_S = 25;         // max servo speed we command (slowed from 90 at the user's request)
const float ALPHA = 0.98f;               // complementary filter gyro weight
const float LOOP_HZ = 200;

// ---------------- state ----------------
float gainKp = 0.3f, gainKi = 2.0f, gainKd = 0.0f;   // UNTUNED starting values

float gyroBias[3] = {0, 0, 0};
float roll = 0, pitch = 0;               // filtered platform tilt (deg), offsets applied
float rollRate = 0, pitchRate = 0;       // deg/s
float rollOffset = 0, pitchOffset = 0;   // from "zero"
bool imuOk = false;
uint8_t whoAmI = 0;
int readFails = 0;

bool armed = false, running = false, testDone = false;
// Axis map found by "test": servo s controls axis axisOf[s] (0 = roll, 1 = pitch) with sign signOf[s]
int axisOf[2] = {0, 1};
float signOf[2] = {1, 1};

float jointCmd[2] = {0, 0};              // what we WANT (deg)
float jointOut[2] = {0, 0};              // what we SEND after slew limiting (deg)
float integ[2] = {0, 0};

// ---------------- MPU ----------------
bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mpuRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

bool mpuInit() {
  uint8_t id = 0;
  if (!mpuRead(0x75, &id, 1)) { Serial.printf("# MPU: no answer on SDA GPIO %d / SCL GPIO %d\n", PIN_SDA, PIN_SCL); return false; }
  whoAmI = id;
  bool is6050 = (id == 0x68 || id == 0x72 || id == 0x98);
  bool is6500 = (id == 0x70 || id == 0x71 || id == 0x73);
  if (!is6050 && !is6500) { Serial.printf("# MPU: unknown WHO_AM_I 0x%02X\n", id); return false; }
  bool ok = mpuWrite(0x6B, 0x01);        // wake, clock = gyro PLL
  delay(50);
  ok &= mpuWrite(0x1A, 0x03);            // DLPF ~44 Hz
  ok &= mpuWrite(0x1B, 0x08);            // gyro +/-500 dps (65.5 LSB/dps)
  ok &= mpuWrite(0x1C, 0x00);            // accel +/-2 g (16384 LSB/g)
  if (is6500) ok &= mpuWrite(0x1D, 0x03);  // MPU6500 has a separate accel filter register
  uint8_t pwr = 0xFF;
  mpuRead(0x6B, &pwr, 1);
  if (!ok || pwr != 0x01) {
    Serial.printf("# MPU: config failed (PWR_MGMT_1 = 0x%02X). Check the sensor's power.\n", pwr);
    return false;
  }
  Serial.printf("# MPU: WHO_AM_I 0x%02X (%s) configured\n", id, is6050 ? "MPU6050" : "MPU6500");
  return true;
}

// ax..az in g, gx..gz in deg/s (bias removed)
bool mpuSample(float a[3], float g[3]) {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)(b[2 * i] << 8 | b[2 * i + 1]) / 16384.0f;
    g[i] = (int16_t)(b[8 + 2 * i] << 8 | b[9 + 2 * i]) / 65.5f - gyroBias[i];
  }
  return true;
}

bool calibrateGyro() {
  Serial.println("# Gyro calibration: keep the gimbal STILL for 2 s...");
  float sum[3] = {0, 0, 0};
  int good = 0;
  gyroBias[0] = gyroBias[1] = gyroBias[2] = 0;
  for (int i = 0; i < 400; i++) {
    float a[3], g[3];
    if (mpuSample(a, g)) { for (int k = 0; k < 3; k++) sum[k] += g[k]; good++; }
    delay(5);
  }
  if (good < 300) { Serial.println("# Gyro calibration FAILED (read errors)"); return false; }
  for (int k = 0; k < 3; k++) gyroBias[k] = sum[k] / good;
  Serial.printf("# Gyro bias: %.2f %.2f %.2f deg/s\n", gyroBias[0], gyroBias[1], gyroBias[2]);
  return true;
}

// Seed the filter from the accelerometer so it doesn't start at 0
void seedAngles() {
  float a[3], g[3];
  if (!mpuSample(a, g)) return;
  roll = atan2f(a[1], a[2]) * RAD_TO_DEG - rollOffset;
  pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG - pitchOffset;
}

void updateAttitude(float dt) {
  float a[3], g[3];
  if (!mpuSample(a, g)) {
    if (++readFails >= 5) imuOk = false;
    return;
  }
  readFails = 0;
  for (int k = 0; k < 3; k++) { lastA[k] = a[k]; lastG[k] = g[k]; }
  float accRoll = atan2f(a[1], a[2]) * RAD_TO_DEG - rollOffset;
  float accPitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * RAD_TO_DEG - pitchOffset;
  rollRate = g[0];
  pitchRate = g[1];
  roll = ALPHA * (roll + rollRate * dt) + (1 - ALPHA) * accRoll;
  pitch = ALPHA * (pitch + pitchRate * dt) + (1 - ALPHA) * accPitch;
}

// ---------------- servos (LEDC, 50 Hz) ----------------
const int LEDC_BITS = 14;
uint32_t usToDuty(float us) { return (uint32_t)(us * ((1 << LEDC_BITS) - 1) / 20000.0f); }

float jointToUs(float jointDeg) {
  float servoDeg = 90 + constrain(jointDeg, -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG);
  return SERVO_MIN_US + servoDeg * (SERVO_MAX_US - SERVO_MIN_US) / SERVO_RANGE_DEG;
}

void servoWrite(int pin, float jointDeg) {
  ledcWrite(pin, armed ? usToDuty(jointToUs(jointDeg)) : 0);  // duty 0 = no pulses = limp
}

void servoOutput(float dt) {
  float step = SLEW_DEG_PER_S * dt;
  for (int s = 0; s < 2; s++) {
    float want = constrain(jointCmd[s], -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG);
    jointOut[s] += constrain(want - jointOut[s], -step, step);
  }
  servoWrite(PIN_SERVO_ROLL, jointOut[0]);
  servoWrite(PIN_SERVO_PITCH, jointOut[1]);
}

// ---------------- feedback control ----------------
void feedbackStep(float dt) {
  for (int s = 0; s < 2; s++) {
    float angle = axisOf[s] == 0 ? roll : pitch;
    float rate = axisOf[s] == 0 ? rollRate : pitchRate;
    float target = axisOf[s] == 0 ? targetRoll : targetPitch;
    float err = target - angle;
    float out = gainKp * err + integ[s] - gainKd * rate;
    // anti-windup: only integrate if not pushing further into a limit
    bool atMax = signOf[s] * out >= JOINT_LIMIT_DEG && err * signOf[s] > 0;
    bool atMin = signOf[s] * out <= -JOINT_LIMIT_DEG && err * signOf[s] < 0;
    if (!atMax && !atMin) integ[s] += gainKi * err * dt;
    integ[s] = constrain(integ[s], -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG);
    jointCmd[s] = signOf[s] * (gainKp * err + integ[s] - gainKd * rate);
  }
}

// Keep the filter and servos running while waiting (used by "test" and "arm")
uint32_t lastUs = 0;
void tick() {
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  if (dt < 1.0f / LOOP_HZ) return;
  lastUs = now;
  if (dt > 0.05f) dt = 0.05f;
  if (imuOk) updateAttitude(dt);
  if (running && imuOk) feedbackStep(dt);
  servoOutput(dt);
}

void waitTicking(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) tick();
}

// Wait until both servos have reached their commanded angle (slew-limited), then let them settle
void waitSettled() {
  uint32_t t0 = millis();
  while (millis() - t0 < 6000 &&
         (fabsf(jointOut[0] - constrain(jointCmd[0], -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG)) > 0.05f ||
          fabsf(jointOut[1] - constrain(jointCmd[1], -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG)) > 0.05f))
    tick();
  waitTicking(600);
}

void averageAngles(float& r, float& p) {
  r = p = 0;
  for (int i = 0; i < 50; i++) { waitTicking(10); r += roll; p += pitch; }
  r /= 50; p /= 50;
}

// ---------------- commands ----------------
void runTest() {
  if (!armed) { Serial.println("# arm first"); return; }
  if (!imuOk) { Serial.println("# IMU not working, cannot test"); return; }
  running = false;
  const float MOVE = 15;
  Serial.println("# TEST: each servo moves +15 deg and back. Base must be on a level table.");
  float d[2][2];
  jointCmd[0] = jointCmd[1] = 0;
  waitSettled();
  for (int s = 0; s < 2; s++) {
    float r0, p0, r1, p1;
    averageAngles(r0, p0);
    jointCmd[s] = MOVE;
    waitSettled();
    averageAngles(r1, p1);
    jointCmd[s] = 0;
    waitSettled();
    d[s][0] = r1 - r0;
    d[s][1] = p1 - p0;
    Serial.printf("# %s servo +%.0f deg -> platform roll %+.1f, pitch %+.1f deg\n",
                  s == 0 ? "Roll " : "Pitch", MOVE, d[s][0], d[s][1]);
  }
  for (int s = 0; s < 2; s++) {
    axisOf[s] = fabsf(d[s][0]) >= fabsf(d[s][1]) ? 0 : 1;
    float delta = d[s][axisOf[s]];
    if (fabsf(delta) < 5) {
      Serial.printf("# TEST FAILED: %s servo barely moved the platform (%.1f deg). Check its signal wire, "
                    "5 V supply and shared GND.\n", s == 0 ? "roll" : "pitch", delta);
      testDone = false;
      return;
    }
    signOf[s] = delta > 0 ? 1 : -1;
  }
  if (axisOf[0] == axisOf[1]) {
    Serial.println("# TEST FAILED: both servos move the same axis. Check the sensor is mounted flat.");
    testDone = false;
    return;
  }
  testDone = true;
  prefs.putInt("ax0", axisOf[0]); prefs.putInt("ax1", axisOf[1]);
  prefs.putFloat("sg0", signOf[0]); prefs.putFloat("sg1", signOf[1]);
  prefs.putBool("test", true);
  Serial.printf("# TEST OK: roll servo -> %s axis (sign %+.0f), pitch servo -> %s axis (sign %+.0f)\n",
                axisOf[0] ? "pitch" : "roll", signOf[0], axisOf[1] ? "pitch" : "roll", signOf[1]);
  Serial.println("# Now type: zero (platform level), then run");
}

// Servo check that does not need the IMU
void runSweep() {
  if (!armed) { Serial.println("# arm first"); return; }
  running = false;
  const char* names[2] = {"ROLL (GPIO 4)", "PITCH (GPIO 5)"};
  for (int s = 0; s < 2; s++) {
    Serial.printf("# SWEEP %s: -20, +20, 0 deg\n", names[s]);
    jointCmd[s] = -20; waitSettled();
    jointCmd[s] = 20;  waitSettled();
    jointCmd[s] = 0;   waitSettled();
  }
  Serial.println("# SWEEP done. If a servo did not move: check its 5 V supply, shared GND and signal wire.");
}

// Optional one-shot sequence, only when you type "calibrate": arm -> zero -> direction test
bool autoCalPending = false;
void handleCommand(String c);
void autoCalibrate() {
  autoCalPending = false;
  Serial.println("# CALIBRATE starts in 3 s: base on a level table, hands clear of the gimbal");
  for (int i = 3; i > 0; i--) { Serial.printf("# %d...\n", i); waitTicking(1000); }
  handleCommand("arm");
  waitTicking(1500);                     // servos reach centre and settle
  if (zeroSaved) Serial.printf("# using SAVED zero: roll %.2f pitch %.2f deg\n", rollOffset, pitchOffset);
  else handleCommand("zero");            // first boot: centre position = level
  runTest();
  if (testDone) Serial.println("# CALIBRATION DONE. Adjust anything else, then type: run");
  else Serial.println("# CALIBRATION FAILED - see the message above. Fix it, then type: test, zero, run");
}

// Setup checklist: what is configured and what is still missing before "run"
void printConfig() {
  Serial.println("# ---------------- CONFIG ----------------");
  Serial.printf("#  IMU          %s (WHO_AM_I 0x%02X) on SDA %d / SCL %d\n", imuOk ? "OK" : "NOT WORKING", whoAmI, PIN_SDA, PIN_SCL);
  Serial.printf("#  Zero (level) %s  roll %.2f  pitch %.2f\n", zeroSaved ? "saved" : "not set (raw sensor = level)", rollOffset, pitchOffset);
  Serial.printf("#  Target       roll %+.2f  pitch %+.2f  %s\n", targetRoll, targetPitch,
                (targetRoll == 0 && targetPitch == 0) ? "(level)" : "(taught)");
  if (testDone)
    Serial.printf("#  Directions   done: roll servo -> %s (%+.0f), pitch servo -> %s (%+.0f)\n",
                  axisOf[0] ? "pitch" : "roll", signOf[0], axisOf[1] ? "pitch" : "roll", signOf[1]);
  else Serial.println("#  Directions   NOT done  -> arm, then test");
  Serial.printf("#  Gains        kp %.3f  ki %.3f  kd %.3f\n", gainKp, gainKi, gainKd);
  Serial.printf("#  Servos       %s, max speed %.0f deg/s, limit +/-%.0f deg\n", armed ? "ARMED" : "disarmed", SLEW_DEG_PER_S, JOINT_LIMIT_DEG);
  Serial.println(imuOk && testDone ? "#  READY -> type: run" : "#  NOT READY -> fix the items above");
  Serial.println("# ----------------------------------------");
}

void printStatus() {
  Serial.printf("# IMU %s (WHO_AM_I 0x%02X) | armed %d | running %d | test %s\n",
                imuOk ? "OK" : "FAIL", whoAmI, armed, running, testDone ? "done" : "NOT done");
  Serial.printf("# gains kp %.3f ki %.3f kd %.3f | offsets roll %.2f pitch %.2f | target roll %+.2f pitch %+.2f\n",
                gainKp, gainKi, gainKd, rollOffset, pitchOffset, targetRoll, targetPitch);
}

void handleCommand(String c) {
  c.trim();
  c.toLowerCase();
  if (c == "arm") {
    if (!imuOk) Serial.println("# warning: IMU not working; servos will only hold centre");
    jointOut[0] = jointOut[1] = 0;
    jointCmd[0] = jointCmd[1] = 0;
    armed = true;
    teaching = false;
    Serial.println("# ARMED: servos at centre (they may jump once to centre)");
  } else if (c == "disarm") {
    armed = running = false;
    Serial.println("# DISARMED: servos limp");
  } else if (c == "sweep") {
    runSweep();
  } else if (c == "test") {
    runTest();
  } else if (c == "zero") {
    if (running) { Serial.println("# stop first"); return; }
    rollOffset = pitchOffset = 0;
    seedAngles();
    float r, p;
    averageAngles(r, p);
    rollOffset = r;
    pitchOffset = p;
    seedAngles();
    prefs.putFloat("rollOff", rollOffset);
    prefs.putFloat("pitchOff", pitchOffset);
    prefs.putBool("saved", true);
    zeroSaved = true;
    Serial.printf("# ZERO saved to flash: offsets roll %.2f pitch %.2f deg (kept after power-off)\n", rollOffset, pitchOffset);
  } else if (c == "teach") {
    running = false;
    armed = false;
    teaching = true;
    Serial.println("# TEACH: servos limp. Move the platform BY HAND to the angle you want,");
    Serial.println("#        hold it still, then type: save      (or jog it: arm, then jog r 2 / jog p -2)");
  } else if (c == "save") {
    float r, p;
    averageAngles(r, p);
    if (fabsf(r) > 35 || fabsf(p) > 35) {
      Serial.printf("# NOT saved: roll %.1f / pitch %.1f is beyond the +/-35 deg reachable range\n", r, p);
      return;
    }
    targetRoll = r;
    targetPitch = p;
    prefs.putFloat("tRoll", targetRoll);
    prefs.putFloat("tPitch", targetPitch);
    teaching = false;
    Serial.printf("# TAUGHT target saved: roll %+.2f  pitch %+.2f deg. Type: arm, then run\n", targetRoll, targetPitch);
  } else if (c == "level") {
    targetRoll = targetPitch = 0;
    prefs.putFloat("tRoll", 0);
    prefs.putFloat("tPitch", 0);
    Serial.println("# target reset to LEVEL (0 / 0)");
  } else if (c.startsWith("jog ")) {
    if (!armed || running) { Serial.println("# jog needs: arm, and not running"); return; }
    char axis = c.charAt(4);
    float d = c.substring(6).toFloat();
    int sIdx = axis == 'r' ? 0 : axis == 'p' ? 1 : -1;
    if (sIdx < 0 || d == 0) { Serial.println("# usage: jog r 2   or   jog p -2   (degrees)"); return; }
    jointCmd[sIdx] = constrain(jointCmd[sIdx] + d, -JOINT_LIMIT_DEG, JOINT_LIMIT_DEG);
    waitSettled();
    Serial.printf("# JOG: servo roll %+.1f  pitch %+.1f deg -> platform roll %+.2f pitch %+.2f. Type save to keep\n",
                  jointCmd[0], jointCmd[1], roll, pitch);
  } else if (c == "clearzero") {
    prefs.remove("saved"); prefs.remove("rollOff"); prefs.remove("pitchOff");
    zeroSaved = false;
    rollOffset = pitchOffset = 0;
    seedAngles();
    Serial.println("# ZERO cleared: next boot re-zeros at centre");
  } else if (c == "run") {
    if (!imuOk) Serial.println("# NOT STARTED: IMU not working");
    else if (!testDone) Serial.println("# NOT STARTED: servo directions unknown. Type: arm, then test");
    else {
      if (!armed) { handleCommand("arm"); waitTicking(1500); }
      integ[0] = integ[1] = 0;
      running = true;
      teaching = false;
      Serial.printf("# FEEDBACK RUNNING: holding roll %+.2f pitch %+.2f deg (stop / disarm to halt)\n",
                    targetRoll, targetPitch);
    }
  } else if (c == "stop") {
    running = false;
    jointCmd[0] = jointCmd[1] = 0;
    Serial.println("# STOPPED: servos holding centre");
  } else if (c.startsWith("kp ")) { gainKp = c.substring(3).toFloat(); prefs.putFloat("kp", gainKp); printStatus(); }
  else if (c.startsWith("ki ")) { gainKi = c.substring(3).toFloat(); prefs.putFloat("ki", gainKi); integ[0] = integ[1] = 0; printStatus(); }
  else if (c.startsWith("kd ")) { gainKd = c.substring(3).toFloat(); prefs.putFloat("kd", gainKd); printStatus(); }
  else if (c == "calibrate") { autoCalibrate(); }
  else if (c.startsWith("stream ")) { streamJson = c.endsWith("1"); Serial.printf("# STREAM %s\n", streamJson ? "ON (JSON 20 Hz)" : "OFF"); }
  else if (c == "config") { printConfig(); }
  else if (c == "reset") {
    prefs.clear();
    Serial.println("# ALL saved settings erased. Restart the board (press RESET) to start fresh.");
  }
  else if (c == "status") printStatus();
  else if (c.length()) Serial.println("# commands: config run stop arm disarm sweep test calibrate zero clearzero teach save jog level kp ki kd status reset");
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.setTxBufferSize(4096);           // JSON stream must never block the control loop
  Serial.begin(115200);
  delay(1500);
  Serial.printf("\n# STARFORGE feedback-only: IMU SDA %d / SCL %d, servos on GPIO %d / %d\n", PIN_SDA, PIN_SCL, PIN_SERVO_ROLL, PIN_SERVO_PITCH);

  ledcAttach(PIN_SERVO_ROLL, 50, LEDC_BITS);
  ledcAttach(PIN_SERVO_PITCH, 50, LEDC_BITS);
  ledcWrite(PIN_SERVO_ROLL, 0);          // disarmed: no pulses
  ledcWrite(PIN_SERVO_PITCH, 0);

  prefs.begin("gimbal", false);
  zeroSaved = prefs.getBool("saved", false);
  testDone = prefs.getBool("test", false);
  if (testDone) {
    axisOf[0] = prefs.getInt("ax0", 0); axisOf[1] = prefs.getInt("ax1", 1);
    signOf[0] = prefs.getFloat("sg0", 1); signOf[1] = prefs.getFloat("sg1", 1);
  }
  gainKp = prefs.getFloat("kp", gainKp);
  gainKi = prefs.getFloat("ki", gainKi);
  gainKd = prefs.getFloat("kd", gainKd);
  targetRoll = prefs.getFloat("tRoll", 0);
  targetPitch = prefs.getFloat("tPitch", 0);
  if (zeroSaved) {
    rollOffset = prefs.getFloat("rollOff", 0);
    pitchOffset = prefs.getFloat("pitchOff", 0);
    Serial.printf("# Loaded saved zero: roll %.2f pitch %.2f deg | target roll %+.2f pitch %+.2f\n",
                  rollOffset, pitchOffset, targetRoll, targetPitch);
  }

  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
  imuOk = mpuInit() && calibrateGyro();
  if (imuOk) seedAngles();
  Serial.println("# CONFIG MODE: servos disarmed, nothing moves until you say so.");
  Serial.println("#   setup : zero  teach/save  jog  test  kp/ki/kd   (all saved in flash)");
  Serial.println("#   start : run      |  see everything: config");
  printConfig();
  lastUs = micros();
}

uint32_t lastPrint = 0, lastRetry = 0;
String line;

void loop() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (line.length()) handleCommand(line); line = ""; }
    else line += ch;
  }

  // Sensor lost: hold position and retry once a second
  if (!imuOk && millis() - lastRetry > 1000) {
    lastRetry = millis();
    if (running) { running = false; Serial.println("# IMU lost: feedback stopped, servos holding"); }
    if (mpuInit()) {
      if (gyroBias[0] == 0 && gyroBias[1] == 0 && gyroBias[2] == 0 && !calibrateGyro()) return;  // first time
      imuOk = true; readFails = 0; seedAngles();
    }
  }

  if (imuOk && autoCalPending) autoCalibrate();

  tick();

  if (streamJson && millis() - lastPrint >= 50) {   // 20 Hz JSON for the SIL digital twin
    lastPrint = millis();
    const char* st = !imuOk ? "IMU FAIL" : running ? "FEEDBACK" : teaching ? "TEACH" : armed ? "ARMED" : "DISARMED";
    Serial.printf("{\"t\":%lu,\"st\":\"%s\",\"imu\":%d,\"who\":%u,\"r\":%.3f,\"p\":%.3f,\"rr\":%.2f,\"pr\":%.2f,"
                  "\"a\":[%.4f,%.4f,%.4f],\"g\":[%.2f,%.2f,%.2f],\"jc\":[%.2f,%.2f],\"jo\":[%.2f,%.2f],"
                  "\"tr\":%.2f,\"tp\":%.2f,\"arm\":%d,\"run\":%d,\"test\":%d,\"axis\":[%d,%d],\"sign\":[%d,%d],"
                  "\"k\":[%.3f,%.3f,%.4f],\"z\":[%.2f,%.2f],\"zs\":%d,\"slew\":%.0f,\"lim\":%.0f}\n",
                  millis(), st, imuOk, whoAmI, roll, pitch, rollRate, pitchRate, lastA[0], lastA[1], lastA[2],
                  lastG[0], lastG[1], lastG[2], jointCmd[0], jointCmd[1], jointOut[0], jointOut[1], targetRoll, targetPitch,
                  armed, running, testDone, axisOf[0], axisOf[1], (int)signOf[0], (int)signOf[1], gainKp, gainKi, gainKd,
                  rollOffset, pitchOffset, zeroSaved, SLEW_DEG_PER_S, JOINT_LIMIT_DEG);
  } else if (!streamJson && millis() - lastPrint > 100) {      // 10 Hz human-readable telemetry
    lastPrint = millis();
    Serial.printf("roll %+6.2f  pitch %+6.2f  | servoR %+6.2f  servoP %+6.2f | %s\n",
                  roll, pitch, jointOut[0], jointOut[1],
                  !imuOk ? "IMU FAIL" : running ? "FEEDBACK" : teaching ? "TEACH (move by hand)" : armed ? "ARMED" : "DISARMED");
  }
}
