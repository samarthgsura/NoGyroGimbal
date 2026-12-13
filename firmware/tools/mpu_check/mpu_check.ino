// STARFORGE tool: MPU sensor check, v2. Repeats every ~1.5 s for both I2C buses and prints one JSON
// line per bus, for tools/mpu_check/dashboard.html (or read it in Serial Monitor, 115200 baud).
//
// Per bus it checks, in order:
//   1. pull-ups:  are SDA and SCL pulled HIGH by the sensor board? (pins read with the ESP32's weak
//                 pull-down on: an external pull-up wins -> HIGH; no board / no power -> LOW)
//   2. scan:      every address 1..126 that answers
//   3. WHO_AM_I:  chip ID at 0x68 / 0x69 (0x68 MPU6050, 0x70 MPU6500, 0x71 MPU9250 ...)
//   3b. pre-wake: 5 reads of WHO_AM_I and 5 data reads while the chip still sleeps (low current).
//                 If these pass but post-wake reads fail, the chip loses power when it wakes up.
//   4. wake-up:   write PWR_MGMT_1 = 0 and read it back
//   5. data:      10 burst reads of accel + temp + gyro; count successes; last values
#include <Wire.h>

struct Bus { TwoWire* w; const char* name; int sda, scl; uint32_t cycles, readsOk, readsTotal; };
Bus buses[2] = {{&Wire, "base", 8, 18, 0, 0, 0}, {&Wire1, "payload", 10, 11, 0, 0, 0}};
const uint32_t HZ = 100000;
const int SAMPLES = 10;

static const char* chipName(int id) {
  switch (id) {
    case 0x68: return "MPU6050";
    case 0x70: return "MPU6500";
    case 0x71: return "MPU9250";
    case 0x73: return "MPU9255";
    case 0x72: case 0x98: return "MPU6050 clone";
    default: return "unknown";
  }
}

static int wr(TwoWire& w, uint8_t a, uint8_t r, uint8_t v) {
  w.beginTransmission(a); w.write(r); w.write(v);
  return w.endTransmission();   // 0 ok, 2 address NACK, 3 data NACK, 4/5 other / timeout
}
// returns bytes received, or -(endTransmission code) if the register write failed
static int rd(TwoWire& w, uint8_t a, uint8_t r, uint8_t* b, uint8_t n) {
  w.beginTransmission(a); w.write(r);
  uint8_t e = w.endTransmission(false);
  if (e) return -(int)e;
  size_t g = w.requestFrom(a, n);
  for (size_t i = 0; i < g; ++i) b[i] = w.read();
  return (int)g;
}

static void checkBus(Bus& B) {
  TwoWire& w = *B.w;
  ++B.cycles;
  // 1. pull-up test with the bus released
  w.end();
  pinMode(B.sda, INPUT_PULLDOWN); pinMode(B.scl, INPUT_PULLDOWN);
  delay(3);
  int puSda = digitalRead(B.sda), puScl = digitalRead(B.scl);
  bool begun = w.begin(B.sda, B.scl, HZ);

  // 2. scan
  String devs = "";
  int addr = -1, nDev = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    w.beginTransmission(a);
    if (w.endTransmission() == 0) {
      if (nDev++) devs += ",";
      devs += a;
      if ((a == 0x68 || a == 0x69) && addr < 0) addr = a;
    }
  }

  int who = -1, whoRes = 0, wakeErr = -1, pwr = -1, ok = 0, lastErr = 0, preWho = 0, preData = 0, whoAfter = -1;
  int16_t v[7] = {0};
  if (addr >= 0) {
    // 3. identity
    uint8_t id = 0;
    whoRes = rd(w, addr, 0x75, &id, 1);
    if (whoRes == 1) who = id;
    // 3b. reads while still asleep (the chip may already be awake from the last cycle: sleep it first)
    wr(w, addr, 0x6B, 0x40);
    delay(20);
    for (int i = 0; i < 5; ++i) { uint8_t x; if (rd(w, addr, 0x75, &x, 1) == 1 && x == id) ++preWho; delay(2); }
    for (int i = 0; i < 5; ++i) { uint8_t b[14]; if (rd(w, addr, 0x3B, b, 14) == 14) ++preData; delay(2); }
    // 4. wake + config (+/-2 g, +/-250 dps, DLPF ~44 Hz), read back PWR_MGMT_1
    wakeErr = wr(w, addr, 0x6B, 0x00);
    delay(50);
    wr(w, addr, 0x1A, 0x03); wr(w, addr, 0x1B, 0x00); wr(w, addr, 0x1C, 0x00);
    uint8_t p = 0xFF;
    if (rd(w, addr, 0x6B, &p, 1) == 1) pwr = p;
    uint8_t ida = 0;
    if (rd(w, addr, 0x75, &ida, 1) == 1) whoAfter = ida;
    // 5. data
    for (int i = 0; i < SAMPLES; ++i) {
      uint8_t b[14];
      int g = rd(w, addr, 0x3B, b, 14);
      ++B.readsTotal;
      if (g == 14) {
        ++ok; ++B.readsOk;
        for (int k = 0; k < 7; ++k) v[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]);
      } else {
        lastErr = g;
      }
      delay(5);
    }
  }
  float ax = v[0] / 16384.0f, ay = v[1] / 16384.0f, az = v[2] / 16384.0f;
  float gx = v[4] / 131.0f, gy = v[5] / 131.0f, gz = v[6] / 131.0f;
  bool is6050 = who == 0x68 || who == 0x72 || who == 0x98;
  float temp = is6050 ? v[3] / 340.0f + 36.53f : v[3] / 333.87f + 21.0f;

  Serial.printf("{\"t\":\"bus\",\"ms\":%lu,\"bus\":%d,\"name\":\"%s\",\"sda\":%d,\"scl\":%d,\"begun\":%d,"
                "\"puSda\":%d,\"puScl\":%d,\"devices\":[%s],\"addr\":%d,\"who\":%d,\"whoRes\":%d,\"chip\":\"%s\","
                "\"preWho\":%d,\"preData\":%d,\"whoAfter\":%d,\"wakeErr\":%d,\"pwr\":%d,\"ok\":%d,\"n\":%d,\"lastErr\":%d,\"cycle\":%lu,\"totOk\":%lu,\"tot\":%lu",
                (unsigned long)millis(), (int)(&B - buses), B.name, B.sda, B.scl, begun ? 1 : 0, puSda, puScl,
                devs.c_str(), addr, who, whoRes, who >= 0 ? chipName(who) : "", preWho, preData, whoAfter, wakeErr, pwr, ok,
                addr >= 0 ? SAMPLES : 0, lastErr, (unsigned long)B.cycles, (unsigned long)B.readsOk,
                (unsigned long)B.readsTotal);
  if (ok) Serial.printf(",\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,\"temp\":%.1f",
                        ax, ay, az, gx, gy, gz, temp);
  Serial.println("}");
}

void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.printf("{\"t\":\"hello\",\"fw\":\"mpu_check 2\",\"hz\":%lu,\"chip\":\"%s\"}\n", (unsigned long)HZ,
                ESP.getChipModel());
  Wire.begin(buses[0].sda, buses[0].scl, HZ);
  Wire1.begin(buses[1].sda, buses[1].scl, HZ);
}

void loop() {
  for (auto& B : buses) checkBus(B);
  delay(1000);
}
