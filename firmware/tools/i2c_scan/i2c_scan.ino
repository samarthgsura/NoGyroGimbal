// STARFORGE tool: I2C scanner for the two-bus layout. Bus 0 (base MPU6050) and bus 1 (payload
// MPU6050) are scanned separately, and WHO_AM_I is read at 0x68 / 0x69. Pins must match
// sf_config.h. Serial 115200; press Enter to scan again.
#include <Wire.h>

const int BUS0_SDA = 8, BUS0_SCL = 18;     // base sensor
const int BUS1_SDA = 10, BUS1_SCL = 11;   // payload sensor
const uint32_t I2C_HZ = 100000;           // slow and tolerant for a first test

static const char* idName(uint8_t who) {
  switch (who) {
    case 0x68: return "-> MPU6050";
    case 0x70: return "-> MPU6500 (also works)";
    case 0x72: case 0x98: return "-> MPU6050 clone (works)";
    default: return "-> unexpected ID: tell your mentor the value";
  }
}

void scanBus(TwoWire& w, const char* label, int sda, int scl) {
  Serial.printf("\n%s (SDA GPIO %d / SCL GPIO %d):\n", label, sda, scl);
  int n = 0;
  for (uint8_t a = 1; a < 127; ++a) {
    w.beginTransmission(a);
    if (w.endTransmission() != 0) continue;
    ++n;
    Serial.printf("  found 0x%02X\n", a);
    if (a == 0x68 || a == 0x69) {
      w.beginTransmission(a);
      w.write(0x75);
      uint8_t who = 0;
      if (w.endTransmission(false) == 0 && w.requestFrom(a, (uint8_t)1) == 1) who = w.read();
      Serial.printf("    WHO_AM_I = 0x%02X %s\n", who, idName(who));
    }
  }
  if (!n) Serial.println("  nothing found: check 3V3, GND, SDA/SCL not swapped, and the pins above");
}

void scan() {
  scanBus(Wire, "Bus 0 - base sensor", BUS0_SDA, BUS0_SCL);
  scanBus(Wire1, "Bus 1 - payload sensor", BUS1_SDA, BUS1_SCL);
  Serial.println("\nExpected: 0x68 on bus 0 AND 0x68 on bus 1. Press Enter to scan again.");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  if (!Wire.begin(BUS0_SDA, BUS0_SCL, I2C_HZ)) Serial.println("bus 0 begin failed");
  if (!Wire1.begin(BUS1_SDA, BUS1_SCL, I2C_HZ)) Serial.println("bus 1 begin failed");
  scan();
}

void loop() {
  if (Serial.available()) {
    while (Serial.available()) Serial.read();
    scan();
  }
}
