// Wiring diagnostic, v2.
// 1) PULL-UP test: a powered GY-521/MPU board pulls SDA and SCL HIGH even with the ESP32's pull-DOWN on.
// 2) CONNECTION test: drive one pin LOW at a time; any other pin that follows it LOW is wired to it.
// 3) I2C test on SDA 10 / SCL 11 with every other pin reset to input (no leftover routing).
#include <Wire.h>
#include "driver/gpio.h"

const int PINS[] = {1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 40, 41, 42, 47, 48};
const int N = sizeof(PINS) / sizeof(PINS[0]);

void allInputsPulldown() {
  for (int i = 0; i < N; i++) { gpio_reset_pin((gpio_num_t)PINS[i]); pinMode(PINS[i], INPUT_PULLDOWN); }
  delay(2);
}

void setup() { Serial.begin(115200); delay(1500); Serial.println("# WIRING DIAGNOSTIC v2"); }

void loop() {
  allInputsPulldown();
  int high[N], nh = 0;
  String s = "PULLED-UP:";
  for (int i = 0; i < N; i++) if (digitalRead(PINS[i])) { high[nh++] = PINS[i]; s += " " + String(PINS[i]); }
  Serial.println(nh ? s : s + " none");

  for (int a = 0; a < nh; a++) {
    allInputsPulldown();
    pinMode(high[a], OUTPUT);
    digitalWrite(high[a], LOW);
    delay(2);
    String c = "  GPIO " + String(high[a]) + " LOW -> also LOW:";
    bool any = false;
    for (int b = 0; b < nh; b++)
      if (b != a && !digitalRead(high[b])) { c += " " + String(high[b]); any = true; }
    Serial.println(any ? c : c + " (none - not joined to another pin)");
  }

  // I2C on every ordered pair of pulled-up pins (skip the servo pins 4/5 and the board's 38/39/40),
  // with all pins reset between tries so no old signal routing is left behind.
  bool foundAny = false;
  for (int a = 0; a < nh; a++)
    for (int b = 0; b < nh; b++) {
      int sda = high[a], scl = high[b];
      if (a == b || sda == 4 || sda == 5 || scl == 4 || scl == 5 || sda >= 38 || scl >= 38) continue;
      for (uint8_t addr = 0x68; addr <= 0x69; addr++) {
        allInputsPulldown();
        Wire.begin(sda, scl, 100000);
        Wire.setTimeOut(20);
        int ack = 0, valid = 0;
        uint8_t lastWho = 0;
        for (int i = 0; i < 20; i++) {
          Wire.beginTransmission(addr);
          if (Wire.endTransmission() == 0) ack++;
          Wire.beginTransmission(addr); Wire.write(0x75);
          if (Wire.endTransmission(false) == 0 && Wire.requestFrom(addr, (uint8_t)1) == 1) {
            lastWho = Wire.read();
            if (lastWho == 0x68 || lastWho == 0x70 || lastWho == 0x71 || lastWho == 0x73 || lastWho == 0x72 || lastWho == 0x98) valid++;
          }
          delay(5);
        }
        Wire.end();
        if (ack) {
          foundAny = true;
          const char* chip = lastWho == 0x68 ? "MPU6050" : lastWho == 0x70 ? "MPU6500" : "?";
          Serial.printf("I2C SDA=%d SCL=%d addr 0x%02X: ACK %d/20, valid WHO_AM_I %d/20 (last 0x%02X %s)\n",
                        sda, scl, addr, ack, valid, lastWho, chip);
        }
      }
    }
  if (!foundAny) Serial.println("I2C: no sensor answers on any pulled-up pin pair");
  Serial.println("---");
  delay(1500);
}
