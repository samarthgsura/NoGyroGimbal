// STARFORGE tool: find out which header pin is which GPIO on YOUR ESP32-S3 N16R8 board.
// Type a GPIO number + Enter: that GPIO toggles once a second (3.3 V / 0 V). Put an LED with a
// 330-1000 ohm resistor (or a multimeter) between the header pin you think it is and GND.
// Type "x" + Enter to stop. Serial 115200. Nothing else may be wired while you do this.
#include <Arduino.h>

// Not offered: these are taken inside an N16R8 module or by USB/serial [ESP32-S3 datasheet,
// ESP32-S3-WROOM-1 datasheet]. 26-32: SPI flash/PSRAM. 33-37: octal PSRAM on R8 parts (35-37 at
// least). 19/20: USB D-/D+. 43/44: UART0 TX/RX (USB-serial chip on many boards).
static bool forbidden(int g) {
  return g < 0 || g > 48 || (g >= 22 && g <= 37) || g == 19 || g == 20 || g == 43 || g == 44;
}
static bool strapping(int g) { return g == 0 || g == 3 || g == 45 || g == 46; }

int active = -1;
String buf;

void stopPin() {
  if (active >= 0) { pinMode(active, INPUT); Serial.printf("GPIO %d released\n", active); }
  active = -1;
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\npin_identify: type a GPIO number and Enter (x = stop)");
}

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { buf += c; continue; }
    buf.trim();
    if (buf == "x") { stopPin(); }
    else if (buf.length()) {
      int g = buf.toInt();
      if (forbidden(g)) Serial.printf("GPIO %d is not usable on an N16R8 board (flash/PSRAM/USB/UART0)\n", g);
      else {
        stopPin();
        if (strapping(g)) Serial.printf("note: GPIO %d is a strapping pin - fine to test, avoid for STARFORGE\n", g);
        active = g;
        pinMode(active, OUTPUT);
        Serial.printf("GPIO %d now toggles every 0.5 s - find the header pin that blinks\n", g);
      }
    }
    buf = "";
  }
  static uint32_t last = 0;
  if (active >= 0 && millis() - last >= 500) {
    last = millis();
    digitalWrite(active, !digitalRead(active));
  }
}
