// STARFORGE tool: identify the TPM408-2.8 TFT controller by asking it for its ID over SPI.
// It assumes NOTHING about the controller: it sends standard MIPI-DCS read commands (most TFT
// controllers implement them) plus a few vendor ID registers, and prints the raw bytes.
//
// Needs: the module's SPI pins wired, INCLUDING its data-out pin (often labelled SDO or MISO).
// Check the module's supply and logic voltage on its label/listing BEFORE wiring (BRINGUP step 12).
// Fill in the pins below (-1 = not wired). Serial 115200.
#include <SPI.h>

const int PIN_SCK = -1;    // display SCK / CLK
const int PIN_MOSI = -1;   // display SDI / MOSI / SDA(*)   (*some modules label SPI data "SDA")
const int PIN_MISO = -1;   // display SDO / MISO
const int PIN_CS = -1;     // display CS
const int PIN_DC = -1;     // display DC / RS / A0
const int PIN_RST = -1;    // display RESET (-1 if tied to 3.3 V)
const int PIN_TOUCH_CS = -1;   // optional: a separate touch-controller chip-select, if the module has one

SPIClass bus(FSPI);

void readCmd(uint8_t cmd, const char* what, int n) {
  uint8_t b[8] = {0};
  bus.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(PIN_CS, LOW);
  digitalWrite(PIN_DC, LOW);
  bus.transfer(cmd);
  digitalWrite(PIN_DC, HIGH);
  for (int i = 0; i < n; ++i) b[i] = bus.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  bus.endTransaction();
  Serial.printf("  0x%02X %-28s:", cmd, what);
  for (int i = 0; i < n; ++i) Serial.printf(" %02X", b[i]);
  // some controllers insert one dummy CLOCK (not byte) before data: show the 1-bit-shifted view too
  Serial.print("   | shifted 1 bit:");
  for (int i = 0; i < n - 1; ++i) Serial.printf(" %02X", (uint8_t)((b[i] << 1) | (b[i + 1] >> 7)));
  Serial.println();
}

void probeTouchSpi() {
  if (PIN_TOUCH_CS < 0) return;
  // Asks the touch chip for a measurement the way ADS7843/XPT2046-compatible parts expect. A
  // varying answer while you press the screen suggests that family; it does not prove it.
  Serial.println("\nTouch CS test (press and release the screen during this):");
  pinMode(PIN_TOUCH_CS, OUTPUT);
  digitalWrite(PIN_TOUCH_CS, HIGH);
  for (int i = 0; i < 20; ++i) {
    bus.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(PIN_TOUCH_CS, LOW);
    bus.transfer(0xB0);   // Z1-type pressure measurement request
    uint16_t z = (uint16_t)(bus.transfer16(0) >> 3);
    digitalWrite(PIN_TOUCH_CS, HIGH);
    bus.endTransaction();
    Serial.printf("  %u", z);
    delay(250);
  }
  Serial.println("\n  all 0 or all 4095 = no answer of this kind; changing values = it answers");
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\ndisplay_probe");
  if (PIN_SCK < 0 || PIN_MOSI < 0 || PIN_MISO < 0 || PIN_CS < 0 || PIN_DC < 0) {
    Serial.println("Fill in PIN_SCK, PIN_MOSI, PIN_MISO, PIN_CS and PIN_DC at the top first. Nothing was driven.");
    return;
  }
  pinMode(PIN_CS, OUTPUT); digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_DC, OUTPUT); digitalWrite(PIN_DC, HIGH);
  if (PIN_RST >= 0) {
    pinMode(PIN_RST, OUTPUT);
    digitalWrite(PIN_RST, HIGH); delay(5);
    digitalWrite(PIN_RST, LOW); delay(20);
    digitalWrite(PIN_RST, HIGH); delay(150);
  }
  bus.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);
  Serial.println("Raw replies (copy all of this to your mentor):");
  readCmd(0x04, "RDDID display ID (DCS)", 4);
  readCmd(0x09, "RDDST status (DCS)", 5);
  readCmd(0x0A, "RDDPM power mode (DCS)", 2);
  readCmd(0xDA, "RDID1", 2);
  readCmd(0xDB, "RDID2", 2);
  readCmd(0xDC, "RDID3", 2);
  readCmd(0xD3, "ID4 (vendor register)", 4);
  readCmd(0xBF, "vendor ID register", 6);
  Serial.println("All bytes 00 or all FF = the module did not answer: check SDO/MISO wiring, CS, DC and power.");
  probeTouchSpi();
}

void loop() {}
