// STARFORGE - two-axis stabilisation firmware (ESP32-S3 N16R8, 2x MPU6050, 2x MG90S)
//
// Foundation build: sensors, fusion, servo output, stabiliser and the display abstraction are in
// place; hardware verification comes first. Read docs/BRINGUP.md before flashing.
//
// Board settings (Arduino IDE, core esp32 3.x): "ESP32S3 Dev Module", Flash Size 16MB,
// PSRAM "OPI PSRAM", Partition "16M Flash (3MB APP/9.9MB FATFS)". USB CDC On Boot: see BRINGUP.md.
#include "src/app/app.h"

static sf::App app;

void setup() { app.setup(); }

void loop() { app.loop(); }
