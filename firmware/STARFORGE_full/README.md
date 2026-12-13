# STARFORGE firmware

Two-axis stabilisation firmware for the STARFORGE / No-Gyro gimbal.

**Confirmed hardware:** ESP32-S3 N16R8, 2 × MPU6500 (base and payload), 2 × SG90 (roll and pitch),
and a TPM408-2.8 standalone TFT touchscreen, which replaces the OLED.

**Status: foundation build.** It compiles and its maths is tested on a PC. **It has not yet been
run on hardware.** Follow `docs/BRINGUP.md` in order.

## Folders

```
STARFORGE/                       the firmware (Arduino sketch)
  STARFORGE.ino                  entry point: creates sf::App
  src/config/sf_config.h         ALL pins, addresses, limits (one place)
  src/core/rate_timer.h          drift-free fixed-rate scheduling
  src/sensors/mpu6500.*          register-level MPU6500 driver (I2C)
  src/sensors/imu_channel.*      calibration, validity monitoring, fusion per sensor
  src/sensors/imu_math.h         axis mapping, statistics, six-position accel calibration
  src/fusion/attitude_filter.*   pitch/roll complementary filter (Z-Y-X)
  src/control/pid.*              PID with anti-windup
  src/control/leveling_ik.*      base-side feed-forward kinematics (port of the twin)
  src/control/stabilizer.*       modes OFF / NEUTRAL / FEEDBACK / FEEDFORWARD + fallbacks
  src/actuators/servo_math.h     joint -> servo angle -> pulse, limits, slew
  src/actuators/servo_output.*   SG90 output on LEDC at 50 Hz, arm/disarm, smooth start
  src/storage/settings.*         calibration, servo setup, gains in flash (NVS)
  src/ui/display.h               IDisplay / ITouch abstraction, null drivers
  src/app/app.*, console.cpp     scheduler loop and serial console
tools/i2c_scan                   bus scan + WHO_AM_I check
tools/pin_identify               which header pin is which GPIO
tools/display_probe              reads the TFT controller's ID registers (no assumptions)
tests/host/test_logic.cpp        PC tests of fusion, kinematics, PID, servo maths, timing, fallbacks
docs/WIRING_PLAN.md              power and signal plan, GPIO rules, verification checklist
docs/BRINGUP.md                  steps 1-15 with pass conditions
```

## Safety built in

- **The servos stay locked** until you set `SF_PINS_VERIFIED 1` in `sf_config.h`, which you do
  only after the wiring checks. While locked, the servo pins aren't driven at all.
- **The servos are disarmed at boot** and the stabiliser is OFF. Motion needs `servo arm`, then a
  mode. Arming moves each servo to neutral, then ramps slowly.
- **Limits:**
  - Joints: ±40° (rev B CAD)
  - Pulses: inside a hard 500–2500 µs window
  - Frame rate: 50 Hz only
- **Gains start at zero.** Nothing is tuned from assumed mechanics.
- **Sensor validity** is checked continuously:
  - no response
  - wrong WHO_AM_I
  - read errors
  - stale data
  - frozen data
  - gyro saturation
  - accelerometer not near 1 g

  A failed sensor is re-initialised every second. The stabiliser falls back (feed-forward only,
  or feedback only) or holds its last command.
- **Only commanded positions:** the SG90 has no position feedback, and the code never treats its
  command as a measurement.

## Build

| What | How |
|---|---|
| Firmware | Arduino IDE: open `STARFORGE/STARFORGE.ino`, use the board settings in `docs/BRINGUP.md` step 1 |
| Command line | `arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB" STARFORGE` |
| PC tests | `bash tests/run_host_tests.sh` |

## Verified so far (12 Dec 2026)

| Check | Result |
|---|---|
| Firmware compiles, core 3.0.7, all warnings on | ✅ no warnings, 11 % of the app partition |
| Firmware compiles with the servo output unlocked | ✅ no warnings |
| Tools compile (`i2c_scan`, `pin_identify`, `display_probe`) | ✅ no warnings |
| PC tests | ✅ 62 / 62 checks |
| Feed-forward kinematics | ✅ payload error < 0.01° over base tilts ±30° and targets ±10° |
| Runs on the real board, sensors and servos | ❌ not yet: bring-up steps 4–15 |
| Board pinout, TFT controller, touch controller | ❌ unknown: steps 3 and 12 |
