# STARFORGE bring-up guide (development priority 1–15)

Work through the steps in order. Each step has a **pass condition**: don't start the next step
until it passes. Console commands are typed in the Arduino Serial Monitor (115200 baud, line
ending "Newline").

## 1. Development environment ✅ prepared

- Arduino IDE 2 with the **esp32 core 3.x** (core 3.0.7 is installed on this PC). The firmware
  refuses to build on core 2.x.
- Board **ESP32S3 Dev Module**, with these settings:
  - Flash Size **16MB**
  - PSRAM **OPI PSRAM**
  - Partition **16M Flash (3MB APP/9.9MB FATFS)**
- **USB CDC On Boot** depends on which USB port you plug into:
  - Port marked **USB** (native): **Enabled**
  - Port marked **COM/UART** (USB-serial chip): **Disabled**
- Command-line build (same settings):
  `arduino-cli compile --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,PartitionScheme=app3M_fat9M_16MB" STARFORGE`
- If the port doesn't appear, install the USB-serial driver for your board's chip. A
  `CP210x_Universal_Windows_Driver` folder is already on D:.

**Pass:** the banner prints a chip model of ESP32-S3, a flash of 16 MB and a PSRAM of about
8192 KB.

## 2. Modular project structure ✅ done

See `README.md`. All pins and limits live in `STARFORGE/src/config/sf_config.h`.

## 3. Wiring plan 🟡 draft

Follow `docs/WIRING_PLAN.md`, and complete its section 5 checklist before step 8.

## 4. First MPU6500 (base) alone

1. Wire only the base sensor (AD0 to GND).
2. Run `tools/i2c_scan`. **Pass:** `found 0x68`, `WHO_AM_I = 0x70`.
3. Flash STARFORGE, then type `imu base`.
4. Check the readings:
   - With the board flat, chip up: `a` is about `+0.000 +0.000 +1.000 g` and `|a|` is about 1.000.
   - Tilt toward its +X arrow: `roll` stays near 0 and `pitch` changes. Tilt toward its +Y arrow:
     `roll` changes. If the axes or signs disagree, fix `SF_IMU_BASE_MAP`.
5. Calibrate:
   - `cal gyro base`, with the sensor completely still. **Pass:** "OK", noise under 0.6 dps.
   - Six-position accelerometer calibration, optional but recommended: run
     `cal accel base +z`, `-z`, `+x`, `-x`, `+y`, `-y`, holding that board axis pointing straight
     up each time. Then `cal accel base done`.
   - `save`.
6. Type `status`. **Pass:** base IMU `OK`, bad reads not increasing.

## 5. Second MPU6500 (payload) alone

1. Disconnect the base sensor and wire only the payload sensor with **AD0 to 3V3**.
2. `i2c_scan` must show 0x69 with WHO_AM_I 0x70.
3. Repeat step 4 with `payload`.
4. Reconnect both. **Pass:** the scan shows 0x68 and 0x69, and `status` shows both IMUs `OK`.

**Sensor-failure check:** unplug one sensor's SDA while running. **Pass:** the console prints
`FAILED`. Plug it back in, and within about 1 s it returns to `OK`.

## 6. Sensor fusion

1. Type `stream on`. CSV lines `S,t,base_roll,base_pitch,...` print at 10 Hz, ready to paste into
   a spreadsheet.
2. Tilt each sensor to about 20° against a printed protractor.
   **Pass:** the angle agrees within about 1°, and there's no drift while it's held still for 60 s.
3. Mount both sensors in the gimbal. With the platform mechanically level, run `cal level payload`;
   with the base level, run `cal level base`. Then `save`.

## 7. Pitch and roll PID ✅ code ready, tuning pending

The PID code is ready and tested on the PC: anti-windup, no derivative kick, output limits.
Default gains are **0**, because they can only be tuned on the real mechanism (step 10).

## 8. Each SG90 alone (needs `SF_PINS_VERIFIED 1`)

1. Remove the horns, so the servo can turn freely without forcing the frame. Connect **one**
   servo to the external supply and its signal pin.
2. Type `servo arm`. The servo moves to neutral: it may jump once, because an SG90 can't report
   where it is.
3. Type `servo roll 20`, then `servo roll -20`, then `servo roll 0`. Movement is ramped.
   - Note which way it turns, and set `servo roll dir -1` if it turns the wrong way.
   - Measure the real angle with a protractor. If 20° isn't about 20°, correct the travel with
     `servo roll pulse <min> <max> <range>`. Start from `1000 2000 180` and widen only while the
     servo still moves freely without buzzing at the ends.
4. Fit the horn with the joint level at `servo roll 0`, then fine-tune with
   `servo roll neutral <deg>`.
5. Type `save`. **Pass:** smooth motion, no buzzing at rest, and the commanded angle matches the
   measured angle within about 2°.
6. Measure the supply current while it moves. Peaks show what the servo supply must handle.

## 9. Both servos together

Arm both servos and move each through ±40°.
**Pass:**
- Nothing in the gimbal hits anything.
- The ESP32 doesn't reset.
- The 5 V rail stays above 4.8 V during movement.

## 10. Basic stabilisation (feedback)

1. `mode feedback`, `target 0 0`.
2. Tune one axis at a time, raising each value slowly:
   - **KI first.** The SG90 is a position servo, so the integral builds up the needed angle.
     Start with `gain roll 0 0.5 0` and raise KI until a 10° base tilt is corrected within about
     1 s without overshoot.
   - **Then KP.** Add a little: `gain roll 0.1 <ki> 0`. Stop raising it at the first sign of
     oscillation, then halve it.
   - **KD** usually stays 0 with SG90s.
3. Log with `stream on` and keep the numbers you settle on.
4. Repeat for pitch, then `save`.

**Pass:** a 15° slow tilt leaves the platform within about 2°, with no sustained oscillation.

## 11. Base-side feed-forward

1. `mode feedforward`. The lower sensor now predicts the correction, and the PID trims the rest.
2. Compare it with step 10 for the same tilts.
   **Pass:** a smaller and faster error than feedback alone.
3. Check the fallbacks:
   - Disconnect the payload sensor: it shows `payload IMU unusable: feed-forward only`.
   - Disconnect the base sensor: it shows `base IMU unusable: feedback only`.

## 12. Identify and integrate the TFT

1. Read the module's label or listing for its supply and logic voltage, and photograph both sides.
2. Wire its SPI lines, including SDO/MISO, fill in the pins at the top of `tools/display_probe`,
   and run it. Keep the raw ID bytes.
3. If it has touch, look for a capacitive touch address with `tools/i2c_scan`, or use the probe's
   touch-CS test for an SPI touch chip.
4. Once the controller is known, add a driver class implementing `IDisplay` / `ITouch` in
   `src/ui/`, select it in `sf_config.h`, and fill in the TFT pins.

## 13. Touchscreen dashboard

Build it on `UiSnapshot`, which already carries:
- mode
- both IMU health states
- base and payload angles
- target
- joint commands
- armed state
- pin-verification state

## 14. Telemetry and digital twin

Add a telemetry module that speaks the twin's JSON protocol v1. Its reference is
`D:\NoGyro_Twin_App\firmware\starforge5_esp32s3`, over USB serial and WebSocket.

## 15. Complete system test

Run the full stand test with the tilts used in the digital twin (20° roll, 20° pitch, both
combined, circle, and the sensor-failure cases). Record the results as **measured**, alongside the
simulated values.
