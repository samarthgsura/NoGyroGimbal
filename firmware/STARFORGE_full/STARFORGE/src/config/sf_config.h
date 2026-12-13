// STARFORGE firmware - the ONE place for pins, addresses and hardware limits.
//
// Every value is marked:
//   [DATASHEET]  from a datasheet or the Arduino-ESP32 core
//   [CAD]        from the rev B CAD (D:/NoGyro_CAD)
//   [CANDIDATE]  a sensible starting value that is NOT yet verified on your board
//   [UNKNOWN]    not known yet: left unassigned (-1) on purpose
//
// See docs/WIRING_PLAN.md before changing or trusting any pin.
#pragma once
#include <stdint.h>

// ============================================================================ board and pin gate
// Board: "ESP32-S3 N16R8" development board (16 MB flash, 8 MB octal PSRAM). The exact board model
// and its silk-screen labels are NOT yet identified.
//
// SF_PINS_VERIFIED stays 0 until every check in docs/WIRING_PLAN.md section 5 has passed on YOUR
// board. While it is 0 the firmware reads sensors and runs the console, but it refuses to send
// any servo pulses or start a display driver.
#ifndef SF_PINS_VERIFIED
#define SF_PINS_VERIFIED 1   // unlocked 12 Dec 2026 for the assembled gimbal (MG90S on GPIO 4 / 5)
#endif

// ============================================================================ serial console
#define SF_SERIAL_BAUD 115200

// ============================================================================ I2C buses
// Bus 0 [CANDIDATE]: GPIO 8 / 9 are the Arduino-ESP32 core's default Wire pins for the ESP32-S3
// [DATASHEET: core variant pins_arduino.h]. Not yet checked against your board's labels.
#define SF_I2C0_SDA 8
#define SF_I2C0_SCL 18   // moved from GPIO 9 at the user's request (12 Dec 2026)
#define SF_I2C0_HZ 100000        // 100 kHz: the payload wires run through both joints; 400 kHz failed on the gimbal (12 Dec 2026)

// Bus 1 [CANDIDATE]: the payload sensor's own bus (chosen 12 Dec 2026). GPIO 10 / 11 are general
// purpose with no boot role on the ESP32-S3 [DATASHEET]. They are free because no TFT is fitted.
#define SF_I2C1_SDA 10
#define SF_I2C1_SCL 11
#define SF_I2C1_HZ 100000

// ============================================================================ MPU6050 sensors (2x)
// One sensor per bus: base on bus 0 (GPIO 8 / 9), payload on bus 1 (GPIO 10 / 11). Each is alone on
// its bus, so both use address 0x68: AD0 to GND (AD0 low = 0x68, AD0 high = 0x69 [DATASHEET]).
#define SF_IMU_BASE_BUS 0
#define SF_IMU_BASE_ADDR 0x68
#define SF_IMU_PAYLOAD_BUS 1
#define SF_IMU_PAYLOAD_ADDR 0x68

// WHO_AM_I register 0x75 reads 0x68 on a genuine MPU6050, whatever AD0 is [DATASHEET]. The driver
// also accepts the register-compatible IDs listed in mpu6500.h (MPU6500 0x70, clones 0x72 / 0x98).
// With SF_IMU_ALLOW_UNKNOWN_ID 0 any other ID is refused.
#define SF_IMU_EXPECTED_ID 0x68
#define SF_IMU_ALLOW_UNKNOWN_ID 0

// Board axes -> gimbal axes: signed index (1 = board X, 2 = board Y, 3 = board Z; minus = reversed).
// [CANDIDATE] assumes each board lies flat, chip up, X arrow toward the roll servo (+X), Y arrow
// toward the pitch servo (+Y). Check with the console command "imu" (docs/BRINGUP.md step 4).
#define SF_IMU_BASE_MAP {1, 2, 3}
#define SF_IMU_PAYLOAD_MAP {1, 2, 3}

// Sample and filter settings
#define SF_IMU_HZ 200                 // sensor read + fusion rate
#define SF_FUSION_ALPHA 0.98f         // complementary filter: weight of the gyro path
#define SF_ACCEL_TRUST_MIN_G 0.85f    // accel used for tilt only while |a| is near 1 g
#define SF_ACCEL_TRUST_MAX_G 1.15f

// Validity monitoring
#define SF_IMU_FAIL_LIMIT 5           // consecutive read failures -> FAILED
#define SF_IMU_STALE_MS 50            // no good sample for this long -> FAILED
#define SF_IMU_FROZEN_SAMPLES 40      // identical raw data this many times in a row -> FAILED
#define SF_IMU_RETRY_MS 1000          // re-initialise a FAILED sensor this often
#define SF_IMU_ID_CHECK_MS 2000       // re-read WHO_AM_I this often

// Calibration
#define SF_CAL_SAMPLES 600            // samples per calibration step (~3 s at 200 Hz)
#define SF_CAL_GYRO_MAX_STD_DPS 0.6f  // reject gyro calibration if the sensor moved
#define SF_CAL_ACCEL_MAX_STD_G 0.02f  // reject an accel position if the sensor moved

// ============================================================================ MG90S servos (metal gear)
// Positional MG90S. Pins [CANDIDATE]: GPIO 4 / 5 are general-purpose pins with no boot role on the
// ESP32-S3 [DATASHEET]. Not yet checked against your board's labels.
#define SF_SERVO_ROLL_PIN 4
#define SF_SERVO_PITCH_PIN 5

#define SF_SERVO_FREQ_HZ 50           // standard analogue-servo frame rate. Do NOT raise for SG90.
#define SF_SERVO_RES_BITS 14          // LEDC resolution: 20 ms / 16384 = 1.22 us per step
#define SF_SERVO_UPDATE_HZ 50         // command updates; the control maths may run faster

// Pulse limits [CANDIDATE]: SG90 data sheets differ (often 500-2400 us or 1000-2000 us for less
// travel). Start narrow and widen only after the travel test in docs/BRINGUP.md step 8.
// MG90S [CANDIDATE]: the usual seller figure is 500-2400 us for about 180 deg. Inside the +/-40 deg
// joint limit this outputs only about 1030-1870 us. Re-measure with the travel test.
#define SF_SERVO_MIN_US 500
#define SF_SERVO_MAX_US 2400
#define SF_SERVO_RANGE_DEG 180.0f     // servo degrees spanned by MIN_US..MAX_US (re-measure!)
#define SF_SERVO_HARD_MIN_US 500      // never output outside this window, whatever the settings
#define SF_SERVO_HARD_MAX_US 2500

// Neutral and direction per servo (runtime adjustable, saved in flash).
#define SF_ROLL_NEUTRAL_DEG 90.0f
#define SF_ROLL_DIR 1
#define SF_PITCH_NEUTRAL_DEG 90.0f
#define SF_PITCH_DIR 1

// Mechanical joint limits [CAD]: the rev B gimbal is clash-free to +/-40 deg on both axes.
#define SF_JOINT_LIMIT_DEG 40.0f

// Smooth motion
#define SF_SERVO_START_SLEW_DPS 30.0f // slow ramp right after arming
#define SF_SERVO_START_RAMP_MS 3000
#define SF_SERVO_SLEW_DPS 300.0f      // normal limit (an SG90 is roughly 0.1 s / 60 deg unloaded)

// ============================================================================ stabiliser
#define SF_CONTROL_HZ 200
// Gains start at ZERO on purpose: they must be tuned on the real hardware (docs/BRINGUP.md
// step 10). Values are runtime adjustable with the "gain" command and saved in flash.
#define SF_DEFAULT_KP 0.0f
#define SF_DEFAULT_KI 0.0f
#define SF_DEFAULT_KD 0.0f
#define SF_PID_I_LIMIT_DEG 15.0f      // integral contribution limit
#define SF_PID_D_TAU_S 0.02f          // derivative low-pass time constant
#define SF_TARGET_LIMIT_DEG 30.0f     // largest platform target the console accepts

// ============================================================================ display (TPM408-2.8)
// Controller and touch controller are [UNKNOWN]. Only the "none" driver exists until they are
// identified with tools/display_probe (docs/BRINGUP.md step 12).
#define SF_DISPLAY_NONE 0
#define SF_DISPLAY_DRIVER SF_DISPLAY_NONE

#define SF_TOUCH_NONE 0
#define SF_TOUCH_DRIVER SF_TOUCH_NONE

// SPI bus for the TFT [CANDIDATE]: GPIO 10/11/12/13 = the core's default SPI SS/MOSI/SCK/MISO for
// the ESP32-S3 [DATASHEET: core variant pins_arduino.h]. Control lines are [UNKNOWN] until the
// module's pin header is identified.
#define SF_TFT_SCK 12
#define SF_TFT_MOSI 11
#define SF_TFT_MISO 13
#define SF_TFT_CS 10
#define SF_TFT_DC -1
#define SF_TFT_RST -1
#define SF_TFT_BL -1
#define SF_TOUCH_CS -1
#define SF_TOUCH_IRQ -1

#define SF_UI_HZ 10
