# STARFORGE wiring plan (draft, pending board verification)

This plan fixes **what connects to what**. It does **not** yet fix GPIO numbers: the exact
ESP32-S3 N16R8 development board has not been identified, and boards with this module do not
share one layout. GPIO values in the tables are **candidates** that are free of boot, USB, flash
and PSRAM duties on every ESP32-S3 N16R8 module (section 4). They become final only after the
checks in section 5. Until then `SF_PINS_VERIFIED` stays `0` and the firmware sends no servo
pulses and starts no display.

| Mark | Meaning |
|---|---|
| **candidate** | Datasheet-safe starting value, not yet checked on your board |
| **TBD** | Unknown until a part is identified, left unassigned (`-1`) in `sf_config.h` |

## 1. Power distribution

```
 USB (laptop) ── 5 V ──> ESP32-S3 board ── 3V3 pin ──┬──> base MPU6500 VCC
                                                     └──> payload MPU6500 VCC

 External 5 V supply (2 A or more) ──+──> servo rail + ──┬──> roll SG90 red
                                     │                   └──> pitch SG90 red
                                 470-1000 uF capacitor (stripe to -)
                                     │
 Servo supply − ─────────────────────┴──> COMMON GROUND <── ESP32 GND, both MPU6500 GND,
                                                            both SG90 brown, TFT GND

 TFT module power: TBD (read the module's label / listing first, section 3.4)
```

Rules:

1. **Never** power the servos from the ESP32's 3.3 V pin, and do not run them from the board's
   5 V pin either. Each SG90 can draw several hundred mA when it starts or stalls, which resets
   the ESP32.
2. **Join the grounds.** The servo signal is measured against ground, so the servo supply's −
   must connect to the ESP32's GND.
3. **Don't connect the external 5 V to the ESP32's 5 V pin while USB is plugged in.** Two supplies
   would then push against each other. Keep them separate; join only the grounds.
4. **Capacitor:** put 470–1000 µF (10 V or higher) across the servo rail, close to the servo
   connectors.
5. **Supply rating:** 5 V and 2 A or more. SG90 stall currents differ between sellers. 3 A gives
   more margin. Measure the real current with a meter during step 9 of `BRINGUP.md`.
6. **MPU6500 boards** take very little current from 3.3 V. Check that your breakout accepts
   3.3 V on VCC (most do). Never feed 5 V into a pin the ESP32 reads.

## 2. Signal connections

### 2.1 Base MPU6500 (lower, on the base plate)

| MPU6500 board pin | Connects to | GPIO |
|---|---|---|
| VCC | ESP32 3V3 | – |
| GND | common ground | – |
| SCL | I2C bus 0 SCL | **candidate 9** |
| SDA | I2C bus 0 SDA | **candidate 8** |
| AD0 / SA0 | GND (address 0x68) | – |
| NCS (if present) | 3V3 if the sensor is not found (keeps it in I2C mode) | – |
| INT, FSYNC, EDA, ECL | not connected | – |

### 2.2 Payload MPU6500 (upper, on the platform)

The same as 2.1, except **AD0 to 3V3** (address 0x69). Both sensors share SDA and SCL.

- **Wire routing:** this cable runs through two moving joints. Use thin, flexible wire with
  slack, because a stiff cable pulls on the platform.
- **Long wires:** if they're over about 30 cm and you see read errors, set `SF_I2C0_HZ` to 100000.
- **Separate buses:** to give each sensor its own bus, set the `SF_I2C1_*` pins and
  `SF_IMU_PAYLOAD_BUS 1`.

### 2.3 SG90 servos

| Servo wire | Roll servo (right post) | Pitch servo (roll frame) |
|---|---|---|
| Brown (GND) | common ground | common ground |
| Red (+5 V) | servo rail + | servo rail + |
| Orange (signal) | **candidate GPIO 4** | **candidate GPIO 5** |

The ESP32 drives the signal at 3.3 V, which SG90 servos normally accept. Confirm this on the
bench in `BRINGUP.md` step 8.

### 2.4 TPM408-2.8 TFT and touch

The display controller, touch controller, supply voltage and pin header are **not yet
identified**. Expected SPI display lines, with names that vary by module:

| Module pin (typical names) | Connects to | GPIO |
|---|---|---|
| VCC | TBD: 3.3 V or 5 V, from the module's label | – |
| GND | common ground | – |
| CS | SPI CS | **candidate 10** |
| SCK / CLK | SPI SCK | **candidate 12** |
| SDI / MOSI / "SDA" | SPI MOSI | **candidate 11** |
| SDO / MISO | SPI MISO (needed for `display_probe`) | **candidate 13** |
| DC / RS / A0 | data/command | TBD |
| RESET / RST | reset | TBD |
| LED / BL | backlight | TBD (its current decides whether it needs a transistor) |

Touch lines depend on the touch controller:
- **SPI type:** T_CS, T_CLK, T_DIN, T_DO, T_IRQ
- **I2C type:** SDA, SCL, INT, RST, which could share I2C bus 0 if its address doesn't clash
  with 0x68 or 0x69

All touch pins are TBD.

**Before connecting the TFT:** read the supply voltage and the logic-level note from the module's
label or listing. If its data-out line (SDO/MISO) can output 5 V, it must not go straight to an
ESP32 pin.

## 3. Wiring summary (candidates)

| Function | GPIO (candidate) | Why this pin |
|---|---|---|
| I2C0 SDA | 8 | Arduino-ESP32 core default `SDA` for ESP32-S3 |
| I2C0 SCL | 9 | Arduino-ESP32 core default `SCL` for ESP32-S3 |
| Roll servo | 4 | General-purpose pin, no boot role |
| Pitch servo | 5 | General-purpose pin, no boot role |
| TFT CS / MOSI / SCK / MISO | 10 / 11 / 12 / 13 | Core default `SS/MOSI/SCK/MISO` for ESP32-S3 |
| TFT DC, RST, BL, touch | TBD | Chosen from the free list in section 4 once the module is identified |

## 4. ESP32-S3 N16R8 GPIO rules (datasheet facts)

| GPIO | Status on an N16R8 module | Source |
|---|---|---|
| 26–32 | Used by the SPI flash/PSRAM: not usable (not broken out on most boards) | ESP32-S3 datasheet |
| 33–37 | Octal PSRAM on R8 parts (at least 35, 36, 37): not usable | ESP32-S3-WROOM-1 datasheet |
| 0, 3, 45, 46 | Strapping pins (boot mode, JTAG, flash voltage): avoid | ESP32-S3 datasheet |
| 19, 20 | USB D− / D+: avoid (native USB) | ESP32-S3 datasheet |
| 43, 44 | UART0 TX / RX: on many boards these go to the USB-serial chip, so avoid | ESP32-S3 datasheet |
| 38 or 48 | Often wired to an on-board RGB LED, depending on the board: check yours | board-dependent |
| 39–42 | Usable; JTAG by default, which is fine when JTAG isn't used | ESP32-S3 datasheet |
| 1, 2, 4–18, 21, 47 | General purpose | ESP32-S3 datasheet |

## 5. Verification checklist (required before `SF_PINS_VERIFIED 1`)

1. **Identify the board.** Write down its name or marking, take a clear photo of both sides, and
   note how many USB ports it has and how they're labelled ("USB" means native; "COM" or "UART"
   means a USB-serial chip).
2. **Check every candidate pin with `tools/pin_identify`.** For GPIO 4, 5, 8 and 9 (and later the
   TFT pins), confirm with an LED or meter that the header pin you plan to use really is that
   GPIO. Correct `sf_config.h` if a label differs.
3. **I2C:** wire both MPU6500 boards. `tools/i2c_scan` must list **0x68 and 0x69**, each with
   WHO_AM_I **0x70**. If an ID differs, stop and report the value: it's a different chip.
4. **Servo signal pins:** with no servo connected, flash STARFORGE. A meter between GPIO 4/5 and
   GND must read about 0 V (the pins are left untouched while unverified).
5. **Power:** measure the external supply at the servo rail (4.8–6.0 V), confirm the grounds are
   joined, and confirm that nothing connects the external 5 V to the ESP32's 5 V pin.
6. Set `#define SF_PINS_VERIFIED 1` in `src/config/sf_config.h`, rebuild and flash.

The final wiring diagram is drawn only after these checks, with the confirmed GPIOs and the
identified TFT.
