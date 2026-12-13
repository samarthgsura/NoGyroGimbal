# NoGyroGimbal

Low-cost 3D-printed roll/pitch servo gimbal for the No-Gyro Spacecraft project. ESP32-S3 + MPU6500 IMU + MG90S servos hold the payload at a taught angle using PID control. Includes a browser simulator with 10 verification tests and a live digital twin over Web Serial. Measured on the bench: within 0.06° of target with the base still.

![Render of the gimbal](docs/images/gimbal_hero.png)

## What's in this repository

| Folder | Contents |
|---|---|
| [`firmware/feedback_only/`](firmware/feedback_only) | **The firmware running on the gimbal.** Payload-IMU feedback, PID per axis, teach/save, JSON telemetry |
| [`firmware/STARFORGE_full/`](firmware/STARFORGE_full) | Earlier modular firmware for a two-IMU design (base and payload), with host-side unit tests. Not yet run on hardware |
| [`firmware/tools/`](firmware/tools) | Bring-up sketches: I²C scan, MPU check, pin finder, display probe |
| [`sim/`](sim) | Software-in-the-loop simulator and **live digital twin** (`starforge_sil.html`) |
| [`cad/STL/`](cad/STL) | Printable parts |
| [`cad/STEP/`](cad/STEP) | The same parts for editing in other CAD software, plus assembly references |
| [`cad/src/`](cad/src) | Parametric build123d source (text-to-cad) |
| [`cad/PDF/`](cad/PDF) | Engineering drawings |
| [`docs/`](docs) | Circuit diagram and images |

## Hardware

| Qty | Part | Role |
|---|---|---|
| 1 | ESP32-S3 N16R8 dev board | Sensor fusion, control, settings in flash |
| 1 | MPU6500 IMU breakout | Measures the payload's angle (mounted on the platform) |
| 2 | MG90S servo | Roll and pitch actuators |
| 1 | 5 V supply, 2 A or more | Servo power (separate from the ESP32) |
| 1 | 470–1000 µF capacitor, 10 V or more | Across the servo supply rail |
| – | Printed parts, M3 bolts and nuts | Frame (see [`cad/README.txt`](cad/README.txt) for the full hardware list) |
| 1 | 6 mm 650 nm laser module (optional) | Pointing indicator on the payload |

## Wiring

![Circuit diagram](docs/circuit_diagram.png)

| From | To |
|---|---|
| MPU6500 VCC / GND | ESP32 3V3 / GND |
| MPU6500 SDA / SCL | **GPIO 6 / GPIO 7** (I²C, 100 kHz, address 0x68) |
| Roll servo signal | **GPIO 4** (50 Hz PWM) |
| Pitch servo signal | **GPIO 5** (50 Hz PWM) |
| Servo red / brown | External 5 V + / − |
| External supply − | ESP32 GND (common ground) |

**Never power the servos from the ESP32's 3.3 V pin.** Join the grounds, and don't connect the external 5 V to the ESP32 while USB is plugged in.

## Firmware: flash and run

1. Arduino IDE with the **esp32 core 3.0.7**. Board: *ESP32S3 Dev Module*, Flash Size 16 MB, PSRAM *OPI PSRAM*, Partition Scheme *16M Flash (3MB APP/9.9MB FATFS)*.
2. Open `firmware/feedback_only/feedback_only.ino` and upload.
3. Open a serial monitor at **115200** baud. The board starts in **config mode**, with the servos disarmed.

Bench workflow:

```
arm        servos on, centred
test       direction test: finds which servo moves which axis, and which way
           (position the platform by hand, or with: jog r 2 / jog p -1)
teach      take the current angle as the target
save       store zero, target, direction test and gains in flash
run        hold the target with feedback
stop       stop feedback
```

Other commands: `disarm`, `sweep`, `calibrate`, `zero`, `clearzero`, `level`, `kp X` / `ki X` / `kd X`, `config`, `status`, `stream 1` (JSON telemetry at 20 Hz), `reset`.

Control loop: complementary filter (α 0.98) → error against the taught target → PID per axis with anti-windup (Kp 0.3, Ki 2.0, Kd 0) → 25°/s slew limit and ±40° travel → servo.

## Simulator and live digital twin

Open [`sim/starforge_sil.html`](sim/starforge_sil.html) in **Chrome or Edge**. It runs from the file, with no server.

- **Simulation:** a 500 Hz plant model of the gimbal, sensor fault injection, and 10 verification tests (`node sim/tests/run_tests.js`).
- **Live hardware:** click *Live hardware*, choose the board's COM port, and the 3D twin moves with the real gimbal from its 20 Hz telemetry. You can arm, test, teach, jog, tune gains and export CSV from the page. Close any other serial monitor first, because only one program can use the port.

In live mode the payload attitude is **measured**. The joint angles are the **commanded** servo positions, because MG90S servos report no position. The base attitude is **inferred** from both.

Rebuild after editing `sim/src/`: `cd sim && node build.js`.

![Simulator](docs/images/simulator.png)

## Printing

Parts are modelled in print orientation and need no supports. Suggested settings: PLA or PETG, 0.4 mm nozzle, 0.2 mm layers, 3 walls, 25–30 % infill. The base plate needs a 200 × 150 mm bed. Print `cad/STL/_revD_extras/00_FIT_TEST_print_first.stl` first to check servo fit. Assembly steps are in [`cad/README.txt`](cad/README.txt) and [`cad/README_revD.txt`](cad/README_revD.txt).

![Exploded view](docs/images/exploded_view.png)

## Results

| Result | Value | Source |
|---|---|---|
| Roll hold, 10 s, base still | within 0.06° of target (+1.28° to +1.31°, target +1.34°) | Measured |
| Pitch hold, 10 s, base still | within 0.01° of target (−8.43° to −8.45°, target −8.44°) | Measured |
| Disturbance rejection | 7.0° RMS base motion reduced to 0.2° (about 97 %) | Simulated only |

## Known limits

- MG90S servos have no position feedback. Their deadband makes roll creep slowly toward the target.
- Moving the pitch servo also changes roll. The IMU is probably rotated about 30° on the platform.
- There's no base IMU in this build, so disturbance rejection hasn't been measured on hardware yet.
