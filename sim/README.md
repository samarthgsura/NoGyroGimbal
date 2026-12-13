# STARFORGE SIL simulator (rev B hardware)

`starforge_sil.html` is a single self-contained file: open it in any browser (double-click). It needs an
internet connection only for the IBM Plex fonts (Google Fonts) and three.js (cdnjs). Without three.js the 3D view
shows a notice and everything else still works. The simulation and the part meshes are inline.

**Everything it shows is simulated.** The geometry and the mass properties come from the rev B CAD. The
servo, linkage and sensor constants are datasheet-order or estimated values, not measurements of the
printed gimbal. Replace them with measured values after hardware bring-up (`src/engine.js`, `CFG`). Four
of them also have sliders under "Plant estimates".

## Taken from the rev B CAD (D:\NoGyro_CAD, gimbal.py + stand.py)

- **Parts.** The 3D view draws all 16 parts as assembled on the pole stand: about 22k triangles,
  0.1 mm quantised.
- **Joint order.** The outer roll frame turns about X and the inner pitch yoke about Y. The payload attitude
  is R_base·Rx(roll)·Ry(pitch), and both axes pass through the pivot at (0, 0, 72) mm.
- **Base and limits.** The base sits on the stand's ball at (0, 10, −29) mm with a 31° tilt stop. The
  joints are limited to ±40°.
- **Moving bodies.** Mass and inertia come from the solids: pitch 22.1 g and 7.6e-6 kg·m², roll 61.5 g and
  6.9e-5 kg·m². PLA is taken at 0.91 g/cm³ effective, for 40 % infill. Bought parts use estimated masses.
- **Payload IMU.** It sits on the pitch-yoke plate, 20.5 mm toward +X of the pivot and 5.2 mm below it.

## Estimated (not in the CAD, not measured)

- **SG90 servo.** 500 dps, a 147 N·mm stall torque line, an internal position loop at 33 /s, 30,000 dps²
  acceleration, a 50 Hz latch and an 18 ms delay.
- **Linkage.** Horn and frame compliance of k = 2.8 N·m/rad and ζ = 0.3.
- **Base IMU position.** Assumed at (40, 61, 1.5) mm in the electronics tray, because it is not placed in
  the CAD.

## Files

| File | What it is |
|---|---|
| `starforge_sil.html` | The built simulator (generated; do not edit by hand) |
| `src/engine.js` | Engine, no DOM. It models the 3D nested-joint plant, virtual MPU6500s (with DLPF) and SG90s (with the torque limit), plus fusion, PID, IK feed-forward, the state machine and Tests 1-10 |
| `src/meshes.js` | The CAD part meshes: `export_parts.py` (run with `cad run`) writes `simmesh/*.stl`, then `mkmesh.py` encodes them |
| `src/engine_v1_decoupled.js` | The first, small-angle decoupled engine, kept for reference |
| `src/ui.html` | Ground-control interface; `build.js` inlines the meshes and the engine into it |
| `build.js` | `node build.js` writes `starforge_sil.html` |
| `tests/run_tests.js` | `node tests/run_tests.js` runs Tests 1-10 headless, plus a determinism check |
| `tests/check_kinematics.js` | IK round trip through R_base·Rx·Ry, and the IMU reading and gravity torques at rest |

## Verified (in Node 22 and headless Edge)

- **Tests 1-10 pass** (10/10), in about 0.7 s, and the same seed gives bit-identical results. The
  in-browser suite gives the same 10/10. It always runs on the default plant, whatever the sliders say.
- **IK round trip.** The worst error is 1.8e-14°. A still, level payload IMU reads (0, 0, 1) g.
- **Planted faults.** Each one makes at least one test fail:

  | Planted fault | Tests that fail |
  |---|---|
  | Feed-forward gain 0 | T4, T5, T9, T10 |
  | 1 s stale-data timeout | T6 |
  | No anti-windup or saturation | T7 |
  | Lever-arm compensation off | T10 |

- **Tabs.** All three tabs load without script errors, and the 3D view renders.

## Findings worth carrying to the firmware (simulation only, check on hardware)

1. **Lever-arm compensation is the biggest single gain.** The stand ball is 101 mm below the pivot, so
   rocking the base accelerates the payload sideways, and the accelerometer reads that as tilt.
   - The fix subtracts the pivot's acceleration, worked out from the base gyro (rate and its derivative)
     and the CAD lever arm.
   - It cut the endurance estimate error from 1.63° to 0.66° RMS.
   - The fusion also ignores the payload accelerometer while the base turns faster than 60 dps.
2. **Feed-forward rate gain.** Krate near 0.06 s (about the servo's total lag) works best. The old default
   of 0.028 is too low.
3. **Servo load.** The peak roll load was 66 N·mm in the endurance run, about 45 % of SG90 stall. Pitch stays
   near 6 N·mm. When level, gravity loads roll with 6.3 N·mm.
4. **Corrections to the first model.** Two of its findings did not survive the rev B model. The servo's
   proportional position loop and the MPU's 41 Hz DLPF remove the ringing that had caused them:
   - ±500 dps no longer clips. ±1000 dps is still the safer setting (GYRO_CONFIG 0x10, 32.8 LSB/dps).
   - Kd 0.004 no longer makes the loop hunt. Starting real tuning at Kd = 0 is still sensible.

## Test criteria changed from the original spec (disclosed)

- **Test 10** checks drift and divergence: estimate RMS under 1°, not growing, peaks under 3°. It does not
  use a 1° worst case, because impulses on the compliant linkage briefly fool the accelerometer.
- **Test 7** compares the integrator against a fixed 40° spec clamp, not against the config value.
- **Joint stops** are ±40° (the printed frames), not the spec's ±45°.

`?warm=N` (pre-run N seconds) and `?autorun` (run the suite on load) are for local debugging.

## Live hardware mode (added 13 Dec 2026)

The header switch **Simulation / Live hardware** connects the page to the real gimbal over Web Serial (Chrome or
Edge; the file can be opened straight from disk). The board must run `tools/feedback_only` (it answers `stream 1`
with JSON telemetry at 20 Hz). Only one program can hold the port: close the Arduino Serial Monitor and
`live_monitor.ps1` first.

| What the page shows | Source |
|---|---|
| Payload pitch and roll, raw accel and gyro, chip ID, zero offsets | **Measured** by the payload IMU (MPU6500 on GPIO 6/7) |
| Servo command and slew-limited output | What the ESP32 sends; an MG90S reports **no position** |
| Twin joint angles | Those commands, mapped through the direction test (axis and sign) |
| Base attitude, disturbance rejection | **Inferred**: payload attitude x (Rx(roll joint)·Ry(pitch joint))^T. No base IMU is fitted |

The hardware panel sends the firmware's own commands (arm, disarm, sweep, test, zero, teach, save, level, jog,
run, stop, gains, and a free console). Export CSV writes the live buffer, marked as real data. The page
re-asks for the stream if no data arrives for 3 s, and reopens the port by itself when a dropped USB link comes back.
Verified headless with a fake serial port (all panels fill, commands go out, no script errors) and against the board
on COM5 (JSON received). The verification tests still run on the simulated plant only.
