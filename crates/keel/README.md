# Keel development

Keel 0.1 reads a direct-drive board and calculates a diagnostic current prediction on each IMU callback. **Keel cannot drive the motor or balance the board. Do not ride with it installed.** It starts without calibration, creates no worker thread and discards its state on unload.

## Build and test

Run `cargo build --release` from the workspace root or from `crates/keel`. To build Keel alone from the root, run `cargo build --release -p keel`. The release build compiles the ARM payload, audits it and writes the installable archive to `vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg` under Cargo's target directory. The host executable is empty.

The project environment supplies the ARM toolchain and may override the target directory. From the workspace root, the following commands print the archive location and run the package checks. The UI tests need Qt Quick Controls and Qt Test, with `qmltestrunner` on the path.

```sh
cargo build --release
cargo metadata --format-version 1 --no-deps | python3 -c 'import json, sys; print(json.load(sys.stdin)["target_directory"] + "/vescpkg/Keel-0.1.0/Keel-0.1.0.vescpkg")'
cargo test -p keel-core -p keel
cargo run -p cargo-vescpkg -- size-report -p keel
QT_QUICK_CONTROLS_STYLE=Basic qmltestrunner -platform offscreen -import crates/keel/tests/imports -input crates/keel/tests
```

## App data, version 1

### Near-level prediction

Command `02` reads the most recent IMU callback result. Send it with `cargo run -p cargo-vescpkg -- custom-app-data 75,69,69,76,1,2 --device "VESC BLE UART"`. No polling is needed for the calculation to run.

The 40-byte little-endian reply begins with `KEEL`, version 1 and response code `83` (hex). Byte 6 gives the state. Byte 7 is reserved. Three u32 values at offsets 8, 12 and 16 give the callback count, sample clock tick and reply clock tick. Compare counts and ticks across replies to detect a stalled callback. Recalibration resets the snapshot.

State 1 contains five f32 values at offset 20, in order. They give the sample period in seconds, nose-down pitch in radians, nose-down pitch axis rate in rad/s, measured Iq in amps and predicted current in amps. For all other states the fields are zero. State 0 means waiting for a sample, 2 means the IMU is unavailable, 3 indicates a firmware fault and 4 indicates missing inputs or measurements outside the diagnostic range.

The calculation linearizes the first move of the host Predictive model around upright with a nominal 2 ms model step. Each sample assumes an empty command queue and zero surge and disturbance estimates. It uses instantaneous Iq in place of interval mean current. The pitch reference defaults to firmware zero until session calibration. The calculation accepts pitch and roll within 0.05 rad of level, pitch rate within 0.5 rad/s, Iq within 10 A and sample periods from 0.1 to 10 ms. These are diagnostic bounds. The package never sends the result to the motor.

### Status and calibration

Each frame starts with ASCII `KEEL`, version byte `01`, then a command byte. Multibyte fields use little-endian order. A status request ends with command `00`. Command `01` takes the eight calibration bytes below. The device replaces all four settings together or keeps the previous calibration. It ignores unknown commands, versions and incorrect lengths.

| Reply offset | Type | Meaning |
|---|---|---|
| 5 | u8 | Status `80`, applied `81`, rejected `82` (hex) |
| 6 | u8 | Waiting for IMU (0), raw (1), calibrated (2), firmware fault (3), unavailable reading (4) |
| 7 | u8 | Firmware fault code. Zero in state 3 means unknown fault |
| 8 | u16 | Loaded radius, 30–500 mm |
| 10 | u16 | Motor pole pairs, 1–128 |
| 12 | u16 | Torque constant, 1–5000 mN·m per amp of Iq |
| 14 | i16 | Level pitch, −300 to 300 tenths of a degree |
| 16 | u32 | Wrapping firmware clock ticks at the end of the read |
| 20 | 3 × f32 | Electrical RPM, Iq in A, firmware pitch in degrees |
| 32 | 3 × f32 | Wheel surface speed in m/s, estimated rim force in N, corrected pitch in degrees |

All replies are 44 bytes. An unset calibration occupies eight zero bytes. Raw readings are valid in states 1 and 2. Derived readings are valid only in state 2. Firmware getters run sequentially. The timestamp records when Keel read the values and cannot establish the age of the underlying sensor samples.
