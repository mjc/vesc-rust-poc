# Keel development

Keel 0.1 reads a direct-drive board on demand. **It has no balance controller. Do not ride with it installed.** The native package registers one app-data callback. It starts with no calibration, creates no worker thread and discards its state on unload.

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
