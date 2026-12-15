# Keel

Keel is a VESC direct-drive balance package. The release build produces `Keel-0.1.0.vescpkg` for installation on a compatible VESC.

Keel starts armed in Ride mode on every load. It waits for clear pads and a stable mount before commanding the motor. A dismount releases output but leaves Ride armed. Closing the panel does not disarm the board.

## Build and checks

Run these commands from the workspace root. The release build creates the package archive under Cargo's target directory. UI tests require `qmltestrunner`, Qt Quick Controls, and Qt Test.

```sh
cargo build --release -p keel
cargo test -p keel -p keel-core
QT_QUICK_CONTROLS_STYLE=Basic qmltestrunner -platform offscreen -import crates/keel/tests/imports -input crates/keel/tests/tst_panel.qml
```

## Configuration and VESC Tool

The package stores its settings in a versioned `KL02` EEPROM image. Its custom configuration XML defines the fields shown by VESC Tool. Configuration changes are validated before they replace the saved settings.

## App data and trace capture

The `KEEL\x02` app-data protocol provides status and diagnostics, balance controls, settings access, and CCM trace capture. Trace data can be downloaded to a CSV file with the `keel trace` command in `cargo-vescpkg`. Use `cargo run -p cargo-vescpkg -- keel --help` and `cargo run -p cargo-vescpkg -- keel trace --help` for available options.

The VESC terminal command `keel status` reports two peak durations in microseconds since package startup. `max_callback_us` covers the IMU handler from before the first state lock through publication or rejection. `max_work_us` covers the worker's controller calculation. Both use the firmware timer. The callback measurement excludes the firmware wrapper and final unlock.

The `ext-keel-bms` LispBM extension supplies battery telemetry to Keel.

## Replay and resource checks

Run the registered callbacks and worker against simulated firmware from the workspace root. The replay checks engagement, warnings, missed samples, delayed telemetry, output limits and teardown. The host timing sample uses the host clock and fake firmware calls. Measure the controller separately with `keel status`.

```sh
cargo test --locked -p keel --lib tests::replay -- --nocapture
VESCPKG_REPORT_STACK=1 cargo run --locked -p cargo-vescpkg -- size-report -p keel --build
```

Set `KEEL_PRINT_REPLAY=1` for the ordered event trace. Stack estimates cover package call chains visible in the ARM disassembly. Indirect firmware calls can consume additional stack.
