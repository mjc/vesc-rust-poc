# Keel

Keel is a VESC direct-drive balance package. The release build produces `Keel-0.1.0.vescpkg` for installation on a compatible VESC.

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

The package registers the `keel` VESC terminal command for device-side status. It also registers the `ext-keel-bms` LispBM extension used to check BMS state before balancing.
