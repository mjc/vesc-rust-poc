# Rust VESC package flow

Run `cargo vescpkg init my-package` to create a standalone Rust package. Use
`cargo vescpkg init --list-templates` to see the available starter templates.
From the generated directory, `cargo vescpkg build` selects that package
and produces the STM32 archive. Use `-p` to select a member of a workspace.

## Write and test a message handler

The starter calls `handle_message` in `src/app.rs` for each incoming message.
Return the bytes you want to send back, or `None` to send nothing. Each
reply can contain up to 511 bytes.

```rust
pub fn handle_message(message: &[u8]) -> Option<&[u8]> {
    match message {
        b"ping" => Some(b"pong"),
        b"" => None,
        other => Some(other),
    }
}
```

Try `cargo run -- ping` and `cargo run -- hello` on your computer. Add a
case and a unit test in the same file, then run `cargo test`. These commands
exercise your function without starting firmware or driving a motor.

Before making the archive, run `cargo vescpkg doctor` to check the build
tools. Run `cargo vescpkg build` to compile and package the app. The command
prints the archive path and does not install it.

Use `cargo vescpkg check --size` to include a native size report with package
checks. `cargo vescpkg preview --overwrite` regenerates existing settings
preview files, and `cargo vescpkg simulate --list-scenarios` lists the
available host inputs, including `thermal-throttle` and `regen-braking`.
Simulation can write a multi-series HTML report with `--html`.

Use `cargo vescpkg simulate --set field=value` to override a configuration
field for a host run. Add `--compare-set field=value` to compare a second
configuration against the first on the same app. These host-only overrides use
`VescConfig::set_field_str` through `run_simulation_cli_with_config::<App>()`
and add no ARM32 flash cost.

## Simulate a stateful app

From the SDK repository root, create a monitor that compares motor
electrical speed with a configurable threshold.

```console
$ cargo vescpkg init my-monitor --template monitor --sdk-path .
$ cd my-monitor
$ cargo run -- -30 0 NaN
ERPM magnitude: above threshold
ERPM magnitude: at or below threshold
ERPM magnitude: unknown
$ cargo test
```

Each number supplies one speed in electrical revolutions per minute.
A negative value represents reverse motion. `NaN` simulates a missing
reading. The monitor compares the absolute value with a default threshold
of 1 ERPM. A reading below the threshold can still mean the wheel is turning.
To work out wheel RPM, divide ERPM by the motor pole-pair count and then
by the number of motor revolutions per wheel revolution.

Edit the `VescApp` implementation in `src/app.rs`. The SDK calls `start`
once to create the app, `update` to deliver readings, `on_message` for
incoming messages, and `stop` before releasing the installed state.
Only `start` is required. The generated firmware adapter connects these
methods to the controller.

To test the app at a particular point in time, set the readings and advance
the simulator's clock. The default update interval is 100 milliseconds.

```rust
let mut app = AppSimulator::<Monitor>::new();
app.set_inputs(AppInputs { erpm: Some(1200.0), ..Default::default() });
app.advance_ms(99);
assert_eq!(app.message(b"status"), Some(&b"unknown"[..]));
app.advance_ms(1);
assert_eq!(app.message(b"status"), Some(&b"above threshold"[..]));
```

For one update per sample, call `app.step(inputs)`. You can also supply
`input_voltage` in volts and `pitch_radians` in radians. Each field is
optional. Both the simulator and the controller treat non-finite values as
missing. On hardware, pitch is unavailable until the IMU is ready.

The simulator runs your logic without sleeping. It doesn't model motor
physics, thread timing or the electrical behavior of the controller.
On hardware the SDK waits `UPDATE_INTERVAL_MS` before each update, then
reads the sensors and runs your code. Keep handlers short because messages
and updates share exclusive access to your app. Use `cargo vescpkg build`
to compile and audit the same app for STM32. `cargo vescpkg check` performs
host and ARM compilation checks for a package without assembling the final
archive.

## Define settings in Rust

From the generated monitor, run `cargo run -- --threshold 1000 900 -1000 1200`.
Only the last sample exceeds the threshold. Try `--threshold 60001` to see
the validation error.

The monitor enables the SDK's `config-derive` feature. Its `src/app.rs`
declares the threshold once.

```rust
#[derive(vescpkg_rs::VescConfig)]
pub struct Preferences {
    #[vesc(default = 1, min = 0, max = 60000, label = "ERPM threshold", unit = "ERPM")]
    pub threshold: u16,
}
```

The derive supplies `Default`, checks inclusive bounds and generates the
compressed XML and binary format a VESC client uses. Numeric fields can be
`u8`, `u16`, `i32` or `f32`. A `bool` only needs a default, such as
`#[vesc(default = true)]`. Labels and units are optional. The controller
packet has room for 510 bytes including the four-byte signature. Changing
the name, type or order of fields can invalidate saved records.

The app holds `settings: vescpkg_rs::Settings<Preferences>`. Initialize it
with `Default::default()` and read `self.settings.threshold` in `update`.
The adapter in `src/firmware.rs` connects that field to the controller
callbacks and simulator.

```rust
vescpkg_rs::vesc_app!(
    Package,
    state = crate::app::Monitor,
    config = (settings, crate::app::Preferences),
    library
);
```

In a test, change the threshold with `configure`. A rejected update leaves the
previous settings active. To simulate a restart, save the record and load it
into a fresh simulator.

```rust
use vescpkg_rs::{AppSimulator, Settings};

let mut app = AppSimulator::<Monitor>::new();
let mut preferences = Preferences::default();
preferences.threshold = 1000;
app.configure(preferences).unwrap();
let mut record = [0; Settings::<Preferences>::STORAGE_LEN];
app.settings().save_into(&mut record).unwrap();

let mut restarted = AppSimulator::<Monitor>::new();
restarted.settings_mut().load_from(&record).unwrap();
assert_eq!(restarted.settings().threshold, 1000);
```

### Choose when to save on hardware

The monitor keeps changes in RAM. If your package owns a range in firmware
NVM, reserve `Settings::<Preferences>::STORAGE_LEN` bytes there. Implement
`VescApp::load_settings` to call `self.settings.load_at(nvm, offset)` before
callbacks start. If the read fails or the record has a bad checksum, the
existing values stay in place.

The optional `VescApp::save_settings` hook runs after callbacks and workers
drain, including during startup rollback. Call `self.settings.save_at(nvm,
offset)` only for an intentional save when your application knows writing is
safe. A failed write can invalidate the previous record. The SDK never picks
an address or starts a write for you.

## Add firmware features

When using the SDK from this checkout, `vescpkg_rs::vesc_app!(Package,
app::handle_message)` supplies the stateless firmware adapter. Projects
pinned to the earlier SDK use an explicit adapter with the same behavior.
Neither form requires changes to `src/app.rs`.

For custom threading or additional callbacks, use `vesc_package!` to install
state and register typed handlers. List any required subsystems before the state initializer. The
SDK checks them before starting the package and reports the first missing
firmware entry. See the [startup examples](../crates/vescpkg-rs/tests/startup.rs)
for configuration, app data, IMU callbacks and retry after failed startup.

Use `AppDataPacket::be_reader` or `le_reader` to read numbers from a message
and `AppDataReply::write_be` or `write_le` to encode a reply. Propagate
writer errors with `?` so a message that does not fit stays unsent.
Use `NvmEffects::region` to give a component relative access to a bounded
range of nonvolatile storage. Its offsets start at zero and a write that
crosses the end fails before reaching firmware.

## Package inputs

Each package owns:

- one Rust binary or static-library payload;
- `[package.metadata.vescpkg]` metadata;
- a small build script using `vescpkg-build-support`; and
- a recursive `package/` asset tree.

When working against the local SDK, a build script can return asset and linker
errors directly to Cargo.

```rust
fn main() -> std::io::Result<()> {
    vescpkg_build_support::try_build_current_package()
}
```

The starter uses `build_current_package()` for compatibility with its pinned
SDK revision. Both entry points prepare the same assets and linker arguments.

The reserved `src/package_lib.bin` archive path is always supplied by the
compiled native payload. Metadata may set the display name and fullscreen-QML
policy; if `package/pkgdesc.qml` declares the same policy, the values must
agree.

The [package UI and asset authoring reference](package-ui.md) documents the
QML, LispBM, description, descriptor, and default-generation contracts.

For application code, typed readings, message schemas, simulation, and managed
storage, see the [SDK application guide](sdk-application-guide.md).

## Build pipeline

```console
cargo run -p cargo-vescpkg -- build -p float-out-boy
```

The command:

1. resolves the selected package with `cargo metadata`;
2. runs one target Cargo build with JSON diagnostics;
3. selects exactly one final binary or static-library artifact;
4. performs the package's final ARM link when the input is a static library;
5. checks the ELF machine, layout, load range, relocation safety, and size;
6. converts the linked ELF to the flat native payload;
7. stages package assets under Cargo's target directory;
8. assembles the `.vescpkg`; and
9. decodes the result through the same reader used by installation.

The build never writes generated assets into the source tree and never invokes
Make, VESC Tool, another source checkout, or a package-specific host process.
Its outputs remain inside the ignored Cargo target tree.

## Device boundary

`deploy` is build plus install. `package-install` begins at an existing archive.
Both validate the complete package before opening BLE, then stop LispBM,
replace package data, restore QML/native assets, and restart the installed
program. `loopback` and `control-loop` are separate probes of already installed
packages.

The full command list, selectors, side-effect classifications, and mutation
warnings live in the
[`cargo vescpkg` command reference](cargo-vescpkg-command.md).

Inspect a built archive with `cargo vescpkg inspect <archive.vescpkg>`; add
`--json` for machine-readable output. The report includes package name,
description size, Lisp and native payload sizes, and QML UI size and fullscreen
metadata.

## Repository checks

```console
cargo xtask check
cargo xtask check-full
```

`cargo xtask check` covers formatting, host and target checks, lints, tests, and
documentation. `cargo xtask check-full` adds representative ARM ELF and package
assembly gates. Hardware-in-the-loop deployment is separate because a green
host/package build cannot establish BLE, firmware, or physical-controller
behavior.
