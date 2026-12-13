# vescpkg-rs

Unofficial Rust SDK and Cargo tooling for building native [VESC](https://vesc-project.com/) packages.

This workspace provides a `no_std` package-author API, raw firmware ABI bindings, shared protocol and unit types, build-script support, and a `cargo vescpkg` command that builds, assembles, installs, and probes `.vescpkg` artifacts.

The project is experimental, its APIs are not stable, and it is not affiliated with or endorsed by the VESC project.

## Nix development environment

Direnv loads the flake's Rust toolchain, ARM target, linker tools, and native
dependencies:

```console
$ direnv allow
```

All commands below assume that environment is active.

## Create a package

`cargo-vescpkg` is a host-side Cargo command. Install it from Git without
cloning the SDK checkout:

```console
$ cargo install --locked --git https://github.com/mjc/vesc-rust-poc.git cargo-vescpkg
```

If you already have this checkout, install the command from its local source
instead. Create a project and send it a message on your computer.

```console
$ cargo install --locked --path crates/cargo-vescpkg
$ cargo vescpkg init my-controller
$ cargo vescpkg init --list-templates
$ cd my-controller
$ cargo run -- ping
pong
$ cargo test
$ cargo vescpkg check
$ cargo vescpkg check --size
```

Open `src/app.rs` and change the reply from `pong` to something else. Run
`cargo run -- ping` again to see your change. The controller will call the
same Rust function. You can develop and test it without a connected device
or an ARM toolchain.

When you're ready to build the firmware package, check the build tools and
create the archive.

```console
$ cargo vescpkg setup
$ cargo vescpkg build
```

The build prints the path to the finished `.vescpkg`. It leaves the controller
untouched. The generated project pins a Git revision of the SDK. To develop
against this checkout, run `cargo vescpkg init my-controller --sdk-path .`
from the repository root. Run `cargo vescpkg upgrade` in the generated project
to update its SDK pins to the installed CLI's revision. Pass
`--revision <40-hex-revision>` to choose a specific revision.

## Simulate a controller

Generate the monitor to compare electrical RPM with a configurable threshold.
The [settings guide](docs/package-flow.md#define-settings-in-rust)
shows how to change the threshold and save a configuration.

```console
$ cargo vescpkg init my-monitor --template monitor
$ cd my-monitor
$ cargo run -- 1200 0 900
ERPM magnitude: above threshold
ERPM magnitude: at or below threshold
ERPM magnitude: above threshold
$ cargo test
$ cargo vescpkg build
```

Run the host preview with named scenarios or replay recorded samples. From the
SDK checkout, select the generated package manifest explicitly:

```console
$ cargo vescpkg simulate --manifest-path my-monitor/Cargo.toml --scenario hill-climb --samples 120 --interval-ms 50 --html ride.html
```

Tune host simulations without editing the app: pass `--set field=value` for a
configuration override and `--compare-set field=value` to compare a second
configuration on the same app. The host-only `VescConfig::set_field_str` and
`run_simulation_cli_with_config::<App>()` APIs add no ARM32 flash cost.

Use `--replay samples.csv` instead of `--scenario` to replay a CSV with columns
`timestamp_ms,erpm,input_voltage,pitch_radians`. `--compare other-package/Cargo.toml`
runs a second package with the same inputs.

For a settings type marked with `#[vesc(preview = true)]`, run
`cargo vescpkg preview --manifest-path my-monitor/Cargo.toml` to generate a QML
panel and an interactive HTML preview. This command runs the package's host
executable. Pass `--qml-output my-monitor/package/ui.qml` to put the generated
panel where the next package build will include it. Existing output files are
left untouched; choose new paths to regenerate previews.

The dashboard template demonstrates grouped typed readings, named telemetry
and events, typed routed messages, a choice setting with numeric step metadata,
settings preview metadata, and simulation:

```console
$ cargo vescpkg init my-dashboard --template dashboard
$ cd my-dashboard
$ cargo test
$ cargo vescpkg check
$ cargo vescpkg preview --qml-output package/ui.qml --overwrite
$ cargo vescpkg simulate --scenario hill-climb --samples 40
$ cargo vescpkg simulate --list-scenarios
$ cargo vescpkg build
```

The generated QML panel is included in the package build. The template leaves
settings changes in RAM and does not write NVM automatically.

`AppContext` groups readings through `motor()`, `battery()`, `imu()`,
`controller()`, and `control_inputs()`. `AppReadings` carries supported
telemetry, controller snapshots, sensor readings, and energy counters; its
clock exposes elapsed time and update `delta`. `vescpkg_rs::control` provides
no-allocation filters, limiters, hysteresis, debounce, and PID utilities.
`vescpkg_rs::ring_buffer` (also exported through `prelude`) provides
allocation-free `RingBuffer<T, N>` with eviction on push, oldest/latest access,
and chronological forward/reverse iteration. `MovingAverage<N>` provides
NaN-safe rolling mean, minimum, and maximum using hardware 32-bit math on ARM32.
`VescConfig` supports physical-unit fields and struct-level
`#[vesc(check = "...")]` cross-field validation. `publish_named` and
`notify_named` add stable output names. `AppSimulator` provides typed
`step_readings`, `step_with_readings`, `with_settings`, and
`send_message::<Req, Resp>` helpers. `MessageRouter` chains typed handlers,
and `render_qml_message_bundle` combines generated message codecs. The message
derive supports choices and physical unit fields; the config derive supports
numeric `step` and `decimals` metadata.

See the [package guide](docs/package-flow.md) for simulated inputs, the
[SDK application guide](docs/sdk-application-guide.md) for typed app APIs, and
[command reference](docs/cargo-vescpkg-command.md) for build options.

Inspect an archive with `cargo vescpkg inspect <archive.vescpkg>`; pass
`--json` for machine-readable output. The report includes package name,
description size, Lisp and native payload sizes, and QML UI size and fullscreen
metadata.

## Build Float Out Boy

[Float Out Boy](crates/float-out-boy/README.md) is a self-balancing skateboard
application ported from [Refloat](https://github.com/lukash/refloat). Select
its Cargo package by name from the workspace root.

```console
$ cargo run -p cargo-vescpkg -- build -p float-out-boy
```

The workspace shortcut is `cargo xtask package-only`.

## Workspace

| Path | Purpose |
| --- | --- |
| `crates/vescpkg-rs` | Target-side `no_std` SDK with lifecycle, firmware, GPIO, LispBM extension, app-data, allocation, and typed helper APIs |
| `crates/vescpkg-config-derive` | Generates VESC configuration XML, defaults, validation and codecs at compile time |
| `crates/vescpkg-rs-sys` | Raw `no_std` bindings to the VESC native-package firmware ABI |
| `crates/vescpkg-rs-units` | Reusable `no_std` physical-unit newtypes |
| `crates/vescpkg-build-support` | Shared Cargo build-script support for package assets and ARM linking |
| `crates/cargo-vescpkg` | Host-side `cargo vescpkg` build, install, deploy, erase, and probe commands |
| `crates/vesc-protocol` | Shared `no_std` framing, buffer, and smoke-test wire codecs used by host tools and package code |
| `crates/float-out-boy-protocol` | Shared `no_std` wire and companion-EEPROM codecs for Float Out Boy |
| `crates/float-out-boy` | Float Out Boy firmware, tests, and VESC package assets |
| `crates/xtask` | Workspace check, ARM/ELF audit, packaging, and deploy task runner |
| `examples` | Buildable packages that exercise the SDK and packaging flow |

## Examples

- `alloc-smoke` proves that Rust allocation can use the firmware allocator.
- `control-loop-smoke` exercises a no-actuation periodic thread and shared state.
- `loopback` is a small optional BLE loopback demo package.

## Device commands

The [`cargo vescpkg` command reference](docs/cargo-vescpkg-command.md) lists
every device command, BLE selector, controller-side effect, and mutation
warning. Device operations use the VESC BLE UART transport directly.

## Development

```console
$ cargo xtask check
$ cargo xtask check-full
```

More detail is available in the documentation for the
[workspace layout](docs/workspace-layout.md),
[package build flow](docs/package-flow.md),
[SDK application development](docs/sdk-application-guide.md),
[package UI and assets](docs/package-ui.md),
[`cargo vescpkg` command](docs/cargo-vescpkg-command.md), and
[SDK capabilities](docs/sdk-compatibility.md).
