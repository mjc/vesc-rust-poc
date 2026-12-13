# `cargo vescpkg` command reference

`cargo-vescpkg` builds, installs, and probes Rust VESC packages. Run it from the
repository root in the development environment described by the root README:

```console
cargo run -p cargo-vescpkg -- --help
```

The command does not require or invoke VESC Tool. Device operations use the
VESC BLE UART or USB serial transport directly.
Run `cargo vescpkg --version` to see the CLI version and the SDK pin used by
newly generated projects.

## Device selection

Every device command accepts the same selectors:

- no selector: use the first discovered peripheral advertising the VESC BLE
  UART service or one of the loopback compatibility names;
- `--device <name>`: require a case-insensitive BLE local-name match;
- `--address <address>`: require a case-insensitive address match;
- `--usb`: auto-detect an attached USB VESC serial port;
- `--port <path>`: open the specified serial device path directly (for example
  `/dev/cu.usbmodem303` or `/dev/ttyACM0`).

`--address` wins when paired with `--device`. `--usb` and `--port` conflict
with each other and with `--device` and `--address`. Prefer an explicit
selector whenever more than one controller is nearby.

## Command inventory

The classification names the most important controller-side boundary:

- **read-only** queries firmware or a running package without changing
  controller state;
- **package-mutating** installs, replaces, or erases controller package data;
- **firmware-config-mutating** changes live or stored firmware configuration;
- **physical-output** asks the installed package to produce a bounded physical
  effect without changing stored configuration;
- **package-specific** sends a protocol understood only by a particular
  installed package. Its payload determines whether it reads or mutates.

This table is checked against the live Clap subcommand list by a unit test.

| Command | Classification | What it does |
| --- | --- | --- |
| `doctor` | host only | Check the Rust target and ARM build tools |
| `setup` | host only | Check build tools and optionally install the Rust target with `--install-rust-target` |
| `check` | host only | Run host tests, build the selected ARM target, and audit its ELF |
| `init` | host only | Create a standalone Rust package for STM32 in a new or empty directory |
| `upgrade` | host only | Update the generated Git SDK pins in the current manifest, or use `--revision` to choose a pin explicitly |
| `simulate` | host only | Run one of five built-in scenarios or replay CSV (`timestamp_ms,erpm,input_voltage,pitch_radians`); `--samples`/`--interval-ms` set sample count and pace, `--compare` runs a second package, `--set field=value` overrides config, `--compare-set field=value` compares a second config on the same app, and `--html` saves a multi-series HTML report |
| `preview` | host only; runs package code | Run the opted-in package executable to generate a VESC QML settings panel and interactive HTML preview; `--qml-output package/ui.qml` writes the panel to the package asset path for the next build, `--messages-output package/messages.js` writes a QML message bundle; `--overwrite`/`-f` replaces existing output files |
| `inspect` | host only | Inspect a `.vescpkg` package name, description size, Lisp/native payload sizes, and QML UI size/fullscreen metadata; `--json` emits machine-readable output |
| `build` | read-only on the controller; host output only | Build, link, validate, and assemble one Cargo package below `target/vescpkg/` |
| `contract` | host only | Show the package contract embedded in an ARM ELF with `contract show <ELF>`; `--json` emits the complete contract as JSON |
| `elf-audit` | read-only on the controller; host check only | Audit an ARM ELF32 package binary for loader/writable sections, relocations, `.got`, and native stack call-chain budgets (requires `arm-none-eabi-objdump` on `PATH`). Package mode (`-p`) scans forbidden builtin symbols only when the package sets `audit-builtins = true` in metadata (a passing `-p` run does not verify builtins otherwise); `--elf` scans builtins by default unless `--no-builtins` is passed (`--no-builtins` disables only the builtin symbol scan) |
| `size-report` | read-only on the controller; host output only | Report native payload, `.vescpkg` archive, ELF section, symbol-category, double soft-float call-path, and thread-entry child sizes, with optional comparison against a supplied upstream `.vescpkg` archive |
| `package-pack` | read-only on the controller; host output only | Pack an external `pkgdesc.qml` descriptor and its Lisp, QML, markdown, and native assets into a `.vescpkg` archive |
| `audio-beep` | physical-output, package-specific | Ask the installed loopback package for one fixed, short FOC-audio beep and validate its typed response |
| `loopback` | read-only, package-specific | Probe the installed loopback package and validate its response sequence |
| `custom-app-data` | package-specific | Send decimal payload bytes to the installed package and wait for app-data |
| `custom-config` | read-only | Fetch custom-config index 0 as raw bytes |
| `firmware-values` | read-only | Read odometer and uptime from selective setup values |
| `firmware-imu` | read-only or firmware-config-mutating | Read IMU gains, update them live, or update and store them |
| `fob-log` | read-only, package-specific | Capture bounded Float Out Boy command 31 responses to stdout or a host CSV file |
| `fob-trail-config` | read-only or package-config-mutating | Read or update Trail Feel companion config (`SetTrailConfig` saves to EEPROM when stopped) |
| `fob-trail-log` | read-only, package-specific | Poll `TrailSessionInfo` and bounded `TrailTelemetry` frames into a decoded host CSV file |
| `fob-trail-dump` | package-specific | Arm `TrailTuning` (Profile `1`, `--arm`, with optional `--decimation` and `--start`) CCM recorder, or download retained `TrailTuning` samples to CSV |
| `fob-contact-log` | read-only, package-specific | Poll `TrailSessionInfo` and command `48` `TrailContactTelemetry` frames into CSV with an episode summary (works without CCM); streams and flushes each row incrementally, and can be scored offline with `cargo xtask fob-contact-score` |
| `fob-contact-dump` | package-specific | Select `TrailContactInput` (Profile `2`) with optional trigger flags/holdoff, or download 54-byte CCM samples to `.ccm` or CSV (requires firmware CCM bit `31`) |
| `lisp-stats` | read-only | Read LispBM CPU, heap, memory, stack, and result statistics |
| `qml-read` | read-only | Read `COMM_FW_VERSION` QML/`hwConfCrc` metadata and `COMM_GET_QML_UI_APP`, verify `qUncompress`, and optionally dump (`-o`) or compare (`--vescpkg`) |
| `control-loop` | read-only, package-specific | Probe the no-actuation control-loop package and report progress/timing |
| `control-loop-deploy` | package-mutating | Build and install a package, then run the control-loop probe |
| `package-install` | package-mutating | Decode, validate, and install an existing `.vescpkg` file |
| `erase-package` | package-mutating | Stop and erase installed package data |
| `deploy` | package-mutating | Build the selected Cargo package and install the resulting artifact |

## Create a package

Install the subcommand with `cargo install --locked --path crates/cargo-vescpkg`
from the workspace root. The [development environment](../README.md#nix-development-environment)
supplies the Rust ARM target, GNU Arm toolchain, libclang for bindgen, and
`rust-objcopy` for extracting the payload.

```console
cargo vescpkg init my-package
cd my-package
cargo run -- ping
cargo test
cargo vescpkg doctor
cargo vescpkg build
```

`init [PATH]` defaults to the current directory. Use a new or empty directory.
The directory name supplies the Cargo package name unless you pass `--name`.
Pass `--sdk-path /path/to/vesc-rust-poc` to use a local SDK checkout in place
of the pinned Git dependencies. The monitor template also uses the pinned Git
SDK by default.

Run `cargo vescpkg init --list-templates` to list templates without creating
project files. `starter` includes host tests and a message handler. `monitor`
and `dashboard` include host tests, settings, typed context, messaging, a
simulator, and a settings preview.

The default `--template starter` generates a message handler. For a periodic
app with a desktop simulator, use `--template monitor`. See the
[monitor walkthrough](package-flow.md#simulate-a-stateful-app).

Edit `src/app.rs` to change the reply. The starter responds to `ping` with
`pong` and echoes other nonempty messages. Run `cargo run -- ping` to try it
without hardware. Run `cargo test` to check the examples in that file.

The generated `src/firmware.rs` connects the same handler to firmware.
`Cargo.toml` holds the package name and version. The loader lives in
`package/code.lisp`. The starter supplies the build script and
linker configuration.

## Check the build tools

Run `cargo vescpkg setup` to check the Rust target, ARM linker and binary tools.
It reports installation guidance and returns a nonzero status if a required
tool is missing. Add `--install-rust-target` to explicitly ask rustup to install
the Rust target. `cargo vescpkg doctor` performs the same checks without
installation.

## Check a package

Run host tests, compile the ARM target, and audit the resulting ELF without
building a `.vescpkg` archive:

```console
cargo vescpkg check
cargo vescpkg check -p vesc-example-loopback --features telemetry
cargo vescpkg check --manifest-path path/to/Cargo.toml --skip-host-tests
cargo vescpkg check --size
```

`-p, --package` selects a workspace member; a sole package is discovered
automatically. `--manifest-path` selects another Cargo manifest. `--target`
defaults to `thumbv7em-none-eabihf`, `--profile` defaults to `release`, and
`--features` forwards the feature list to both Cargo steps. Use
`--skip-host-tests` to run only the ARM build and ELF audit. Missing ARM target
or linker tools are reported with a pointer to `cargo vescpkg setup`.

Pass `--size` to include the native ELF and archive size report after a
successful check.

## Show an ELF package contract

Use `cargo vescpkg contract show <ELF>` to read the contract metadata embedded
in an ARM ELF. Add `--json` to emit the complete contract as JSON.

Run `cargo vescpkg upgrade` in a generated project to update its SDK Git pins
to the revision used by the installed `cargo-vescpkg`. The command updates
only the two generated SDK dependencies and recognizes the previous starter
pin. For another revision, pass `--revision <40-hex-revision>`; local SDK paths
are left unchanged.

The default Git revision also needs libclang for firmware builds. Use the
development environment or point `LIBCLANG_PATH` at the directory containing
the shared library. With `--sdk-path` pointing to this checkout, the SDK
ships the bindings and only the SDK maintenance tests require libclang.

## Preview settings

Mark a derived settings type with `#[vesc(preview = true)]`, then run
`cargo vescpkg preview` to execute the package's host binary and generate a QML
panel plus interactive HTML preview. Use `--qml-output` and `--html-output` to
choose output paths. Existing files are preserved by default; pass `--overwrite`
or `-f` to replace them.

For message schemas, expose generated codecs from the package host runner with
`run_message_bundle_cli(&[Msg::QML_JS, ...])`, then write them into the asset
tree with `cargo vescpkg preview --messages-output package/messages.js`.

## Simulate a package

`cargo vescpkg simulate --list-scenarios` lists the built-in scenarios:
`hill-climb`, `low-battery`, `missing-sensors`, `thermal-throttle`, and
`regen-braking`. `--scenario` runs one, while `--replay` accepts recorded CSV
samples. Use `--compare <manifest>` to run a second package against the same
inputs. `--html <path>` writes a standalone report with separate series for
package telemetry and comparison outputs.

Pass `--set field=value` to override a `VescConfig` field for the host run.
`--compare-set field=value` runs the same app with a second config and reports
output differences. The host-only `VescConfig::set_field_str` helper and
`run_simulation_cli_with_config::<App>()` runner support these overrides;
they add no ARM32 flash cost.

## Host-only build

```console
cargo run -p cargo-vescpkg -- build -p vesc-example-loopback
```

Build options:

- `-p, --package <package>` selects a workspace member. A standalone package can omit it.
- `--manifest-path <path>` selects another Cargo manifest;
- `--target <triple>` defaults to `thumbv7em-none-eabihf`;
- `--profile <name>` defaults to `release`;
- `--features <list>` forwards Cargo's feature list unchanged;
- `--compression <zopfli|fast>` selects Zopfli (`zopfli`, default) or fast level-9 `flate2` (`fast`) zlib compression for `.vescpkg` archives.

When a compiler-generated lookup table prevents the loader from relocating
a package, the build retries once with jump tables disabled on supported
compilers (Rust 1.93 and newer). The retry runs the full audit again. On
older compilers, write each reply inside its match arm to avoid a table
of pointers to static strings.

The build consumes Cargo metadata and compiler-artifact JSON, links a single
binary or static-library payload, rejects unsupported absolute data
relocations, flattens the ARM ELF, stages the complete `package/` asset tree,
and validates the assembled archive. It writes only Cargo target output.

To inspect native ELF and `.vescpkg` sizes for a built Cargo package (pass `--build` to build first, `--compare <path>` to diff against a captured upstream `.vescpkg`, `--compression <zopfli|fast>` for `--build` and QML `qCompress` measurement, or `--json` for machine-readable output):

```console
cargo run -p cargo-vescpkg -- size-report -p float-out-boy --build
cargo run -p cargo-vescpkg -- size-report -p float-out-boy --compare upstream-refloat.vescpkg
cargo vescpkg inspect target/vescpkg/example.vescpkg --json
```

`cargo vescpkg inspect <archive.vescpkg> [--json]` reports the package name,
description size, Lisp and native payload sizes, and QML UI size and fullscreen
metadata.

To assemble an existing external `pkgdesc.qml` tree without Cargo metadata:

```console
cargo run -p cargo-vescpkg -- package-pack pkgdesc.qml
```

Pass `--reduce-lisp` to strip `;` comments and redundant whitespace from the
primary `pkgLisp` source and from UTF-8 imports declared with a `.lisp` or
`.lbm` extension before packing into the archive (non-UTF-8 payloads and
other declared extensions such as `.bin` are left unchanged, and string or
character literals are preserved). Pass `--compression fast` for rapid `flate2`
iteration instead of the default `zopfli` compression.

Declare `pkgName` and, unless you pass `--output <path>` (`-o`), `pkgOutput`.
The optional `pkgDescriptionMd`, `pkgLisp`, and `pkgQml` properties default to
empty strings. The archive needs a Lisp or QML payload. `pkgQmlIsFullscreen`
defaults to `false`.

Put each property on its own line. Use double-quoted strings without escape
sequences and the literals `true` or `false` for booleans. A trailing semicolon
and a `//` line comment are allowed.

Descriptor asset and output paths are relative to the directory containing
`pkgdesc.qml`. Lisp imports are searched first beside the Lisp source and then
beside `pkgdesc.qml`. These paths must resolve within the package directory.
An explicit output path can point elsewhere. Either form of output must be
separate from the descriptor and every asset used to build the archive.

## Read-only device queries

These commands require a reachable controller but do not change its package or
firmware configuration:

```console
cargo run -p cargo-vescpkg -- custom-config --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- firmware-values --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- firmware-imu --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- lisp-stats --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- qml-read --vescpkg target/vescpkg/Float-Out-Boy-0.1.0/Float-Out-Boy-0.1.0.vescpkg --device "Floatwheel PintV"
```

Package-specific read-only probes:

```console
cargo run -p cargo-vescpkg -- loopback --device "VESC BLE UART"
cargo run -p cargo-vescpkg -- control-loop --device "VESC BLE UART"
cargo run -p cargo-vescpkg -- fob-log
cargo run -p cargo-vescpkg -- fob-log target/fob.csv --samples 100 --interval-ms 100 --device "Floatwheel PintV"
```

`fob-log` opens one session, requests Float Out Boy realtime command 31 for
each sample, validates the package/command prefix, and writes host elapsed
milliseconds plus the complete response bytes as CSV (to stdout when no output
path is given, or to the specified file). It does not decode away unknown
future fields.

## Restrained audio probe

With the loopback package installed, `audio-beep` requests one 440 Hz,
50-millisecond FOC-audio beep at 0.5 V and requires the package to return a
typed `Played` result:

```console
$ cargo run -p cargo-vescpkg -- audio-beep --device "VESC BLE UART"
```

> **Warning:** This is physical motor output even though it does not issue a
> torque command. Restrain the controller, keep the wheel clear, and use the
> command only for the focused hardware check. The command does not install a
> package; install the loopback package first and restore the prior package
> afterward.

## Package-specific app-data

`custom-app-data` accepts one or more decimal bytes. Include the package ID and
command byte expected by the installed package:

```console
cargo run -p cargo-vescpkg -- custom-app-data 101,0,2,0 --device "Floatwheel PintV"
```

The example above is a read-only Float Out Boy info query. Other payloads can
change runtime tuning, persist configuration, control lights, or request motor
behavior.

> **Warning:** `custom-app-data` is package-specific and may mutate controller
> state. Inspect the installed package protocol before sending a payload.

Float Out Boy deliberately sends no app-data response for several successful
mutation commands, including runtime tune and config save/restore. This generic
command still waits for a response, so it can exit with a timeout after the
package consumed the mutation. A timeout alone proves neither success nor
failure. Use a documented readback, such as custom config, info, realtime, or
the package UI. See the
[Float Out Boy protocol](float-out-boy-protocol.md) for its response contract.

## Firmware IMU changes

Read current values by omitting mutation flags. Update the running firmware
configuration with:

```console
cargo run -p cargo-vescpkg -- firmware-imu --set-live 0.2 0.0 0.1 --device "Floatwheel PintV"
```

> **Warning:** `--set-live` changes the controller's live firmware IMU
> configuration. The values are not persisted without `--store`.

Persist the same change with:

```console
cargo run -p cargo-vescpkg -- firmware-imu --set-live 0.2 0.0 0.1 --store --device "Floatwheel PintV"
```

> **Warning:** `--store` writes the firmware application configuration. Back up
> the controller configuration and verify the intended gains before using it.

The command first reads the complete application configuration, replaces the
three IMU fields, writes the live or stored configuration through the matching
firmware command, then reads the values back.

## Install, deploy, and erase

Install an existing archive:

```console
cargo run -p cargo-vescpkg -- package-install target/vescpkg/Example.vescpkg --device "VESC BLE UART"
```

> **Warning:** `package-install` stops the running LispBM program and replaces
> package Lisp, QML, and native payload data.

Pass `--skip-qml` to `package-install`, `deploy`, or `control-loop-deploy` to
keep the QML App UI already stored on the controller instead of erasing and
re-uploading it (or erasing it during a Lisp-only package install). The installer
checks controller firmware metadata for QML App UI presence—not content
parity—before touching Lisp flash. Pass `--compression <zopfli|fast>` to
`package-install`, `deploy`, or `control-loop-deploy` to select Zopfli
(`zopfli`, default) or fast level-9 `flate2` (`fast`) compression for the
uploaded QML `qCompress` payload (and the built `.vescpkg` on deploy).

Build and install in one command:

```console
cargo run -p cargo-vescpkg -- deploy -p vesc-example-loopback --device "VESC BLE UART"
```

> **Warning:** `deploy` performs the same controller mutation as
> `package-install` after building the selected package.

Build, install, then run the no-actuation control-loop probe:

```console
cargo run -p cargo-vescpkg -- control-loop-deploy -p vesc-example-control-loop-smoke --device "VESC BLE UART"
```

> **Warning:** `control-loop-deploy` replaces the installed package before
> probing it.

Erase the installed package:

```console
cargo run -p cargo-vescpkg -- erase-package --device "VESC BLE UART"
```

> **Warning:** `erase-package` removes installed package Lisp/QML/native data.
> Its normal preflight identifies the firmware and stops LispBM first.

`--no-preflight` skips firmware identification and uses the short-timeout
best-effort stop path before erasing. Use it only to recover a controller whose
normal preflight cannot complete.

## Hardware-in-the-loop test

The ignored HIL profile exercises a real control-loop package over BLE:

```console
VESC_DEVICE="Floatwheel PintV" VESC_BLE_ADDR="AA:BB:CC:DD:EE:FF" cargo nextest run -p cargo-vescpkg --features hil --profile hil -- --ignored
```

It is intentionally outside the default workspace gate. Building a package or
passing host tests does not establish controller behavior.
