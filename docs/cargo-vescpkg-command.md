# `cargo vescpkg` command reference

`cargo-vescpkg` builds, installs, and probes Rust VESC packages. Run it from the
repository root in the development environment described by the root README:

```console
cargo run -p cargo-vescpkg -- --help
```

The command does not require or invoke VESC Tool. Device operations use the
VESC BLE UART or USB serial transport directly.

## Device selection

Every device command accepts the same selectors:

- no selector: use the first discovered peripheral advertising the VESC BLE
  UART service or one of the loopback compatibility names;
- `--device-profile <name-or-id>`: resolve a saved user-owned profile from
  `VESCPKG_PROFILES_PATH` or `~/.config/vescpkg/profiles.json` to its explicit
  BLE or USB serial target before opening a session;
- `--device <name>`: require a case-insensitive BLE local-name match;
- `--address <address>`: require a case-insensitive address match;
- `--device <name> --address <address>`: require both the case-insensitive
  BLE local-name and address to match;
- `--usb`: auto-detect an attached USB VESC serial port;
- `--port <path>`: open the specified serial device path directly (for example
  `/dev/cu.usbmodem303` or `/dev/ttyACM0`);
- `--can-id <0..=254>`: forward commands through the selected bridge controller
  to unicast CAN node ID `0` through `254` (also accepted on
  `cargo vescpkg device profile add <name> ... --can-id <ID>`).

`--device` and `--address` can be combined to disambiguate devices that share a
name. `--device-profile`, `--usb`, and `--port` conflict with each other and
with either BLE selector. Prefer an explicit selector or saved profile whenever
more than one controller is nearby.

## CAN-target routing and bus scan

Pass `--can-id <0..=254>` on any device-targeting command to reach a controller
behind the directly connected BLE or USB bridge, or record `--can-id <ID>` in a
saved profile with `cargo vescpkg device profile add <name> ... --can-id <ID>`.

```console
cargo run -p cargo-vescpkg -- device can scan --usb
cargo run -p cargo-vescpkg -- device can scan --usb --json
cargo run -p cargo-vescpkg -- device firmware identity --usb --can-id 2
cargo run -p cargo-vescpkg -- device profile add rear-vesc --usb --can-id 2
```

`device can scan` sends `COMM_PING_CAN` (opcode `62`) directly to the bridge
controller to list responding CAN node IDs in wire order (`--json` emits
structured output). Because discovery is a local bridge operation, `device can
scan` rejects `--can-id`.

CAN forwarding enforces these wire and routing boundaries:

- **Unicast only**: CAN ID `255` (broadcast) is rejected.
- **Single hop only**: nested CAN-over-CAN targets are rejected (combining
  `--can-id` with a `--device-profile` that already defines a CAN node fails
  before opening a session).
- **Forwarding header and payload caps**: `COMM_FORWARD_CAN` (opcode `34`)
  prepends a 2-byte `[34, can_id]` header inside the 512-byte CAN reassembly
  buffer, capping forwarded inner packets at 510 bytes (including the inner
  command byte) and package upload chunks over CAN at 505 bytes (down from
  507 bytes on a direct link).
- **Unwrapped replies**: only outgoing requests carry the `[34, can_id]`
  header; replies return unwrapped on the bridge link.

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
| `check` | read-only on the controller; host validation and output only | Run the package build pipeline, including native compilation, ELF audits, asset assembly, and archive validation; print the generated archive path |
| `doctor` | read-only host diagnostics | Verify host `rustc`, `cargo`, `thumbv7em-none-eabihf` target stdlib, `arm-none-eabi-*` tools, and discovered `vescpkg-*` companions on `PATH`; use `--json` for structured output |
| `extensions` | read-only host diagnostics | List `vescpkg-*` companions found on `PATH`, including the active executable, shadowed copies, and non-executable files; use `--json` for structured output |
| `scan` | read-only | Discover nearby VESC BLE and USB serial devices; defaults to a 3-second scan and supports human, JSON, and JSONL output. `--probe-firmware` opts into connecting to every discovered device to query firmware identity |
| `build` | read-only on the controller; host output only | Build, link, validate, and assemble one Cargo package below `target/vescpkg/` |
| `elf-audit` | read-only on the controller; host check only | Alias: `audit`. Audit an ARM ELF32 package binary for loader/writable sections, relocations, `.got`, forbidden builtin symbols, and native stack call-chain budgets (requires `arm-none-eabi-objdump` on `PATH`). Builtin and strict writable/GOT checks are enabled by default in both package mode (`-p`) and `--elf` mode; packages may explicitly opt out with `audit-builtins = false` in `[package.metadata.vescpkg]`, or callers may pass `--no-builtins` to skip only the builtin symbol scan |
| `size-report` | read-only on the controller; host output only | Alias: `size`. Report native payload, `.vescpkg` archive, ELF section, symbol-category, double soft-float call-path, and thread-entry child sizes, with optional comparison against a supplied upstream `.vescpkg` archive |
| `watch` | host build; package-mutating only with `--auto-install` | Build and validate on startup and after package input changes; install each successful archive only when explicitly enabled |
| `inspect` | read-only on the controller; host validation only | Validate a `.vescpkg` archive and summarize its name, description, Lisp payload size, and QML metadata; use `--json` for structured output |
| `new` | host-only | Create a standalone `#![forbid(unsafe_code)]`, panic-free native Rust VESC package from a built-in template (`--template minimal\|monitor\|worker`) using `--sdk-path` or `--sdk-git` (`--sdk-rev`/`--sdk-branch`/`--sdk-tag`), including `.cargo/config.toml` and host `FirmwareTest` coverage |
| `init` | host-only | Add a Rust VESC package scaffold (`--template minimal\|monitor\|worker`) to an existing directory without overwriting files |
| `package-pack` | read-only on the controller; host output only | Pack an external `pkgdesc.qml` descriptor and its Lisp, QML, markdown, and native assets into a `.vescpkg` archive |
| `audio-beep` | physical-output, package-specific | Ask the installed loopback package for one fixed, short FOC-audio beep and validate its typed response |
| `loopback` | read-only, package-specific | Probe the installed loopback package and validate its response sequence |
| `device message app-data` | package-specific | Send package-defined decimal bytes to the installed package app-data handler; payload meaning and side effects depend on that package |
| `device message raw` | raw firmware protocol | Send one explicit VESC command with decimal payload bytes and wait for a selected reply command; effects depend on firmware and are never retried |
| `custom-app-data` | compatibility alias | Same installed-package app-data exchange as `device message app-data` |
| `custom-config` | compatibility alias | Same raw custom-config read as `device config custom read`, retaining its existing flags |
| `firmware-values` | compatibility alias | Same odometer and uptime read as `device firmware values`, retaining its existing flags |
| `motion-log` | read-only | Record paired firmware IMU and setup replies in a new CSV file |
| `device` | device operations | Group generic CAN, firmware, config, message, monitor, profile, and QML operations; `device firmware` reads identity, setup values, and Lisp stats, with CAN scan, config, package-message, read-only monitor streaming, saved profile, and QML commands in their own namespaces |
| `device can scan` | read-only | Query the directly connected bridge controller with `COMM_PING_CAN` (opcode `62`) and report responding CAN node IDs (`--json` for structured output); rejects `--can-id` |
| `device monitor` | read-only | Poll selective firmware setup values (`COMM_GET_VALUES_SETUP_SELECTIVE`) at `--interval-ms` (`50–60000`, default `250`) and stream bus voltage, motor/input current, duty, ERPM, speed, fault code, controller ID, odometer, and uptime as `--format table\|jsonl\|csv` to stdout or a new `--output` file |
| `device profile add` | host-only | Persist a named VESC device profile with a stable UUID, explicit BLE or USB serial route, and optional `--can-id <ID>` |
| `device profile rename` | host-only | Rename a saved device profile by name or stable UUID while preserving its identity and default flag |
| `device profile remove` | host-only | Remove a saved device profile by name or stable UUID |
| `device profile list` | host-only | List all saved device profiles from the user-owned store (`--json` for structured output) |
| `device profile show` | host-only | Show a single saved device profile by name or stable UUID (`--json` for structured output) |
| `device profile resolve` | host-only | Resolve a saved device profile to its target route without opening a session (`--check-path` validates saved serial paths) |
| `device firmware identity` | read-only | Read the connected controller's hardware name, firmware version, and controller UUID |
| `device firmware values` | read-only | Read odometer and uptime from selective firmware setup values |
| `device firmware lisp-stats` | read-only | Read LispBM CPU, heap, memory, stack, and result statistics |
| `device config appconf export` | read-only | Export live (`COMM_GET_APPCONF`, `17`) or firmware-default (`--default`, `COMM_GET_APPCONF_DEFAULT`, `18`) `app_configuration` as schema-v1 JSON (`-o <PATH>` writes atomically) |
| `device config appconf inspect` | host-only | Inspect a saved `app_configuration` schema-v1 JSON document offline with optional `--filter` and `--json` |
| `device config appconf patch` | firmware-config-mutating (read-only with `--dry-run`) | Read live `app_configuration`, atomically apply `--set <FIELD=VALUE>` updates while preserving untouched and unknown wire bytes verbatim, and write via `--mode <live-only\|store-requested>` (supports `--dry-run`, `--save-expected <PATH>`, `--json`) |
| `device config appconf import` | firmware-config-mutating (read-only with `--dry-run`) | Validate an `app_configuration` schema-v1 JSON `<FILE>` against the connected controller and write via `--mode <live-only\|store-requested>` (supports `--dry-run`, `--json`) |
| `device config appconf verify-persistence` | read-only (reboots controller with `--reboot`) | Prove durable flash/EEPROM storage against `--expected <PATH>` via an independent post-reboot `COMM_GET_APPCONF` readback (`--reboot` with `--reconnect-delay-ms`, or `--post-reboot`; `--json` for structured output) |
| `device config imu` | read-only or firmware-config-mutating | Read IMU gains, update them in RAM, or request storage of the firmware app config |
| `device config custom read` | read-only | Fetch indexed raw custom-config bytes; print hex or atomically export the exact response bytes |
| `device qml read` | read-only | Read QML app metadata and bytes, verify decompression, and optionally dump or compare the UI |
| `firmware-imu` | compatibility alias | Same firmware IMU config operation in the existing flat command form |
| `lisp-stats` | compatibility alias | Same runtime-statistics query as `device firmware lisp-stats`, retaining its existing flags |
| `qml-read` | compatibility alias | Same QML inspection operation as `device qml read`, retaining its existing flags |
| `control-loop` | read-only, package-specific | Probe the no-actuation control-loop package and report progress/timing |
| `control-loop-deploy` | package-mutating | Build and install a package, then run the control-loop probe |
| `package-install` | package-mutating | Decode, validate, and install an existing `.vescpkg` file |
| `run` | package-mutating | Explicitly start or stop the installed LispBM package and require a positive firmware acknowledgement |
| `erase-package` | package-mutating | Stop and erase installed package data |
| `deploy` | package-mutating | Build the selected Cargo package and install the resulting artifact |

`extensions` lists companion executables named `vescpkg-<namespace>` on
`PATH`; pass `--json` for machine-readable output. An unknown single-word
namespace runs the matching executable with the remaining arguments. For
example, `cargo vescpkg sample --help` runs `vescpkg-sample --help`.

For compatibility with older command names, an unknown `<namespace>-<subcmd>`
command runs `vescpkg-<namespace> <subcmd> ...`. For example,
`cargo vescpkg sample-deploy --device board` runs
`vescpkg-sample deploy --device board`. If the companion is missing, the error
names the executable and explains that it must be installed or added to `PATH`.

Use `cargo vescpkg --local <namespace> <args...>` (also accepted after the
`vescpkg` shim) to build and run the workspace binary target named
`vescpkg-<namespace>`. `--local` requires a namespace and dispatches only to a
matching target in the current Cargo workspace.

## Host-only build

```console
cargo run -p cargo-vescpkg -- check -p vesc-example-loopback
cargo run -p cargo-vescpkg -- build -p vesc-example-loopback
cargo run -p cargo-vescpkg -- inspect target/vescpkg/vesc-example-loopback/vesc-example-loopback.vescpkg
cargo run -p cargo-vescpkg -- inspect target/vescpkg/vesc-example-loopback/vesc-example-loopback.vescpkg --json
cargo run -p cargo-vescpkg -- new sample-package
cargo run -p cargo-vescpkg -- init existing-package --name existing-package
```

`check` uses the same package selection and build options as `build`. It runs
the full artifact pipeline and writes the validated `.vescpkg` and staged
assets under Cargo's target directory, then prints the archive path.

`new` creates a new directory; `init` adds the scaffold to an existing directory and refuses to overwrite `Cargo.toml`, `build.rs`, `src/main.rs`, or `package/README.md`. Both commands use the SDK checkout that built `cargo-vescpkg` when available. Pass `--sdk-path <checkout>` when the checkout is elsewhere. The generated manifest uses relative path dependencies to that checkout and includes the release profile required by the VESC linker and flat-image audit.

Build options:

- `-p, --package <package>` is required;
- `--manifest-path <path>` selects another Cargo manifest;
- `--target <triple>` defaults to `thumbv7em-none-eabihf`;
- `--profile <name>` defaults to `release`;
- `--features <list>` forwards Cargo's feature list unchanged;
- `--compression <zopfli|fast>` selects Zopfli (`zopfli`, default) or fast level-9 `flate2` (`fast`) zlib compression for `.vescpkg` archives.

The build consumes Cargo metadata and compiler-artifact JSON, links a single
binary or static-library payload, rejects unsupported absolute data
relocations, flattens the ARM ELF, stages the complete `package/` asset tree,
and validates the assembled archive. It writes only Cargo target output.

To inspect native ELF and `.vescpkg` sizes for a built Cargo package (pass `--build` to build first, `--compare <path>` to diff against a captured upstream `.vescpkg`, `--compression <zopfli|fast>` for `--build` and QML `qCompress` measurement, or `--json` for machine-readable output):

```console
cargo run -p cargo-vescpkg -- size-report -p vesc-example-float-out-boy --build
cargo run -p cargo-vescpkg -- size-report -p vesc-example-float-out-boy --compare upstream-refloat.vescpkg
```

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

`cargo vescpkg scan` performs passive discovery by default. Pass
`--probe-firmware` to open each discovered device, query its firmware identity,
and disconnect. Probe failures leave the discovered device in the output and
include the failing stage and detail. The probe can add connection and firmware
response time to the scan, so use it when identity data is needed.

```console
cargo vescpkg scan --probe-firmware --format json
```

```console
cargo run -p cargo-vescpkg -- custom-config --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- custom-config --index 2 --output config-2.bin --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- firmware-values --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- device firmware identity --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- device firmware values --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- motion-log --device "Floatwheel PintV" --samples 100 --output motion.csv
cargo run -p cargo-vescpkg -- firmware-imu --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- lisp-stats --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- device firmware lisp-stats --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- device config custom read --index 2 --output config-2.bin --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- device qml read --vescpkg target/vescpkg/Float-Out-Boy-0.1.0/Float-Out-Boy-0.1.0.vescpkg --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- qml-read --vescpkg target/vescpkg/Float-Out-Boy-0.1.0/Float-Out-Boy-0.1.0.vescpkg --device "Floatwheel PintV"
```

`device firmware identity` reads firmware identity from the selected device.
`scan --probe-firmware` remains available to enrich discovery results for every
discovered device. `firmware-values` and `lisp-stats` remain compatibility
aliases for the grouped setup-values and Lisp stats commands.

`device qml read` groups the existing read-only QML inspection under the device
command. `qml-read` remains a compatibility alias with the same flags and
behavior.

`device config custom read` reads the firmware response for the selected index.
The existing `custom-config` command remains a compatibility alias. Without
`--output`, it prints the bytes in hex; `-o, --output <PATH>` writes the
response bytes unchanged and atomically replaces an existing destination.
Replacement applies to the destination path itself, so a symbolic link there
is replaced rather than writing through to its target. The command only reads
configuration bytes and makes no claim about active RAM state or persistent
storage.

`motion-log` requires a new output path and accepts 1 to 65,535 samples
(default 100). It requests IMU data and selective setup values in sequence on
one connection. Each complete pair includes both request and reply times in
microseconds from capture start. A disconnect leaves completed rows in place.
The firmware reports angles in radians, gyro rates in degrees per second and
acceleration in g. Speed depends on firmware calibration. The current columns
are filtered setup totals across controllers, unsuitable for measuring
individual motor Iq. See the [Keel turn checks](../crates/keel-sim/README.md#check-a-board-recording)
for timing and motion analysis.

Package-specific commands are provided by companion executables. Use
`cargo vescpkg extensions` to see which companions are available on `PATH`, or
see the dispatch rules above to select a workspace build with `--local`.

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

## Package-specific app-data message

`device message app-data` accepts one or more decimal bytes. Include the package
ID and command byte expected by the installed package:

```console
cargo run -p cargo-vescpkg -- device message app-data 101,0,2,0 --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- custom-app-data 101,0,2,0 --device "Floatwheel PintV"
```

`custom-app-data` remains a compatibility alias with the same payload format.

The example above is a read-only Float Out Boy info query. Other payloads can
change runtime tuning, persist configuration, control lights, or request motor
behavior.

> **Warning:** `device message app-data` (also available as `custom-app-data`)
> is package-specific and may mutate controller state. Inspect the installed
> package protocol before sending a payload.

Float Out Boy deliberately sends no app-data response for several successful
mutation commands, including runtime tune and config save/restore. This generic
command still waits for a response, so it can exit with a timeout after the
package consumed the mutation. A timeout alone proves neither success nor
failure. Use a documented readback, such as custom config, info, realtime, or
the package UI. See the
[Float Out Boy protocol](float-out-boy-protocol.md) for its response contract.

## Raw firmware message

`device message raw` sends one VESC command byte and optional decimal payload
bytes, then waits for the matching reply command. Use `--reply-command` when the
firmware replies under a different command ID; otherwise the request command is
used. The payload can contain at most 511 bytes so the command and payload fit
the 512-byte firmware packet limit.

```console
cargo run -p cargo-vescpkg -- device message raw --command 36 --payload 1,2,3 --timeout-ms 2000 --device "Floatwheel PintV"
```

The command clears queued and partial packet state before sending and never
retries. A write failure or reply timeout can leave the device-side result
unknown; inspect the firmware or package contract before using a command that
may mutate state. The reply payload is printed in hex.

## Firmware IMU changes

Read current values by omitting mutation flags. Update the running firmware
configuration with:

```console
cargo run -p cargo-vescpkg -- device config imu --set-live 0.2 0.0 0.1 --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- firmware-imu --set-live 0.2 0.0 0.1 --device "Floatwheel PintV"
```

> **Warning:** `--set-live` changes the controller's live firmware IMU
> configuration. The values are not persisted without `--store`.

Persist the same change with:

```console
cargo run -p cargo-vescpkg -- device config imu --set-live 0.2 0.0 0.1 --store --device "Floatwheel PintV"
cargo run -p cargo-vescpkg -- firmware-imu --set-live 0.2 0.0 0.1 --store --device "Floatwheel PintV"
```

> **Warning:** `--store` writes the firmware application configuration. Back up
> the controller configuration and verify the intended gains before using it.

The command first reads the complete application configuration, replaces the
three IMU fields, writes the live or stored configuration through the matching
firmware command, then reads the values back and compares all three float32
values with the request. A successful live update reports `accepted in RAM`;
`--store` reports `store request acknowledged; live readback matches`. The
store response and live readback do not independently prove that values were
durably committed to EEPROM or flash. Reads without `--set-live` report
`read only`. If an update exchange or its readback fails, the command reports
that the device state may have changed and exits unsuccessfully.

The firmware IMU operation uses known field offsets for firmware `6.06` and
`7.00`. For full `app_configuration` export, inspection, partial patching,
import, and post-reboot persistence verification across those pinned schemas,
use `cargo vescpkg device config appconf`. `device config custom read` exports
the separate indexed custom-config payload.

## Firmware `app_configuration` interchange

`cargo vescpkg device config appconf` exports, inspects, patches, imports, and
verifies firmware `app_configuration` images over direct BLE/USB connections or
`--can-id` routes:

```console
cargo run -p cargo-vescpkg -- device config appconf export --usb -o appconf.json
cargo run -p cargo-vescpkg -- device config appconf export --usb --default -o defaults.json
cargo run -p cargo-vescpkg -- device config appconf inspect appconf.json --filter controller_id
cargo run -p cargo-vescpkg -- device config appconf patch --usb --set controller_id=2 --dry-run
cargo run -p cargo-vescpkg -- device config appconf patch --usb --set controller_id=2 --mode store-requested --save-expected expected.json
cargo run -p cargo-vescpkg -- device config appconf import appconf.json --usb --mode live-only
cargo run -p cargo-vescpkg -- device config appconf verify-persistence --usb --expected expected.json --reboot --reconnect-delay-ms 3000
cargo run -p cargo-vescpkg -- device config appconf verify-persistence --usb --expected expected.json --post-reboot
```

### Subcommands

- `export`: reads the active `app_configuration` (`COMM_GET_APPCONF`, opcode
  `17`) or firmware defaults (`--default`, `COMM_GET_APPCONF_DEFAULT`, opcode
  `18`) and writes a schema-v1 JSON interchange document to stdout or atomically
  to `-o <PATH>`.
- `inspect`: reads a saved schema-v1 JSON document offline without opening a
  device session; pass `--filter` to narrow fields or `--json` for structured
  output.
- `patch`: reads the live configuration, atomically validates and applies each
  `--set <FIELD=VALUE>` update over the full wire image, and writes according to
  `--mode <live-only|store-requested>` (or diffs without writing under
  `--dry-run`). Pass `--save-expected <PATH>` to save the candidate document for
  a later `verify-persistence` check, and `--json` for structured output.
- `import <FILE>`: validates a schema-v1 JSON file against the target
  controller before any write, diffs against the live image, and writes
  according to `--mode <live-only|store-requested>` (or diffs without writing
  under `--dry-run`, `--json` for structured output).
- `verify-persistence`: checks durable flash/EEPROM storage against
  `--expected <PATH>` using an independent post-reboot readback. Pass
  `--reboot` (issues `COMM_REBOOT`, opcode `29`, waits `--reconnect-delay-ms`,
  and reconnects) or `--post-reboot` (connects to a controller you already
  rebooted); pass `--json` for structured output.

### Schema and byte-preservation guarantees

- **Pinned wire schemas**: supports VESC firmware `6.06` (signature
  `0x7D217EB8`, 278 bytes, 119 fields) and `7.00` (signature `0x8E195E93`, 284
  bytes, 121 fields).
- **Lossless JSON schema v1**: documents carry `schema_version` (`1`),
  `firmware_schema`, `signature_hex`, `raw_hex`, `provenance`
  (`controller_uuid`, `hw_name`, `firmware_version`, `can_node`), and sorted
  `fields`. Because `raw_hex` retains the complete wire image, untouched and
  unmodeled bytes survive export, patch, and import verbatim.
- **Fail-closed preflight**: unsupported firmware versions, unknown signatures,
  and schema mismatches between the document and connected controller fail before
  any write packet is sent. Invalid `--set` entries fail atomically without
  modifying the staged or live image. A failed or timed-out `COMM_SET_APPCONF*`
  write reports an unknown write outcome and never retries blindly.

### Persistence-proof boundary

`appconf` commands separate write dispatch from durable storage proof into four
distinct states:

1. **No-write**: `--dry-run` or a candidate image already matching live
   configuration byte-for-byte sends no `COMM_SET_APPCONF*` packet.
2. **Volatile live-only write (`--mode live-only`)**: sends
   `COMM_SET_APPCONF_NO_STORE` (opcode `149`), applying changes to RAM only;
   changes are lost on reboot.
3. **Store-requested write (`--mode store-requested`)**: sends
   `COMM_SET_APPCONF` (opcode `16`) to request flash/EEPROM storage. Receiving a
   command-`16` ACK and matching immediate pre-reboot `COMM_GET_APPCONF`
   readback do **not** prove durable EEPROM/flash storage.
4. **Durable persistence proof (`verify-persistence`)**: requires an
   independent post-reboot `COMM_GET_APPCONF` readback (`--reboot` or
   `--post-reboot`) whose bytes match the `--expected` wire image verbatim.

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

Start or stop an installed package without uploading it again:

```console
cargo run -p cargo-vescpkg -- run start --device "VESC BLE UART"
cargo run -p cargo-vescpkg -- run stop --device "VESC BLE UART"
```

Both actions require a positive `COMM_LISP_SET_RUNNING` acknowledgement.

Build whenever package inputs change:

```console
cargo run -p cargo-vescpkg -- watch -p vesc-example-loopback
```

`watch` builds and validates once at startup, then after the selected package's
files or local path dependencies change. It also watches the workspace manifest,
lockfile, and Cargo configuration. It excludes `.git`, `target`, `.direnv`, and
`node_modules` from input scans. By default it only writes validated archives
under Cargo's target directory. Pass `--auto-install --device "VESC BLE UART"` to install after
each successful build; failed builds are never installed. Select
`--poll-interval-ms` to change the 500 ms default. Installation uses the same
progress, `--skip-qml`, and compression options as `deploy`.

If an installation fails after device operations begin, package data may be
partial. Reconnect and rerun `package-install` with the complete archive. If
the normal firmware preflight cannot complete, `erase-package --no-preflight`
uses a best-effort stop and erase path before reinstalling.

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
