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

## Quick start

```console
$ cargo xtask check
```

Build the full Float Out Boy example package:

```console
$ cargo xtask package-only
```

Generated packages are written below `target/vescpkg/`.

## Building packages

`cargo-vescpkg` accepts ordinary Cargo package selections. A package owns its Rust binary, `[package.metadata.vescpkg]` metadata, build script, and `package/` asset tree.

```console
$ cargo run -p cargo-vescpkg -- build -p vesc-example-float-out-boy
```

The command performs the ARM build and final link, checks the resulting image, copies the package assets, and assembles the `.vescpkg` archive without modifying the source tree.

## Workspace

| Path | Purpose |
| --- | --- |
| `crates/vescpkg-rs` | Target-side `no_std` SDK with lifecycle, firmware, GPIO, LispBM extension, app-data, allocation, and typed helper APIs |
| `crates/vescpkg-rs-sys` | Raw `no_std` bindings to the VESC native-package firmware ABI |
| `crates/vescpkg-rs-units` | Reusable `no_std` physical-unit newtypes |
| `crates/vescpkg-build-support` | Shared Cargo build-script support for package assets and ARM linking |
| `crates/cargo-vescpkg` | Host-side `cargo vescpkg` build, install, deploy, erase, and probe commands |
| `crates/vesc-protocol` | Shared `no_std` framing, buffer, and smoke-test wire codecs used by host tools and package code |
| `crates/float-out-boy-protocol` | Shared `no_std` wire and companion-EEPROM codecs for Float Out Boy |
| [`crates/keel`](crates/keel/README.md) | VESC direct-drive balance package, built by `cargo build --release -p keel` as `Keel-0.1.0.vescpkg` |
| `crates/keel-core` | Shared `no_std` Keel balance, calibration, and direct-drive calculations |
| [`crates/keel-sim`](crates/keel-sim/README.md) | Host simulations of rider, wheel, and deck motion using Keel's balance model |
| `crates/xtask` | Workspace check, ARM/ELF audit, packaging, and deploy task runner |
| `examples` | Buildable packages that exercise the SDK and packaging flow |

## Examples

- [Float Out Boy](examples/float-out-boy/README.md) is a full self-balancing skateboard package and a Rust port of [Refloat](https://github.com/lukash/refloat). The port is intentionally renamed to prevent confusion with the original project.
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
[package UI and assets](docs/package-ui.md),
[package companion commands](docs/package-commands.md),
[`cargo vescpkg` command](docs/cargo-vescpkg-command.md), and
[SDK capabilities](docs/sdk-compatibility.md).
