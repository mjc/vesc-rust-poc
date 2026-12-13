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

Install the Cargo subcommand from the repository root. Keep the development
environment active when you build the new crate so Cargo can find the ARM tools.

```console
$ cargo install --locked --path crates/cargo-vescpkg
$ cargo vescpkg init my-controller
$ cd my-controller
$ cargo test
$ cargo vescpkg build
```

`cargo test` runs on the host. `cargo vescpkg build` compiles the release
binary for `thumbv7em-none-eabihf`, audits the ELF, and prints the path to
the finished `.vescpkg` under Cargo's target directory.

The new crate uses a pinned Git revision of the SDK. To develop against
this checkout, run `cargo vescpkg init my-controller --sdk-path .` from
the repository root. See the [command reference](docs/cargo-vescpkg-command.md)
for the generated files and build options.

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
[package UI and assets](docs/package-ui.md),
[`cargo vescpkg` command](docs/cargo-vescpkg-command.md), and
[SDK capabilities](docs/sdk-compatibility.md).
