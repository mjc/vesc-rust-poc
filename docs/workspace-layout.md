# Workspace Layout

This repo is organized around layered responsibilities:

- This is an unofficial Rust workspace for VESC package experiments; it is not
  an official VESC project or endorsed package stack.
- `vescpkg-rs-*` crates are for code that runs inside a VESC package or builds
  `.vescpkg` artifacts. `vesc-*` names are reserved here for host/protocol
  communication surfaces, matching the broader Rust ecosystem naming split.
- `crates/vescpkg-rs-sys/` — raw firmware ABI (`no_std`, unsafe table calls). See [vescpkg-rs-sys testing](testing/vescpkg-rs-sys.md).
- `crates/vescpkg-rs-units/` — reusable `no_std` physical-unit newtypes.
- `crates/vescpkg-derive/` — `no_std`-compatible derive macros for VESC wire
  messages and custom configs.
- `crates/vescpkg-rs/` — target-side SDK linked into native VESC packages.
- `crates/vescpkg-build-support/` — Cargo build-script support for package
  assets and ARM linking.
- `crates/vesc-protocol/` — shared `no_std` framing, buffer, and smoke-test wire types for host and target.
- `crates/float-out-boy-protocol/` — shared `no_std` wire and companion-EEPROM codecs for Float Out Boy.
- `crates/keel-core/` — shared `no_std` Keel wheel, deck, and balance calculations.
- `crates/keel-protocol/` — shared `no_std` wire protocol for Keel firmware and host tools.
- `crates/keel-sim/` — host-only rider, deck, and wheel simulations for Keel.
- `crates/keel/` — Keel direct-drive balance VESC package.
- `crates/keel/cli/` — `vescpkg-keel` companion CLI (`keel` namespace). See [package companion commands](package-commands.md).
- `crates/vescpkg-client/` — reusable host VESC BLE and USB serial discovery, framing, and `VescSession` client (`cli` feature provides `DeviceArgs`).
- `crates/cargo-vescpkg/` — the `cargo vescpkg` command for building, installing, and probing `.vescpkg` artifacts and dispatching `vescpkg-<namespace>` companions.
- `crates/xtask/` — workspace check, ARM/ELF audit, packaging, and deploy task runner.
- `examples/loopback/` — small BLE loopback demo package (optional workspace example, not an ARM or packaging gate).
- `examples/alloc-smoke/` — firmware-allocation smoke package.
- `examples/control-loop-smoke/` — no-actuation shared-state and periodic-loop
  package.
- `examples/float-out-boy/` — full Rust Refloat port, renamed to distinguish it
  from the upstream project.
- `examples/float-out-boy/cli/` — `vescpkg-fob` Float Out Boy companion CLI (`fob` namespace) and offline capture/replay tools.
- `scripts/` and `tools/` — small workspace helpers outside Rust crates.

Host-only dependencies stay in `cargo-vescpkg`, `vescpkg-client`, and companion
CLI crates (`crates/keel/cli/`, `examples/float-out-boy/cli/`). Target code
stays in `vescpkg-rs`, `vescpkg-rs-sys`, `vescpkg-rs-units`, `crates/keel/`,
`crates/keel-core/`, `crates/keel-protocol/`, and `examples/`. Firmware crates
must not depend on `vescpkg-client` or companion CLIs, `vescpkg-client` and
`cargo-vescpkg` must not depend on package-specific protocol crates, and host
tools must not depend on `vescpkg-rs` except when building examples.
