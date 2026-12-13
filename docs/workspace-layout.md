# Workspace Layout

This repo is organized around layered responsibilities:

- This is an unofficial Rust workspace for VESC package experiments; it is not
  an official VESC project or endorsed package stack.
- `vescpkg-rs-*` crates are for code that runs inside a VESC package or builds
  `.vescpkg` artifacts. `vesc-*` names are reserved here for host/protocol
  communication surfaces, matching the broader Rust ecosystem naming split.
- `crates/vescpkg-rs-sys/` — raw firmware ABI (`no_std`, unsafe table calls). See [vescpkg-rs-sys testing](testing/vescpkg-rs-sys.md).
- `crates/vescpkg-rs-units/` — reusable `no_std` physical-unit newtypes.
- `crates/vescpkg-rs/` — target-side SDK linked into native VESC packages.
- `crates/vescpkg-build-support/` — Cargo build-script support for package
  assets and ARM linking.
- `crates/vesc-protocol/` — shared `no_std` framing, buffer, and smoke-test wire types for host and target.
- `crates/float-out-boy-protocol/` — shared `no_std` wire and companion-EEPROM codecs for Float Out Boy.
- `crates/float-out-boy/` — the Float Out Boy application, with its own Rust
  binary, build script, tests, and package assets.
- `crates/cargo-vescpkg/` — the `cargo vescpkg` command and its host-side
  `.vescpkg` format, build, install, and device probes.
- `crates/xtask/` — workspace check, ARM/ELF audit, packaging, and deploy task runner.
- `examples/loopback/` — small BLE loopback demo package (optional workspace example, not an ARM or packaging gate).
- `examples/alloc-smoke/` — firmware-allocation smoke package.
- `examples/control-loop-smoke/` — no-actuation shared-state and periodic-loop
  package.
- `scripts/` and `tools/` — small workspace helpers outside Rust crates.

Host-only dependencies stay in `cargo-vescpkg`. Target code stays in
`vescpkg-rs`, `vescpkg-rs-sys`, `vescpkg-rs-units`, and the applications
that use them. Host tools build target packages through Cargo and inspect
their artifacts.
