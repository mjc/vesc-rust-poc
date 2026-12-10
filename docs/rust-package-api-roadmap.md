# Rust Package API Roadmap

This page preserves the original migration ladder for the Rust-backed VESC
package work. The implemented general-purpose SDK surface and current
compatibility boundaries live in [the SDK capability reference](sdk-compatibility.md)
and the pinned design roadmap. This workspace is unofficial and is not an
official VESC project or endorsed Rust package API.

## Current workspace shape

The authoritative crate and example inventory lives in the
[workspace layout](workspace-layout.md). This roadmap records migration
principles rather than duplicating that changing inventory.

## Validation

- `cargo xtask check`
- `cargo xtask check-full` — strict host checks, target checks, package
  ELF build, and `.vescpkg` emission

## Deferred

Hardware-in-the-loop validation is intentionally out of the default CI path.
The default gates cover symbol resolution and semantic instruction audits
against device-proven fixtures. `cargo vescpkg` device commands provide the
manual hardware path.

The feature-gated, ignored sketch lives in
`crates/cargo-vescpkg/tests/hil_loopback.rs` and is filtered by the `hil`
nextest profile.

## Current Rust-Owned Boundary

- Rust exports `prog_ptr` and `init` for the native loader.
- Rust owns LispBM extension table registration.
- Rust owns BLE app-data and stop-hook lifecycle setup.
- Cargo uses the checked-in package linker script and emits the final ELF;
  `cargo-vescpkg` only packages the Cargo artifact after the build.

## Package-Author API Surface

Package code running inside the controller should import the common surface with
`use vescpkg_rs::prelude::*;`. That prelude exposes the curated core package-authoring
surface (lifecycle controllers, thread/sync primitives, callback and effect handles,
LispBM extension types, and core physical units), while specialized and domain-specific
VESC types remain explicitly importable from `vescpkg_rs::*`. It does not re-export the
raw `ffi` module.

Raw ABI bools can remain in `vescpkg-rs-sys` and low-level binding traits.
Package-author APIs should translate firmware success/failure into named
results such as `AppDataHandlerRegistrationError` so call sites do not have to
remember firmware polarity.

## Persistent storage boundary

`CustomEeprom` stores lossless words and exposes fixed-size byte-image helpers;
`Nvm` is a separate byte-addressed capability. Both APIs operate on caller-
provided slices, so the same surface works in the no-alloc package build.
Callers may attach a discovered `NvmCapacity` to reject out-of-range accesses
before dispatch. Neither subsystem promises atomicity or rollback: an EEPROM
image write stops at the first failed word, and NVM reports the firmware
operation result. Signature validation, migrations, defaults, and interrupted-
update recovery remain package-owned policy.

## Next Migration Ladder

1. Keep artifact, size, symbol, and ABI guards green under `cargo xtask package` and `cargo xtask fob-elf-audit`.
2. When running manual hardware validation after native boundary changes, target `examples/control-loop-smoke` or `vesc-example-float-out-boy` (`examples/loopback` remains an optional demo).
3. Grow `vescpkg-rs` only where tests prove the ABI boundary is stable.
4. Keep `cargo vescpkg build` driven by Cargo metadata and compiler artifacts.
5. Replace generic VESC references only after tests prove byte/layout equivalence.

## Guardrail

Do not dump all of `vesc_c_if.h` into an ergonomic-looking API prematurely.
Do not publish the package-author crate as `vesc`, `vesc-api`, or `vesc-comm`;
those names are host/controller communication territory in the Rust ecosystem.

Keep the package code `no_std` and no-alloc, keep the unsafe surface small, and
move one capability at a time with tests first.
