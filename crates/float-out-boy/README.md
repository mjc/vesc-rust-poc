# Float Out Boy

Float Out Boy is a self-balancing skateboard firmware application written in Rust. It is an unofficial port of [Refloat](https://github.com/lukash/refloat) that uses the `vescpkg-rs` SDK and `cargo-vescpkg` packaging flow.

The port has a different name on purpose. It follows Refloat's behavior and package design, but it is a separate implementation; retaining the Refloat name would create confusion around releases, bugs, and support.

## Build and test

From the workspace root:

```console
$ cargo nextest run -p float-out-boy --features test-support
$ cargo run -p cargo-vescpkg -- build -p float-out-boy
```

The finished artifact is written below `target/vescpkg/Float-Out-Boy-0.1.0/`.

## Protocol compatibility

The legacy realtime and all-data commands remain implemented for existing clients. New integrations should use the mask-selected realtime command; the package AppUI uses the internal realtime path and recorder protocol from the pinned cutoff.

See the [app-data protocol](../../docs/float-out-boy-protocol.md) for client
wire formats and the
[architecture reference](../../docs/float-out-boy-architecture.md) for
maintainer-facing control, timing, and persistence boundaries.

## Layout

- `src/` contains the Rust package implementation and host-side tests.
- `package/` contains the QML, LispBM, and rider-facing package assets.
- [`package/README.md`](package/README.md) contains installation, safety, and configuration guidance shown with the packaged application.

## Upstream lineage

Refloat is authored by Lukáš Hrázký and builds on the original Float package by Mitch Lustig, Dado Mista, and Nico Aleman.

- [Refloat source](https://github.com/lukash/refloat)
- [Refloat releases](https://github.com/lukash/refloat/releases)
- [Refloat 1.2 release notes](https://pev.dev/t/refloat-version-1-2/2795)
- [Refloat 1.3 release notes](https://pev.dev/t/refloat-version-1-3/2995)
