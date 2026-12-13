# Rust VESC package flow

Run `cargo vescpkg init my-package` to create a standalone Rust package.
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

## Add firmware features

When using the SDK from this checkout, `vescpkg_rs::vesc_app!(Package,
app::handle_message)` supplies the stateless firmware adapter. Projects
pinned to the earlier SDK use an explicit adapter with the same behavior.
Neither form requires changes to `src/app.rs`.

For an app with state, use `vesc_package!` to install it and register typed
handlers. List any required subsystems before the state initializer. The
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
