# Package companion commands (`vescpkg-<namespace>`)

Optional package-specific host commands live in standalone `vescpkg-<namespace>` executables outside `cargo-vescpkg`. Package authors can publish or install a companion CLI—in Rust with `vescpkg-client` or in any other language—without modifying `cargo-vescpkg` or `vescpkg-rs`, and without adding host dependencies to firmware release builds.

In this workspace, [`crates/keel/cli`](../crates/keel/cli) builds `vescpkg-keel` (`keel` namespace) and [`examples/float-out-boy/cli`](../examples/float-out-boy/cli) builds `vescpkg-fob` (`fob` namespace).

## Naming and discovery

`cargo-vescpkg` recognizes a companion binary by its executable filename `vescpkg-<namespace>`:

- `<namespace>` must start with a lowercase ASCII letter (`a`–`z`) and contain only lowercase ASCII letters and ASCII digits (`a`–`z`, `0`–`9`).
- Hyphens, dots, slashes, and uppercase characters are rejected as companion namespaces.
- Built-in `cargo-vescpkg` subcommands (`build`, `deploy`, `scan`, `extensions`, etc.) take precedence; broken flags on a built-in command never fall through to a companion.

Use `cargo vescpkg extensions` (or `cargo vescpkg extensions --json`) to inspect every `vescpkg-*` entry found on `PATH`. It reports the active executable that `cargo vescpkg <namespace>` would launch, any shadowed executables later in `PATH`, and non-executable files that share the `vescpkg-` prefix.

## Dispatch modes

| Invocation | Resolution | Behavior |
| --- | --- | --- |
| `cargo vescpkg <ns> <args...>` | Searches `PATH` for `vescpkg-<ns>` | Spawns the active executable with `<args...>`, forwarding stdin, stdout, stderr, and exit status (Unix signals map to `128 + signal`) |
| `cargo vescpkg --local <ns> <args...>` | Searches the current Cargo workspace via `cargo metadata` for a unique `[[bin]]` named `vescpkg-<ns>` | Builds that workspace binary target and runs it directly without falling back to `PATH`; errors if zero or multiple targets match |
| `cargo vescpkg <ns>-<subcommand> <args...>` | Legacy dashed forwarding | Forwards legacy `<ns>-<subcommand>` names (for example `keel-status`, `keel-config`, `keel-trace`, `keel-timing`, or `fob-log`) to `vescpkg-<ns> <subcommand> <args...>` |

Prefer the spaced `cargo vescpkg <ns> <subcommand>` form for new scripts and documentation. Both `cargo vescpkg <command>` and direct `cargo-vescpkg <command>` accept `--local` and companion dispatch.

## Writing a Rust companion with `vescpkg-client`

[`crates/vescpkg-client`](../crates/vescpkg-client) provides VESC BLE and USB serial discovery, UART framing, and `VescSession` lifecycle without pulling in `cargo-vescpkg` or any package protocol.

### 1. Keep shared wire codecs in a `no_std` crate

Put packet encoding and decoding in a small `no_std` protocol crate shared between the firmware package and the host companion (for example [`crates/keel-protocol`](../crates/keel-protocol) or [`crates/float-out-boy-protocol`](../crates/float-out-boy-protocol)). Keep host-only crates (`clap`, `serde_json`, `vescpkg-client`) in the companion crate so firmware builds stay `no_std` and isolated.

### 2. Add `vescpkg-client` with the `cli` feature

In the companion's `Cargo.toml`, declare a `[[bin]]` or package named `vescpkg-<namespace>` and enable the `cli` feature on `vescpkg-client` to expose `DeviceArgs`:

```toml
[package]
name = "vescpkg-myns"
version = "0.1.0"
edition = "2024"

[dependencies]
clap = { version = "4.6", features = ["derive"] }
vescpkg-client = { path = "../vescpkg-client", features = ["cli"] }
```

### 3. Reuse `DeviceArgs` for device selection

Flatten `vescpkg_client::DeviceArgs` into each subcommand or top-level Clap struct so the companion accepts the same `--device`, `--address`, `--port`, and `--usb` flags and conflict checks as `cargo-vescpkg`:

```rust
use clap::Args;
use vescpkg_client::{DeviceArgs, open_vesc_session};

#[derive(Debug, Args)]
struct StatusArgs {
    #[command(flatten)]
    device: DeviceArgs,
}

fn open(device: DeviceArgs) -> Result<vescpkg_client::VescSession, String> {
    let target = device.try_into_loopback_target()?;
    open_vesc_session(&target).map_err(|err| err.to_string())
}
```

### 4. Classify `COMM_CUSTOM_APP_DATA` replies with `AppDataReply`

VESC controllers can emit unrelated app-data frames or telemetry while waiting for a command response. Use `VescSession::app_data_exchange_with` (or `receive_app_data_with`) and return `AppDataReply<T, E>` from the reply classifier:

- `AppDataReply::Match(value)`: the frame matches the active request; stop waiting and return `Ok(value)`.
- `AppDataReply::Ignore`: unrelated traffic (such as another protocol prefix or telemetry stream); queue it into the session's unsolicited packet queue and keep waiting until the timeout expires.
- `AppDataReply::Reject(error)`: malformed, stale, or out-of-order reply for the active request; stop waiting immediately and return `Err(AppDataExchangeError::Rejected(error))`.

Call `session.disconnect()` explicitly when finished so transport teardown errors are reported rather than silently dropped. See [`crates/keel/cli/src/transport.rs`](../crates/keel/cli/src/transport.rs) and [`examples/float-out-boy/cli/src/realtime.rs`](../examples/float-out-boy/cli/src/realtime.rs) for complete examples.

## Isolation from firmware release builds

Companions remain decoupled from both firmware builds and `cargo-vescpkg`:

- Firmware crates (such as [`crates/keel`](../crates/keel)) depend only on target-side crates (`vescpkg-rs`, `vesc-protocol`, domain/protocol `no_std` crates) and build-script packaging (`vescpkg-build-support`, plus `cargo-vescpkg` with `default-features = false`). They never depend on `vescpkg-<namespace>` or `vescpkg-client`.
- `cargo build --release -p keel` builds `Keel-0.1.0.vescpkg` without compiling `vescpkg-keel` or `vescpkg-client`.
- `vescpkg-client` does not depend on `cargo-vescpkg` or any package-specific crate, and `cargo-vescpkg` does not depend on `keel-protocol` or `float-out-boy-protocol`.
