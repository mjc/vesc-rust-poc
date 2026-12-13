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

## Host balance-loop replay

Run the package's balance loop against a built-in ride or a recorded CSV:

```console
$ cargo vescpkg simulate -p float-out-boy --scenario hill-climb --samples 500 --interval-ms 2 --html /tmp/float-out-boy.html
$ cargo vescpkg simulate -p float-out-boy --replay ride.csv
```

CSV files use `timestamp_ms,erpm,input_voltage,pitch_radians`; a blank sensor
cell means that sample is unavailable. `--interval-ms` sets the time between
generated scenario samples. Replay callbacks run at the recorded timestamps,
independent of Float Out Boy's firmware callback interval. The simulator advances
the balance calculation in 2 ms steps between samples and holds the previous
sample until the next timestamp.

This balance path consumes ERPM and pitch from the replay. Voltage remains in
the recorded inputs but does not change the balance-loop request.

The JSON result records input values, events, and telemetry. Telemetry key 1 is
the requested balance current in amps, key 2 is the filtered current in amps,
and key 3 is the integral torque in newton-metres. Event code 1 reports missing
pitch (`value: 0`) or ERPM (`value: 1`); code 2 reports an injected simulator
failure. The optional HTML file is a standalone report with a telemetry chart.

This host path calls the production `LoopState::advance_balance_loop_elapsed`
using the checked-in default config, a zero setpoint, zero pitch rate, the
Refloat-compatible torque constant, and a 40 A limit in both directions. It
records requested values without a motor handle. It does not run the firmware
IMU filter, engagement and fault transitions, setpoint modifiers, traction
control, motor-output policy, or the rest of the controller. Use it to compare
the balance loop under recorded inputs, not to validate controller operation.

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
