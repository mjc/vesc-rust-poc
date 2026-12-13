# SDK application guide

This guide covers the stateful `VescApp` interface, typed readings and outputs,
host simulation, settings persistence, and fixed-layout typed messages. The
examples use the SDK exports from `vescpkg_rs` and the `config-derive` feature
used by the generated monitor package.

## Read typed values and emit telemetry

`AppInputs` remains the small compatibility view for electrical RPM, input
voltage, and pitch. Set `USES_TYPED_CONTEXT` when an app needs richer sampled
firmware data. `AppContext` supplies typed optional readings, grouped domain
views, configured controller values, an elapsed clock with per-update `delta`,
and a bounded output sink. Use `ctx.motor()`, `ctx.battery()`, `ctx.imu()`,
`ctx.controller()`, and `ctx.control_inputs()` to access related values.
Missing or invalid samples are represented as `None`.

```rust
use vescpkg_rs::{AppContext, AppInputs, VescApp};

struct SpeedMonitor;

impl VescApp for SpeedMonitor {
    const USES_TYPED_CONTEXT: bool = true;

    fn start() -> Self { Self }

    fn update_with_context(&mut self, ctx: &mut AppContext<'_>) {
        if let Some(speed) = ctx.motor().electrical_speed() {
            let erpm = speed.as_revolutions_per_minute();
            ctx.outputs().publish_named(1, "motor.erpm", erpm);
            if erpm.abs() > 10_000.0 {
                ctx.outputs().notify_named(1, "motor.alert", erpm);
            }
        }
        let _elapsed = ctx.clock().elapsed;
        let _delta = ctx.clock().delta;
    }

    fn update(&mut self, _inputs: AppInputs) {}
}
```

`publish_named` and `notify_named` attach stable names to telemetry and event
records; `record_telemetry` and `emit_event` remain available for unnamed
records. `AppOutputs` retains up to four events and four telemetry points for each
callback. Non-finite values and records beyond capacity are counted in the
corresponding dropped counter. The SDK calls `on_outputs` after an update only
when at least one record was emitted. Keep this hook short; it shares exclusive
access to the app state with updates and messages.

`AppReadings::from_inputs(inputs, settings)` derives typed electrical speed and
input voltage from finite legacy inputs. Mechanical speed is available when a
pole count is supplied. Firmware also samples the optional telemetry getters
that are present in the selected controller API. ADC and BMS values are only
available when explicitly supplied by the application.

`AppReadings` also accepts the expanded controller snapshot: motor and battery
currents, duty cycle, temperatures, battery power and level, IMU orientation,
acceleration and gyro, remote and PPM input snapshots, explicit ADC/BMS
samples, trip and odometer distances, charge and energy counters, and firmware
faults. Firmware populates supported passive readings; applications must
explicitly supply ADC and BMS data.

## Run deterministic simulation and replay

`vescpkg_rs::control` (also exported through `prelude`) provides `no_std`,
zero-allocation, `#![forbid(unsafe_code)]` utilities: `LowPassFilter` with
`from_time_constant`, `from_cutoff_hz`, and `update(sample, dt)`;
`SlewRateLimiter::new` and `asymmetric`; `HysteresisThreshold::new(clear_below,
trigger_above)`; `DebounceTimer::new(required)`; and `PidController` configured
by `PidConfig`, with bounded anti-windup and derivative on measurement.
Invalid configurations return `ControlConfigError`. Use `ctx.clock().delta`
as `dt` for time-based updates.

`vescpkg_rs::ring_buffer` (also exported through `prelude`) provides
`RingBuffer<T, N>` and `MovingAverage<N>`. Both are allocation-free and forbid
unsafe code. A full ring buffer evicts its oldest item on push;
`pop_oldest`, `oldest`, `latest`, and forward or reverse `iter` expose values
in chronological order. `MovingAverage<N>` provides rolling `mean`, `min`,
and `max`, safely ignores NaN samples, and uses hardware 32-bit math on ARM32.

The simulator runs callbacks synchronously, without sleeping or requiring
firmware. Use `advance_ms` to follow the app's `UPDATE_INTERVAL_MS` schedule;
every completed interval runs one callback. `step_readings(timestamp_ms,
readings)` delivers typed readings at an exact time, while
`step_with_readings(readings)` advances one update interval with a typed
snapshot. Use `step_at` for sparse recorded
data: each frame runs once at its recorded timestamp, regardless of the app's
update interval.

```rust
use vescpkg_rs::{AppInputs, AppSimulator, VescApp};

struct Counter(u32);
impl VescApp for Counter {
    fn start() -> Self { Self(0) }
    fn update(&mut self, _inputs: AppInputs) { self.0 += 1; }
}

#[test]
fn recorded_times_are_preserved() {
    let mut sim = AppSimulator::<Counter>::new();
    sim.step_at(25, AppInputs { erpm: Some(900.0), ..Default::default() });
    sim.step_at(87, AppInputs { erpm: Some(1200.0), ..Default::default() });
    assert_eq!(sim.snapshots().len(), 2);
    assert_eq!(sim.snapshots()[1].clock.elapsed.as_millis(), 87);
}
```

`snapshots()` records the inputs, derived and injected readings, clock, and
outputs seen at each callback, up to `SIMULATOR_SNAPSHOT_CAPACITY`. Check
`dropped_snapshots()` when running a schedule longer than that bound. The
public `CsvRideReplay` parser accepts a header containing
`timestamp_ms,erpm,input_voltage,pitch_radians`; optional input columns can be
left blank. Optional `motor_current`, `battery_current`, `duty_cycle`,
`mosfet_temp_c`, `motor_temp_c`, `battery_level`, `imu_roll_rad`,
`imu_yaw_rad`, `gyro_roll_rps`, `gyro_pitch_rps`, and `gyro_yaw_rps` populate
the corresponding `ctx.motor()`, `ctx.battery()`, and `ctx.imu()` readings.
Timestamps must be increasing, values finite or empty, and sample
gaps at most 60 seconds. The parser rejects malformed rows and more than
100,000 samples instead of silently truncating a ride.

Built-in scenarios are `hill-climb`, `low-battery`, `missing-sensors`,
`thermal-throttle`, and `regen-braking`; list them with
`cargo vescpkg simulate --list-scenarios`. The arguments are sample count
and interval in milliseconds. `ScenarioBuilder` can define custom
frames and simulated controller, sensor, or storage failures. Failures are
available to app code through `AppContext::failure()` and are also retained in
the simulator's failure records.

The generated host binary and Cargo command use the same app runner:

```console
cargo vescpkg simulate -p float-out-boy --scenario hill-climb --samples 300 --interval-ms 20
cargo vescpkg simulate -p float-out-boy --replay ride.csv --html ride-report.html
```

`--interval-ms` controls generated scenario spacing. A replay uses timestamps
from the CSV. `--compare Cargo.toml` runs a second package with the same replay
input and checks that input timestamps and values match before comparing
emitted telemetry and events. `--html` writes a standalone report with charts
and output differences; it does not start a server. Simulation evaluates the
application code and supplied input data. It does not reproduce controller
threads, motor physics, or electrical effects.

For host tuning, `VescConfig::set_field_str` applies a field override by name
without adding ARM32 flash cost; it is host-only. Generated runners expose
`run_simulation_cli_with_config::<App>()`. The CLI accepts `--set
field=value` and `--compare-set field=value` to compare two parameter sets on
the same app without editing code.

## Persist settings and application data

`Settings<C>` validates derived configuration and serializes it with the
schema signature. For a simple app-owned record, a package can reserve a
bounded `NvmRegion` and use `load_at`/`save_at` from its lifecycle hooks.
Choose an address owned by the package, and call `save_at` only when a write
is intentional and safe.

For application data that needs versioned recovery, `ManagedStorage<MAX>` keeps
a fixed-size pending record and stores it in two slots. Flushes invalidate the
inactive slot, write the payload and header, then write a commit marker last.
The previously committed slot remains available if the new write is
interrupted. Writes require an explicit `FlushPermission`:

```rust
use vescpkg_rs::ManagedStorage;

fn queue_data() -> Result<(), vescpkg_rs::ManagedStorageError> {
    let mut data = ManagedStorage::<16>::new(1);
    data.set(1, b"ride-count:42")?;
    // Flush only from code that owns a correctly sized NvmRegion and is ready
    // to make a persistent write:
    // data.flush(region, FlushPermission::explicit())?;
    let _write_is_pending = data.is_dirty();
    Ok(())
}
```

Use `ManagedStorage::<MAX>::STORAGE_LEN` to reserve enough space for both slots.
`load_with_migration` receives the stored version and bytes, then writes a
migrated payload into a fixed caller-provided buffer. Migration remains pending
until the next explicit flush. `load_settings` applies the recovered payload
through normal settings validation.

For desktop tests, configurable apps can persist their active config without
firmware NVM. A restart creates a fresh app and validates the serialized
record. In the generated monitor package, put this test in `src/app.rs` where
`Monitor` and `Preferences` are defined:

```rust
use vescpkg_rs::AppSimulator;

#[test]
fn settings_survive_simulator_restart() -> Result<(), vescpkg_rs::ConfigError> {
    let mut before_restart = AppSimulator::<Monitor>::new();
    let mut config = Preferences::default();
    config.threshold = 900;
    before_restart.configure(config)?;
    let record = before_restart.settings_record();

    let after_restart = AppSimulator::<Monitor>::with_settings_record(&record)?;
    assert_eq!(after_restart.settings().threshold, 900);
    Ok(())
}
```

This only restores serialized settings. Runtime state is recreated by
`VescApp::start` and is not included in the record.

### Use a typed enum setting

Derive `VescChoice` for a fieldless `repr(u8)` enum with explicit, contiguous
values starting at zero. Mark exactly one variant as the default and label each
variant. In the `VescConfig` field, `choice` stores that enum as one byte:

```rust
use vescpkg_rs::{VescChoice, VescConfig};

#[derive(Debug, Clone, Copy, PartialEq, Eq, VescChoice)]
#[repr(u8)]
enum DriveMode {
    #[vesc_choice(label = "Coast", default)]
    Coast = 0,
    #[vesc_choice(label = "Brake")]
    Brake = 1,
}

#[derive(VescConfig)]
struct Tuning {
    #[vesc(default = 0, choices = "Coast:0,Brake:1", choice)]
    mode: DriveMode,
}
```

The labels and indexes appear in both the enum attributes and field mapping so
generated VESC settings carry their display names. The derive checks these
declarations at compile time for the same default, number of entries, order,
values, and labels. As shown in
[`derived_settings.rs`](../crates/vescpkg-rs/tests/derived_settings.rs), the
generated field metadata is an enum and the wire image stores the selection in
one byte. `DriveMode::from_u8(2)` returns `None`; decoding a settings image
with that unknown value returns `ConfigError::InvalidValue("mode")` without
applying it.

## Define typed request and response messages

`#[derive(VescMessage)]` generates fixed-length codecs, field metadata, JSON
schema, and QML JavaScript helpers. Each type needs an ID. Primitive fields are
encoded in network byte order; optional bounds validate numeric fields. The
derive supports `VescChoice` fields and physical unit types including `Speed`,
`Voltage`, `Current`, `Temperature`, `Angle`, `Distance`, and `Rpm`.

Structs and enum variants can contain `[u8; N]` fields for `1 <= N <= 64`.
Their schema uses `wire_type: "bytes"`; generated JavaScript encodes and
decodes them as `Uint8Array`. A host runner can expose bidirectional QML
message codecs with `run_message_bundle_cli(&[Msg::QML_JS, ...])`; pair it
with `cargo vescpkg preview --messages-output package/messages.js` to write
the bundle for package UI use.

```rust
use vescpkg_rs::VescMessage;

#[derive(VescMessage)]
#[vesc_message(id = 0x1234)]
struct SetLimit {
    #[vesc_message(min = 0, max = 100)]
    limit: u16,
    enabled: bool,
}

fn roundtrip() -> Result<(), vescpkg_rs::MessageError> {
    let request = SetLimit { limit: 42, enabled: true };
    let mut wire = [0; SetLimit::LEN];
    request.encode(&mut wire)?;
    assert_eq!(SetLimit::decode(&wire)?.limit, 42);
    Ok(())
}
```

`MessageRouter::new(packet, reply).on::<Request, Response>(handler).finish()`
chains handlers by message ID and stages a bounded typed reply. On the host,
`AppSimulator::send_message::<Req, Resp>(&request)` encodes and decodes the
round trip without manual byte buffers. `render_qml_message_bundle(&[T::QML_JS])`
combines generated QML codecs for host-side tooling. `dispatch_typed_message`
remains available for a single route. `HostMessageClient::roundtrip`
uses a transport closure so message handling can be exercised without a
controller connection. Keep message handlers bounded and avoid I/O from app
callbacks.

`AppSimulator::with_settings(config)` constructs a simulator with validated
configuration. `step_readings`, `step_with_readings`, and
`send_message::<Req, Resp>` let tests use typed data and messages without
wire-array setup. `configure` remains useful when a test needs to change
settings after construction.

`VescConfig` fields can use physical-unit types `Voltage` (V), `Current` (A),
`Speed` (m/s), `Temperature` (C), `Angle` (rad), `Distance` (m), `Power` (W),
`Energy` (Wh), `Charge` (Ah), and `Rpm` (RPM). The derive infers the unit
label unless `unit` is supplied explicitly. Field-level `min`/`max` bounds
validate each value. Add `#[vesc(check = path::to::validator)]` to the struct
for cross-field validation. The validator receives `&Self` and returns
`Result<(), ConfigError>`; it can reject related field values.

For numeric fields, `step` sets the generated QML control increment and
`decimals` sets its displayed fractional precision. These settings are exposed
in `ConfigField` metadata and validated by the derive:

```rust
#[derive(vescpkg_rs::VescConfig)]
struct Preferences {
    #[vesc(default = 1.5, min = 0.0, max = 5.0, step = 0.25, decimals = 2)]
    gain: f32,
}
```
