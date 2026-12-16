# Keel

Keel is a VESC direct-drive balance package. The release build produces `Keel-0.1.0.vescpkg` for installation on a compatible VESC.

Keel starts armed in Ride mode on every load. It waits for clear pads and a stable mount before commanding the motor. A dismount ends balance control and leaves Ride armed. Closing the panel does not disarm the board.

During a healthy dismount, Keel maintains balance through the 250 ms contact delay. If both pads remain clear and opposing current is authorized, it switches directly to a 6 A brake request without releasing the motor. High duty saturates balance assistance while Ride remains active; `assist_limit` reports that limit. Full voltage and thermal margin are required. Contact, reversal, stale data or another hard protection fault ends braking without a retry.

Keel refreshes the 6 A request while the motor remains above 10 ERPM, so braking can continue beyond one second while the wheel is moving. At 49 ERPM, Refloat latches its idle parking brake: Keel requests zero duty while speed stays below 2,000 ERPM. After more than one second without motion, it sets current to zero. This describes the requested output behavior, not a verified hold force.

During braking, status stage 13 identifies the brake request. The signed drive command is zero. The terminal `keel status` output reports the most recent protection limit as `last_limit`. The frozen trace keeps its numeric stop reason for older readers. `vescpkg-keel trace` also prints the reason's name in human and JSON output. The last sample at the balance stop triggers the post-contact rundown capture. It keeps 12 dense samples, then records at roughly 20 ms intervals through up to a third of the ring. In a long rundown, the periodic allowance can fill, leaving larger gaps between later timestamps.

## Build and checks

Run these commands from the workspace root. The release build creates the package archive under Cargo's target directory. UI tests require `qmltestrunner`, Qt Quick Controls, and Qt Test.

```sh
cargo build --release -p keel
cargo test -p keel -p keel-core
QT_QUICK_CONTROLS_STYLE=Basic qmltestrunner -platform offscreen -import crates/keel/tests/imports -input crates/keel/tests/tst_panel.qml
```

## Configuration and VESC Tool

The package stores its settings in a versioned `KL02` EEPROM image. Its custom configuration XML defines the fields shown by VESC Tool. Configuration changes are validated before they replace the saved settings.

## App data and trace capture

The `KEEL\x02` app-data protocol provides status and diagnostics, balance controls, settings access, and CCM trace capture. Trace data can be downloaded to a CSV file with the `keel trace` command in `cargo-vescpkg`. Use `cargo run -p cargo-vescpkg -- keel --help` and `cargo run -p cargo-vescpkg -- keel trace --help` for available options.

With updated firmware and a refreshed `vescpkg-keel` CLI, `vescpkg-keel trace --aligned --output ride.csv` writes an aligned capture and decodes reserved action 14 output markers. To align an older CSV offline, run `vescpkg-keel trace-align old.csv > aligned.csv`. The aligned CSV includes `elapsed_s`, `cmd_time_s`, `cmd_age_ticks`, `target_pitch_rad`, and optional `brake_a` and `park_zero_duty` fields. `brake_a` reports the 6 A brake request separately from the signed drive command `cmd_a` and measured current `iq_a`. `park_zero_duty=true` marks zero-duty parking. These markers do not appear as pitch targets. Command times are relative to the first sample and can be negative. `cmd_time_s` is derived from the age of the previous command and is blank when the age is absent or saturated at 65534 ticks. Target pitch is positive nose down and records the Ride reference associated with the most recently issued command, not a value sent directly to the motor. Captures without a previous issued command have no target, and older captures do not contain target values.

Use `vescpkg-keel trace-rundown ride.csv` to summarize an aligned trace without connecting to a board. Add `--motion motion.csv` to include a separate VESC motion capture from the same session, or `--json` for machine-readable output. The report uses the sample before the first brake or park marker as its reference. If the trace has no such marker, the final trace sample is only a reference point; it does not establish a brake request or stopping time. Sampled zero ERPM is the first recorded zero-speed sample, not an exact stopping time. Motion current (`motor_total_a`) is measured telemetry and is not the Keel brake command.

Each stored sample now uses 26 bytes instead of 24. The heap fallback keeps its 10,752-byte allocation and holds 413 rows instead of 448. The 24 KiB firmware recorder holds 945 rows instead of 1024.

The VESC terminal command `keel status` reports two peak durations in microseconds since package startup. `max_callback_us` covers the IMU handler from before the first state lock through publication or rejection. `max_work_us` covers the worker's controller calculation. Both use the firmware timer. The callback measurement excludes the firmware wrapper and final unlock.

The `ext-keel-bms` LispBM extension supplies battery telemetry to Keel.

## Replay and resource checks

Run the registered callbacks and worker against simulated firmware from the workspace root. The replay checks engagement, warnings, missed samples, delayed telemetry, output limits and teardown. The host timing sample uses the host clock and fake firmware calls. Measure the controller separately with `keel status`.

```sh
cargo test --locked -p keel --lib tests::replay -- --nocapture
VESCPKG_REPORT_STACK=1 cargo run --locked -p cargo-vescpkg -- size-report -p keel --build
```

Set `KEEL_PRINT_REPLAY=1` for the ordered event trace. Stack estimates cover package call chains visible in the ARM disassembly. Indirect firmware calls can consume additional stack.

## Check package replacement on the host

Run `cargo test --locked -p vescpkg-keel --test replacement -- --nocapture` from the workspace root. It builds both release archives, prints their SHA-256 digests and uses simulated flash. It compares the uploaded Lisp and native payload, QML source and fullscreen flag after each complete install. It also interrupts each upload halfway and restores the original Float Out Boy archive. The identity and digest checks belong to this test fixture.

Run `cargo test --locked -p keel --lib interrupted_keel_saves` to exercise each possible write interruption in the 64-byte Keel settings record. Keel uses custom EEPROM words 112–127. The current Float Out Boy image occupies words 0–79. If a save fails after Keel has cleared the signature, Keel falls back to firmware calibration on restart. Retrying a save requires the intended settings.

Reinstalling an archive replaces the package code and UI. It cannot restore a changed firmware configuration or another package's saved settings. Those require independent backups and recovery. Keep the original archives and their digests. An interrupted transfer can leave mismatched code and UI.

The host tests never connect to a board. Physical qualification requires separate authorization and a stationary check of controller identity, package and UI, settings readback and fault state before any ride evaluation. Use a setup that prevents motor output for diagnostics. The normal Keel release can drive the motor.
