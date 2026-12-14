//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::state::FloatOutBoyPackageState;
use super::state::snapshot_motor_config;
use core::time::Duration;
use vescpkg_rs::{
    AdcVoltage, AnalogPin, DigitalPin, FirmwareThreads, FixedRateLoopTiming, Imu, MotorOutput,
    MotorTelemetry, OdometerMeters, ReadToken, ThreadPriority,
};
use vescpkg_rs::{SystemInstant, VescSeconds};

// C map: `LEDS_REFRESH_RATE` is `30` at `third_party/float-out-boy/src/leds.h:26`;
// `aux_thd` sleeps `1e6 / LEDS_REFRESH_RATE` at `third_party/float-out-boy/src/main.c:1155`.
const FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ: u32 = 30;
const FLOAT_OUT_BOY_AUX_LOOP_TIME_US: u32 = 1_000_000 / FLOAT_OUT_BOY_LEDS_REFRESH_RATE_HZ;

const FLOAT_OUT_BOY_WORKING_AREA_BYTES: usize = 3_072;

/// Describe the Float Out Boy runtime threads.
///
/// Upstream passes its position-independent `float_out_boy_thd` and `aux_thd` to spawn
/// with working areas of 1536 and 1024 bytes at
/// third_party/float-out-boy/src/main.c:2438-2445. The Rust main loop reserves
/// 3072 bytes because its entry also performs the persisted-config read moved off
/// VESC's undersized evaluator stack. The auxiliary thread reserves 3072 bytes
/// because it performs Refloat's post-spawn LED hardware setup without
/// consuming the loader's fixed 2048-byte evaluator stack. Its linked LED
/// reconfiguration chain measures 1948 bytes, so it also requests 3072 bytes
/// and retains 2656 usable bytes after VESC/ChibiOS working-area overhead. VESC
/// forwards these byte counts directly to chThdCreateStatic at
/// third_party/vesc/lispBM/lispif_c_lib.c:98-125.
fn float_out_boy_runtime_threads() -> impl vescpkg_rs::ThreadSpecGroup<FloatOutBoyPackageState> {
    (
        vescpkg_rs::ThreadSpec::worker::<FloatOutBoyMainWorker, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB main"),
        ),
        vescpkg_rs::ThreadSpec::worker::<FloatOutBoyAuxWorker, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB aux"),
        ),
    )
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyMainThreadTick {
    pub(crate) beeper_pin_level: Option<vescpkg_rs::DigitalOutputLevel>,
}

struct FloatOutBoyMainThreadPrepare {
    alert_level: Option<crate::beeper::FloatOutBoyBeeperLevel>,
    config_read_token: Option<ReadToken>,
    foc_audio: Option<super::state::FloatOutBoyHapticAudioCommand>,
}

fn prepare_float_out_boy_main_thread_tick(
    state: &mut FloatOutBoyPackageState,
    telemetry: &super::state::MotorRuntimeSnapshot,
    imu: &impl Imu,
    motor: &impl MotorOutput,
    footpads: (AdcVoltage, AdcVoltage),
    system_time_ticks: SystemInstant,
    elapsed: VescSeconds,
) -> FloatOutBoyMainThreadPrepare {
    // C map: `float_out_boy_thd` refreshes runtime inputs, executes state/control
    // logic, applies motor control, then sleeps `loop_time_us` through
    // `third_party/float-out-boy/src/main.c:772-1080`.
    // C calls `beeper_update` before its state switch at
    // `third_party/float-out-boy/src/main.c:776-824`.
    let alert_level = state.tick_beeper_at(system_time_ticks);
    let (config_read_token, foc_audio) = state.refresh_main_loop_runtime_state_elapsed(
        telemetry,
        imu,
        motor,
        footpads,
        system_time_ticks,
        elapsed,
    );
    FloatOutBoyMainThreadPrepare {
        alert_level,
        config_read_token,
        foc_audio,
    }
}

fn finish_float_out_boy_main_thread_tick(
    state: &mut FloatOutBoyPackageState,
    prepared: &FloatOutBoyMainThreadPrepare,
) -> FloatOutBoyMainThreadTick {
    let beeper_level = state.take_beeper_level().or(prepared.alert_level);

    let configure_beeper = state.take_beeper_configuration_request();
    let beeper_pin_level = if state.beeper_pin_configured() {
        match beeper_level {
            None if configure_beeper => Some(crate::beeper::FloatOutBoyBeeperLevel::Low),
            level => level,
        }
    } else {
        None
    };

    FloatOutBoyMainThreadTick { beeper_pin_level }
}

/// Refresh the source-backed auxiliary state and report whether a backup is due.
///
/// `aux_thd` renders LEDs, conditionally stores the backup, then refreshes motor
/// configuration after a strict half-second interval at
/// `third_party/float-out-boy/src/main.c:1131-1155`.
pub(crate) fn prepare_float_out_boy_aux_thread_tick(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: SystemInstant,
) -> super::state::FloatOutBoyInternalLedTick {
    let running = state.all_data_payloads().ride_state().run_state()
        == crate::protocol::FloatOutBoyRunState::Running;
    state.check_frequency_tracking(running, system_time_ticks);
    state.prepare_internal_led_tick(system_time_ticks)
}

/// Start Float Out Boy runtime threads from loader-owned package state.
///
/// Upstream performs this between loader metadata setup
/// (third_party/float-out-boy/src/main.c:2431-2432) and callback registration
/// (third_party/float-out-boy/src/main.c:2455-2459).
fn initialize_float_out_boy_runtime_state(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    settings: vescpkg_rs::FirmwareSettings,
    orientation: vescpkg_rs::ImuOrientation,
    odometer: OdometerMeters,
) {
    state.refresh_motor_config_runtime_state(telemetry, settings);
    state.initialize_balance_filter(orientation);
    state.initialize_aux_odometer(odometer);
}

fn read_float_out_boy_footpads(gpio: vescpkg_rs::Gpio) -> (AdcVoltage, AdcVoltage) {
    let zero = AdcVoltage::new(vescpkg_rs::Voltage::ZERO);
    let sample = |pin| gpio.sample_analog(pin).ok().flatten().unwrap_or(zero);
    (sample(AnalogPin::ADC1), sample(AnalogPin::ADC2))
}

#[cfg_attr(target_arch = "arm", inline(never))]
pub fn start_float_out_boy_runtime_threads(
    start: &mut vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    let firmware = start.firmware();
    let telemetry = firmware.telemetry();
    let odometer = telemetry.odometer();
    let settings = firmware.settings();
    let orientation = firmware.imu().orientation();
    start.with_runtime_state_mut(|state| {
        initialize_float_out_boy_runtime_state(state, &telemetry, settings, orientation, odometer);
    });
    start.spawn_threads(float_out_boy_runtime_threads())
}

enum MainThreadTickOutcome {
    Finished(
        FloatOutBoyMainThreadTick,
        Option<super::state::FloatOutBoyHapticAudioCommand>,
    ),
    Pending {
        system_time_ticks: SystemInstant,
        prepared: FloatOutBoyMainThreadPrepare,
    },
}

struct MainThreadStateTickInputs<'a, I: Imu + ?Sized, M: MotorOutput + ?Sized> {
    input: super::state::ControllerInputSnapshot,
    telemetry: &'a super::state::MotorRuntimeSnapshot,
    imu: &'a I,
    motor: &'a M,
    footpads: (AdcVoltage, AdcVoltage),
    elapsed: VescSeconds,
}

fn prepare_main_thread_state_tick(
    state: &mut FloatOutBoyPackageState,
    inputs: &MainThreadStateTickInputs<'_, impl Imu, impl MotorOutput>,
    now: impl FnOnce() -> SystemInstant,
    input_elapsed: impl FnOnce() -> VescSeconds,
) -> MainThreadTickOutcome {
    // Read time after reacquiring state so callbacks that committed during
    // the unlocked controller-input sample cannot appear to be in the future.
    let system_time_ticks = now();
    state.refresh_controller_input(inputs.input, system_time_ticks, input_elapsed());
    let prepared = prepare_float_out_boy_main_thread_tick(
        state,
        inputs.telemetry,
        inputs.imu,
        inputs.motor,
        inputs.footpads,
        system_time_ticks,
        inputs.elapsed,
    );
    if prepared.config_read_token.is_none()
        && !state.deferred_config_persistence_ready(system_time_ticks)
    {
        let foc_audio = prepared.foc_audio;
        let tick = finish_float_out_boy_main_thread_tick(state, &prepared);
        MainThreadTickOutcome::Finished(tick, foc_audio)
    } else {
        MainThreadTickOutcome::Pending {
            system_time_ticks,
            prepared,
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn probe_ocv_support(
    commands: vescpkg_rs::Commands,
    threads: vescpkg_rs::FirmwareThreadControl,
) -> super::state::OcvProbeOutcome {
    use super::state::OcvProbeOutcome;
    use vescpkg_rs::{CommandError, TerminalProbeBranchOutcome, TerminalProbePatterns};

    // BLDC enables learning in RAM before attempting the EEPROM save.
    // "saved" means enable is already persisted; "RAM only" means support is
    // confirmed but persistence still needs a parked save.
    let patterns = TerminalProbePatterns {
        primary_prefix: b"OCV enable (saved)",
        primary_contains: None,
        secondary_prefix: Some(b"OCV enable (RAM only"),
        reject_prefix: Some(b"Invalid command: batt_soc"),
    };
    match commands.probe_terminal_branch(threads, b"batt_soc ocv enable", patterns, 25) {
        Ok(TerminalProbeBranchOutcome::Primary) => OcvProbeOutcome::SupportedSaved,
        Ok(TerminalProbeBranchOutcome::Secondary) => OcvProbeOutcome::SupportedRamOnly,
        Ok(TerminalProbeBranchOutcome::Rejected) | Err(CommandError::Unavailable) => {
            OcvProbeOutcome::Unsupported
        }
        // Treat unrelated prints as ambiguous (e.g. interleaved firmware logs) and
        // retry through the aux loop so we recheck after the cooldown.
        Ok(TerminalProbeBranchOutcome::Unmatched | TerminalProbeBranchOutcome::NoReply)
        | Err(_) => OcvProbeOutcome::TransientFailure,
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn finish_pending_main_thread_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    system_time_ticks: SystemInstant,
    mut prepared: FloatOutBoyMainThreadPrepare,
) -> Option<FloatOutBoyMainThreadTick> {
    if let Some(token) = prepared.config_read_token.take() {
        let loaded = ctx.with_effects(super::state::load_persisted_config);
        let now = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.begin_restore_persisted_config(&loaded, now);
            state.finish_config_eeprom_read(token);
        });
        let migration = ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        let _ = ctx.with_state_mut(|state| state.finish_configure_active(migration));
    }

    if let Some((stored, token)) = ctx
        .with_state_mut(|state| state.begin_deferred_config_persistence(system_time_ticks))
        .flatten()
        .map(|(config, token)| {
            let stored =
                ctx.with_effects(|effects| super::state::store_persisted_config(effects, &config));
            (stored, token)
        })
    {
        let migration = ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        let finished_at = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.finish_config_persistence(token, stored, finished_at);
            #[cfg(test)]
            state.record_firmware_imu_migration(migration);
        });
        #[cfg(not(test))]
        let _ = migration;
    }

    ctx.with_state_mut(|state| finish_float_out_boy_main_thread_tick(state, &prepared))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup_config(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    startup_time: SystemInstant,
) -> bool {
    let loaded = ctx.with_effects(super::state::load_persisted_config);
    ctx.with_state_mut(|state| {
        state.begin_startup_configure(&loaded, startup_time);
        state.initialize_imu_timeout(startup_time);
        state.take_beeper_configuration_request()
    })
    .unwrap_or(false)
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>) {
    let startup_time = ctx.firmware().clock().now();
    let configure_beeper = run_main_thread_startup_config(ctx, startup_time);
    if configure_beeper {
        let _ = ctx
            .firmware()
            .gpio()
            .write_digital(DigitalPin::PPM, crate::beeper::FloatOutBoyBeeperLevel::Low);
    }
    let migration = ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
    let imu_frequency = ctx.firmware().settings().imu_sample_rate();
    let frequency_epoch = ctx.firmware().clock().now();
    // Publish startup config immediately so the aux thread initializes LEDs without
    // waiting on optional OCV terminal probing (handled asynchronously in aux housekeeping).
    let _ = ctx.with_state_mut(|state| {
        state.finish_startup_configure(migration);
        state.initialize_frequency_tracking(imu_frequency, frequency_epoch);
    });
}

pub(crate) struct FloatOutBoyMainWorker {
    timing: FixedRateLoopTiming,
    loop_timer: vescpkg_rs::HighResInstant,
}

impl vescpkg_rs::Worker for FloatOutBoyMainWorker {
    type State = FloatOutBoyPackageState;

    fn start(ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Self> {
        run_main_thread_startup(ctx);
        Some(Self {
            timing: FixedRateLoopTiming::from_sample_rate(
                crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            ),
            loop_timer: ctx.firmware().clock().high_res_now(),
        })
    }

    fn initial_sleep(&self) -> Duration {
        self.timing.nominal_sleep()
    }

    fn step(&mut self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Duration> {
        let firmware = ctx.firmware();
        let elapsed = firmware.clock().high_res_elapsed_since(self.loop_timer);
        self.loop_timer = firmware.clock().high_res_now();
        // C map: Float Out Boy `footpad_sensor_update` reads ADC1/ADC2 at
        // `third_party/float-out-boy/src/footpad_sensor.c:28-31`; VESC
        // defines those enum slots at `third_party/vesc/lispBM/c_libs/vesc_c_if.h:219-220`.
        let tick = {
            let firmware = ctx.firmware();
            let (footpad_voltage1, footpad_voltage2) = read_float_out_boy_footpads(firmware.gpio());
            let source = ctx.with_state_mut(|state| state.controller_input_source());
            if let Some(source) = source {
                let telemetry = firmware.telemetry();
                let telemetry_snapshot = super::state::snapshot_motor_runtime(&telemetry);
                let firmware_inputs = firmware.inputs();
                let input =
                    super::state::ControllerInputSnapshot::sample(source, firmware_inputs, || {
                        firmware.clock().high_res_now()
                    });
                let imu = firmware.imu();
                let motor = firmware.motor();
                let tick_or_pending = ctx.with_state_mut(|state| {
                    prepare_main_thread_state_tick(
                        state,
                        &MainThreadStateTickInputs {
                            input,
                            telemetry: &telemetry_snapshot,
                            imu: &imu,
                            motor: &motor,
                            footpads: (footpad_voltage1, footpad_voltage2),
                            elapsed,
                        },
                        || firmware.clock().now(),
                        || firmware.clock().high_res_elapsed_since(input.sampled_at()),
                    )
                });

                match tick_or_pending {
                    Some(MainThreadTickOutcome::Finished(tick, foc_audio)) => {
                        if let Some(command) = foc_audio {
                            command.apply(firmware.audio());
                        }
                        Some(tick)
                    }
                    Some(MainThreadTickOutcome::Pending {
                        system_time_ticks,
                        prepared,
                    }) => {
                        if let Some(command) = prepared.foc_audio {
                            command.apply(firmware.audio());
                        }
                        finish_pending_main_thread_tick(ctx, system_time_ticks, prepared)
                    }
                    None => None,
                }
            } else {
                None
            }
        };
        if let Some(level) = tick.and_then(|tick| tick.beeper_pin_level) {
            let _ = ctx.firmware().gpio().write_digital(DigitalPin::PPM, level);
        }
        Some(
            self.timing.sleep_after_work(
                ctx.firmware()
                    .clock()
                    .high_res_elapsed_since(self.loop_timer),
            ),
        )
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_startup(ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>) -> bool {
    let firmware = ctx.firmware();
    let threads = firmware.threads();
    while !threads.should_terminate()
        && !ctx
            .with_state_mut(|state| state.startup_configured())
            .unwrap_or(false)
    {
        threads.sleep_for(Duration::from_millis(1));
    }
    if threads.should_terminate() {
        return false;
    }
    let (footpad_voltage1, footpad_voltage2) = read_float_out_boy_footpads(firmware.gpio());
    let _ = ctx.with_state_mut(|state| {
        state.setup_loaded_led_hardware_after_threads(footpad_voltage1, footpad_voltage2);
    });
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    true
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_led_step(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    system_time_ticks: SystemInstant,
    current_time: f32,
    changed_imu_sample_rate: Option<vescpkg_rs::SampleRate>,
) {
    let mut led_tick = ctx.with_state_mut(|state| {
        if let Some(rate) = changed_imu_sample_rate {
            state.recalibrate_imu_frequency(rate, system_time_ticks);
        }
        prepare_float_out_boy_aux_thread_tick(state, system_time_ticks)
    });
    // Sample after releasing the state lock so any confirmation captured in
    // the detached tick starts no later than the frame rendered below.
    if let Some(tick) = led_tick.as_mut() {
        let telemetry = ctx.firmware().telemetry();
        tick.run(&telemetry, current_time, |_| {});
    }
    let _ = ctx.with_state_mut(|state| {
        if let Some(tick) = led_tick.take() {
            state.finish_internal_led_tick(tick);
        }
    });
    // If shutdown prevented returning `led_tick` to shared state, dropping
    // `led_tick` at scope exit tears down its `Ws2812Strip` via RAII and automatically
    // retains the pinned DMA buffer and peripheral lease if teardown fails.
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_housekeeping_step(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    odometer: OdometerMeters,
    system_time_ticks: SystemInstant,
) {
    use super::state::{AuxBackupOutcome, AuxHousekeepingPlan, AuxMotorConfigRefresh};

    let plan = ctx
        .with_state(|state| state.plan_aux_housekeeping(odometer, system_time_ticks))
        .unwrap_or(AuxHousekeepingPlan::Idle);
    let run_ocv = matches!(plan, AuxHousekeepingPlan::Idle);
    let refresh_motor_config = match plan {
        AuxHousekeepingPlan::AttemptBackup(pending) => {
            let outcome = ctx.with_effects(|effects| {
                AuxBackupOutcome::from_store_result(&effects.inputs().store_backup())
            });
            ctx.with_state_mut(|state| state.finish_aux_backup(pending, outcome))
                .unwrap_or(AuxMotorConfigRefresh::Skip)
        }
        AuxHousekeepingPlan::RefreshMotorConfig => AuxMotorConfigRefresh::Due,
        AuxHousekeepingPlan::Idle => AuxMotorConfigRefresh::Skip,
    };
    match refresh_motor_config {
        AuxMotorConfigRefresh::Due => {
            let firmware = ctx.firmware();
            let telemetry = firmware.telemetry();
            let config = snapshot_motor_config(&telemetry, firmware.settings());
            let _ = ctx.with_state_mut(|state| {
                state.finish_aux_motor_config_refresh(config, system_time_ticks);
            });
        }
        AuxMotorConfigRefresh::Skip => {}
    }
    if run_ocv {
        run_aux_ocv_housekeeping(ctx);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_ocv_housekeeping(ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>) {
    use super::state::ParkedOcvAction;

    let now = ctx.firmware().clock().now();
    let ocv_action = ctx
        .with_state_mut(|state| {
            if state.ocv_startup_probe_due(now) {
                (true, None)
            } else {
                (false, state.parked_ocv_action_ready(now))
            }
        })
        .unwrap_or((false, None));
    if ocv_action.0 {
        let outcome = probe_ocv_support(ctx.firmware().commands(), ctx.firmware().threads());
        let now = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.apply_ocv_probe_outcome(outcome, now);
        });
    } else if let Some(action) = ocv_action.1 {
        // Re-check parked readiness immediately before dispatching the terminal command.
        let now = ctx.firmware().clock().now();
        let still_ready = ctx
            .with_state_mut(|state| state.parked_ocv_action_ready(now) == Some(action))
            .unwrap_or(false);
        if still_ready {
            match action {
                ParkedOcvAction::CheckRest { generation } => {
                    let patterns = vescpkg_rs::TerminalProbePatterns {
                        primary_prefix: b"Coverage",
                        primary_contains: Some(b"rest qualified"),
                        secondary_prefix: None,
                        reject_prefix: Some(b"Invalid command: batt_soc"),
                    };
                    let outcome = ctx.firmware().commands().probe_terminal_branch(
                        ctx.firmware().threads(),
                        b"batt_soc ocv",
                        patterns,
                        50,
                    );
                    let now = ctx.firmware().clock().now();
                    let _ = ctx.with_state_mut(|state| {
                        state.complete_parked_ocv_rest_check(generation, now, outcome);
                    });
                }
                ParkedOcvAction::Save { generation } => {
                    let outcome = ctx.firmware().commands().probe_terminal_prefix(
                        ctx.firmware().threads(),
                        b"batt_soc ocv save",
                        b"OCV EEPROM: saved",
                        50,
                    );
                    let now = ctx.firmware().clock().now();
                    let _ = ctx.with_state_mut(|state| {
                        state.complete_parked_ocv_save(generation, now, outcome);
                    });
                }
            }
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    last_imu_sample_rate: &mut vescpkg_rs::SampleRate,
) {
    let (odometer, system_time_ticks, current_time, changed_imu_sample_rate) = {
        let firmware = ctx.firmware();
        let odometer = firmware.telemetry().odometer();
        let clock = firmware.clock();
        let system_time_ticks = clock.now();
        let current_imu_sample_rate = firmware.settings().imu_sample_rate();
        let changed_imu_sample_rate =
            (current_imu_sample_rate != *last_imu_sample_rate).then(|| {
                *last_imu_sample_rate = current_imu_sample_rate;
                current_imu_sample_rate
            });
        (
            odometer,
            system_time_ticks,
            clock.uptime().as_seconds(),
            changed_imu_sample_rate,
        )
    };
    run_aux_led_step(
        ctx,
        system_time_ticks,
        current_time,
        changed_imu_sample_rate,
    );
    run_aux_housekeeping_step(ctx, odometer, system_time_ticks);
}

pub(crate) struct FloatOutBoyAuxWorker {
    last_imu_sample_rate: vescpkg_rs::SampleRate,
}

impl vescpkg_rs::Worker for FloatOutBoyAuxWorker {
    type State = FloatOutBoyPackageState;

    fn start(ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Self> {
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        if !run_aux_thread_startup(ctx) {
            return None;
        }
        Some(Self {
            last_imu_sample_rate: ctx.firmware().settings().imu_sample_rate(),
        })
    }

    fn step(&mut self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) -> Option<Duration> {
        run_aux_thread_tick(ctx, &mut self.last_imu_sample_rate);
        Some(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )))
    }
}

#[cfg(test)]
mod tests;
