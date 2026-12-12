//! Float Out Boy runtime-thread startup helpers.
//!
//! Source oracle: Float Out Boy v1.2.1 `third_party/float-out-boy/src/main.c:2439-2449`
//! spawns the main and aux threads after loader metadata setup and before the registration tail.

use super::state::FloatOutBoyPackageState;
use super::state::snapshot_motor_config;
use core::time::Duration;
use vescpkg_rs::prelude::{TimestampTicks, VescSeconds};
use vescpkg_rs::{
    AdcVoltage, AnalogPin, DigitalPin, FirmwareThreads, FixedRateLoopTiming, Imu, MotorOutput,
    MotorTelemetry, OdometerMeters, ThreadPriority,
};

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
        vescpkg_rs::ThreadSpec::stateful::<FloatOutBoyMainThread, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB main"),
        ),
        vescpkg_rs::ThreadSpec::stateful::<FloatOutBoyAuxThread, FLOAT_OUT_BOY_WORKING_AREA_BYTES>(
            vescpkg_rs::thread_name!("FOB aux"),
        ),
    )
}

/// Run Float Out Boy's source-backed main thread tick loop.
///
/// Upstream `float_out_boy_thd` calls `configure(d)` at
/// `third_party/float-out-boy/src/main.c:770`, then loops until `should_terminate()` at
/// `third_party/float-out-boy/src/main.c:772`. This narrow Rust tick ports the currently
/// source-backed caller tick, then sleeps the configured `loop_time_us` like
/// `third_party/float-out-boy/src/main.c:1080`.
#[cfg(test)]
pub(crate) fn run_float_out_boy_main_thread_with<F: FnMut() -> u32>(
    threads: &impl FirmwareThreads,
    mut tick: F,
) {
    while !threads.should_terminate() {
        threads.sleep_for(Duration::from_micros(u64::from(tick())));
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyMainThreadTick {
    #[cfg(test)]
    pub(crate) sleep_us: u32,
    pub(crate) beeper_pin_level: Option<vescpkg_rs::DigitalOutputLevel>,
}

#[derive(Clone, Copy)]
struct FloatOutBoyMainThreadPrepare {
    alert_level: Option<crate::beeper::FloatOutBoyBeeperLevel>,
    restore_flywheel_config: bool,
    foc_audio: Option<super::state::FloatOutBoyHapticAudioCommand>,
}

fn prepare_float_out_boy_main_thread_tick(
    state: &mut FloatOutBoyPackageState,
    telemetry: &super::state::MotorRuntimeSnapshot,
    imu: &impl Imu,
    motor: &impl MotorOutput,
    footpads: (AdcVoltage, AdcVoltage),
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> FloatOutBoyMainThreadPrepare {
    // C map: `float_out_boy_thd` refreshes runtime inputs, executes state/control
    // logic, applies motor control, then sleeps `loop_time_us` through
    // `third_party/float-out-boy/src/main.c:772-1080`.
    // C calls `beeper_update` before its state switch at
    // `third_party/float-out-boy/src/main.c:776-824`.
    let alert_level = state.tick_beeper_at(system_time_ticks);
    let (restore_flywheel_config, foc_audio) = state.refresh_main_loop_runtime_state_elapsed(
        telemetry,
        imu,
        motor,
        footpads,
        system_time_ticks,
        elapsed,
    );
    FloatOutBoyMainThreadPrepare {
        alert_level,
        restore_flywheel_config,
        foc_audio,
    }
}

fn finish_float_out_boy_main_thread_tick(
    state: &mut FloatOutBoyPackageState,
    prepared: FloatOutBoyMainThreadPrepare,
) -> FloatOutBoyMainThreadTick {
    let beeper_level = state.take_beeper_level().or(prepared.alert_level);

    let configure_beeper = state.take_beeper_configuration_request();
    let beeper_pin_level = match beeper_level {
        None if configure_beeper => Some(crate::beeper::FloatOutBoyBeeperLevel::Low),
        level => level,
    };

    FloatOutBoyMainThreadTick {
        #[cfg(test)]
        sleep_us: FloatOutBoyPackageState::configured_loop_time_us(),
        beeper_pin_level,
    }
}

#[cfg(test)]
#[inline]
pub(crate) fn tick_float_out_boy_main_thread_with(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    imu: &impl Imu,
    motor: &impl MotorOutput,
    footpad_adc1: AdcVoltage,
    footpad_adc2: AdcVoltage,
    system_time_ticks: TimestampTicks,
) -> FloatOutBoyMainThreadTick {
    let elapsed = VescSeconds::from_seconds(
        f32::from(
            u16::try_from(FloatOutBoyPackageState::configured_loop_time_us()).unwrap_or(u16::MAX),
        ) / 1_000_000.0,
    );
    tick_float_out_boy_main_thread_with_elapsed(
        state,
        telemetry,
        imu,
        motor,
        footpad_adc1,
        footpad_adc2,
        system_time_ticks,
        elapsed,
    )
}

#[cfg(test)]
#[inline]
#[allow(clippy::too_many_arguments)]
pub(crate) fn tick_float_out_boy_main_thread_with_elapsed(
    state: &mut FloatOutBoyPackageState,
    telemetry: &impl MotorTelemetry,
    imu: &impl Imu,
    motor: &impl MotorOutput,
    footpad_adc1: AdcVoltage,
    footpad_adc2: AdcVoltage,
    system_time_ticks: TimestampTicks,
    elapsed: VescSeconds,
) -> FloatOutBoyMainThreadTick {
    if !state.motor_config_initialized_for_test() {
        let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            effects.firmware().settings()
        });
        state.refresh_motor_config_runtime_state(telemetry, settings);
    }
    let telemetry_snapshot = super::state::snapshot_motor_runtime(telemetry);
    let prepared = prepare_float_out_boy_main_thread_tick(
        state,
        &telemetry_snapshot,
        imu,
        motor,
        (footpad_adc1, footpad_adc2),
        system_time_ticks,
        elapsed,
    );
    if let Some(command) = prepared.foc_audio {
        let audio =
            vescpkg_rs::test_support::with_firmware_effects(|effects| effects.firmware().audio());
        command.apply(audio);
    }
    if prepared.restore_flywheel_config {
        let loaded =
            vescpkg_rs::test_support::with_firmware_effects(super::state::load_persisted_config);
        state.begin_restore_persisted_config(&loaded, system_time_ticks);
        state.finish_config_eeprom_read();
        let migration = vescpkg_rs::test_support::with_firmware_effects(
            super::state::migrate_legacy_firmware_imu_settings,
        );
        state.finish_configure_active(migration);
    }
    finish_float_out_boy_main_thread_tick(state, prepared)
}

/// Run Float Out Boy's source-backed auxiliary thread scheduler shell.
///
/// Upstream `aux_thd` optionally lowers its current thread priority at
/// `third_party/float-out-boy/src/main.c:1133-1135`, checks the non-running odometer backup
/// threshold from `main.c:1142-1146`, loops until `should_terminate()` at `main.c:1139`,
/// and sleeps at `1e6 / LEDS_REFRESH_RATE` at `main.c:1155`. The refresh rate is `30` in
/// `third_party/float-out-boy/src/leds.h:26`.
#[cfg(test)]
pub(crate) fn run_float_out_boy_aux_thread_with(threads: &impl FirmwareThreads) {
    if let Ok(priority) = ThreadPriority::try_new(-1) {
        let _ = threads.set_priority(priority);
    }
    while !threads.should_terminate() {
        threads.sleep_for(Duration::from_micros(u64::from(
            FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
        )));
    }
}

/// Refresh the source-backed auxiliary state and report whether a backup is due.
///
/// `aux_thd` renders LEDs, conditionally stores the backup, then refreshes motor
/// configuration after a strict half-second interval at
/// `third_party/float-out-boy/src/main.c:1131-1155`.
pub(crate) fn prepare_float_out_boy_aux_thread_tick(
    state: &mut FloatOutBoyPackageState,
    system_time_ticks: TimestampTicks,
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
        system_time_ticks: TimestampTicks,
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
    now: impl FnOnce() -> TimestampTicks,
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
    if !prepared.restore_flywheel_config
        && !state.deferred_config_persistence_ready(system_time_ticks)
        && !state.deferred_trail_config_persistence_ready(system_time_ticks)
    {
        MainThreadTickOutcome::Finished(
            finish_float_out_boy_main_thread_tick(state, prepared),
            prepared.foc_audio,
        )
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
    const OCV_ENABLE_POLL_STEPS_10MS: u16 = 25;
    for attempt in 0..2 {
        match commands.probe_terminal_prefix(
            threads,
            b"batt_soc ocv enable",
            b"OCV learn enabled",
            OCV_ENABLE_POLL_STEPS_10MS,
        ) {
            Ok(vescpkg_rs::TerminalProbeOutcome::Matched) => {
                return super::state::OcvProbeOutcome::Supported;
            }
            Ok(vescpkg_rs::TerminalProbeOutcome::Unmatched) => {
                return super::state::OcvProbeOutcome::Unsupported;
            }
            Ok(vescpkg_rs::TerminalProbeOutcome::NoReply) => {
                if attempt == 0 && !threads.should_terminate() {
                    threads.sleep_for(Duration::from_millis(10));
                    continue;
                }
                return super::state::OcvProbeOutcome::TransientFailure;
            }
            Err(err) => {
                if err == vescpkg_rs::CommandError::Unavailable {
                    return super::state::OcvProbeOutcome::Unsupported;
                }
                if err == vescpkg_rs::CommandError::Busy
                    && attempt == 0
                    && !threads.should_terminate()
                {
                    threads.sleep_for(Duration::from_millis(10));
                    continue;
                }
                return super::state::OcvProbeOutcome::TransientFailure;
            }
        }
    }
    super::state::OcvProbeOutcome::TransientFailure
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn finish_pending_main_thread_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    system_time_ticks: TimestampTicks,
    prepared: FloatOutBoyMainThreadPrepare,
) -> Option<FloatOutBoyMainThreadTick> {
    if prepared.restore_flywheel_config {
        let loaded = ctx.with_effects(super::state::load_persisted_config);
        let now = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.begin_restore_persisted_config(&loaded, now);
            state.finish_config_eeprom_read();
        });
        let migration = ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        let _ = ctx.with_state_mut(|state| state.finish_configure_active(migration));
    }

    if let Some(config) = ctx
        .with_state_mut(|state| state.begin_deferred_config_persistence(system_time_ticks))
        .flatten()
    {
        let stored =
            ctx.with_effects(|effects| super::state::store_persisted_config(effects, &config));
        let migration = ctx.with_effects(super::state::migrate_legacy_firmware_imu_settings);
        let finished_at = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.finish_config_persistence(&config, stored, finished_at);
            #[cfg(test)]
            state.record_firmware_imu_migration(migration);
        });
        #[cfg(not(test))]
        let _ = migration;
    }

    if let Some(config) = ctx
        .with_state_mut(|state| state.begin_deferred_trail_config_persistence(system_time_ticks))
        .flatten()
    {
        let stored = ctx
            .with_effects(|effects| super::state::store_companion_trail_config(effects, &config));
        let finished_at = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.finish_trail_config_persistence(&config, stored, finished_at);
        });
    }

    ctx.with_state_mut(|state| finish_float_out_boy_main_thread_tick(state, prepared))
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup_config(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    startup_time: TimestampTicks,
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
fn run_main_thread_startup_trail_config(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
) {
    // Only apply the startup EEPROM load if no runtime SetTrailConfig has been
    // accepted yet (initial boot revision is 0 and no persistence write is queued).
    let trail_loaded = ctx.with_effects(super::state::load_companion_trail_config);
    let _ = ctx.with_state_mut(|state| {
        state.apply_persisted_trail_config_if_current(&trail_loaded, 0);
    });
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_main_thread_startup(ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>) {
    let startup_time = ctx.firmware().clock().now();
    let configure_beeper = run_main_thread_startup_config(ctx, startup_time);
    run_main_thread_startup_trail_config(ctx);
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

#[derive(Default)]
struct FloatOutBoyMainThread;

impl vescpkg_rs::FirmwareThread for FloatOutBoyMainThread {
    type State = FloatOutBoyPackageState;

    fn run(self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) {
        // C map: Float Out Boy v1.2.1 `float_out_boy_thd` starts at
        // `third_party/float-out-boy/src/main.c:767`.
        run_main_thread_startup(ctx);

        let timing = FixedRateLoopTiming::from_sample_rate(
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
        );
        let mut next_sleep = timing.nominal_sleep();
        let mut loop_timer = ctx.firmware().clock().timer_now();
        while !ctx.firmware().threads().should_terminate() {
            let firmware = ctx.firmware();
            firmware.threads().sleep_for(next_sleep);
            let elapsed = firmware.clock().timer_elapsed_since(loop_timer);
            loop_timer = firmware.clock().timer_now();
            // C map: Float Out Boy `footpad_sensor_update` reads ADC1/ADC2 at
            // `third_party/float-out-boy/src/footpad_sensor.c:28-31`; VESC
            // defines those enum slots at `third_party/vesc/lispBM/c_libs/vesc_c_if.h:219-220`.
            let tick = {
                let firmware = ctx.firmware();
                let (footpad_voltage1, footpad_voltage2) =
                    read_float_out_boy_footpads(firmware.gpio());
                let source = ctx.with_state_mut(|state| state.controller_input_source());
                if let Some(source) = source {
                    let telemetry = firmware.telemetry();
                    let sampled_at = firmware.clock().now();
                    let mut telemetry_snapshot = super::state::snapshot_motor_runtime(&telemetry);
                    telemetry_snapshot.sampled_at = Some(sampled_at);
                    let firmware_inputs = firmware.inputs();
                    let input = super::state::ControllerInputSnapshot::sample(
                        source,
                        firmware_inputs,
                        || firmware.clock().timer_now(),
                    );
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
                            || firmware.clock().timer_elapsed_since(input.sampled_at),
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
            next_sleep =
                timing.sleep_after_work(ctx.firmware().clock().timer_elapsed_since(loop_timer));
        }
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
    system_time_ticks: TimestampTicks,
    current_time: f32,
    changed_imu_sample_rate: Option<vescpkg_rs::prelude::SampleRate>,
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
    // `led_tick` tears down its `Ws2812Strip` via RAII and automatically
    // retains the pinned DMA buffer and peripheral lease if teardown fails.
    drop(led_tick);
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_housekeeping_step(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    odometer: OdometerMeters,
    system_time_ticks: TimestampTicks,
) {
    let finish = ctx.with_state_mut(|state| {
        let backup_due = state.aux_backup_due(odometer);
        let refresh_motor_config =
            !backup_due && state.aux_motor_config_refresh_due(system_time_ticks);
        (backup_due, refresh_motor_config)
    });
    let (backup_due, mut refresh_motor_config) = finish.unwrap_or((false, false));
    if backup_due {
        let stored = ctx.with_effects(|effects| effects.inputs().store_backup().is_ok());
        refresh_motor_config = ctx
            .with_state_mut(|state| {
                state.record_aux_backup_result(odometer, stored);
                state.aux_motor_config_refresh_due(system_time_ticks)
            })
            .unwrap_or(false);
    }
    if refresh_motor_config {
        let firmware = ctx.firmware();
        let telemetry = firmware.telemetry();
        let config = snapshot_motor_config(&telemetry, firmware.settings());
        let _ = ctx.with_state_mut(|state| {
            state.finish_aux_motor_config_refresh(config, system_time_ticks);
        });
    }
    if !backup_due && !refresh_motor_config {
        run_aux_ocv_housekeeping(ctx);
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_ocv_housekeeping(ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>) {
    let now = ctx.firmware().clock().now();
    let ocv_action = ctx
        .with_state_mut(|state| {
            if state.ocv_startup_probe_due(now) {
                (true, None)
            } else {
                (false, state.parked_ocv_save_ready(now))
            }
        })
        .unwrap_or((false, None));
    if ocv_action.0 {
        let outcome = probe_ocv_support(ctx.firmware().commands(), ctx.firmware().threads());
        let now = ctx.firmware().clock().now();
        let _ = ctx.with_state_mut(|state| {
            state.apply_ocv_probe_outcome(outcome, now);
        });
    } else if let Some(dispatch_gen) = ocv_action.1 {
        // Re-check parked readiness immediately before dispatching the terminal save.
        let now = ctx.firmware().clock().now();
        let still_ready = ctx
            .with_state_mut(|state| state.parked_ocv_save_ready(now) == Some(dispatch_gen))
            .unwrap_or(false);
        if still_ready {
            let outcome = ctx.firmware().commands().probe_terminal_prefix(
                ctx.firmware().threads(),
                b"batt_soc ocv save",
                b"OCV EEPROM: saved",
                50,
            );
            let now = ctx.firmware().clock().now();
            let _ = ctx.with_state_mut(|state| {
                state.complete_parked_ocv_save(dispatch_gen, now, outcome);
            });
        }
    }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn run_aux_thread_tick(
    ctx: &mut vescpkg_rs::ThreadContext<FloatOutBoyPackageState>,
    last_imu_sample_rate: &mut vescpkg_rs::prelude::SampleRate,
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

#[derive(Default)]
struct FloatOutBoyAuxThread;

impl vescpkg_rs::FirmwareThread for FloatOutBoyAuxThread {
    type State = FloatOutBoyPackageState;

    fn run(self, ctx: &mut vescpkg_rs::ThreadContext<Self::State>) {
        // C map: Float Out Boy v1.2.1 `aux_thd` starts at
        // `third_party/float-out-boy/src/main.c:1130`.
        if !run_aux_thread_startup(ctx) {
            return;
        }
        let mut last_imu_sample_rate = ctx.firmware().settings().imu_sample_rate();
        while !ctx.firmware().threads().should_terminate() {
            run_aux_thread_tick(ctx, &mut last_imu_sample_rate);
            ctx.firmware()
                .threads()
                .sleep_for(Duration::from_micros(u64::from(
                    FLOAT_OUT_BOY_AUX_LOOP_TIME_US,
                )));
        }
    }
}

#[cfg(test)]
mod tests;
