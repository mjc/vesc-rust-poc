use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::beeper::{FloatOutBoyBeeper, FloatOutBoyBeeperAlert};
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
#[cfg(test)]
use crate::protocol::{FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAppDataCommand};
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyChargingState, FloatOutBoyFootpadState, FloatOutBoyMode,
    FloatOutBoyRealtimeAtrAccelerationDiff, FloatOutBoyRealtimeAtrSpeedBoost,
    FloatOutBoyRealtimeControlLatency, FloatOutBoyRealtimeLiveValues, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::AdcVoltage;
use vescpkg_rs::BmsSample;
use vescpkg_rs::OdometerMeters;
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    Angle, BatteryVoltage, Current, Distance, MosfetTemperature, MotorCurrent, MotorTemperature,
    Ratio, Rpm, SystemInstant, VescSeconds,
};
#[cfg(test)]
use vescpkg_rs::{FirmwareVersion, SignedRatio};
use vescpkg_rs::{Imu, ImuReadSample, MotorOutput, MotorTelemetry, ReadToken};

mod alerts;
#[cfg(test)]
mod balance_tests;
#[cfg(test)]
pub(in crate::package) mod bms_runtime;
#[cfg(not(test))]
mod bms_runtime;
mod charging;
mod config_runtime;
mod config_storage;
pub(in crate::package) use config_storage::PreparedConfigRestore;
mod darkride;
mod data_recorder;
#[cfg(test)]
mod data_recorder_tests;
mod flywheel;
mod footpad_runtime;
mod frequency_tracker;
#[cfg(test)]
mod frequency_tracker_tests;
mod handtest;
mod haptic_feedback;
mod imu_runtime;
mod internal_leds;
mod konami;
mod lcm;
mod limits;
mod motor_kinematics;
mod motor_runtime;
#[cfg(test)]
mod motor_telemetry_tests;
mod packet_response;
mod remote_control;
mod reverse_stop;
#[cfg(test)]
mod reverse_stop_tests;
mod ride_modifiers;
#[cfg(test)]
mod runtime_tests;
mod transition;
#[cfg(test)]
mod transition_tests;
mod tuning;
#[cfg(test)]
mod tuning_tests;

pub(in crate::package) use alerts::{ALERTS_RESPONSE_CAPACITY, encode_alerts_list};
use config_storage::DeferredConfigPersistence;
#[cfg(test)]
pub(in crate::package) use config_storage::{FirmwareImuMigration, FloatOutBoyConfigLoadOutcome};
pub(in crate::package) use config_storage::{
    FloatOutBoyPersistedConfig, load_persisted_config, migrate_legacy_firmware_imu_settings,
    store_persisted_config,
};
pub(in crate::package) use config_storage::{OcvProbeOutcome, ParkedOcvAction};
use darkride::DarkRide;
use data_recorder::FloatOutBoyDataRecorder;
pub(in crate::package) use data_recorder::{DATA_RESPONSE_CAPACITY, DATA_RESPONSE_HEADER_LEN};
use flywheel::FloatOutBoyFlywheelRuntime;
pub(in crate::package) use haptic_feedback::HapticAudioCommand as FloatOutBoyHapticAudioCommand;
use haptic_feedback::{
    HapticAudioCommand, HapticFeedbackInput, HapticFeedbackState, update_haptic_feedback,
};
use imu_runtime::ImuRuntimeSnapshot;
pub(in crate::package) use internal_leds::FloatOutBoyInternalLedTick;
use konami::FloatOutBoyKonami;
use lcm::LcmState;
pub(in crate::package) use lcm::{
    LcmPollTelemetrySnapshot, encode_lcm_battery_response, encode_lights_control_response,
};
use motor_kinematics::MotorKinematicsTracker;
pub(in crate::package) use motor_runtime::{
    MotorConfigSnapshot, MotorRuntimeSnapshot, snapshot_motor_config, snapshot_motor_runtime,
};
pub(in crate::package) use packet_response::{
    AllDataQueryPlan, RealtimeTelemetrySnapshot, RuntimeAllDataTelemetrySnapshot,
    prepare_all_data_query, reply_all_data, reply_info_snapshot, reply_legacy_realtime_data,
    reply_realtime_data, reply_realtime_data_ids, reply_realtime_selected,
};
pub(in crate::package) use remote_control::ControllerInputSnapshot;
#[cfg(test)]
pub(in crate::package) use remote_control::ControllerInputSource;
use remote_control::RemoteControlState;
use reverse_stop::ReverseStop;
use ride_modifiers::{RideModifierInput, RideModifierState};
use transition::{
    FloatOutBoyStateTransitionAction, FloatOutBoyStateTransitionEffect,
    FloatOutBoyStateTransitionInput, FloatOutBoyStopReason, float_out_boy_state_transition,
};

// C map: `aux_thd` stores backup data after more than 200 m while not running
// at `third_party/float-out-boy/src/main.c:1142-1146`.
const FLOAT_OUT_BOY_AUX_BACKUP_DISTANCE_METERS: u64 = 200;
const AUX_BACKUP_RETRY_COOLDOWN: TickDuration = TickDuration::saturating_from_secs(5);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum AuxBackupCooldown {
    #[default]
    Ready,
    CoolingDown(SystemInstant),
}

impl AuxBackupCooldown {
    fn is_ready(self, now: SystemInstant) -> bool {
        match self {
            Self::Ready => true,
            Self::CoolingDown(timer) => {
                now.wrapping_duration_since(timer) > AUX_BACKUP_RETRY_COOLDOWN
            }
        }
    }
}

/// Result of one auxiliary EEPROM backup write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum AuxBackupOutcome {
    Stored,
    Failed,
}

impl AuxBackupOutcome {
    pub(in crate::package) fn from_store_result<T, E>(result: &Result<T, E>) -> Self {
        match result {
            Ok(_) => Self::Stored,
            Err(_) => Self::Failed,
        }
    }
}

/// Snapshot proving an auxiliary backup attempt was due at `now` for `odometer`.
#[derive(Debug, PartialEq, Eq)]
pub(in crate::package) struct PendingAuxBackup {
    odometer: OdometerMeters,
    now: SystemInstant,
}

/// Scheduled work for one auxiliary housekeeping step.
#[derive(Debug, PartialEq, Eq)]
pub(in crate::package) enum AuxHousekeepingPlan {
    AttemptBackup(PendingAuxBackup),
    RefreshMotorConfig,
    Idle,
}

/// Whether the auxiliary thread should refresh its cached motor configuration this tick.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum AuxMotorConfigRefresh {
    Due,
    Skip,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct AuxBackupState {
    odometer: OdometerMeters,
    cooldown: AuxBackupCooldown,
}

impl AuxBackupState {
    fn reset(&mut self, odometer: OdometerMeters) {
        self.odometer = odometer;
        self.cooldown = AuxBackupCooldown::Ready;
    }

    fn threshold_crossed(&self, odometer: OdometerMeters) -> bool {
        odometer.as_meters()
            > self
                .odometer
                .as_meters()
                .saturating_add(FLOAT_OUT_BOY_AUX_BACKUP_DISTANCE_METERS)
    }

    fn is_due(&self, odometer: OdometerMeters, now: SystemInstant) -> bool {
        self.threshold_crossed(odometer) && self.cooldown.is_ready(now)
    }

    fn record(&mut self, odometer: OdometerMeters, outcome: AuxBackupOutcome, now: SystemInstant) {
        match outcome {
            AuxBackupOutcome::Stored => {
                self.odometer = odometer;
                self.cooldown = AuxBackupCooldown::Ready;
            }
            AuxBackupOutcome::Failed => {
                self.cooldown = AuxBackupCooldown::CoolingDown(now);
            }
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct BeeperRuntimeFlags {
    pin_configured: bool,
    duty_warning_active: bool,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
struct LedRuntimeOverrides {
    enabled: Option<bool>,
    headlights_enabled: Option<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct KonamiRuntime {
    flywheel: FloatOutBoyKonami,
    headlights_on: FloatOutBoyKonami,
    headlights_off: FloatOutBoyKonami,
}

impl Default for KonamiRuntime {
    fn default() -> Self {
        Self {
            flywheel: FloatOutBoyKonami::flywheel(),
            headlights_on: FloatOutBoyKonami::headlights_on(),
            headlights_off: FloatOutBoyKonami::headlights_off(),
        }
    }
}

/// Delay timers gating RUNNING stop conditions and post-stop dirty landings.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct FaultTimers {
    pub(super) switch: SystemInstant,
    pub(super) switch_half: SystemInstant,
    pub(super) angle_pitch: SystemInstant,
    pub(super) angle_roll: SystemInstant,
}

impl FaultTimers {
    /// Restart all fault delay timers together when engaging RUNNING.
    pub(super) fn reset_on_engage(&mut self, now: SystemInstant) {
        self.switch = now;
        self.switch_half = now;
        self.angle_pitch = now;
        self.angle_roll = now;
    }

    /// Refresh the dirty-landing pitch window when stopping upright on full switch.
    pub(super) fn record_stop(
        &mut self,
        now: SystemInstant,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
    ) {
        if stop_condition == Some(FloatOutBoyStopCondition::SwitchFull) && !darkride_active {
            self.angle_pitch = now;
        }
    }

    /// Return whether an upright full-switch stop is still within the 1 s dirty-landing window.
    pub(super) fn dirty_landing_window_open(
        self,
        now: SystemInstant,
        stop_condition: FloatOutBoyStopCondition,
    ) -> bool {
        stop_condition == FloatOutBoyStopCondition::SwitchFull
            && now.wrapping_duration_since(self.angle_pitch)
                <= TickDuration::saturating_from_secs(1)
    }
}

const IMU_TIMEOUT: vescpkg_rs::VescSeconds = vescpkg_rs::VescSeconds::from_seconds(0.1);
const IMU_RECOVERY_GRACE: TickDuration = TickDuration::saturating_from_millis(200);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum ImuTimeoutTracker {
    #[default]
    Disabled,
    Monitoring {
        last_sample: SystemInstant,
        grace_start: SystemInstant,
    },
    TimedOut {
        last_sample: SystemInstant,
        last_timeout: SystemInstant,
    },
}

impl ImuTimeoutTracker {
    pub(super) fn init(&mut self, now: SystemInstant) {
        *self = Self::Monitoring {
            last_sample: now,
            grace_start: now,
        };
    }

    pub(super) fn record_sample(&mut self, now: SystemInstant) {
        match self {
            Self::Disabled => {
                *self = Self::Monitoring {
                    last_sample: now,
                    grace_start: SystemInstant::from_ticks(0),
                };
            }
            // Only the main loop can clear a timeout after checking sample age.
            Self::Monitoring { last_sample, .. } | Self::TimedOut { last_sample, .. } => {
                *last_sample = now;
            }
        }
    }

    pub(super) fn check(&mut self, now: SystemInstant) -> bool {
        let (last_sample, grace_start) = match *self {
            Self::Disabled => return false,
            Self::Monitoring {
                last_sample,
                grace_start,
            } => (last_sample, grace_start),
            Self::TimedOut {
                last_sample,
                last_timeout,
            } => (last_sample, last_timeout),
        };
        if now.wrapping_duration_since(last_sample) > IMU_TIMEOUT.saturating_to_ticks() {
            *self = Self::TimedOut {
                last_sample,
                last_timeout: now,
            };
            true
        } else {
            *self = Self::Monitoring {
                last_sample,
                grace_start,
            };
            false
        }
    }

    pub(super) fn data_settled(self, now: SystemInstant) -> bool {
        match self {
            Self::Disabled => true,
            Self::Monitoring { grace_start, .. } => {
                now.wrapping_duration_since(grace_start) > IMU_RECOVERY_GRACE
            }
            Self::TimedOut { .. } => false,
        }
    }
}

#[test]
fn imu_recovery_requires_a_fresh_check_and_grace_after_the_last_timeout() {
    let mut tracker = ImuTimeoutTracker::default();
    let at = SystemInstant::from_ticks;
    assert!(tracker.data_settled(at(0)));
    tracker.init(at(100));
    assert!(!tracker.check(at(1_100)));
    assert!(tracker.check(at(1_101)));
    assert!(tracker.check(at(2_000)));
    tracker.record_sample(at(4_000));
    assert!(!tracker.check(at(4_000)));
    assert!(!tracker.data_settled(at(4_000)));
    assert!(tracker.data_settled(at(4_001)));

    assert!(tracker.check(at(5_001)));
    tracker.record_sample(at(7_002));
    assert!(!tracker.data_settled(at(7_002)));
    assert!(!tracker.check(at(7_002)));
    assert!(tracker.data_settled(at(7_002)));
}

#[cfg(test)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TestDiagnostics {
    config_load_outcome: FloatOutBoyConfigLoadOutcome,
    firmware_imu_migration: FirmwareImuMigration,
    aux_backup_failures: u32,
    firmware_version: Option<FirmwareVersion>,
}

#[cfg(test)]
impl TestDiagnostics {
    fn new() -> Self {
        Self::default()
    }
}

#[cfg(not(test))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct TestDiagnostics;

#[cfg(not(test))]
impl TestDiagnostics {
    const fn new() -> Self {
        Self
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum MotorTelemetrySampling {
    #[default]
    Unsampled,
    Sampled,
}

/// Float Out Boy package state.
#[derive(Debug)]
#[cfg_attr(test, derive(Clone, PartialEq))]
pub struct FloatOutBoyPackageState {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    serialized_config: FloatOutBoyConfigImage,
    deferred_config_persistence: DeferredConfigPersistence,
    ocv_parked_save: config_storage::OcvParkedSaveState,
    motor_telemetry_sampling: MotorTelemetrySampling,
    startup_configured: bool,
    data_recorder: FloatOutBoyDataRecorder,
    alert_tracker: vescpkg_rs::FirmwareFaultHistory<20>,
    lcm: LcmState,
    led_runtime_overrides: LedRuntimeOverrides,
    konami: KonamiRuntime,
    haptic_feedback: HapticFeedbackState,
    beeper: FloatOutBoyBeeper,
    beeper_flags: BeeperRuntimeFlags,
    bms: bms_runtime::BmsRuntimeState,
    flywheel: FloatOutBoyFlywheelRuntime,
    traction_control: bool,
    motor_control: super::motor_control::MotorControl,
    balance_filter: BalanceFilter,
    balance_filter_accel_smoothing: Ratio,
    imu_timeout: ImuTimeoutTracker,
    latency_tracker: frequency_tracker::LatencyTracker,
    balance_loop: LoopState,
    frequency_trackers: frequency_tracker::FrequencyTrackers,
    reverse_stop: ReverseStop,
    motor_distance: Distance,
    motor_kinematics: MotorKinematicsTracker,
    motor_current_filter: vescpkg_rs::BiquadLowPass,
    motor_config: MotorConfigSnapshot,
    remote_control: RemoteControlState,
    runtime_board_setpoint: vescpkg_rs::Angle,
    ride_modifiers: RideModifierState,
    charging_ticks: SystemInstant,
    engage_ticks: SystemInstant,
    disengage_ticks: SystemInstant,
    pub(in crate::package) idle_ticks: SystemInstant,
    nag_ticks: SystemInstant,
    idle_voltage: BatteryVoltage,
    faults: FaultTimers,
    high_voltage_ticks: SystemInstant,
    wheelslip_ticks: SystemInstant,
    darkride: DarkRide,
    motor_duty_raw: Ratio,
    mosfet_temperature: MosfetTemperature,
    motor_temperature: MotorTemperature,
    aux_backup: AuxBackupState,
    aux_motor_config_refresh_ticks: SystemInstant,
    internal_leds: internal_leds::InternalLedRuntime,
    diagnostics: TestDiagnostics,
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn write_startup_config_payload(
        &mut self,
        offset: usize,
        bytes: &[u8],
    ) -> bool {
        self.serialized_config.write_payload_bytes(offset, bytes)
    }

    pub(in crate::package) fn has_valid_startup_config(&self) -> bool {
        self.serialized_config
            .has_valid_startup_signature_and_semantics()
    }

    pub(in crate::package) fn reset_startup_config(&mut self) {
        self.serialized_config.reset_to_defaults_in_place();
    }
    #[cfg(test)]
    fn default_test_value() -> Self {
        use pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::default_in_place()).expect("infallible initializer"),
        )
    }
    pub(crate) fn default_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyPackageState {
            all_data_payloads: FloatOutBoyAllDataPayloads::default(),
            serialized_config: FloatOutBoyConfigImage::default(),
            deferred_config_persistence: DeferredConfigPersistence::default(),
            ocv_parked_save: config_storage::OcvParkedSaveState::default(),
            motor_telemetry_sampling: MotorTelemetrySampling::Unsampled,
            startup_configured: false,
            data_recorder: data_recorder::default_data_recorder(),
            alert_tracker: vescpkg_rs::FirmwareFaultHistory::default(),
            lcm: LcmState::default(),
            led_runtime_overrides: LedRuntimeOverrides::default(),
            konami: KonamiRuntime::default(),
            haptic_feedback: HapticFeedbackState::default(),
            beeper: FloatOutBoyBeeper::default(),
            beeper_flags: BeeperRuntimeFlags::default(),
            bms: bms_runtime::BmsRuntimeState::default(),
            flywheel: FloatOutBoyFlywheelRuntime::default(),
            traction_control: false,
            motor_control: super::motor_control::MotorControl::default(),
            balance_filter: BalanceFilter::default(),
            balance_filter_accel_smoothing:
                frequency_tracker::default_balance_filter_accel_smoothing(),
            imu_timeout: ImuTimeoutTracker::default(),
            latency_tracker: frequency_tracker::LatencyTracker::default(),
            balance_loop: LoopState::default(),
            frequency_trackers: frequency_tracker::FrequencyTrackers::default(),
            reverse_stop: ReverseStop::default(),
            motor_distance: Distance::default(),
            motor_kinematics: MotorKinematicsTracker::default_in_place(),
            motor_current_filter: vescpkg_rs::BiquadLowPass::default(),
            motor_config: MotorConfigSnapshot::default(),
            remote_control: RemoteControlState::default(),
            runtime_board_setpoint: Angle::default(),
            ride_modifiers: RideModifierState::default(),
            charging_ticks: SystemInstant::default(),
            engage_ticks: SystemInstant::default(),
            disengage_ticks: SystemInstant::default(),
            idle_ticks: SystemInstant::default(),
            nag_ticks: SystemInstant::default(),
            idle_voltage: BatteryVoltage::default(),
            faults: FaultTimers::default(),
            high_voltage_ticks: SystemInstant::default(),
            wheelslip_ticks: SystemInstant::default(),
            darkride: DarkRide::default(),
            motor_duty_raw: Ratio::default(),
            mosfet_temperature: MosfetTemperature::default(),
            motor_temperature: MotorTemperature::default(),
            aux_backup: AuxBackupState::default(),
            aux_motor_config_refresh_ticks: SystemInstant::default(),
            internal_leds: internal_leds::InternalLedRuntime::default(),
            diagnostics: TestDiagnostics::new(),
        })
    }

    fn motor_torque_constant(&self) -> MotorTorqueConstant {
        self.motor_config
            .motor_torque_constant
            .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
    }

    fn realtime_live_values(&self) -> FloatOutBoyRealtimeLiveValues {
        FloatOutBoyRealtimeLiveValues::new(
            self.frequency_trackers.imu.elapsed(),
            self.frequency_trackers.imu.frequency(),
            FloatOutBoyRealtimeControlLatency::from_milliseconds(self.latency_tracker.excess_ms()),
            self.remote_control.input(),
            FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(
                self.ride_modifiers.atr_accel_diff(),
            ),
            FloatOutBoyRealtimeAtrSpeedBoost::from_units(self.ride_modifiers.atr_speed_boost()),
            self.ride_modifiers.atr_transition_boost(),
        )
    }

    /// Build app-data state from the current all-data payload snapshot.
    #[must_use]
    #[cfg(test)]
    pub fn new(all_data_payloads: FloatOutBoyAllDataPayloads) -> Self {
        let mut state = Self::default();
        state.all_data_payloads = all_data_payloads;
        state.runtime_board_setpoint = state.all_data_payloads.setpoints().board();
        state
    }

    pub(in crate::package) fn refresh_controller_input(
        &mut self,
        sample: remote_control::ControllerInputSnapshot,
        now: SystemInstant,
        elapsed_since_sample: VescSeconds,
    ) {
        // C map: cutoff `remote_input` gives command input priority for 0.5 s,
        // selects UART/PPM, rejects samples at 0.5 s, then applies physical
        // deadband, move-idle, and tilt-inversion behavior.
        // A config change between source selection and this commit makes the
        // sample stale. Treat it as an unavailable physical input so the
        // previous source's input and move target are cleared. The remote
        // command priority check in `refresh_physical_input` still applies.
        // Advance input age from its high-resolution timer anchor through
        // this commit so lock wait time can expire the sample.
        let raw = if sample.source() == self.controller_input_source() {
            sample.raw_at(elapsed_since_sample)
        } else {
            None
        };
        let config = &self.serialized_config;
        self.remote_control
            .refresh_physical_input(remote_control::PhysicalRemoteInput {
                raw,
                now,
                disengage_epoch: self.disengage_ticks,
                deadband: config.input_tilt_deadband(),
                inverted: config.input_tilt_inverted(),
                maximum_move_speed: config.remote().max_move_speed(),
                move_grace: config.remote().grace_period(),
            });
    }

    pub(in crate::package) fn controller_input_source(
        &self,
    ) -> remote_control::ControllerInputSource {
        match self.serialized_config.input_tilt_remote_type() {
            1 => remote_control::ControllerInputSource::Remote,
            2 => remote_control::ControllerInputSource::Ppm,
            _ => remote_control::ControllerInputSource::Disabled,
        }
    }

    /// Build startup state and apply the config persisted by firmware.
    ///
    /// Upstream `data_init` reads EEPROM and falls back to generated defaults
    /// at `third_party/float-out-boy/src/main.c:1160-1185`.
    #[cfg(test)]
    pub(super) fn from_persisted_config(all_data_payloads: FloatOutBoyAllDataPayloads) -> Self {
        let mut state = Self::new(all_data_payloads);
        let now = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            effects.firmware().clock().now()
        });
        state.load_persisted_config_on_main_thread(now);
        state.configure_loaded_config_on_main_thread();
        state
    }

    /// Seed the auxiliary backup threshold from the firmware odometer at startup.
    pub(crate) fn initialize_aux_odometer(&mut self, odometer: OdometerMeters) {
        self.aux_backup.reset(odometer);
    }

    /// Return whether the source-backed auxiliary backup threshold has been crossed.
    #[cfg(test)]
    pub(crate) fn aux_backup_due(&self, odometer: OdometerMeters) -> bool {
        self.all_data_payloads.ride_state().run_state() != FloatOutBoyRunState::Running
            && self.aux_backup.threshold_crossed(odometer)
    }

    fn aux_backup_attempt_due(&self, odometer: OdometerMeters, now: SystemInstant) -> bool {
        self.all_data_payloads.ride_state().run_state() != FloatOutBoyRunState::Running
            && self.aux_backup.is_due(odometer, now)
    }

    /// Plan the next auxiliary housekeeping step for the current odometer and tick timestamp.
    pub(in crate::package) fn plan_aux_housekeeping(
        &self,
        odometer: OdometerMeters,
        now: SystemInstant,
    ) -> AuxHousekeepingPlan {
        if self.aux_backup_attempt_due(odometer, now) {
            AuxHousekeepingPlan::AttemptBackup(PendingAuxBackup { odometer, now })
        } else if self.aux_motor_config_refresh_due(now) {
            AuxHousekeepingPlan::RefreshMotorConfig
        } else {
            AuxHousekeepingPlan::Idle
        }
    }

    /// Commit the outcome of a planned auxiliary backup and return whether motor config refresh is due.
    #[expect(
        clippy::needless_pass_by_value,
        reason = "consumes the single-use typestate token"
    )]
    pub(in crate::package) fn finish_aux_backup(
        &mut self,
        pending: PendingAuxBackup,
        outcome: AuxBackupOutcome,
    ) -> AuxMotorConfigRefresh {
        self.record_aux_backup_outcome(pending.odometer, outcome, pending.now);
        if self.aux_motor_config_refresh_due(pending.now) {
            AuxMotorConfigRefresh::Due
        } else {
            AuxMotorConfigRefresh::Skip
        }
    }

    fn record_aux_backup_outcome(
        &mut self,
        odometer: OdometerMeters,
        outcome: AuxBackupOutcome,
        now: SystemInstant,
    ) {
        self.aux_backup.record(odometer, outcome, now);
        #[cfg(test)]
        if let AuxBackupOutcome::Failed = outcome {
            self.diagnostics.aux_backup_failures =
                self.diagnostics.aux_backup_failures.saturating_add(1);
        }
    }

    pub(crate) fn aux_motor_config_refresh_due(&self, now: SystemInstant) -> bool {
        now.wrapping_duration_since(self.aux_motor_config_refresh_ticks)
            > TickDuration::saturating_from_millis(500)
    }

    pub(in crate::package) fn finish_aux_motor_config_refresh(
        &mut self,
        config: MotorConfigSnapshot,
        now: SystemInstant,
    ) {
        self.motor_config = config;
        self.aux_motor_config_refresh_ticks = now;
    }

    #[cfg(test)]
    pub(crate) const fn aux_backup_failures(&self) -> u32 {
        self.diagnostics.aux_backup_failures
    }

    #[cfg(test)]
    pub(crate) fn record_firmware_version(&mut self, version: FirmwareVersion) {
        self.diagnostics.firmware_version = Some(version);
    }

    pub(crate) fn record_bms_sample(&mut self, sample: BmsSample) {
        self.bms.record_sample(sample);
    }

    pub(crate) fn alert_beeper(&mut self, alert: FloatOutBoyBeeperAlert) {
        self.beeper.alert(alert);
    }

    pub(crate) fn force_beeper_on(&mut self) {
        self.beeper.on(true);
    }

    pub(crate) fn release_beeper(&mut self) {
        self.beeper.off(false);
    }

    pub(crate) fn tick_beeper_at(&mut self, now: SystemInstant) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick_at(now)
    }

    #[cfg(test)]
    pub(crate) fn tick_beeper(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick()
    }

    pub(crate) fn take_beeper_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.take_level()
    }

    pub(crate) fn beeper_pin_configured(&self) -> bool {
        self.beeper_flags.pin_configured
    }

    pub(crate) fn take_beeper_configuration_request(&mut self) -> bool {
        let uses_ppm_input = self.serialized_config.input_tilt_remote_type() == 2;
        let uses_b6_leds = self
            .serialized_config
            .led_configs()
            .is_some_and(|(hardware, _)| {
                hardware.mode.uses_internal_leds()
                    && hardware.pin == crate::leds::FloatOutBoyLedPin::B6
            });
        // Refloat checks this only during startup, so enabling the beeper later
        // can write through a PPM pin that is still configured as an input.
        // Acquire it on the first configuration that actually needs the output.
        if self.beeper_flags.pin_configured
            || (!self.serialized_config.beeper_enabled() && (uses_ppm_input || uses_b6_leds))
        {
            return false;
        }
        self.beeper_flags.pin_configured = true;
        true
    }

    /// Recompute the BMS fault mask before control-loop state selection.
    ///
    /// C map: `bms_update` runs immediately before state logic at
    /// `third_party/float-out-boy/src/main.c:824-831`.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn refresh_bms_runtime_state(&mut self, system_time_ticks: SystemInstant) {
        self.bms.refresh(
            self.serialized_config.bms().monitoring_config(),
            system_time_ticks,
        );
    }

    #[cfg(test)]
    pub(crate) fn bms_sample_for_test(&self) -> BmsSample {
        self.bms.sample()
    }

    #[cfg(test)]
    pub(crate) fn bms_faults_for_test(&self) -> vescpkg_rs::BmsFaults {
        self.bms.faults()
    }

    #[cfg(test)]
    pub(crate) const fn recorded_firmware_version(&self) -> Option<FirmwareVersion> {
        self.diagnostics.firmware_version
    }

    /// Return the current all-data payload snapshot.
    #[must_use]
    pub const fn all_data_payloads(&self) -> FloatOutBoyAllDataPayloads {
        self.all_data_payloads
    }

    #[cfg(test)]
    pub(in crate::package) const fn remote_input_for_test(&self) -> SignedRatio {
        self.remote_control.input()
    }

    #[cfg(test)]
    pub(in crate::package) fn remote_move_target_for_test(&self) -> Option<vescpkg_rs::Speed> {
        self.remote_control.move_target_for_test()
    }

    /// Request a motor current for the next motor-control apply step.
    pub fn request_motor_current(&mut self, current: MotorCurrent) {
        self.motor_control.request_current(current);
    }

    #[cold]
    #[inline(never)]
    fn play_motor_click(&mut self) {
        let startup = self.serialized_config.startup();
        self.motor_control.play_click(
            startup.click_current(),
            self.frequency_trackers.imu.filter_frequency(),
        );
    }

    /// Apply and clear a pending motor-current request.
    #[cfg(test)]
    pub fn apply_requested_motor_current(&mut self, motor: &impl MotorOutput) -> bool {
        self.motor_control.apply_requested_current(motor)
    }

    /// Apply motor control for the current run state.
    pub fn apply_motor_control(
        &mut self,
        motor: &impl MotorOutput,
        run_state: FloatOutBoyRunState,
        system_time_ticks: SystemInstant,
    ) -> bool {
        // Upstream `motor_control_configure` copies brake and parking config at
        // `third_party/float-out-boy/src/motor_control.c:36-40`; this Rust state keeps
        // the serialized config as source of truth until full `Data` parity.
        self.motor_control.apply_with_current_bounds(
            motor,
            run_state.into(),
            self.motor_kinematics.0.smoothed_abs_erpm(),
            system_time_ticks,
            self.serialized_config.motor_control().parking_brake_mode(),
            self.serialized_config.motor_control().brake_current(),
            None,
        )
    }

    pub(crate) fn update_balance_filter(&mut self, sample: vescpkg_rs::ImuReadSample) {
        self.frequency_trackers.imu.update(sample.period());
        self.balance_filter
            .update(sample, self.balance_filter_accel_smoothing, 0.02);
    }

    pub(crate) fn update_imu_latency(
        &mut self,
        imu_ready: bool,
        timer_now: vescpkg_rs::HighResInstant,
        dt: vescpkg_rs::VescSeconds,
    ) {
        self.latency_tracker.update(imu_ready, timer_now, dt);
    }

    pub(in crate::package) fn accept_imu_callback_sample(
        sample_age: vescpkg_rs::VescSeconds,
    ) -> bool {
        let age = sample_age.as_seconds();
        age.is_finite() && age >= 0.0 && age < IMU_TIMEOUT.as_seconds()
    }

    #[cfg(test)]
    pub(crate) fn handle_imu_control_sample(
        &mut self,
        sample: ImuReadSample,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) {
        self.handle_imu_control_sample_with_inputs(sample, imu.pitch(), imu.roll(), motor, now);
    }

    pub(in crate::package) fn handle_imu_control_sample_with_inputs(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: &impl MotorOutput,
        now: SystemInstant,
    ) {
        self.imu_timeout.record_sample(now);
        self.update_balance_filter(sample);

        let ride_state = self.all_data_payloads.ride_state();
        let (pitch, roll) = self.flywheel_attitude(ride_state.mode(), imu_pitch, imu_roll);
        let balance_pitch = if ride_state.mode() == FloatOutBoyMode::Flywheel {
            pitch
        } else {
            self.balance_filter.pitch()
        };

        if ride_state.run_state() == FloatOutBoyRunState::Running {
            let angular_rate = sample.angular_rate();
            let setpoints = self.all_data_payloads.setpoints();
            let darkride = ride_state.darkride();
            let elapsed = sample.period();
            let output = self.balance_loop.advance_balance_loop_elapsed(
                self.runtime_balance_loop_config(),
                LoopInput {
                    setpoint: setpoints.board(),
                    brake_tilt_setpoint: setpoints.brake_tilt(),
                    balance_pitch,
                    raw_pitch: pitch,
                    pitch_rate: darkride.apply_sign(crate::balance::pitch_rate(
                        imu_roll,
                        angular_rate.pitch(),
                        angular_rate.yaw(),
                    )),
                    motor_erpm: self.all_data_payloads.electrical_speed(),
                    motor_current: self.all_data_payloads.motor_current(),
                    motor_current_limits: self.motor_config.motor_current_limits,
                    mode: ride_state.mode(),
                    motor_torque_constant: self.motor_torque_constant(),
                },
                elapsed,
            );
            self.balance_loop = output.state;
            let requested_current = if self.traction_control {
                self.balance_loop.balance_current = MotorCurrent::ZERO;
                MotorCurrent::ZERO
            } else {
                self.balance_loop
                    .smooth_current(darkride.apply_sign(output.target_current), elapsed)
            };
            self.request_motor_current(requested_current);
        } else if ride_state.run_state() == FloatOutBoyRunState::Ready
            && let Some(current) = self.remote_control.request_ready_current(
                self.all_data_payloads.vehicle_speed().speed(),
                sample.period(),
                self.motor_torque_constant(),
            )
        {
            self.request_motor_current(current);
        }

        self.all_data_payloads.update_imu_fields(
            self.balance_loop.balance_current,
            balance_pitch,
            roll,
            pitch,
            self.balance_loop.booster_torque,
        );

        self.apply_motor_control(motor, ride_state.run_state(), now);
        self.sample_data_recorder(now);
    }

    pub(crate) fn initialize_frequency_tracking(
        &mut self,
        imu_frequency: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) {
        self.frequency_trackers.main = frequency_tracker::FrequencyTracker::new(
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_SAMPLE_RATE,
            now,
            frequency_tracker::TRACKING_POLICY,
        );
        self.frequency_trackers.imu = frequency_tracker::FrequencyTracker::new(
            frequency_tracker::imu_start_frequency(imu_frequency),
            now,
            frequency_tracker::TRACKING_POLICY,
        );
        self.balance_filter_accel_smoothing = frequency_tracker::balance_filter_accel_smoothing(
            self.frequency_trackers.imu.filter_frequency(),
        );
        self.configure_data_recorder_sample_rate(self.frequency_trackers.imu.filter_frequency());
    }

    pub(crate) fn recalibrate_imu_frequency(
        &mut self,
        configured: vescpkg_rs::SampleRate,
        now: SystemInstant,
    ) {
        self.frequency_trackers
            .imu
            .recalibrate(frequency_tracker::imu_start_frequency(configured), now);
    }

    pub(super) fn reconfigure_main_loop_filters(&mut self, frequency: vescpkg_rs::SampleRate) {
        motor_runtime::reconfigure_filters(self, frequency);
        self.ride_modifiers
            .configure_smooth_setpoints(self.serialized_config.balance(), frequency);
        self.remote_control.configure_input_tilt(
            self.serialized_config
                .balance()
                .remote_filter_time_constant(),
            frequency,
        );
    }

    pub(crate) fn check_frequency_tracking(&mut self, running: bool, now: SystemInstant) {
        if let Some(frequency) =
            self.frequency_trackers
                .main
                .check(running, now, frequency_tracker::TRACKING_POLICY)
        {
            self.reconfigure_main_loop_filters(frequency);
        }
        if let Some(frequency) =
            self.frequency_trackers
                .imu
                .check(running, now, frequency_tracker::TRACKING_POLICY)
        {
            self.balance_filter_accel_smoothing =
                frequency_tracker::balance_filter_accel_smoothing(frequency);
            self.configure_data_recorder_sample_rate(frequency);
        }
    }

    pub(crate) fn initialize_imu_timeout(&mut self, now: SystemInstant) {
        self.imu_timeout.init(now);
    }

    pub(super) const fn resolve_alert_beep_reason(
        &self,
        fallback: crate::protocol::FloatOutBoyBeepReason,
    ) -> crate::protocol::FloatOutBoyBeepReason {
        if self.alert_tracker.firmware_fault_active() {
            crate::protocol::FloatOutBoyBeepReason::FirmwareFault
        } else if self
            .alert_tracker
            .is_alert_active(alerts::IMU_TIMEOUT_ALERT_ID)
        {
            crate::protocol::FloatOutBoyBeepReason::Error
        } else {
            fallback
        }
    }

    fn check_imu_timeout(&mut self, motor: &impl MotorOutput, now: SystemInstant) {
        let timed_out = self.imu_timeout.check(now);
        if timed_out {
            let ride_state = self.all_data_payloads.ride_state();
            if ride_state.run_state() == FloatOutBoyRunState::Running {
                self.all_data_payloads.set_ride_state(
                    ride_state
                        .with_run_state(FloatOutBoyRunState::Ready)
                        .with_stop_condition(FloatOutBoyStopCondition::ImuTimeout)
                        .with_wheelslip(FloatOutBoyWheelSlipState::None),
                );
                self.disengage_ticks = now;
                self.trigger_data_recorder(false);
            }
            let run_state = self.all_data_payloads.ride_state().run_state();
            self.apply_motor_control(motor, run_state, now);
        }
        self.alert_tracker
            .record_alert(alerts::IMU_TIMEOUT_ALERT_ID, timed_out, now);
        let beep_reason = self.resolve_alert_beep_reason(self.all_data_payloads.beep_reason());
        self.all_data_payloads.set_beep_reason(beep_reason);
    }

    pub(crate) fn initialize_balance_filter(&mut self, orientation: vescpkg_rs::ImuOrientation) {
        // C map: `data_init` initializes the Float Out Boy filter from VESC's live
        // quaternion through `balance_filter_init` before thread startup at
        // `third_party/float-out-boy/src/main.c:1168-1171` and
        // `third_party/float-out-boy/src/balance_filter.c:53-61`.
        self.balance_filter = BalanceFilter::from_orientation(orientation);
        let filter = self.serialized_config.filter();
        self.balance_filter
            .configure(filter.mahony_kp(), filter.mahony_kp_roll());
        self.balance_filter_accel_smoothing = frequency_tracker::balance_filter_accel_smoothing(
            self.frequency_trackers.imu.filter_frequency(),
        );
    }

    #[cfg(test)]
    pub(crate) fn set_balance_filter_for_test(&mut self, balance_filter: BalanceFilter) {
        self.balance_filter = balance_filter;
    }

    #[cfg(test)]
    pub(crate) const fn configured_mahony_gains_for_test(
        &self,
    ) -> (vescpkg_rs::MahonyPitchGain, vescpkg_rs::MahonyRollGain) {
        self.balance_filter.configured_gains()
    }

    #[cfg(test)]
    pub(crate) const fn lcm_hardware_mode_for_test(&self) -> crate::leds::FloatOutBoyLedMode {
        self.lcm.hardware_mode()
    }

    pub(super) fn refresh_idle_epoch(&mut self, now: SystemInstant) {
        self.idle_ticks = now;
    }

    pub(super) fn refresh_running_epochs(&mut self, now: SystemInstant) {
        self.deferred_config_persistence.retry_failed();
        self.mark_ocv_parked_save_needed();
        self.disengage_ticks = now;
        self.refresh_idle_epoch(now);
    }

    pub(super) fn initialize_time_epochs(&mut self, now: SystemInstant) {
        // Refloat fixed its 1.2.1 tick/second mismatch in `f727e1d` so the
        // startup disengage epoch is actually one minute old.
        self.engage_ticks = now;
        self.disengage_ticks = now.wrapping_sub(TickDuration::saturating_from_secs(60));
        self.idle_ticks = now;
        self.bms.initialize_start_epoch(now);
        self.beeper.sync_clock(now);
    }

    pub(super) fn record_engage(&mut self, now: SystemInstant) {
        self.play_motor_click();
        self.engage_ticks = now;
        self.faults.reset_on_engage(now);
        self.mark_ocv_parked_save_needed();
        self.trigger_data_recorder(true);
    }

    pub(super) fn record_fault_stop(
        &mut self,
        now: SystemInstant,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
        flywheel_footpad_pressed: bool,
    ) {
        self.play_motor_click();
        self.disengage_ticks = now;
        self.trigger_data_recorder(false);
        self.faults
            .record_stop(now, stop_condition, darkride_active);
        self.flywheel.latch_abort(flywheel_footpad_pressed);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_config_runtime_state(&mut self) {
        config_runtime::refresh(self);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_led_config_runtime_state(&mut self) {
        config_runtime::refresh_leds(self);
    }

    fn led_runtime_status(&self) -> crate::leds::FloatOutBoyLedRuntimeStatus {
        crate::leds::FloatOutBoyLedRuntimeStatus {
            enabled: self
                .led_runtime_overrides
                .enabled
                .unwrap_or_else(|| self.serialized_config.leds_enabled()),
            headlights_enabled: self
                .led_runtime_overrides
                .headlights_enabled
                .unwrap_or_else(|| self.serialized_config.headlights_enabled()),
        }
    }

    fn effective_led_config(
        &self,
    ) -> Option<(
        crate::leds::FloatOutBoyHardwareLedsConfig,
        crate::leds::FloatOutBoyLedsConfig,
    )> {
        self.serialized_config
            .led_configs()
            .map(|(hardware, mut config)| {
                let status = self.led_runtime_status();
                config.on = status.enabled;
                config.headlights_on = status.headlights_enabled;
                (hardware, config)
            })
    }

    fn set_led_runtime_overrides(
        &mut self,
        enabled: Option<bool>,
        headlights_enabled: Option<bool>,
    ) {
        self.led_runtime_overrides.enabled = enabled.or(self.led_runtime_overrides.enabled);
        self.led_runtime_overrides.headlights_enabled =
            headlights_enabled.or(self.led_runtime_overrides.headlights_enabled);
        config_runtime::refresh_led_effects(self);
    }

    /// Refresh the source-backed runtime slices that Float Out Boy updates near the
    /// top of `float_out_boy_thd`.
    ///
    /// C map: Float Out Boy v1.2.1 `imu_ref_callback` starts at `third_party/float-out-boy/src/main.c:760`.
    ///
    /// Upstream applies `configure(d)` before runtime work at
    /// `third_party/float-out-boy/src/main.c:184-191`, updates IMU at `third_party/float-out-boy/src/main.c:775`, motor data at
    /// `third_party/float-out-boy/src/main.c:796`, and performs the `STATE_STARTUP` -> `STATE_READY`
    /// gate at `third_party/float-out-boy/src/main.c:833-838`.
    #[cfg(test)]
    pub(crate) fn refresh_runtime_state(
        &mut self,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) {
        self.refresh_config_runtime_state();
        self.refresh_motor_runtime_state(telemetry);
        self.alert_tracker.update(
            telemetry.firmware_fault(),
            system_time_ticks,
            self.serialized_config.persistent_fatal_error(),
        );
        let _ = self.refresh_imu_runtime_state(imu, system_time_ticks);
    }

    #[cfg(test)]
    pub(crate) fn refresh_main_loop_runtime_state(
        &mut self,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        footpad_adc1: AdcVoltage,
        footpad_adc2: AdcVoltage,
        system_time_ticks: SystemInstant,
    ) -> Option<ReadToken> {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let telemetry_snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        let (config_read, foc_audio) = self.refresh_main_loop_runtime_state_elapsed(
            &telemetry_snapshot,
            imu,
            motor,
            (footpad_adc1, footpad_adc2),
            system_time_ticks,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );
        if let Some(command) = foc_audio {
            vescpkg_rs::test_support::with_firmware_effects(|effects| {
                command.apply(effects.firmware().audio());
            });
        }
        config_read
    }

    pub(in crate::package) fn refresh_main_loop_runtime_state_elapsed(
        &mut self,
        telemetry: &MotorRuntimeSnapshot,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        footpads: (AdcVoltage, AdcVoltage),
        system_time_ticks: SystemInstant,
        elapsed: vescpkg_rs::VescSeconds,
    ) -> (Option<ReadToken>, Option<HapticAudioCommand>) {
        self.frequency_trackers.main.update(elapsed);
        // Keep the ARM refresh phases in separate frames so LTO cannot merge
        // their independent stack use inside VESC's fixed thread working area.
        self.refresh_config_runtime_state();
        self.refresh_motor_runtime_state_elapsed(telemetry, elapsed);
        let foc_audio = self.refresh_haptic_runtime_state(system_time_ticks);
        self.alert_tracker.update(
            telemetry.firmware_fault,
            system_time_ticks,
            self.serialized_config.persistent_fatal_error(),
        );
        self.check_imu_timeout(motor, system_time_ticks);
        self.refresh_footpad_runtime_state(footpads.0, footpads.1);
        let imu_snapshot = ImuRuntimeSnapshot::sample(imu);
        let config_read = self.refresh_konami_runtime_state(imu_snapshot.pitch, system_time_ticks);
        self.refresh_charging_runtime_state(system_time_ticks);
        self.refresh_bms_runtime_state(system_time_ticks);
        let imu_restore =
            self.refresh_imu_runtime_state_elapsed(&imu_snapshot, system_time_ticks, elapsed);
        let config_read = if config_read.is_some() {
            config_read
        } else if imu_restore {
            self.begin_config_eeprom_read()
        } else {
            None
        };
        (config_read, foc_audio)
    }

    pub(in crate::package) const fn motor_duty_raw(&self) -> Ratio {
        self.motor_duty_raw
    }

    fn refresh_konami_runtime_state(
        &mut self,
        current_pitch: Angle,
        system_time_ticks: SystemInstant,
    ) -> Option<ReadToken> {
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Ready {
            return None;
        }
        // C refreshes `d->imu.pitch` before entering the READY Konami branch at
        // `third_party/float-out-boy/src/main.c:775,947-953`.
        let footpad = self.all_data_payloads.footpad().state();
        if ride_state.mode() == FloatOutBoyMode::Flywheel
            && self
                .flywheel
                .should_stop(footpad != FloatOutBoyFootpadState::None)
        {
            return None;
        }

        let config_read = if ride_state.mode() != FloatOutBoyMode::Flywheel
            && self
                .konami
                .flywheel
                .check_flywheel(current_pitch, footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            // C map: `main.c:85-89` and `main.c:945-949`; this is the same
            // armed default flywheel command used by the native handler.
            match self.prepare_flywheel_command(&[0x82, 0, 0, 0, 0, 1]) {
                Some(PreparedConfigRestore::Read(token)) => Some(token),
                Some(PreparedConfigRestore::AcceptedWithoutRead) | None => None,
            }
        } else {
            None
        };

        if self.serialized_config.hardware_led_mode() == crate::leds::FloatOutBoyLedMode::Off {
            return config_read;
        }
        let status = self.led_runtime_status();
        if !status.headlights_enabled && self.konami.headlights_on.check(footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            self.set_led_runtime_overrides(None, Some(true));
        }
        if status.headlights_enabled && self.konami.headlights_off.check(footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            self.set_led_runtime_overrides(None, Some(false));
        }
        config_read
    }

    pub(super) fn handle_remote_command(&mut self, now: SystemInstant, payload: &[u8]) -> bool {
        self.remote_control.handle_command(
            now,
            self.disengage_ticks,
            self.serialized_config.remote().max_move_speed(),
            payload,
        )
    }

    pub(super) fn current_saturations(&self) -> (f32, f32) {
        let unbounded_saturation = |current: Current, limit: Current| -> f32 {
            let limit = limit.abs();
            if limit.is_positive() {
                (current.abs() / limit).max(0.0)
            } else {
                0.0
            }
        };
        let payloads = &self.all_data_payloads;
        let motor_config = &self.motor_config;
        let filtered_current = payloads.filtered_motor_current().current();
        let motor_limit = motor_config
            .motor_current_limits
            .for_current(payloads.motor_current().current());
        let motor_saturation = unbounded_saturation(filtered_current, motor_limit.current());
        let battery_current = payloads.battery_current().current();
        let battery_limit = motor_config
            .battery_current_limits
            .for_current(battery_current);
        let battery_saturation = unbounded_saturation(battery_current, battery_limit.current());
        (motor_saturation, battery_saturation)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_haptic_runtime_state(
        &mut self,
        system_time_ticks: SystemInstant,
    ) -> Option<HapticAudioCommand> {
        let config = &self.serialized_config;
        let payloads = &self.all_data_payloads;
        let ride_state = payloads.ride_state();
        let (motor_saturation, battery_saturation) = self.current_saturations();
        let duty_solid_threshold = Ratio::clamped(
            self.runtime_duty_pushback_threshold().as_ratio()
                + config.haptic().duty_solid_offset().as_ratio(),
        );
        let duty_cycle = payloads.duty_cycle().magnitude();
        let speed = payloads.vehicle_speed().speed();
        update_haptic_feedback(
            &mut self.haptic_feedback,
            self.serialized_config.haptic(),
            HapticFeedbackInput {
                run_state: ride_state.run_state(),
                mode: ride_state.mode(),
                setpoint_adjustment: ride_state.setpoint_adjustment(),
                duty_cycle,
                duty_solid_threshold,
                speed,
                current_saturation: motor_saturation.max(battery_saturation),
                fatal_error: self.alert_tracker.fatal_error(),
            },
            &mut self.motor_control,
            system_time_ticks,
            self.frequency_trackers.imu.filter_frequency(),
        )
    }

    #[cfg(test)]
    pub(crate) fn refresh_motor_runtime_state(&mut self, telemetry: &impl MotorTelemetry) {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        self.refresh_motor_runtime_state_elapsed(
            &snapshot,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );
    }

    #[cfg(test)]
    pub(in crate::package) fn mark_motor_telemetry_sampled(&mut self) {
        self.motor_telemetry_sampling = MotorTelemetrySampling::Sampled;
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn refresh_motor_runtime_state_elapsed(
        &mut self,
        telemetry: &MotorRuntimeSnapshot,
        elapsed: vescpkg_rs::VescSeconds,
    ) {
        self.motor_telemetry_sampling = MotorTelemetrySampling::Sampled;
        motor_runtime::refresh(self, telemetry, elapsed);
    }

    pub(crate) fn refresh_motor_config_runtime_state(
        &mut self,
        telemetry: &impl MotorTelemetry,
        settings: vescpkg_rs::FirmwareSettings,
    ) {
        motor_runtime::refresh_config(self, telemetry, settings);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn refresh_footpad_runtime_state(&mut self, adc1: AdcVoltage, adc2: AdcVoltage) {
        footpad_runtime::refresh(self, adc1, adc2);
    }

    #[cfg(test)]
    fn refresh_imu_runtime_state(
        &mut self,
        imu: &impl Imu,
        system_time_ticks: SystemInstant,
    ) -> bool {
        let snapshot = imu_runtime::ImuRuntimeSnapshot::sample(imu);
        self.refresh_imu_runtime_state_elapsed(
            &snapshot,
            system_time_ticks,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        )
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_imu_runtime_state_elapsed(
        &mut self,
        imu: &ImuRuntimeSnapshot,
        system_time_ticks: SystemInstant,
        elapsed: vescpkg_rs::VescSeconds,
    ) -> bool {
        imu_runtime::refresh(self, imu, system_time_ticks, elapsed)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_charging_runtime_state(&mut self, system_time_ticks: SystemInstant) {
        charging::timeout(
            &mut self.all_data_payloads,
            system_time_ticks,
            self.charging_ticks,
        );
    }

    pub(super) fn handle_charging_state_command(
        &mut self,
        now: SystemInstant,
        payload: &[u8],
    ) -> bool {
        if charging::handle_command(&mut self.all_data_payloads, payload) {
            self.charging_ticks = now;
            true
        } else {
            false
        }
    }
}

impl From<FloatOutBoyRunState> for super::motor_control::MotorControlRunState {
    fn from(state: FloatOutBoyRunState) -> Self {
        match state {
            FloatOutBoyRunState::Disabled => Self::Disabled,
            FloatOutBoyRunState::Running => Self::Running,
            FloatOutBoyRunState::Startup | FloatOutBoyRunState::Ready => Self::Idle,
        }
    }
}

#[cfg(test)]
impl Default for FloatOutBoyPackageState {
    fn default() -> Self {
        Self::default_test_value()
    }
}

#[cfg(test)]
mod config_tests;
#[cfg(test)]
mod flywheel_tests;
#[cfg(test)]
mod footpad_tests;
#[cfg(test)]
mod motor_control_tests;
#[cfg(test)]
mod ready_darkride_tests;
#[cfg(test)]
mod ready_tests;

#[cfg(test)]
mod fault_timer_tests {
    use super::*;

    #[test]
    fn fault_timers_reset_all_on_engage_and_gate_dirty_landing_window() {
        let mut timers = FaultTimers::default();
        let engage_at = SystemInstant::from_ticks(20_000);
        timers.reset_on_engage(engage_at);
        assert_eq!(timers.switch, engage_at);
        assert_eq!(timers.switch_half, engage_at);
        assert_eq!(timers.angle_pitch, engage_at);
        assert_eq!(timers.angle_roll, engage_at);

        let darkride_stop = SystemInstant::from_ticks(30_000);
        timers.record_stop(
            darkride_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            true,
        );
        assert_eq!(timers.angle_pitch, engage_at);

        let upright_stop = SystemInstant::from_ticks(40_000);
        timers.record_stop(
            upright_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            false,
        );
        assert_eq!(timers.angle_pitch, upright_stop);
        assert!(timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_000),
            FloatOutBoyStopCondition::SwitchFull,
        ));
        assert!(!timers.dirty_landing_window_open(
            SystemInstant::from_ticks(50_001),
            FloatOutBoyStopCondition::SwitchFull,
        ));
    }
}
