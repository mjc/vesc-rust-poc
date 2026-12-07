use crate::balance::{BalanceFilter, LoopConfig, LoopInput, LoopState};
use crate::beeper::FloatOutBoyBeeperLevel;
use crate::beeper::{FloatOutBoyBeeper, FloatOutBoyBeeperAlert};
use crate::config::FloatOutBoyConfigImage;
use crate::motor_torque::{MotorTorqueConstant, REFLOAT_COMPAT_TORQUE_CONSTANT};
#[cfg(test)]
use crate::protocol::FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
use crate::protocol::{
    FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand, FloatOutBoyChargingState,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeAtrAccelerationDiff,
    FloatOutBoyRealtimeAtrSpeedBoost, FloatOutBoyRealtimeControlLatency,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRunState, FloatOutBoySetpointAdjustment,
    FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
};
use vescpkg_rs::BmsSample;
use vescpkg_rs::prelude::AdcVoltage;
use vescpkg_rs::prelude::OdometerMeters;
#[cfg(test)]
use vescpkg_rs::prelude::SignedRatio;
use vescpkg_rs::prelude::{
    Angle, BatteryVoltage, Current, Distance, MosfetTemperature, MotorCurrent, MotorTemperature,
    Ratio, Rpm, TimestampTicks, VescSeconds,
};
use vescpkg_rs::{Imu, ImuReadSample, MotorOutput, MotorTelemetry, WrappingTimer};

mod alerts;
#[cfg(test)]
mod balance_tests;
mod bms_runtime;
mod charging;
mod config_runtime;
mod config_storage;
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
mod trail_config;
#[cfg(test)]
mod trail_validation_tests;
mod transition;
#[cfg(test)]
mod transition_tests;
mod tuning;
#[cfg(test)]
mod tuning_tests;

#[cfg(test)]
use alerts::ALERTS_RESPONSE_CAPACITY;
pub(in crate::package) use alerts::encode_alerts_list;
use config_storage::{ConfigEepromReadState, DeferredConfigPersistence};
pub(in crate::package) use config_storage::{
    FLOAT_OUT_BOY_EEPROM_TAG, FLOAT_OUT_BOY_EEPROM_TAG_OFFSET, FloatOutBoyPersistedConfig,
    load_persisted_config, migrate_legacy_firmware_imu_settings, store_persisted_config,
};
#[cfg(test)]
pub(in crate::package) use config_storage::{
    FirmwareImuMigration, FloatOutBoyConfigLoadOutcome, float_out_boy_eeprom_image,
};
use darkride::DarkRide;
use data_recorder::{
    ContactRecorderCaptureMeta, FloatOutBoyContactDataRecorder, FloatOutBoyDataRecorder,
};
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
use trail_config::DeferredTrailConfigPersistence;
pub(in crate::package) use trail_config::{
    load_companion_trail_config, store_companion_trail_config,
};
use transition::{
    FloatOutBoyStateTransitionEffect, FloatOutBoyStateTransitionInput,
    float_out_boy_state_transition,
};

// C map: `aux_thd` stores backup data after more than 200 m while not running
// at `third_party/float-out-boy/src/main.c:1142-1146`.
const FLOAT_OUT_BOY_AUX_BACKUP_DISTANCE_METERS: u64 = 200;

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
    pub(super) switch: WrappingTimer,
    pub(super) switch_half: WrappingTimer,
    pub(super) angle_pitch: WrappingTimer,
    pub(super) angle_roll: WrappingTimer,
}

impl FaultTimers {
    /// Restart all fault delay timers together when engaging RUNNING.
    pub(super) fn reset_on_engage(&mut self, now: TimestampTicks) {
        self.switch.restart(now);
        self.switch_half.restart(now);
        self.angle_pitch.restart(now);
        self.angle_roll.restart(now);
    }

    /// Refresh the dirty-landing pitch window when stopping upright on full switch.
    pub(super) fn record_stop(
        &mut self,
        now: TimestampTicks,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
    ) {
        if stop_condition == Some(FloatOutBoyStopCondition::SwitchFull) && !darkride_active {
            self.angle_pitch.restart(now);
        }
    }

    /// Return whether an upright full-switch stop is still within the 1 s dirty-landing window.
    pub(super) fn dirty_landing_window_open(
        self,
        now: TimestampTicks,
        stop_condition: FloatOutBoyStopCondition,
    ) -> bool {
        stop_condition == FloatOutBoyStopCondition::SwitchFull
            && !self.angle_pitch.older_than_secs(now, 1)
    }
}

const IMU_TIMEOUT: vescpkg_rs::VescSeconds = vescpkg_rs::VescSeconds::from_seconds(0.1);
const IMU_RECOVERY_GRACE: vescpkg_rs::VescSeconds = vescpkg_rs::VescSeconds::from_seconds(0.2);

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) struct ImuTimeoutTracker {
    enabled: bool,
    data_ticks: WrappingTimer,
    timeout_ticks: WrappingTimer,
    timed_out: bool,
}

impl ImuTimeoutTracker {
    pub(super) fn init(&mut self, now: TimestampTicks) {
        self.enabled = true;
        self.data_ticks.restart(now);
        self.timeout_ticks.restart(now);
        self.timed_out = false;
    }

    pub(super) fn record_sample(&mut self, now: TimestampTicks) {
        self.enabled = true;
        self.data_ticks.restart(now);
    }

    pub(super) fn check(&mut self, now: TimestampTicks) -> bool {
        if !self.enabled {
            return false;
        }
        self.timed_out = self.data_ticks.older_than(now, IMU_TIMEOUT);
        if self.timed_out {
            self.timeout_ticks.restart(now);
        }
        self.timed_out
    }

    pub(super) fn data_settled(self, now: TimestampTicks) -> bool {
        !self.enabled || (!self.timed_out && self.timeout_ticks.older_than(now, IMU_RECOVERY_GRACE))
    }
}

#[cfg(test)]
#[derive(Debug, Default, Clone, Copy, PartialEq)]
struct TestDiagnostics {
    config_load_outcome: FloatOutBoyConfigLoadOutcome,
    firmware_imu_migration: FirmwareImuMigration,
    aux_backup_failures: u32,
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct RegenCutThresholds {
    start_v: f32,
    end_v: f32,
}

impl RegenCutThresholds {
    #[must_use]
    pub(crate) fn try_new(start_v: f32, end_v: f32) -> Option<Self> {
        if start_v.is_finite() && end_v.is_finite() && start_v > 1.0 && end_v > start_v {
            Some(Self { start_v, end_v })
        } else {
            None
        }
    }

    #[must_use]
    pub(crate) const fn start_v(self) -> f32 {
        self.start_v
    }

    #[must_use]
    pub(crate) const fn end_v(self) -> f32 {
        self.end_v
    }
}

/// Armed/unarmed timer for the 0.5 s Early HV debounce so non-running ticks cannot satisfy wait.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package::state) enum EarlyHvDebounceTimer {
    #[default]
    Unarmed,
    Armed(WrappingTimer),
}

impl EarlyHvDebounceTimer {
    pub(in crate::package::state) const fn disarm(&mut self) {
        *self = Self::Unarmed;
    }

    pub(in crate::package::state) fn arm_if_unarmed(&mut self, now: TimestampTicks) {
        if let Self::Unarmed = self {
            *self = Self::Armed(WrappingTimer::started_at(now));
        }
    }

    pub(in crate::package::state) fn has_elapsed(
        self,
        now: TimestampTicks,
        delay: vescpkg_rs::VescSeconds,
    ) -> bool {
        match self {
            Self::Unarmed => false,
            Self::Armed(timer) => timer.older_than(now, delay),
        }
    }
}

/// Resolved per-tick effective wheel/motor plant parameters for Trail Feel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct TrailPlantParams {
    pub(in crate::package) wheel_radius: crate::trail::WheelRadius,
    pub(in crate::package) torque_constant: crate::trail::TorqueConstant,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(in crate::package::state) enum EarlyHvPushbackStatus {
    #[default]
    Inactive,
    /// Hard HV tiltback is actively commanding full HV pushback; keep Early HV
    /// hysteresis armed (carrying the commanded HV angle floor) without reporting
    /// Early HV active in telemetry so easing back into the Early HV band does not unwind.
    PostHardHvHold {
        retained_angle: Angle,
    },
    Active {
        retained_angle: Angle,
    },
}

impl EarlyHvPushbackStatus {
    pub(in crate::package::state) const fn is_active(self) -> bool {
        match self {
            Self::Inactive | Self::PostHardHvHold { .. } => false,
            Self::Active { .. } => true,
        }
    }

    pub(in crate::package::state) const fn holds_hysteresis(self) -> bool {
        match self {
            Self::Inactive => false,
            Self::PostHardHvHold { .. } | Self::Active { .. } => true,
        }
    }

    pub(in crate::package::state) const fn retained_angle(self) -> Angle {
        match self {
            Self::Inactive => Angle::ZERO,
            Self::PostHardHvHold { retained_angle } | Self::Active { retained_angle } => {
                retained_angle
            }
        }
    }

    pub(in crate::package::state) fn update_tiltback(&mut self, applied_angle: Angle) {
        let angle_deg = applied_angle.as_degrees();
        *self = if angle_deg.is_finite() && angle_deg >= 0.0 {
            let retained_deg = self.retained_angle().as_degrees().max(angle_deg);
            Self::Active {
                retained_angle: Angle::from_degrees(retained_deg),
            }
        } else {
            Self::Inactive
        };
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
enum TrailContactActivity {
    #[default]
    Idle,
    Active,
}

/// Float Out Boy package state.
#[derive(Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct FloatOutBoyPackageState {
    all_data_payloads: FloatOutBoyAllDataPayloads,
    pub(in crate::package) serialized_config: FloatOutBoyConfigImage,
    deferred_config_persistence: DeferredConfigPersistence,
    trail_config: crate::trail::TrailConfigV1,
    trail_active_config: crate::trail::TrailConfigV1,
    trail_active_config_crc32: Option<crate::trail::ConfigCrc32>,
    trail_config_revision: u32,
    trail_config_persistence: DeferredTrailConfigPersistence,
    trail_config_persist_retry: crate::package::state::trail_config::TrailPersistRetry,
    trail_observer: crate::trail::LongitudinalLoadObserver,
    trail_observer_output: crate::trail::ObserverOutput,
    trail_setpoint: crate::trail::TrailLoadSetpointState,
    trail_setpoint_output: crate::trail::SetpointOutput,
    trail_brake: crate::trail::TrailBrakeState,
    trail_brake_output: crate::trail::BrakeOutput,
    trail_turn: crate::trail::TrailTurnState,
    trail_turn_output: crate::trail::TurnOutput,
    trail_gains: crate::trail::TrailGainScheduler,
    trail_gains_output: crate::trail::GainScheduleOutput,
    trail_landing: crate::trail::TrailLandingDetector,
    trail_landing_output: crate::trail::LandingOutput,
    trail_allocator: crate::trail::TrailCurrentAllocator,
    trail_allocator_output: crate::trail::AllocatorOutput,
    trail_bounds: crate::trail::PrecomputedMotorBounds,
    trail_voc_estimator: crate::trail::OpenCircuitVoltageEstimator,
    trail_voc_est_v: Option<f32>,
    trail_unloaded_guard: crate::trail::TrailUnloadedDriveGuard,
    trail_unloaded_guard_output: crate::trail::UnloadedDriveGuardOutput,
    trail_early_hv_status: EarlyHvPushbackStatus,
    trail_early_hv_ticks: EarlyHvDebounceTimer,
    trail_regen_cut: Option<RegenCutThresholds>,
    trail_regen_cut_elapsed_s: Option<f32>,
    trail_i_fb_filtered: crate::trail::RideCurrent,
    trail_shadow: crate::trail::ShadowEvalState,
    trail_shadow_output: crate::trail::ShadowEvalOutput,
    trail_imu_fast_latch: crate::trail::TrailImuFastLatch,
    trail_imu_exp: crate::trail::TrailImuExperiments,
    trail_imu_exp_output: crate::trail::ImuExperimentsOutput,
    trail_shadow_ahrs: crate::trail::TrailShadowAhrs,
    trail_shadow_ahrs_output: crate::trail::ShadowAhrsOutput,
    trail_active_ahrs_orientation: Option<crate::trail::KinematicsAidedOrientation>,
    trail_online_id: crate::trail::TrailOnlineIdTracker,
    trail_online_id_output: crate::trail::OnlineIdOutput,
    trail_motor_id_sample: motor_runtime::TrailOnlineIdMotorSample,
    trail_firmware_log_ticks: WrappingTimer,
    trail_telemetry: crate::trail::TrailTelemetryAccumulator,
    trail_contact: crate::trail::TrailContactObserver,
    trail_contact_output: crate::trail::ContactOutput,
    trail_contact_telemetry: crate::trail::TrailContactTelemetryAccumulator,
    trail_contact_activity: TrailContactActivity,
    trail_rho_body: crate::trail::BodyLeverArmM,
    trail_device_clock_anchor: Option<TimestampTicks>,
    trail_device_time_us: u64,
    trail_imu_seq: u32,
    trail_main_seq: u32,
    trail_motor_sample_ticks: Option<TimestampTicks>,
    config_eeprom_read_state: ConfigEepromReadState,
    startup_configured: bool,
    data_recorder: FloatOutBoyDataRecorder,
    trail_contact_recorder: FloatOutBoyContactDataRecorder,
    trail_contact_trigger_mask: float_out_boy_protocol::trail_contact::ContactFlags,
    trail_contact_trigger_holdoff_ms: u16,
    trail_contact_trigger_holdoff_remaining_us: Option<u32>,
    trail_contact_capture_meta: Option<ContactRecorderCaptureMeta>,
    data_recorder_profile: float_out_boy_protocol::trail_telemetry::DataRecorderProfile,
    data_recorder_sample_rate_hz: u16,
    data_recorder_capture_decimation: core::num::NonZeroU8,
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
    motor_control: vescpkg_rs::MotorControl,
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
    runtime_board_setpoint: vescpkg_rs::prelude::Angle,
    ride_modifiers: RideModifierState,
    charging_ticks: WrappingTimer,
    engage_ticks: WrappingTimer,
    disengage_ticks: WrappingTimer,
    pub(in crate::package) idle_ticks: WrappingTimer,
    nag_ticks: WrappingTimer,
    idle_voltage: BatteryVoltage,
    faults: FaultTimers,
    high_voltage_ticks: WrappingTimer,
    wheelslip_ticks: WrappingTimer,
    darkride: DarkRide,
    motor_duty_raw: Ratio,
    mosfet_temperature: MosfetTemperature,
    motor_temperature: MotorTemperature,
    aux_odometer: OdometerMeters,
    aux_motor_config_refresh_ticks: WrappingTimer,
    internal_leds: Option<internal_leds::RuntimeAllocation>,
    internal_led_refresh_pending: bool,
    internal_led_confirmation_pending: Option<TimestampTicks>,
    internal_led_confirmation_cooldown: Option<internal_leds::ConfirmationCooldown>,
    internal_led_config_pending: Option<crate::leds::FloatOutBoyLedsConfig>,
    internal_led_tick: Option<bool>,
    diagnostics: TestDiagnostics,
}

impl FloatOutBoyPackageState {
    #[cfg(test)]
    fn default_test_value() -> Self {
        use vescpkg_rs::pin_init::PtrPinWith;
        *core::pin::Pin::into_inner(
            Box::pin_with(Self::default_in_place()).expect("infallible initializer"),
        )
    }
    #[expect(
        clippy::too_many_lines,
        reason = "single in-place init literal avoids intermediate stack frames on ARM"
    )]
    pub(crate) fn default_in_place()
    -> impl vescpkg_rs::pin_init::Init<Self, core::convert::Infallible> {
        vescpkg_rs::init_in_place!(FloatOutBoyPackageState {
            all_data_payloads: FloatOutBoyAllDataPayloads::default(),
            serialized_config: FloatOutBoyConfigImage::default(),
            deferred_config_persistence: DeferredConfigPersistence::default(),
            trail_config: crate::trail::TrailConfigV1::default(),
            trail_active_config: crate::trail::TrailConfigV1::default(),
            trail_active_config_crc32: Option::default(),
            trail_config_revision: 0,
            trail_config_persistence: DeferredTrailConfigPersistence::default(),
            trail_config_persist_retry:
                crate::package::state::trail_config::TrailPersistRetry::default(),
            trail_observer: crate::trail::LongitudinalLoadObserver::new(),
            trail_observer_output: crate::trail::ObserverOutput::default(),
            trail_setpoint: crate::trail::TrailLoadSetpointState::new(),
            trail_setpoint_output: crate::trail::SetpointOutput::default(),
            trail_brake: crate::trail::TrailBrakeState::new(),
            trail_brake_output: crate::trail::BrakeOutput::default(),
            trail_turn: crate::trail::TrailTurnState::new(),
            trail_turn_output: crate::trail::TurnOutput::default(),
            trail_gains: crate::trail::TrailGainScheduler::new(),
            trail_gains_output: crate::trail::GainScheduleOutput::default(),
            trail_landing: crate::trail::TrailLandingDetector::new(),
            trail_landing_output: crate::trail::LandingOutput::default(),
            trail_allocator: crate::trail::TrailCurrentAllocator::new(),
            trail_allocator_output: crate::trail::AllocatorOutput::default(),
            trail_bounds: crate::trail::PrecomputedMotorBounds::default(),
            trail_voc_estimator: crate::trail::OpenCircuitVoltageEstimator::new(),
            trail_voc_est_v: Option::default(),
            trail_unloaded_guard: crate::trail::TrailUnloadedDriveGuard::new(),
            trail_unloaded_guard_output: crate::trail::UnloadedDriveGuardOutput::default(),
            trail_early_hv_status: EarlyHvPushbackStatus::default(),
            trail_early_hv_ticks: EarlyHvDebounceTimer::default(),
            trail_regen_cut: Option::default(),
            trail_regen_cut_elapsed_s: Option::default(),
            trail_i_fb_filtered: crate::trail::RideCurrent::ZERO,
            trail_shadow: crate::trail::ShadowEvalState::new(),
            trail_shadow_output: crate::trail::ShadowEvalOutput::default(),
            trail_imu_fast_latch: crate::trail::TrailImuFastLatch::new(),
            trail_imu_exp: crate::trail::TrailImuExperiments::new(),
            trail_imu_exp_output: crate::trail::ImuExperimentsOutput::default(),
            trail_shadow_ahrs: crate::trail::TrailShadowAhrs::new(),
            trail_shadow_ahrs_output: crate::trail::ShadowAhrsOutput::default(),
            trail_active_ahrs_orientation: Option::default(),
            trail_online_id: crate::trail::TrailOnlineIdTracker::new(),
            trail_online_id_output: crate::trail::OnlineIdOutput::default(),
            trail_motor_id_sample: motor_runtime::TrailOnlineIdMotorSample::default(),
            trail_firmware_log_ticks: WrappingTimer::default(),
            trail_telemetry: crate::trail::TrailTelemetryAccumulator::new(),
            trail_contact: crate::trail::TrailContactObserver::new(),
            trail_contact_output: crate::trail::ContactOutput::default(),
            trail_contact_telemetry: crate::trail::TrailContactTelemetryAccumulator::new(),
            trail_contact_activity: TrailContactActivity::Idle,
            trail_rho_body: crate::trail::BodyLeverArmM::ZERO,
            trail_device_clock_anchor: Option::default(),
            trail_device_time_us: 0,
            trail_imu_seq: 0,
            trail_main_seq: 0,
            trail_motor_sample_ticks: Option::default(),
            config_eeprom_read_state: ConfigEepromReadState::default(),
            startup_configured: false,
            data_recorder: data_recorder::default_data_recorder(),
            trail_contact_recorder: data_recorder::default_trail_contact_recorder(),
            trail_contact_trigger_mask: float_out_boy_protocol::trail_contact::ContactFlags::EMPTY,
            trail_contact_trigger_holdoff_ms: 0,
            trail_contact_trigger_holdoff_remaining_us: Option::default(),
            trail_contact_capture_meta: Option::default(),
            data_recorder_profile: data_recorder::default_data_recorder_profile(),
            data_recorder_sample_rate_hz: 620,
            data_recorder_capture_decimation: core::num::NonZeroU8::MIN,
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
            motor_control: vescpkg_rs::MotorControl::default(),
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
            charging_ticks: WrappingTimer::default(),
            engage_ticks: WrappingTimer::default(),
            disengage_ticks: WrappingTimer::default(),
            idle_ticks: WrappingTimer::default(),
            nag_ticks: WrappingTimer::default(),
            idle_voltage: BatteryVoltage::default(),
            faults: FaultTimers::default(),
            high_voltage_ticks: WrappingTimer::default(),
            wheelslip_ticks: WrappingTimer::default(),
            darkride: DarkRide::default(),
            motor_duty_raw: Ratio::default(),
            mosfet_temperature: MosfetTemperature::default(),
            motor_temperature: MotorTemperature::default(),
            aux_odometer: OdometerMeters::default(),
            aux_motor_config_refresh_ticks: WrappingTimer::default(),
            internal_leds: Option::default(),
            internal_led_refresh_pending: false,
            internal_led_confirmation_pending: Option::default(),
            internal_led_confirmation_cooldown: Option::default(),
            internal_led_config_pending: Option::default(),
            internal_led_tick: Option::default(),
            diagnostics: TestDiagnostics::new(),
        })
    }

    #[cfg(test)]
    pub(super) fn new_legacy_refloat(all_data_payloads: FloatOutBoyAllDataPayloads) -> Self {
        let mut state = Self::new(all_data_payloads);
        state.disable_trail_for_legacy_test();
        state
    }

    #[cfg(test)]
    pub(super) fn disable_trail_for_legacy_test(&mut self) {
        self.trail_config.mode = crate::trail::TrailMode::Disabled;
        self.trail_active_config.mode = crate::trail::TrailMode::Disabled;
        self.trail_active_config_crc32 = None;
    }

    fn motor_torque_constant(&self) -> MotorTorqueConstant {
        self.motor_config
            .motor_torque_constant
            .unwrap_or(REFLOAT_COMPAT_TORQUE_CONSTANT)
    }

    pub(in crate::package) fn effective_wheel_radius(
        &self,
        cfg: &crate::trail::TrailConfigV1,
    ) -> crate::trail::WheelRadius {
        cfg.wheel_radius_override()
            .or(self.motor_config.wheel_radius)
            .unwrap_or(crate::trail::WheelRadius::DEFAULT)
    }

    pub(in crate::package) fn effective_torque_constant(
        &self,
        cfg: &crate::trail::TrailConfigV1,
    ) -> crate::trail::TorqueConstant {
        cfg.torque_constant_override()
            .or_else(|| {
                self.motor_config.motor_torque_constant.and_then(|kt| {
                    crate::trail::TorqueConstant::try_new(kt.as_newton_meters_per_amp())
                })
            })
            .unwrap_or(crate::trail::TorqueConstant::DEFAULT)
    }

    pub(in crate::package) fn trail_plant_params(
        &self,
        cfg: &crate::trail::TrailConfigV1,
    ) -> TrailPlantParams {
        TrailPlantParams {
            wheel_radius: self.effective_wheel_radius(cfg),
            torque_constant: self.effective_torque_constant(cfg),
        }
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
            .data_recorder
            .replace_storage(Some(data_recorder::test_data_recorder_buffer()));
        state
    }

    pub(in crate::package) fn refresh_controller_input(
        &mut self,
        sample: remote_control::ControllerInputSnapshot,
        now: TimestampTicks,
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
        let raw = if sample.source == self.controller_input_source() {
            sample.raw_at(elapsed_since_sample)
        } else {
            None
        };
        let config = &self.serialized_config;
        self.remote_control
            .refresh_physical_input(remote_control::PhysicalRemoteInput {
                raw,
                now,
                disengage_epoch: self.disengage_ticks.started(),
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
        self.aux_odometer = odometer;
    }

    /// Return whether the source-backed auxiliary backup threshold has been crossed.
    pub(crate) fn aux_backup_due(&self, odometer: OdometerMeters) -> bool {
        self.all_data_payloads.ride_state().run_state() != FloatOutBoyRunState::Running
            && odometer.as_meters()
                > self
                    .aux_odometer
                    .as_meters()
                    .saturating_add(FLOAT_OUT_BOY_AUX_BACKUP_DISTANCE_METERS)
    }

    pub(crate) fn record_aux_backup_result(&mut self, odometer: OdometerMeters, stored: bool) {
        if stored {
            self.aux_odometer = odometer;
        } else {
            #[cfg(test)]
            {
                self.diagnostics.aux_backup_failures =
                    self.diagnostics.aux_backup_failures.saturating_add(1);
            }
        }
    }

    pub(crate) fn aux_motor_config_refresh_due(&self, now: TimestampTicks) -> bool {
        self.aux_motor_config_refresh_ticks
            .older_than(now, vescpkg_rs::VescSeconds::from_seconds(0.5))
    }

    pub(in crate::package) fn finish_aux_motor_config_refresh(
        &mut self,
        config: MotorConfigSnapshot,
        now: TimestampTicks,
    ) {
        let prev_plant = self.trail_plant_params(&self.trail_config);
        if config.battery_cell_count != self.motor_config.battery_cell_count
            || config.battery_current_limits != self.motor_config.battery_current_limits
        {
            self.trail_regen_cut = None;
            self.trail_regen_cut_elapsed_s = None;
        }
        self.motor_config = config;
        let next_plant = self.trail_plant_params(&self.trail_config);
        if prev_plant != next_plant {
            self.trail_online_id.reset();
            self.trail_observer.reset();
            self.trail_observer_output = crate::trail::ObserverOutput::default();
            self.trail_online_id_output = self.trail_online_id.persisted_output(&self.trail_config);
            self.trail_telemetry.clear_online_id_validity();
        }
        self.aux_motor_config_refresh_ticks.restart(now);
    }

    #[cfg(test)]
    pub(crate) const fn aux_backup_failures(&self) -> u32 {
        self.diagnostics.aux_backup_failures
    }

    pub(crate) fn record_regen_cut_thresholds(&mut self, start_v: f32, end_v: f32) {
        self.trail_regen_cut = RegenCutThresholds::try_new(start_v, end_v);
        if self.trail_regen_cut.is_some() {
            self.trail_regen_cut_elapsed_s = None;
        }
    }

    #[cfg(test)]
    pub(crate) fn recorded_regen_cut_thresholds(&self) -> Option<(f32, f32)> {
        self.trail_regen_cut.map(|cut| (cut.start_v(), cut.end_v()))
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

    pub(crate) fn tick_beeper_at(&mut self, now: TimestampTicks) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick_at(now)
    }

    #[cfg(test)]
    pub(crate) fn tick_beeper(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.tick()
    }

    pub(crate) fn take_beeper_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.beeper.take_level()
    }

    pub(crate) fn take_beeper_configuration_request(&mut self) -> bool {
        let uses_ppm_input = self.serialized_config.input_tilt_remote_type() == 2;
        // Refloat checks this only during startup, so enabling the beeper later
        // can write through a PPM pin that is still configured as an input.
        // Acquire it on the first configuration that actually needs the output.
        if self.beeper_flags.pin_configured
            || (!self.serialized_config.beeper_enabled() && uses_ppm_input)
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
    pub(crate) fn refresh_bms_runtime_state(&mut self, system_time_ticks: TimestampTicks) {
        let bms = self.serialized_config.bms();
        self.bms
            .refresh(bms.enabled(), bms.thresholds(), system_time_ticks);
    }

    #[cfg(test)]
    pub(crate) fn bms_sample_for_test(&self) -> BmsSample {
        self.bms.sample()
    }

    #[cfg(test)]
    pub(crate) fn bms_faults_for_test(&self) -> vescpkg_rs::BmsFaults {
        self.bms.faults()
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
        system_time_ticks: TimestampTicks,
    ) -> bool {
        // Upstream `motor_control_configure` copies brake and parking config at
        // `third_party/float-out-boy/src/motor_control.c:36-40`; this Rust state keeps
        // the serialized config as source of truth until full `Data` parity.
        let post_tone_bounds = (run_state == FloatOutBoyRunState::Running
            && self.trail_active_config.mode == crate::trail::TrailMode::TrailFeel
            && crate::trail::trail_control_eligibility(self.all_data_payloads.ride_state())
                .is_eligible()
            && self.trail_unloaded_guard_output.drive_cap_limit.is_some())
        .then(|| {
            vescpkg_rs::MotorCurrentBounds::try_new(
                self.trail_bounds.i_min_motor,
                self.trail_bounds.i_max_motor,
            )
        })
        .flatten();
        self.motor_control.apply_with_current_bounds(
            motor,
            run_state.into(),
            self.motor_kinematics.0.smoothed_abs_erpm(),
            system_time_ticks,
            self.serialized_config.motor_control().parking_brake_mode(),
            self.serialized_config.motor_control().brake_current(),
            post_tone_bounds,
        )
    }

    pub(crate) fn update_balance_filter(&mut self, sample: vescpkg_rs::prelude::ImuReadSample) {
        self.frequency_trackers.imu.update(sample.period());
        let prepared = self.maybe_aid_balance_filter_sample(sample);
        self.trail_active_ahrs_orientation = prepared.apply_to(
            &mut self.balance_filter,
            self.balance_filter_accel_smoothing,
            0.02,
        );
    }

    fn maybe_aid_balance_filter_sample(
        &self,
        sample: vescpkg_rs::prelude::ImuReadSample,
    ) -> crate::trail::experiments_ahrs::AidedBalanceSample {
        use crate::trail::experiments_ahrs::AidedBalanceSample;
        let cfg = self.trail_active_config;
        let trail_feel = match cfg.mode {
            crate::trail::TrailMode::TrailFeel => true,
            crate::trail::TrailMode::Disabled | crate::trail::TrailMode::ObserverOnly => false,
        };
        if !trail_feel || !cfg.aided_ahrs_enable || cfg.aided_ahrs_strength <= 0.0 {
            return AidedBalanceSample::Unaided(sample);
        }
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Running
            || !crate::trail::trail_control_eligibility(ride_state).is_eligible()
            || ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected
            || !self.trail_observer_output.valid
            || self.trail_landing_output.phase == crate::trail::LandingPhase::InAir
            || self.trail_unloaded_guard_output.slip_tc_active
        {
            return AidedBalanceSample::Unaided(sample);
        }
        let (applied, corrected) = crate::trail::experiments_ahrs::prepare_kinematics_aided_sample(
            self.balance_filter.orientation(),
            sample,
            self.trail_observer_output.v_board,
            self.trail_observer_output.a_meas_board,
            cfg.aided_ahrs_strength,
        );
        if applied {
            AidedBalanceSample::Aided(corrected)
        } else {
            AidedBalanceSample::Unaided(sample)
        }
    }

    pub(crate) fn update_imu_latency(
        &mut self,
        imu_ready: bool,
        timer_now: vescpkg_rs::TimerInstant,
        dt: vescpkg_rs::VescSeconds,
    ) {
        self.latency_tracker.update(imu_ready, timer_now, dt);
    }

    pub(in crate::package) fn accept_imu_callback_sample(
        sample_age: vescpkg_rs::VescSeconds,
    ) -> bool {
        sample_age.is_finite() && !sample_age.is_negative() && sample_age < IMU_TIMEOUT
    }

    #[cfg(test)]
    pub(crate) fn handle_imu_control_sample(
        &mut self,
        sample: ImuReadSample,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        now: TimestampTicks,
    ) {
        self.handle_imu_control_sample_with_inputs(sample, imu.pitch(), imu.roll(), motor, now);
    }

    pub(in crate::package) fn handle_imu_control_sample_with_inputs(
        &mut self,
        sample: ImuReadSample,
        imu_pitch: Angle,
        imu_roll: Angle,
        motor: &impl MotorOutput,
        now: TimestampTicks,
    ) {
        self.trail_imu_seq = self.trail_imu_seq.wrapping_add(1);
        self.imu_timeout.record_sample(now);
        self.update_balance_filter(sample);
        self.trail_imu_fast_latch
            .record_sample(sample, self.balance_filter.orientation());

        let ride_state = self.all_data_payloads.ride_state();
        let (pitch, roll) = self.flywheel_attitude(ride_state.mode(), imu_pitch, imu_roll);
        let balance_pitch = if ride_state.mode() == FloatOutBoyMode::Flywheel {
            pitch
        } else {
            self.balance_filter.pitch()
        };

        if ride_state.run_state() == FloatOutBoyRunState::Running {
            let angular_rate = sample.angular_rate();
            let pitch_rate = ride_state.darkride().apply_sign(crate::balance::pitch_rate(
                imu_roll,
                angular_rate.pitch(),
                angular_rate.yaw(),
            ));
            let elapsed = sample.period();
            let loop_cfg = self.runtime_balance_loop_config();
            let requested_current = if self.trail_active_config.mode
                == crate::trail::TrailMode::TrailFeel
                && crate::trail::trail_control_eligibility(ride_state).is_eligible()
            {
                self.run_trail_feel_imu_control_step_with_config(
                    &loop_cfg,
                    ride_state,
                    balance_pitch,
                    pitch,
                    pitch_rate,
                    elapsed,
                )
            } else {
                let legacy_current = self.run_legacy_imu_control_step_with_config(
                    &loop_cfg,
                    ride_state,
                    balance_pitch,
                    pitch,
                    pitch_rate,
                    elapsed,
                );
                self.trail_allocator
                    .sync_from_legacy(self.balance_loop.balance_current);
                self.trail_allocator_output = crate::trail::AllocatorOutput::default();
                self.trail_i_fb_filtered = crate::trail::RideCurrent::ZERO;
                legacy_current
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

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_legacy_imu_control_step_with_config(
        &mut self,
        loop_cfg: &LoopConfig,
        ride_state: crate::protocol::FloatOutBoyRideState,
        balance_pitch: Angle,
        raw_pitch: Angle,
        pitch_rate: vescpkg_rs::prelude::AngularVelocity,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        let setpoints = self.all_data_payloads.setpoints();
        let darkride = ride_state.darkride();
        let output = self.balance_loop.advance_balance_loop_elapsed(
            *loop_cfg,
            LoopInput {
                setpoint: setpoints.board(),
                brake_tilt_setpoint: setpoints.brake_tilt(),
                balance_pitch,
                raw_pitch,
                pitch_rate,
                motor_erpm: self.all_data_payloads.electrical_speed(),
                motor_current: self.all_data_payloads.motor_current(),
                motor_current_limits: self.motor_config.motor_current_limits,
                mode: ride_state.mode(),
                motor_torque_constant: self.motor_torque_constant(),
            },
            elapsed,
        );
        self.balance_loop = output.state;
        if self.traction_control {
            self.balance_loop.balance_current = MotorCurrent::ZERO;
            MotorCurrent::ZERO
        } else {
            self.balance_loop
                .smooth_current(output.target_current.into_motor_current(darkride), elapsed)
        }
    }

    #[cfg(test)]
    fn run_trail_feel_imu_control_step(
        &mut self,
        ride_state: crate::protocol::FloatOutBoyRideState,
        balance_pitch: Angle,
        raw_pitch: Angle,
        pitch_rate: vescpkg_rs::prelude::AngularVelocity,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        let loop_cfg = self.runtime_balance_loop_config();
        self.run_trail_feel_imu_control_step_with_config(
            &loop_cfg,
            ride_state,
            balance_pitch,
            raw_pitch,
            pitch_rate,
            elapsed,
        )
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn run_trail_feel_imu_control_step_with_config(
        &mut self,
        loop_cfg: &LoopConfig,
        ride_state: crate::protocol::FloatOutBoyRideState,
        balance_pitch: Angle,
        raw_pitch: Angle,
        pitch_rate: vescpkg_rs::prelude::AngularVelocity,
        elapsed: VescSeconds,
    ) -> MotorCurrent {
        let setpoints = self.all_data_payloads.setpoints();
        let motor_torque_constant = self.motor_torque_constant();
        let loop_input = LoopInput {
            setpoint: setpoints.board(),
            brake_tilt_setpoint: setpoints.brake_tilt(),
            balance_pitch,
            raw_pitch,
            pitch_rate,
            motor_erpm: self.all_data_payloads.electrical_speed(),
            motor_current: self.all_data_payloads.motor_current(),
            motor_current_limits: self.motor_config.motor_current_limits,
            mode: ride_state.mode(),
            motor_torque_constant,
        };
        let wheelslip = ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected;
        let centering =
            ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::Centering;
        let protection_active = wheelslip
            || ride_state.setpoint_adjustment().is_pushback()
            || centering
            || ride_state.setpoint_adjustment() == FloatOutBoySetpointAdjustment::ReverseStop
            || self.motor_duty_raw >= self.serialized_config.duty_pushback_threshold();
        let ff_permitted_gate = if crate::trail::trail_control_eligibility(ride_state).is_eligible()
            && !protection_active
            && !self.trail_unloaded_guard_output.suppress_ff()
        {
            crate::trail::FeedforwardPermission::Allowed
        } else {
            crate::trail::FeedforwardPermission::Suppressed
        };
        let plant = self.trail_plant_params(&self.trail_active_config);
        let propulsion_gain = self
            .trail_observer_output
            .propulsion_gain
            .or_else(|| self.trail_effective_propulsion_gain(&self.trail_active_config, plant));
        let step_in = crate::balance::TrailBalanceStepInput {
            elapsed,
            darkride: ride_state.darkride(),
            traction_control: self.traction_control,
            ff_permitted_gate,
            trail_config: &self.trail_active_config,
            gains: self.trail_gains_output,
            observer_valid: self.trail_observer_output.valid,
            v_board: self.trail_observer_output.v_board,
            r_slow: self.trail_observer_output.r_slow,
            r_transient: self.trail_observer_output.r_transient,
            s_v: self.trail_observer_output.s_v,
            confidence: self.trail_observer_output.confidence,
            propulsion_gain,
            ff_derate: self.trail_turn_output.ff_derate,
            bounds: &self.trail_bounds,
        };
        let (commanded_current, i_fb_granted_ride) =
            self.balance_loop.advance_balance_loop_in_place_with_trail(
                loop_cfg,
                &loop_input,
                &step_in,
                &mut self.trail_allocator,
                &mut self.trail_allocator_output,
            );
        let alpha_25hz = crate::balance::ema_alpha(25.0, elapsed);
        if self.traction_control {
            self.trail_i_fb_filtered = crate::trail::RideCurrent::ZERO;
        } else {
            self.trail_i_fb_filtered = self.trail_i_fb_filtered.lerp(i_fb_granted_ride, alpha_25hz);
        }
        commanded_current
    }

    /// Resolve the single effective propulsion gain shared by the load observer and FF allocator.
    #[must_use]
    pub(super) fn trail_effective_propulsion_gain(
        &self,
        config: &crate::trail::TrailConfigV1,
        plant: TrailPlantParams,
    ) -> Option<crate::trail::PropulsionGain> {
        if let Some(calibrated) = self.trail_online_id.active_propulsion_gain(config) {
            return Some(calibrated);
        }
        crate::trail::PropulsionGain::try_new(
            plant.torque_constant.as_nm_per_a()
                / (plant.wheel_radius.as_meters() * config.mass_kg.max(20.0)),
        )
    }

    pub(super) fn trail_hardware_headroom_input(&self) -> crate::trail::HardwareHeadroomInput {
        let v_hv_start_v = imu_runtime::pack_voltage_threshold(
            self.serialized_config.high_voltage_threshold(),
            self.motor_config.battery_cell_count,
        )
        .as_volts();
        // Isolate active allocator limits from shadow `online_id` estimates so
        // `shadow_eval` remains strictly observational and cannot perturb control bounds.
        let r_pack_ohm = self.trail_config.r_pack_default_ohm;
        let foc_motor_r_ohm = self.motor_config.foc_motor_r_ohm;
        crate::trail::HardwareHeadroomInput {
            motor_current_max_a: self
                .motor_config
                .motor_current_limits
                .positive()
                .current()
                .as_amps(),
            motor_current_min_a: self
                .motor_config
                .motor_current_limits
                .negative()
                .current()
                .as_amps(),
            battery_drive_max_a: self
                .motor_config
                .battery_current_limits
                .positive()
                .current()
                .as_amps(),
            battery_regen_max_a: self
                .motor_config
                .battery_current_limits
                .negative()
                .current()
                .as_amps(),
            i_batt_unfiltered_a: self.trail_motor_id_sample.i_batt_unfiltered.as_amps(),
            v_bus_v: self
                .all_data_payloads
                .motor_battery_voltage()
                .voltage()
                .as_volts(),
            v_hv_start_v,
            r_pack_ohm,
            duty_max_with_margin: self.motor_config.duty_max_with_margin.ratio().as_ratio(),
            motor_duty_abs: self.motor_duty_raw.as_ratio().abs(),
            mosfet_temp_c: self.mosfet_temperature.temperature().as_degrees_celsius(),
            mosfet_temp_start_c: self
                .motor_config
                .mosfet_temperature_limit_start
                .temperature()
                .as_degrees_celsius(),
            mosfet_temp_end_c: self
                .motor_config
                .mosfet_temperature_limit_end
                .temperature()
                .as_degrees_celsius(),
            motor_temp_c: self.motor_temperature.temperature().as_degrees_celsius(),
            motor_temp_start_c: self
                .motor_config
                .motor_temperature_limit_start
                .temperature()
                .as_degrees_celsius(),
            motor_temp_end_c: self
                .motor_config
                .motor_temperature_limit_end
                .temperature()
                .as_degrees_celsius(),
            omega_e_rad_s: self
                .all_data_payloads
                .electrical_speed()
                .rpm()
                .as_revolutions_per_minute()
                * (core::f32::consts::TAU / 60.0),
            foc_motor_r_ohm,
            foc_flux_linkage_wb: self.motor_config.foc_motor_flux_linkage_wb,
            foc_i_d_a: self
                .trail_motor_id_sample
                .foc_i_d
                .map_or(0.0, vescpkg_rs::prelude::DCurrent::as_amps),
            temp_accel_dec: self.motor_config.temp_accel_dec,
            bms_hv_alert: self.bms.is_hv_alert_active(),
            v_oc_est_v: self.trail_voc_est_v,
            drive_cap_limit: self.trail_unloaded_guard_output.drive_cap_limit,
        }
    }

    pub(crate) fn reset_trail_protection_runtime(&mut self) {
        self.trail_unloaded_guard.reset();
        self.trail_unloaded_guard_output = crate::trail::UnloadedDriveGuardOutput::default();
        self.trail_voc_est_v = None;
        self.trail_early_hv_status = EarlyHvPushbackStatus::Inactive;
        self.trail_early_hv_ticks.disarm();
        self.trail_regen_cut_elapsed_s = None;
    }

    pub(crate) fn initialize_frequency_tracking(
        &mut self,
        imu_frequency: vescpkg_rs::prelude::SampleRate,
        now: TimestampTicks,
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
        configured: vescpkg_rs::prelude::SampleRate,
        now: TimestampTicks,
    ) {
        self.frequency_trackers
            .imu
            .recalibrate(frequency_tracker::imu_start_frequency(configured), now);
    }

    pub(super) fn reconfigure_main_loop_filters(
        &mut self,
        frequency: vescpkg_rs::prelude::SampleRate,
    ) {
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

    pub(crate) fn check_frequency_tracking(&mut self, running: bool, now: TimestampTicks) {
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

    pub(crate) fn initialize_imu_timeout(&mut self, now: TimestampTicks) {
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

    fn check_imu_timeout(&mut self, motor: &impl MotorOutput, now: TimestampTicks) {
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
                self.reset_trail_protection_runtime();
                self.disengage_ticks.restart(now);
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

    pub(super) fn refresh_idle_epoch(&mut self, now: TimestampTicks) {
        self.idle_ticks.restart(now);
    }

    pub(super) fn refresh_running_epochs(&mut self, now: TimestampTicks) {
        self.deferred_config_persistence.retry_failed();
        self.retry_failed_trail_config_persistence();
        self.disengage_ticks.restart(now);
        self.refresh_idle_epoch(now);
    }

    pub(super) fn initialize_time_epochs(&mut self, now: TimestampTicks) {
        // Refloat fixed its 1.2.1 tick/second mismatch in `f727e1d` so the
        // startup disengage epoch is actually one minute old.
        self.engage_ticks.restart(now);
        self.disengage_ticks.expire_whole_seconds(now, 60);
        self.idle_ticks.restart(now);
        self.bms.initialize_start_epoch(now);
    }

    pub(super) fn record_engage(&mut self, now: TimestampTicks) {
        self.play_motor_click();
        self.engage_ticks.restart(now);
        self.faults.reset_on_engage(now);
        self.trigger_data_recorder(true);
    }

    pub(super) fn record_fault_stop(
        &mut self,
        now: TimestampTicks,
        stop_condition: Option<FloatOutBoyStopCondition>,
        darkride_active: bool,
        flywheel_footpad_pressed: bool,
    ) {
        self.play_motor_click();
        self.disengage_ticks.restart(now);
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

    #[cfg(test)]
    /// Parse and handle one raw app-data packet in host tests.
    pub fn handle_packet_with_runtime(
        &mut self,
        telemetry: &impl MotorTelemetry,
        imu: &impl Imu,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool {
        let Some((command, payload)) = vescpkg_rs::protocol_app_data::parse_app_data_command(
            bytes,
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        ) else {
            return false;
        };
        // The device's dedicated IMU callback already refreshed state.
        let _ = imu;
        self.handle_command_with_telemetry(telemetry, now, reply, command, payload)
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
        system_time_ticks: TimestampTicks,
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
        system_time_ticks: TimestampTicks,
    ) -> bool {
        if !self.motor_config.initialized {
            let settings = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().settings()
            });
            self.refresh_motor_config_runtime_state(telemetry, settings);
        }
        let telemetry_snapshot = motor_runtime::snapshot_motor_runtime(telemetry);
        let (restore_flywheel_config, foc_audio) = self.refresh_main_loop_runtime_state_elapsed(
            &telemetry_snapshot,
            imu,
            motor,
            (footpad_adc1, footpad_adc2),
            system_time_ticks,
            crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
        );
        if let Some(command) = foc_audio {
            let audio = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                effects.firmware().audio()
            });
            command.apply(audio);
        }
        restore_flywheel_config
    }

    pub(in crate::package) fn refresh_main_loop_runtime_state_elapsed(
        &mut self,
        telemetry: &MotorRuntimeSnapshot,
        imu: &impl Imu,
        motor: &impl MotorOutput,
        footpads: (AdcVoltage, AdcVoltage),
        system_time_ticks: TimestampTicks,
        elapsed: vescpkg_rs::prelude::VescSeconds,
    ) -> (bool, Option<HapticAudioCommand>) {
        self.frequency_trackers.main.update(elapsed);
        self.trail_main_seq = self.trail_main_seq.wrapping_add(1);
        self.record_trail_clock_tick(system_time_ticks);
        // Keep the ARM refresh phases in separate frames so LTO cannot merge
        // their independent stack use inside VESC's fixed thread working area.
        self.refresh_config_runtime_state();
        self.refresh_motor_runtime_state_elapsed(telemetry, elapsed);
        self.trail_motor_sample_ticks = Some(system_time_ticks);
        let foc_audio = self.refresh_haptic_runtime_state(system_time_ticks);
        self.alert_tracker.update(
            telemetry.firmware_fault,
            system_time_ticks,
            self.serialized_config.persistent_fatal_error(),
        );
        self.check_imu_timeout(motor, system_time_ticks);
        self.refresh_footpad_runtime_state(footpads.0, footpads.1);
        let imu_snapshot = ImuRuntimeSnapshot::sample(imu);
        let restore_flywheel_config =
            self.refresh_konami_runtime_state(imu_snapshot.pitch, system_time_ticks);
        self.refresh_charging_runtime_state(system_time_ticks);
        self.refresh_bms_runtime_state(system_time_ticks);
        let imu_restore =
            self.refresh_imu_runtime_state_elapsed(&imu_snapshot, system_time_ticks, elapsed);
        (imu_restore || restore_flywheel_config, foc_audio)
    }

    fn refresh_konami_runtime_state(
        &mut self,
        current_pitch: Angle,
        system_time_ticks: TimestampTicks,
    ) -> bool {
        let ride_state = self.all_data_payloads.ride_state();
        // C refreshes `d->imu.pitch` before entering the READY Konami branch at
        // `third_party/float-out-boy/src/main.c:775,947-953`.
        let footpad = self.all_data_payloads.footpad().state();

        let restore_flywheel_config = if ride_state.run_state() == FloatOutBoyRunState::Ready
            && ride_state.mode() != FloatOutBoyMode::Flywheel
            && self
                .konami
                .flywheel
                .check_flywheel(current_pitch, footpad, system_time_ticks)
        {
            self.start_internal_led_confirmation(system_time_ticks);
            // C map: `main.c:85-89` and `main.c:945-949`; this is the same
            // armed default flywheel command used by the native handler.
            self.prepare_flywheel_command(&[0x82, 0, 0, 0, 0, 1])
                .unwrap_or(false)
        } else {
            false
        };

        if ride_state.run_state() != FloatOutBoyRunState::Ready
            || self.serialized_config.hardware_led_mode() == crate::leds::FloatOutBoyLedMode::Off
        {
            return restore_flywheel_config;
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
        restore_flywheel_config
    }

    pub(super) fn handle_remote_command(&mut self, now: TimestampTicks, payload: &[u8]) -> bool {
        self.remote_control.handle_command(
            now,
            self.disengage_ticks.started(),
            self.serialized_config.remote().max_move_speed(),
            payload,
        )
    }

    pub(super) fn current_saturations(&self) -> (Ratio, Ratio) {
        let payloads = &self.all_data_payloads;
        let motor_config = &self.motor_config;
        let filtered_current = payloads.filtered_motor_current().current();
        let motor_limit = motor_config
            .motor_current_limits
            .for_current(payloads.motor_current().current());
        let motor_saturation =
            vescpkg_rs::current_limit_saturation(filtered_current, motor_limit.current());
        let battery_current = payloads.battery_current().current();
        let battery_limit = motor_config
            .battery_current_limits
            .for_current(battery_current);
        let battery_saturation =
            vescpkg_rs::current_limit_saturation(battery_current, battery_limit.current());
        (motor_saturation, battery_saturation)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_haptic_runtime_state(
        &mut self,
        system_time_ticks: TimestampTicks,
    ) -> Option<HapticAudioCommand> {
        let config = &self.serialized_config;
        let payloads = &self.all_data_payloads;
        let ride_state = payloads.ride_state();
        let (motor_saturation, battery_saturation) = self.current_saturations();
        let duty_solid_threshold = self
            .runtime_duty_pushback_threshold()
            .saturating_add(config.haptic().duty_solid_offset());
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

    /// Handle one decoded app-data command after refreshing live telemetry fields.
    #[cfg(test)]
    pub fn handle_command_with_telemetry(
        &mut self,
        telemetry: &impl MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> bool {
        {
            let mut ctx = vescpkg_rs::test_support::TestCallbackContext::new(self);
            let (handled, staged_reply) = ctx.with_reply(|context, app_reply| {
                super::callbacks::handle_effectful_float_out_boy_packet(
                    context, app_reply, command, payload, now,
                )
            });
            if let Some(handled) = handled {
                if let Some(bytes) = staged_reply.as_bytes() {
                    return handled && reply(bytes);
                }
                return handled;
            }
        }
        if self.handle_tuning_command(now, command, payload) {
            return true;
        }
        match command {
            FloatOutBoyAppDataCommand::PrintInfo | FloatOutBoyAppDataCommand::Experiment => true,
            FloatOutBoyAppDataCommand::ChargingState => {
                self.handle_charging_state_command(now(), payload)
            }
            FloatOutBoyAppDataCommand::Remote => self.handle_remote_command(now(), payload),
            FloatOutBoyAppDataCommand::AlertsList => {
                let mut scratch = [0_u8; ALERTS_RESPONSE_CAPACITY];
                let mut writer = vescpkg_rs::PacketWriter::new(&mut scratch);
                alerts::encode_alerts_list(&self.alert_tracker, telemetry, payload, &mut writer);
                reply(writer.written())
            }
            FloatOutBoyAppDataCommand::AlertsControl => {
                self.handle_alerts_control(payload);
                true
            }
            FloatOutBoyAppDataCommand::LcmPoll
            | FloatOutBoyAppDataCommand::LcmLightInfo
            | FloatOutBoyAppDataCommand::LcmLightControl
            | FloatOutBoyAppDataCommand::LcmDeviceInfo
            | FloatOutBoyAppDataCommand::LcmGetBattery
            | FloatOutBoyAppDataCommand::LightsControl => {
                self.handle_lcm_command(telemetry, reply, command, payload)
            }
            FloatOutBoyAppDataCommand::DataRecordRequest => {
                self.handle_data_recorder_packet(reply, payload)
            }
            FloatOutBoyAppDataCommand::Info | FloatOutBoyAppDataCommand::RealtimeDataIds => {
                self.reply_to_metadata_command(reply, command, payload)
            }
            FloatOutBoyAppDataCommand::GetRealtimeData => {
                self.reply_to_legacy_realtime_data_command(reply)
            }
            FloatOutBoyAppDataCommand::RealtimeData => {
                self.reply_to_realtime_data_command(telemetry, now, reply)
            }
            FloatOutBoyAppDataCommand::RealtimeDataSelected => {
                self.reply_to_realtime_selected_command(telemetry, now, reply, payload)
            }
            FloatOutBoyAppDataCommand::GetAllData => {
                self.reply_to_all_data_command(telemetry, reply, payload)
            }
            FloatOutBoyAppDataCommand::GetTrailConfig => {
                let encoded = crate::trail::encode_get_trail_config_response(&self.trail_config());
                reply(&encoded)
            }
            FloatOutBoyAppDataCommand::TrailSessionInfo => {
                let encoded = self.trail_session_info().encode_response();
                reply(&encoded)
            }
            FloatOutBoyAppDataCommand::TrailTelemetry => {
                let encoded = self.take_trail_telemetry_snapshot(now()).encode_response();
                reply(&encoded)
            }
            FloatOutBoyAppDataCommand::TrailContactTelemetry => {
                let encoded = self
                    .take_trail_contact_telemetry_snapshot(now())
                    .encode_response();
                reply(&encoded)
            }
            _ => false,
        }
    }

    #[cfg(test)]
    /// Parse and handle one raw app-data packet in telemetry-only host tests.
    pub fn handle_packet_with_telemetry(
        &mut self,
        telemetry: &impl MotorTelemetry,
        now: &mut impl FnMut() -> TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        bytes: &[u8],
    ) -> bool {
        let Some((command, payload)) = vescpkg_rs::protocol_app_data::parse_app_data_command(
            bytes,
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        ) else {
            return false;
        };
        self.handle_command_with_telemetry(telemetry, now, reply, command, payload)
    }

    #[cfg(test)]
    fn handle_tuning_command(
        &mut self,
        now: &mut impl FnMut() -> TimestampTicks,
        command: FloatOutBoyAppDataCommand,
        payload: &[u8],
    ) -> bool {
        let mut config = *self.serialized_config();
        let Some(commit) = Self::prepare_tune_config(&mut config, command, payload) else {
            return false;
        };
        self.commit_prepared_tune(&config, commit, now());
        true
    }

    #[cfg(test)]
    pub(in crate::package) const fn motor_config_initialized_for_test(&self) -> bool {
        self.motor_config.initialized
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

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn refresh_motor_runtime_state_elapsed(
        &mut self,
        telemetry: &MotorRuntimeSnapshot,
        elapsed: vescpkg_rs::prelude::VescSeconds,
    ) {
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
        system_time_ticks: TimestampTicks,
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
        system_time_ticks: TimestampTicks,
        elapsed: vescpkg_rs::prelude::VescSeconds,
    ) -> bool {
        imu_runtime::refresh(self, imu, system_time_ticks, elapsed)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn refresh_charging_runtime_state(&mut self, system_time_ticks: TimestampTicks) {
        charging::timeout(
            &mut self.all_data_payloads,
            system_time_ticks,
            self.charging_ticks,
        );
    }

    pub(super) fn handle_charging_state_command(
        &mut self,
        now: TimestampTicks,
        payload: &[u8],
    ) -> bool {
        if charging::handle_command(&mut self.all_data_payloads, payload) {
            self.charging_ticks.restart(now);
            true
        } else {
            false
        }
    }
}

impl From<FloatOutBoyRunState> for vescpkg_rs::MotorControlRunState {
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
        let engage_at = TimestampTicks::from_ticks(20_000);
        timers.reset_on_engage(engage_at);
        assert_eq!(timers.switch.started(), engage_at);
        assert_eq!(timers.switch_half.started(), engage_at);
        assert_eq!(timers.angle_pitch.started(), engage_at);
        assert_eq!(timers.angle_roll.started(), engage_at);

        let darkride_stop = TimestampTicks::from_ticks(30_000);
        timers.record_stop(
            darkride_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            true,
        );
        assert_eq!(timers.angle_pitch.started(), engage_at);

        let upright_stop = TimestampTicks::from_ticks(40_000);
        timers.record_stop(
            upright_stop,
            Some(FloatOutBoyStopCondition::SwitchFull),
            false,
        );
        assert_eq!(timers.angle_pitch.started(), upright_stop);
        assert!(timers.dirty_landing_window_open(
            TimestampTicks::from_ticks(50_000),
            FloatOutBoyStopCondition::SwitchFull,
        ));
        assert!(!timers.dirty_landing_window_open(
            TimestampTicks::from_ticks(50_001),
            FloatOutBoyStopCondition::SwitchFull,
        ));
    }
}
