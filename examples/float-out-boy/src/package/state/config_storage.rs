use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::FloatOutBoyMetadataConfig as Metadata;
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfigImage};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::{FirmwareEffects, TimestampTicks};

pub(super) const FLOAT_OUT_BOY_EEPROM_LEN: usize = 320;
const DEFERRED_CONFIG_PERSISTENCE_DELAY_SECONDS: u32 = 1;
const PARKED_MAX_SPEED: vescpkg_rs::Speed = vescpkg_rs::Speed::from_meters_per_second(0.25);
const PARKED_OCV_REST_SAVE_DELAY_SECONDS: u32 = 35;
const OCV_PROBE_RETRY_COOLDOWN_SECONDS: u32 = 5;
const OCV_SAVE_RETRY_COOLDOWN_SECONDS: u32 = 1;
const MAX_OCV_SAVE_RETRIES: u8 = 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum OcvProbeOutcome {
    Supported,
    Unsupported,
    TransientFailure,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum OcvParkedSavePhase {
    Unprobed {
        retry_timer: Option<vescpkg_rs::WrappingTimer>,
        ride_pending: bool,
    },
    Unsupported,
    Idle,
    PendingInitialSave {
        retries: u8,
        retry_timer: Option<vescpkg_rs::WrappingTimer>,
    },
    PendingRestSave {
        retries: u8,
        retry_timer: Option<vescpkg_rs::WrappingTimer>,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct OcvParkedSaveState {
    phase: OcvParkedSavePhase,
    generation: u32,
}

impl Default for OcvParkedSaveState {
    fn default() -> Self {
        Self {
            phase: OcvParkedSavePhase::Unprobed {
                retry_timer: None,
                ride_pending: false,
            },
            generation: 0,
        }
    }
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum ConfigEepromReadState {
    #[default]
    Idle,
    Reading,
}
pub(super) type DeferredConfigPersistence = vescpkg_rs::DeferredPersistence<FloatOutBoyConfigImage>;
pub(in crate::package) use vescpkg_rs::PersistedLoadOutcome as FloatOutBoyConfigLoadOutcome;

fn log_config_load_fallback(effects: &FirmwareEffects, outcome: FloatOutBoyConfigLoadOutcome) {
    let message = match outcome {
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure => c"read fail",
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage => c"invalid",
        FloatOutBoyConfigLoadOutcome::NotAttempted | FloatOutBoyConfigLoadOutcome::Persisted => {
            return;
        }
    };
    let _ = effects.log_cstr(message);
}

fn log_config_store_result(effects: &FirmwareEffects, stored: bool) {
    let message = if stored { c"saved" } else { c"save fail" };
    let _ = effects.log_cstr(message);
}

#[cfg(test)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum FirmwareImuMigration {
    #[default]
    Pending,
    NotRequired,
    Applied,
    InvalidRead,
    // Pinned VESC accepts all three supported parameter IDs unconditionally.
    // Retain the outcome for defensive ABI diagnostics and test fakes.
    UnexpectedRejection {
        proportional_gain: bool,
        integral_gain: bool,
        acceleration_confidence_decay: bool,
    },
}

#[cfg(not(test))]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) struct FirmwareImuMigration;

pub(in crate::package) fn migrate_legacy_firmware_imu_settings(
    effects: &FirmwareEffects,
) -> FirmwareImuMigration {
    const TARGET_PROPORTIONAL_GAIN: Option<vescpkg_rs::ImuMahonyProportionalGain> =
        vescpkg_rs::ImuMahonyProportionalGain::try_new(0.2);
    const TARGET_INTEGRAL_GAIN: Option<vescpkg_rs::ImuMahonyIntegralGain> =
        vescpkg_rs::ImuMahonyIntegralGain::try_new(0.0);

    let settings = effects.settings();
    let Ok(gain) = settings.imu_mahony_proportional_gain() else {
        #[cfg(test)]
        return FirmwareImuMigration::InvalidRead;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    };
    if vescpkg_rs::ImuMahonyProportionalGain::try_new(1.0)
        .is_some_and(|threshold| gain <= threshold)
    {
        #[cfg(test)]
        return FirmwareImuMigration::NotRequired;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    }
    let (Some(proportional_gain), Some(integral_gain)) =
        (TARGET_PROPORTIONAL_GAIN, TARGET_INTEGRAL_GAIN)
    else {
        #[cfg(test)]
        return FirmwareImuMigration::InvalidRead;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    };
    let proportional_failed = settings
        .set_imu_mahony_proportional_gain(proportional_gain)
        .is_err();
    let integral_failed = settings
        .set_imu_mahony_integral_gain(integral_gain)
        .is_err();
    let decay_failed = settings
        .set_imu_acceleration_confidence_decay(vescpkg_rs::Ratio::from_ratio_const(0.1))
        .is_err();

    #[cfg(test)]
    if proportional_failed || integral_failed || decay_failed {
        FirmwareImuMigration::UnexpectedRejection {
            proportional_gain: proportional_failed,
            integral_gain: integral_failed,
            acceleration_confidence_decay: decay_failed,
        }
    } else {
        FirmwareImuMigration::Applied
    }
    #[cfg(not(test))]
    {
        let _ = (proportional_failed, integral_failed, decay_failed);
        FirmwareImuMigration
    }
}

/// Trailing ownership tag stamped into words 79 (`[316..320]`) of Float Out Boy's
/// 320-byte EEPROM block so a Refloat image (which shares the wire config signature
/// but leaves `[282..320]` zeroed) resets to Float Out Boy defaults instead of
/// inheriting Refloat's stored configuration.
pub(in crate::package) const FLOAT_OUT_BOY_EEPROM_TAG: [u8; 4] = *b"FOB1";
pub(in crate::package) const FLOAT_OUT_BOY_EEPROM_TAG_OFFSET: usize =
    FLOAT_OUT_BOY_EEPROM_LEN - FLOAT_OUT_BOY_EEPROM_TAG.len();

fn write_float_out_boy_eeprom_image(
    bytes: &mut [u8; FLOAT_OUT_BOY_EEPROM_LEN],
    config: &FloatOutBoyConfigImage,
) {
    bytes.fill(0);
    bytes[..FLOAT_OUT_BOY_CONFIG_LEN].copy_from_slice(config.as_bytes());
    bytes[FLOAT_OUT_BOY_EEPROM_TAG_OFFSET..].copy_from_slice(&FLOAT_OUT_BOY_EEPROM_TAG);
}

#[cfg(test)]
pub(in crate::package) fn float_out_boy_eeprom_image(
    config: &FloatOutBoyConfigImage,
) -> [u8; FLOAT_OUT_BOY_EEPROM_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    write_float_out_boy_eeprom_image(&mut bytes, config);
    bytes
}

pub(in crate::package) fn float_out_boy_config_from_eeprom(
    image: &[u8; FLOAT_OUT_BOY_EEPROM_LEN],
) -> Option<FloatOutBoyConfigImage> {
    if image[FLOAT_OUT_BOY_EEPROM_TAG_OFFSET..] != FLOAT_OUT_BOY_EEPROM_TAG {
        return None;
    }
    FloatOutBoyConfigImage::from_serialized(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
}

pub(in crate::package) type FloatOutBoyPersistedConfig =
    vescpkg_rs::PersistedValue<FloatOutBoyConfigImage>;

pub(in crate::package) fn load_persisted_config(
    effects: &FirmwareEffects,
) -> FloatOutBoyPersistedConfig {
    let loaded = effects
        .eeprom()
        .read_validated_or_default::<FloatOutBoyConfigImage, FLOAT_OUT_BOY_EEPROM_LEN>(
            float_out_boy_config_from_eeprom,
        );
    log_config_load_fallback(effects, loaded.outcome());
    loaded
}

pub(in crate::package) fn store_persisted_config(
    effects: &FirmwareEffects,
    config: &FloatOutBoyConfigImage,
) -> bool {
    let mut image = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    write_float_out_boy_eeprom_image(&mut image, config);
    let stored = effects
        .eeprom()
        .write_signature_committed_image::<FLOAT_OUT_BOY_EEPROM_LEN>(&image)
        .is_ok();
    log_config_store_result(effects, stored);
    stored
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn acknowledge_command_config_write(&mut self, now: TimestampTicks) {
        self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        self.start_internal_led_confirmation(now);
    }

    pub(in crate::package) const fn active_config_image(&self) -> FloatOutBoyConfigImage {
        self.serialized_config
    }

    pub(in crate::package) fn is_running(&self) -> bool {
        self.all_data_payloads.ride_state().run_state() == FloatOutBoyRunState::Running
    }

    fn config_can_persist_now(&self, now: TimestampTicks) -> bool {
        match self.all_data_payloads.ride_state().run_state() {
            FloatOutBoyRunState::Running => false,
            FloatOutBoyRunState::Ready => self
                .disengage_ticks
                .older_than_secs(now, DEFERRED_CONFIG_PERSISTENCE_DELAY_SECONDS),
            FloatOutBoyRunState::Disabled | FloatOutBoyRunState::Startup => true,
        }
    }

    pub(super) fn is_wheel_stationary(&self) -> bool {
        self.all_data_payloads.electrical_speed().rpm().abs()
            < super::limits::quick_stop::STOPPED_ERPM
            && self.all_data_payloads.vehicle_speed().speed().abs() <= PARKED_MAX_SPEED
    }

    pub(super) fn can_persist_config_immediately(&self, now: TimestampTicks) -> bool {
        let read_idle = match self.config_eeprom_read_state {
            ConfigEepromReadState::Idle => true,
            ConfigEepromReadState::Reading => false,
        };
        self.config_can_persist_now(now) && read_idle
    }

    pub(in crate::package) fn begin_active_config_persistence(
        &mut self,
        now: TimestampTicks,
    ) -> Option<FloatOutBoyConfigImage> {
        let config = self.active_config_image();
        let can_begin = self.config_can_persist_now(now)
            && matches!(self.config_eeprom_read_state, ConfigEepromReadState::Idle);
        self.deferred_config_persistence.request(config, can_begin)
    }

    pub(in crate::package) fn deferred_config_persistence_ready(
        &self,
        now: TimestampTicks,
    ) -> bool {
        matches!(
            self.deferred_config_persistence,
            vescpkg_rs::DeferredPersistence::Pending(_)
        ) && self.config_can_persist_now(now)
            && matches!(self.config_eeprom_read_state, ConfigEepromReadState::Idle)
    }

    pub(in crate::package) fn begin_deferred_config_persistence(
        &mut self,
        now: TimestampTicks,
    ) -> Option<FloatOutBoyConfigImage> {
        let can_begin = self.config_can_persist_now(now)
            && matches!(self.config_eeprom_read_state, ConfigEepromReadState::Idle);
        self.deferred_config_persistence.begin_pending(can_begin)
    }

    pub(in crate::package) fn finish_config_persistence(
        &mut self,
        config: &FloatOutBoyConfigImage,
        stored: bool,
        now: TimestampTicks,
    ) {
        self.deferred_config_persistence.finish(*config, stored);
        if stored {
            self.acknowledge_command_config_write(now);
        }
    }

    pub(in crate::package) fn ocv_startup_probe_due(&self, now: TimestampTicks) -> bool {
        if self.is_running() || self.config_eeprom_operation_in_progress() {
            return false;
        }
        match self.ocv_parked_save.phase {
            OcvParkedSavePhase::Unprobed { retry_timer, .. } => retry_timer
                .is_none_or(|timer| timer.older_than_secs(now, OCV_PROBE_RETRY_COOLDOWN_SECONDS)),
            OcvParkedSavePhase::Unsupported
            | OcvParkedSavePhase::Idle
            | OcvParkedSavePhase::PendingInitialSave { .. }
            | OcvParkedSavePhase::PendingRestSave { .. } => false,
        }
    }

    pub(in crate::package) fn apply_ocv_probe_outcome(
        &mut self,
        outcome: OcvProbeOutcome,
        now: TimestampTicks,
    ) {
        let OcvParkedSavePhase::Unprobed { ride_pending, .. } = self.ocv_parked_save.phase else {
            return;
        };
        match outcome {
            OcvProbeOutcome::Supported => {
                self.ocv_parked_save.generation = self.ocv_parked_save.generation.wrapping_add(1);
                self.ocv_parked_save.phase = if ride_pending {
                    OcvParkedSavePhase::PendingInitialSave {
                        retries: 0,
                        retry_timer: None,
                    }
                } else {
                    OcvParkedSavePhase::Idle
                };
            }
            OcvProbeOutcome::Unsupported => {
                self.ocv_parked_save.generation = self.ocv_parked_save.generation.wrapping_add(1);
                self.ocv_parked_save.phase = OcvParkedSavePhase::Unsupported;
            }
            OcvProbeOutcome::TransientFailure => {
                self.ocv_parked_save.phase = OcvParkedSavePhase::Unprobed {
                    retry_timer: Some(vescpkg_rs::WrappingTimer::started_at(now)),
                    ride_pending,
                };
            }
        }
    }

    pub(in crate::package) fn mark_ocv_parked_save_needed(&mut self) {
        self.ocv_parked_save.generation = self.ocv_parked_save.generation.wrapping_add(1);
        self.ocv_parked_save.phase = match self.ocv_parked_save.phase {
            OcvParkedSavePhase::Unsupported => OcvParkedSavePhase::Unsupported,
            OcvParkedSavePhase::Unprobed { retry_timer, .. } => OcvParkedSavePhase::Unprobed {
                retry_timer,
                ride_pending: true,
            },
            OcvParkedSavePhase::Idle
            | OcvParkedSavePhase::PendingInitialSave { .. }
            | OcvParkedSavePhase::PendingRestSave { .. } => {
                OcvParkedSavePhase::PendingInitialSave {
                    retries: 0,
                    retry_timer: None,
                }
            }
        };
    }

    pub(in crate::package) fn parked_ocv_save_ready(&self, now: TimestampTicks) -> Option<u32> {
        if self.config_eeprom_operation_in_progress() || !self.can_persist_config_immediately(now) {
            return None;
        }
        let ready = match self.ocv_parked_save.phase {
            OcvParkedSavePhase::Unprobed { .. }
            | OcvParkedSavePhase::Unsupported
            | OcvParkedSavePhase::Idle => false,
            OcvParkedSavePhase::PendingInitialSave { retry_timer, .. } => retry_timer
                .is_none_or(|timer| timer.older_than_secs(now, OCV_SAVE_RETRY_COOLDOWN_SECONDS)),
            OcvParkedSavePhase::PendingRestSave { retry_timer, .. } => {
                self.disengage_ticks
                    .older_than_secs(now, PARKED_OCV_REST_SAVE_DELAY_SECONDS)
                    && retry_timer.is_none_or(|timer| {
                        timer.older_than_secs(now, OCV_SAVE_RETRY_COOLDOWN_SECONDS)
                    })
            }
        };
        ready.then_some(self.ocv_parked_save.generation)
    }

    pub(in crate::package) fn complete_parked_ocv_save(
        &mut self,
        dispatch_generation: u32,
        now: TimestampTicks,
        outcome: Result<vescpkg_rs::TerminalProbeOutcome, vescpkg_rs::CommandError>,
    ) {
        if self.ocv_parked_save.generation != dispatch_generation {
            return;
        }
        self.ocv_parked_save.phase = match outcome {
            Ok(
                vescpkg_rs::TerminalProbeOutcome::Matched
                | vescpkg_rs::TerminalProbeOutcome::Unmatched,
            ) => match self.ocv_parked_save.phase {
                OcvParkedSavePhase::Unprobed { .. } | OcvParkedSavePhase::Unsupported => {
                    self.ocv_parked_save.phase
                }
                OcvParkedSavePhase::Idle | OcvParkedSavePhase::PendingRestSave { .. } => {
                    OcvParkedSavePhase::Idle
                }
                OcvParkedSavePhase::PendingInitialSave { .. } => {
                    OcvParkedSavePhase::PendingRestSave {
                        retries: 0,
                        retry_timer: None,
                    }
                }
            },
            Ok(vescpkg_rs::TerminalProbeOutcome::NoReply) | Err(vescpkg_rs::CommandError::Busy) => {
                let retry_timer = Some(vescpkg_rs::WrappingTimer::started_at(now));
                match self.ocv_parked_save.phase {
                    OcvParkedSavePhase::PendingInitialSave { retries, .. }
                        if retries < MAX_OCV_SAVE_RETRIES =>
                    {
                        OcvParkedSavePhase::PendingInitialSave {
                            retries: retries.saturating_add(1),
                            retry_timer,
                        }
                    }
                    OcvParkedSavePhase::PendingRestSave { retries, .. }
                        if retries < MAX_OCV_SAVE_RETRIES =>
                    {
                        OcvParkedSavePhase::PendingRestSave {
                            retries: retries.saturating_add(1),
                            retry_timer,
                        }
                    }
                    OcvParkedSavePhase::Unprobed { .. } | OcvParkedSavePhase::Unsupported => {
                        self.ocv_parked_save.phase
                    }
                    _ => OcvParkedSavePhase::Idle,
                }
            }
            Err(_) => OcvParkedSavePhase::Idle,
        };
    }

    pub(super) const fn config_persistence_blocks_engagement(&self) -> bool {
        self.deferred_config_persistence.is_writing() || self.trail_config_persistence.is_writing()
    }

    pub(super) const fn config_eeprom_operation_in_progress(&self) -> bool {
        !matches!(self.config_eeprom_read_state, ConfigEepromReadState::Idle)
            || self.config_persistence_blocks_engagement()
    }

    pub(in crate::package) fn begin_config_eeprom_read(&mut self) -> bool {
        if self.config_eeprom_operation_in_progress() {
            return false;
        }
        self.config_eeprom_read_state = ConfigEepromReadState::Reading;
        true
    }

    pub(in crate::package) fn finish_config_eeprom_read(&mut self) {
        self.config_eeprom_read_state = ConfigEepromReadState::Idle;
    }

    #[cfg(test)]
    pub(in crate::package) fn record_firmware_imu_migration(
        &mut self,
        migration: FirmwareImuMigration,
    ) {
        self.diagnostics.firmware_imu_migration = migration;
    }

    #[cfg(test)]
    pub(super) fn replace_active_config(&mut self, config: &FloatOutBoyConfigImage) {
        self.serialized_config = *config;
        self.reconfigure_active_config();
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_active_config(&mut self) {
        self.refresh_balance_filter_config();
        self.reconfigure_main_loop_filters(self.frequency_trackers.main.filter_frequency());
        self.refresh_led_config_runtime_state();
        self.refresh_config_runtime_state();
    }

    pub(in crate::package) fn apply_persisted_config(
        &mut self,
        loaded: &FloatOutBoyPersistedConfig,
    ) {
        let config = *loaded.value();
        self.serialized_config = config;
        #[cfg(test)]
        {
            self.diagnostics.config_load_outcome = loaded.outcome();
        }
        self.deferred_config_persistence.supersede(config);
    }

    pub(in crate::package) fn begin_configure_active(&mut self, now: TimestampTicks) {
        self.reconfigure_active_config();
        self.refresh_idle_epoch(now);
    }

    pub(in crate::package) fn begin_restore_persisted_config(
        &mut self,
        loaded: &FloatOutBoyPersistedConfig,
        now: TimestampTicks,
    ) {
        self.apply_persisted_config(loaded);
        self.begin_configure_active(now);
    }

    pub(in crate::package) fn finish_configure_active(&mut self, migration: FirmwareImuMigration) {
        #[cfg(test)]
        self.record_firmware_imu_migration(migration);
        #[cfg(not(test))]
        let _ = migration;
        self.alert_after_configure();
    }

    pub(in crate::package) fn prepare_serialized_config(
        &self,
        config: &[u8],
    ) -> Option<FloatOutBoyConfigImage> {
        let mut config = FloatOutBoyConfigImage::from_serialized(config)?;
        let ride_state = self.all_data_payloads.ride_state();
        if !matches!(ride_state.mode(), FloatOutBoyMode::Normal) {
            return None;
        }
        if ride_state.run_state() == FloatOutBoyRunState::Running {
            config.editor().keep_enabled_while_running();
        }
        config.editor().clear_meta_is_default();
        Some(config)
    }

    pub(in crate::package) fn commit_custom_config(
        &mut self,
        config: &FloatOutBoyConfigImage,
        now: TimestampTicks,
    ) {
        self.serialized_config = *config;
        self.begin_configure_active(now);
    }

    pub(in crate::package) fn apply_lock_from_persisted(
        &mut self,
        loaded: &mut FloatOutBoyPersistedConfig,
        disabled: bool,
        now: TimestampTicks,
    ) -> bool {
        if self.is_running() {
            return false;
        }
        loaded
            .value_mut()
            .editor()
            .set(Metadata::DISABLED_FIELD, disabled);
        self.begin_restore_persisted_config(loaded, now);
        true
    }

    pub(in crate::package) fn begin_startup_configure(
        &mut self,
        loaded: &FloatOutBoyPersistedConfig,
        now: TimestampTicks,
    ) {
        self.apply_persisted_config(loaded);
        self.initialize_time_epochs(now);
        self.refresh_balance_filter_config();
        self.reconfigure_main_loop_filters(self.frequency_trackers.main.filter_frequency());
        super::config_runtime::refresh_led_effects(self);
        self.refresh_config_runtime_state();
    }

    pub(in crate::package) fn finish_startup_configure(&mut self, migration: FirmwareImuMigration) {
        #[cfg(test)]
        self.record_firmware_imu_migration(migration);
        #[cfg(not(test))]
        let _ = migration;
        self.alert_after_configure();
        self.startup_configured = true;
    }

    #[cfg(test)]
    pub(in crate::package) fn load_persisted_config_on_main_thread(&mut self, now: TimestampTicks) {
        let loaded = vescpkg_rs::test_support::with_firmware_effects(load_persisted_config);
        self.apply_persisted_config(&loaded);
        let trail_loaded =
            vescpkg_rs::test_support::with_firmware_effects(super::load_companion_trail_config);
        let expected_rev = self.trail_config_revision();
        let _ = self.apply_persisted_trail_config_if_current(&trail_loaded, expected_rev);
        self.initialize_time_epochs(now);
    }

    #[cfg(test)]
    pub(in crate::package) fn configure_loaded_config_on_main_thread(&mut self) {
        self.refresh_balance_filter_config();
        self.reconfigure_main_loop_filters(self.frequency_trackers.main.filter_frequency());
        super::config_runtime::refresh_led_effects(self);
        self.refresh_config_runtime_state();
        let migration =
            vescpkg_rs::test_support::with_firmware_effects(migrate_legacy_firmware_imu_settings);
        self.finish_startup_configure(migration);
    }

    pub(in crate::package) const fn startup_configured(&self) -> bool {
        self.startup_configured
    }

    pub(in crate::package) fn setup_loaded_led_hardware_after_threads(
        &mut self,
        adc1: vescpkg_rs::AdcVoltage,
        adc2: vescpkg_rs::AdcVoltage,
    ) {
        self.refresh_footpad_runtime_state(adc1, adc2);
        self.refresh_led_config_runtime_state();
    }

    pub(in crate::package) fn alert_after_configure(&mut self) {
        let run_state = self.all_data_payloads.ride_state().run_state();
        let alert = match run_state {
            FloatOutBoyRunState::Disabled => FloatOutBoyBeeperAlert::Short(3),
            // Intentional Refloat 1.2.1 bug fix from upstream 37cf343:
            // leave the beeper free for the READY battery-status alert.
            FloatOutBoyRunState::Startup => return,
            FloatOutBoyRunState::Ready | FloatOutBoyRunState::Running => {
                FloatOutBoyBeeperAlert::Short(1)
            }
        };
        self.alert_beeper(alert);
    }

    pub(crate) fn bms_enabled(&self) -> bool {
        self.serialized_config.bms().enabled()
    }

    pub(in crate::package) fn serialized_config(
        &self,
    ) -> &[u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN] {
        // C map: `get_cfg(..., is_default=false)` serializes the current
        // `d->float_conf` image at `third_party/float-out-boy/src/main.c:2335-2356`.
        self.serialized_config.as_bytes()
    }

    #[cfg(test)]
    pub(in crate::package) fn replace_serialized_config_for_test(
        &mut self,
        config: &crate::config::FloatOutBoyConfigImage,
    ) {
        self.serialized_config = *config;
    }

    #[cfg(test)]
    pub(in crate::package) fn balance_config_for_test(
        &self,
    ) -> crate::config::FloatOutBoyBalanceConfig<'_> {
        self.serialized_config.balance()
    }

    #[cfg(test)]
    pub(in crate::package) fn store_serialized_config(&mut self, config: &[u8]) -> bool {
        let Some(config) = self.prepare_serialized_config(config) else {
            return false;
        };
        let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            store_persisted_config(effects, &config)
        });
        if stored {
            self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        }
        self.replace_active_config(&config);
        let migration =
            vescpkg_rs::test_support::with_firmware_effects(migrate_legacy_firmware_imu_settings);
        self.finish_configure_active(migration);
        true
    }

    pub(super) fn refresh_balance_filter_config(&mut self) {
        // C map: `reconfigure(d)` refreshes Mahony filter gains through
        // `balance_filter_configure` at `third_party/float-out-boy/src/main.c:154-160`.
        let filter = self.serialized_config.filter();
        self.balance_filter
            .configure(filter.mahony_kp(), filter.mahony_kp_roll());
    }

    #[cfg(test)]
    pub(crate) const fn configured_loop_time_us() -> u32 {
        // Refloat 7c72c6d3 hardcodes the main thread to 500 Hz; legacy `hertz`
        // bytes are retained only as storage-layout padding.
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_LOOP_TIME_US
    }

    #[cfg(test)]
    pub(super) const fn firmware_imu_migration_for_test(&self) -> FirmwareImuMigration {
        self.diagnostics.firmware_imu_migration
    }

    #[cfg(test)]
    pub(super) const fn config_load_outcome_for_test(&self) -> FloatOutBoyConfigLoadOutcome {
        self.diagnostics.config_load_outcome
    }
}
