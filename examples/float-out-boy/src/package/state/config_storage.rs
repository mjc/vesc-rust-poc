use super::{FloatOutBoyBeeperAlert, FloatOutBoyPackageState};
use crate::config::FloatOutBoyMetadataConfig as Metadata;
use crate::config::{FLOAT_OUT_BOY_CONFIG_LEN, FloatOutBoyConfigImage};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    BeginRead, BeginWrite, FirmwareEffects, ReadToken, SystemInstant, WriteOutcome, WriteToken,
};

pub(super) const FLOAT_OUT_BOY_EEPROM_LEN: usize = 320;
const DEFERRED_CONFIG_PERSISTENCE_DELAY: TickDuration = TickDuration::saturating_from_secs(1);

#[derive(Debug, Default)]
pub(super) struct DeferredConfigPersistence {
    persistence: vescpkg_rs::DeferredPersistence<FloatOutBoyConfigImage>,
}

impl DeferredConfigPersistence {
    pub(super) fn retry_failed(&mut self) {
        self.persistence.retry_failed();
    }

    fn begin_pending(&mut self) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        match self.persistence.begin_pending() {
            BeginWrite::Started { value, token } => Some((value, token)),
            BeginWrite::Blocked(_) => None,
        }
    }
}

#[cfg(test)]
impl Clone for DeferredConfigPersistence {
    fn clone(&self) -> Self {
        assert!(
            !self.persistence.has_pending() && !self.persistence.is_busy(),
            "cannot clone DeferredConfigPersistence while a write is pending or active"
        );
        Self::default()
    }
}

#[cfg(test)]
impl PartialEq for DeferredConfigPersistence {
    fn eq(&self, other: &Self) -> bool {
        self.persistence.status() == other.persistence.status()
            && self.persistence.has_pending() == other.persistence.has_pending()
            && !self.persistence.is_busy()
            && !other.persistence.is_busy()
    }
}
pub(in crate::package) use vescpkg_rs::PersistedLoadOutcome as FloatOutBoyConfigLoadOutcome;

// Startup fallback logging is reachable from `package_lib_init`; an extra call
// frame would exceed the firmware's 2 KiB Lisp evaluator stack.
#[expect(
    clippy::inline_always,
    reason = "the package builder directly proves this firmware stack constraint"
)]
#[inline(always)]
fn log_config_message(effects: &FirmwareEffects, message: &[u8]) {
    let mut log = vescpkg_rs::FirmwareLog::<16>::new();
    log.write_bytes(message);
    let _ = log.flush(effects);
}

fn log_config_load_fallback(effects: &FirmwareEffects, outcome: FloatOutBoyConfigLoadOutcome) {
    let message = match outcome {
        FloatOutBoyConfigLoadOutcome::DefaultAfterReadFailure => b"read fail".as_slice(),
        FloatOutBoyConfigLoadOutcome::DefaultAfterInvalidImage => b"invalid".as_slice(),
        FloatOutBoyConfigLoadOutcome::NotAttempted | FloatOutBoyConfigLoadOutcome::Persisted => {
            return;
        }
    };
    log_config_message(effects, message);
}

fn log_config_store_result(effects: &FirmwareEffects, stored: bool) {
    let message = if stored {
        b"saved".as_slice()
    } else {
        b"save fail".as_slice()
    };
    log_config_message(effects, message);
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
    let settings = effects.settings();
    let Ok(gain) = settings.imu_mahony_proportional_gain() else {
        #[cfg(test)]
        return FirmwareImuMigration::InvalidRead;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    };
    if gain.value() <= 1.0 {
        #[cfg(test)]
        return FirmwareImuMigration::NotRequired;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    }
    let Some(proportional_gain) = vescpkg_rs::ImuMahonyProportionalGain::try_new(0.2) else {
        #[cfg(test)]
        return FirmwareImuMigration::Pending;
        #[cfg(not(test))]
        return FirmwareImuMigration;
    };
    let Some(integral_gain) = vescpkg_rs::ImuMahonyIntegralGain::try_new(0.0) else {
        #[cfg(test)]
        return FirmwareImuMigration::Pending;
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

#[cfg(test)]
pub(super) fn float_out_boy_eeprom_image(
    config: &FloatOutBoyConfigImage,
) -> [u8; FLOAT_OUT_BOY_EEPROM_LEN] {
    let mut bytes = [0; FLOAT_OUT_BOY_EEPROM_LEN];
    for (dst, src) in bytes.iter_mut().zip(config.as_bytes()) {
        *dst = *src;
    }
    bytes
}

#[cfg(test)]
pub(super) fn float_out_boy_config_from_eeprom(
    image: &[u8; FLOAT_OUT_BOY_EEPROM_LEN],
) -> Option<FloatOutBoyConfigImage> {
    FloatOutBoyConfigImage::from_serialized(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
}

pub(in crate::package) type FloatOutBoyPersistedConfig =
    vescpkg_rs::PersistedValue<FloatOutBoyConfigImage>;

pub(in crate::package) enum PreparedConfigRestore {
    AcceptedWithoutRead,
    Read(ReadToken),
}

pub(in crate::package) fn load_persisted_config(
    effects: &FirmwareEffects,
) -> FloatOutBoyPersistedConfig {
    let loaded = effects
        .eeprom()
        .read_validated_or_default::<FloatOutBoyConfigImage, FLOAT_OUT_BOY_EEPROM_LEN>(|image| {
            FloatOutBoyConfigImage::from_serialized(&image[..FLOAT_OUT_BOY_CONFIG_LEN])
        });
    log_config_load_fallback(effects, loaded.outcome());
    loaded
}

pub(in crate::package) fn store_persisted_config(
    effects: &FirmwareEffects,
    config: &FloatOutBoyConfigImage,
) -> bool {
    let stored = effects
        .eeprom()
        .write_signature_committed_prefix::<FLOAT_OUT_BOY_EEPROM_LEN>(config.as_bytes())
        .is_ok();
    log_config_store_result(effects, stored);
    stored
}

impl FloatOutBoyPackageState {
    pub(in crate::package) fn acknowledge_command_config_write(&mut self, now: SystemInstant) {
        self.alert_beeper(FloatOutBoyBeeperAlert::Short(1));
        self.start_internal_led_confirmation(now);
    }

    pub(in crate::package) const fn active_config_image(&self) -> FloatOutBoyConfigImage {
        self.serialized_config
    }

    pub(in crate::package) fn is_running(&self) -> bool {
        self.all_data_payloads.ride_state().run_state() == FloatOutBoyRunState::Running
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn request_active_config_persistence(&mut self) {
        self.deferred_config_persistence
            .persistence
            .request(self.active_config_image());
    }

    fn config_can_persist_now(&self, now: SystemInstant) -> bool {
        match self.all_data_payloads.ride_state().run_state() {
            FloatOutBoyRunState::Running => false,
            FloatOutBoyRunState::Ready => {
                now.wrapping_duration_since(self.disengage_ticks)
                    > DEFERRED_CONFIG_PERSISTENCE_DELAY
            }
            FloatOutBoyRunState::Disabled | FloatOutBoyRunState::Startup => true,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn begin_active_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        let can_begin = self.config_can_persist_now(now);
        self.request_active_config_persistence();
        if can_begin {
            self.deferred_config_persistence.begin_pending()
        } else {
            None
        }
    }

    pub(in crate::package) fn begin_pending_config_write(
        &mut self,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        self.request_active_config_persistence();
        self.deferred_config_persistence.begin_pending()
    }

    pub(in crate::package) fn deferred_config_persistence_ready(&self, now: SystemInstant) -> bool {
        self.deferred_config_persistence.persistence.has_pending()
            && !self.deferred_config_persistence.persistence.is_busy()
            && self.config_can_persist_now(now)
    }

    pub(in crate::package) fn begin_deferred_config_persistence(
        &mut self,
        now: SystemInstant,
    ) -> Option<(FloatOutBoyConfigImage, WriteToken)> {
        let can_begin = self.config_can_persist_now(now);
        if can_begin {
            self.deferred_config_persistence.begin_pending()
        } else {
            None
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn finish_config_persistence(
        &mut self,
        token: WriteToken,
        stored: bool,
        now: SystemInstant,
    ) {
        let outcome = if stored {
            WriteOutcome::Stored
        } else {
            WriteOutcome::Failed
        };
        if self
            .deferred_config_persistence
            .persistence
            .finish(token, outcome)
            .is_ok()
            && stored
        {
            self.acknowledge_command_config_write(now);
        }
    }

    pub(super) const fn config_persistence_blocks_engagement(&self) -> bool {
        self.deferred_config_persistence.persistence.is_writing()
    }

    pub(super) const fn config_eeprom_operation_in_progress(&self) -> bool {
        self.deferred_config_persistence.persistence.is_busy()
    }

    pub(in crate::package) fn begin_config_eeprom_read(&mut self) -> Option<ReadToken> {
        match self.deferred_config_persistence.persistence.begin_read() {
            BeginRead::Started(token) => Some(token),
            BeginRead::Blocked(_) => None,
        }
    }

    pub(in crate::package) fn finish_config_eeprom_read(&mut self, token: ReadToken) {
        let _ = self
            .deferred_config_persistence
            .persistence
            .finish_read(token);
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
        let hardware_leds_changed = self.serialized_config.hardware_led_config_bytes()
            != config.hardware_led_config_bytes();
        self.serialized_config = *config;
        self.reconfigure_active_config_with_led_hardware(hardware_leds_changed);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_active_config(&mut self) {
        self.reconfigure_active_config_with_led_hardware(false);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn reconfigure_tune_config(&mut self) {
        self.reconfigure_active_config_with_led_hardware(false);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn reconfigure_active_config_with_led_hardware(&mut self, hardware_leds_changed: bool) {
        self.refresh_balance_filter_config();
        self.reconfigure_main_loop_filters(self.frequency_trackers.main.filter_frequency());
        if hardware_leds_changed {
            self.refresh_led_config_runtime_state();
        } else {
            super::config_runtime::refresh_led_effects(self);
        }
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
        self.deferred_config_persistence
            .persistence
            .supersede(config);
    }

    pub(in crate::package) fn begin_restore_persisted_config(
        &mut self,
        loaded: &FloatOutBoyPersistedConfig,
        now: SystemInstant,
    ) {
        let hardware_leds_changed = self.serialized_config.hardware_led_config_bytes()
            != loaded.value().hardware_led_config_bytes();
        self.apply_persisted_config(loaded);
        self.reconfigure_active_config_with_led_hardware(hardware_leds_changed);
        self.refresh_idle_epoch(now);
    }

    pub(in crate::package) fn finish_configure_active(&mut self, migration: FirmwareImuMigration) {
        #[cfg(test)]
        self.record_firmware_imu_migration(migration);
        #[cfg(not(test))]
        let _ = migration;
        self.alert_after_configure();
    }

    #[cfg(test)]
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

    #[cfg(test)]
    pub(in crate::package) fn commit_custom_config(
        &mut self,
        config: &FloatOutBoyConfigImage,
        now: SystemInstant,
    ) {
        let hardware_leds_changed = self.serialized_config.hardware_led_config_bytes()
            != config.hardware_led_config_bytes();
        self.serialized_config = *config;
        self.reconfigure_active_config_with_led_hardware(hardware_leds_changed);
        self.refresh_idle_epoch(now);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn stage_custom_config_bytes(&mut self, bytes: &[u8]) -> Option<bool> {
        let ride_state = self.all_data_payloads.ride_state();
        if !matches!(ride_state.mode(), FloatOutBoyMode::Normal) {
            return None;
        }
        let raw = <&[u8; crate::config::FLOAT_OUT_BOY_CONFIG_LEN]>::try_from(bytes).ok()?;
        let mut candidate = FloatOutBoyConfigImage::defaults();
        candidate.copy_from_bytes(raw);
        if !candidate.has_valid_startup_signature_and_semantics() {
            return None;
        }
        if ride_state.run_state() == FloatOutBoyRunState::Running {
            candidate.editor().keep_enabled_while_running();
        }
        candidate.editor().clear_meta_is_default();
        let changed = self.serialized_config.hardware_led_config_bytes()
            != candidate.hardware_led_config_bytes();
        self.serialized_config = candidate;
        Some(changed)
    }

    pub(in crate::package) fn apply_custom_config(
        &mut self,
        bytes: &[u8],
        now: SystemInstant,
    ) -> bool {
        let Some(hardware_leds_changed) = self.stage_custom_config_bytes(bytes) else {
            return false;
        };
        self.reconfigure_active_config_with_led_hardware(hardware_leds_changed);
        self.refresh_idle_epoch(now);
        true
    }

    pub(in crate::package) fn apply_lock_from_persisted(
        &mut self,
        loaded: &mut FloatOutBoyPersistedConfig,
        disabled: bool,
        now: SystemInstant,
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
        now: SystemInstant,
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
    pub(in crate::package) fn load_persisted_config_on_main_thread(&mut self, now: SystemInstant) {
        let loaded = vescpkg_rs::test_support::with_firmware_effects(load_persisted_config);
        self.apply_persisted_config(&loaded);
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
