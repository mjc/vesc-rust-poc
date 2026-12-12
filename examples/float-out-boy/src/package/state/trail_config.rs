//! Package-state integration for Trail Feel companion config & persistence.

use super::FloatOutBoyPackageState;
#[cfg(test)]
use crate::trail::TrailConfigAckStatus;
use crate::trail::{
    TrailConfigPersistStatus, TrailConfigSaveReadiness, TrailConfigV1,
    TrailControlCompensationSnapshot, TrailControlTickSnapshot, TrailExperimentsSnapshot,
    TrailSessionInfoV1, TrailTelemetryV1, load_persisted_trail_config,
    store_persisted_trail_config,
};
use vescpkg_rs::{
    DeferredPersistence, FirmwareEffects, PersistedValue, TimestampTicks, prelude::VescSeconds,
};

pub(super) type DeferredTrailConfigPersistence = DeferredPersistence<TrailConfigV1>;

const MAX_TRAIL_DEFERRED_PERSIST_RETRIES: u8 = 3;
const TRAIL_DEFERRED_PERSIST_BACKOFF_SECS: f32 = 2.0;

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum TrailConfigSyncState {
    #[default]
    Synced,
    UnsavedInRam,
    SaveFailed,
}

#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum TrailPersistRetry {
    #[default]
    Idle,
    Backoff {
        retries: u8,
        timer: vescpkg_rs::WrappingTimer,
    },
    TerminalFailure,
    /// Active write was superseded by a non-persisting request or is a synchronous
    /// `SaveWhenParked` attempt whose failure is reported inline without retrying.
    NoRetry,
}

/// Immediate action required by the caller after applying a `SetTrailConfig` packet in state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum TrailConfigUpdateDisposition {
    RejectedInvalidPayload,
    AppliedInMemoryOnly,
    PersistNow,
}

/// Result of validating and staging a `SetTrailConfig` request.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) struct PreparedTrailConfigUpdate {
    pub(in crate::package) config: TrailConfigV1,
    pub(in crate::package) disposition: TrailConfigUpdateDisposition,
}

impl FloatOutBoyPackageState {
    pub(in crate::package) const fn trail_config(&self) -> TrailConfigV1 {
        self.trail_config
    }

    #[cfg(test)]
    pub(in crate::package) const fn trail_observer_output(&self) -> crate::trail::ObserverOutput {
        self.trail_observer_output
    }

    pub(in crate::package) fn record_trail_clock_tick(&mut self, now: TimestampTicks) -> u64 {
        if let Some(prev) = self.trail_device_clock_anchor {
            let dt_ticks = now.wrapping_duration_since(prev).as_ticks();
            self.trail_device_time_us = self
                .trail_device_time_us
                .saturating_add(u64::from(dt_ticks).saturating_mul(100));
        }
        self.trail_device_clock_anchor = Some(now);
        self.trail_device_time_us
    }

    pub(in crate::package) fn trail_session_info(&self) -> TrailSessionInfoV1 {
        let plant = self.trail_plant_params(&self.trail_active_config);
        TrailSessionInfoV1::from_resolved_config(
            &self.trail_active_config,
            plant.wheel_radius,
            plant.torque_constant,
        )
    }

    #[cfg(test)]
    pub(in crate::package) const fn trail_config_revision(&self) -> u32 {
        self.trail_config_revision
    }

    pub(in crate::package) const fn is_trail_config_persist_failed(&self) -> bool {
        matches!(
            self.trail_config_persist_retry,
            TrailPersistRetry::TerminalFailure
        )
    }

    #[must_use]
    pub(in crate::package) fn trail_config_save_readiness(
        &self,
        now: TimestampTicks,
    ) -> TrailConfigSaveReadiness {
        if self.is_running() {
            TrailConfigSaveReadiness::Riding
        } else if self.config_eeprom_operation_in_progress() {
            TrailConfigSaveReadiness::EepromBusy
        } else if !self.can_persist_config_immediately(now) {
            TrailConfigSaveReadiness::SettlingAfterDisengage
        } else if !self.is_wheel_stationary() {
            TrailConfigSaveReadiness::WheelMoving
        } else {
            TrailConfigSaveReadiness::ParkedReady
        }
    }

    #[must_use]
    pub(in crate::package) const fn trail_config_persist_status(&self) -> TrailConfigPersistStatus {
        match self.trail_config_persistence {
            DeferredPersistence::Writing(_) => TrailConfigPersistStatus::Saving,
            _ if self.is_trail_config_persist_failed()
                || matches!(
                    self.trail_config_sync_state,
                    TrailConfigSyncState::SaveFailed
                ) =>
            {
                TrailConfigPersistStatus::SaveFailed
            }
            DeferredPersistence::Pending(_) | DeferredPersistence::Failed(_) => {
                TrailConfigPersistStatus::UnsavedInRam
            }
            DeferredPersistence::Clean => match self.trail_config_sync_state {
                TrailConfigSyncState::Synced => TrailConfigPersistStatus::Synced,
                TrailConfigSyncState::UnsavedInRam => TrailConfigPersistStatus::UnsavedInRam,
                TrailConfigSyncState::SaveFailed => TrailConfigPersistStatus::SaveFailed,
            },
        }
    }

    pub(in crate::package) fn retry_failed_trail_config_persistence(&mut self) {
        self.trail_config_persist_retry = TrailPersistRetry::Idle;
        self.trail_config_persistence.retry_failed();
    }

    pub(in crate::package) fn record_trail_tick_telemetry(
        &mut self,
        compensation: &TrailControlCompensationSnapshot,
    ) {
        let imu_latched = self.trail_imu_fast_latch.take();
        let plant = self.trail_plant_params(&self.trail_config);
        let learned_mass_kg = self
            .trail_online_id_output
            .learned_mass_kg(plant.torque_constant, plant.wheel_radius);
        let experiments = TrailExperimentsSnapshot {
            imu: self.trail_imu_exp_output,
            imu_latched,
            ahrs: self.trail_shadow_ahrs_output,
            online_id: self.trail_online_id_output,
            learned_mass_kg,
            contact_valid: self.trail_contact_output.valid,
        };
        let tick = TrailControlTickSnapshot {
            ride_state: self.all_data_payloads.ride_state(),
            i_q_meas: self.all_data_payloads.directional_motor_current(),
            observer: &self.trail_observer_output,
            compensation,
            experiments: &experiments,
        };
        self.trail_telemetry.record_tick(&tick);
    }

    pub(in crate::package) fn take_trail_telemetry_snapshot(
        &mut self,
        now: TimestampTicks,
    ) -> TrailTelemetryV1 {
        let device_time_us = self.record_trail_clock_tick(now);
        let motor_age_ms = self.trail_motor_sample.map_or(u16::MAX, |sample| {
            let age_ms = now.wrapping_duration_since(sample.acquired).as_millis();
            u16::try_from(age_ms).unwrap_or(u16::MAX)
        });
        let mut snapshot = self.trail_telemetry.take_snapshot(
            device_time_us,
            self.trail_motor_sample
                .map_or(0, |sample| sample.paired_imu_seq),
            self.trail_main_seq,
            motor_age_ms,
        );
        let age = self
            .trail_motor_sample
            .and_then(|sample| sample.paired_imu_ticks)
            .map_or(0, |ts| {
                let ticks = now.wrapping_duration_since(ts).as_ticks();
                u8::try_from(ticks.div_ceil(10).min(30))
                    .unwrap_or(30)
                    .saturating_add(1)
            });
        let fresh = self.trail_inputs_fresh() && (1..=16).contains(&age) && motor_age_ms <= 15;
        let slip = self.trail_imu_exp_output.slip_imu;
        let supported = self.trail_landing_output.phase != crate::trail::LandingPhase::InAir
            && !self.trail_unloaded_guard_output.slip_tc_active;
        let load = fresh
            && supported
            && snapshot.observer_valid()
            && self.trail_observer_output.confidence > 0.0
            && self
                .trail_unaided_slip
                .is_none_or(|s| s.abs() < self.trail_config.slip_tc_threshold_m_s2)
            && slip.is_none_or(|s| s.as_mps2().abs() < self.trail_config.slip_tc_threshold_m_s2);
        snapshot.source_quality = age
            | (u8::from(load) << 5)
            | (u8::from(fresh && supported && slip.is_some()) << 6)
            | (u8::from(
                fresh
                    && self
                        .trail_online_id
                        .active_propulsion_gain(&self.trail_config)
                        .is_some(),
            ) << 7);
        snapshot.config_persist_status = self.trail_config_persist_status();
        snapshot.config_save_readiness = self.trail_config_save_readiness(now);
        snapshot
    }

    pub(in crate::package) fn take_trail_contact_telemetry_snapshot(
        &mut self,
        now: TimestampTicks,
    ) -> float_out_boy_protocol::trail_contact::TrailContactTelemetryV1 {
        let device_time_us = self.record_trail_clock_tick(now);
        self.trail_contact_telemetry.take_snapshot(device_time_us)
    }

    #[cfg(test)]
    pub(super) fn seed_trail_config(&mut self, config: TrailConfigV1) {
        self.trail_config = config;
        self.set_trail_active_config(config);
    }

    pub(in crate::package::state) fn set_trail_active_config(&mut self, config: TrailConfigV1) {
        self.trail_active_config = config;
        self.trail_active_config_revision = self.trail_config_revision;
        self.trail_active_config_crc32 = None;
    }

    pub(in crate::package::state) fn sync_trail_active_config(&mut self) {
        if self.trail_active_config_revision != self.trail_config_revision {
            self.set_trail_active_config(self.trail_config);
        }
    }

    pub(in crate::package::state) fn cached_trail_active_config_crc32(
        &mut self,
    ) -> crate::trail::ConfigCrc32 {
        *self
            .trail_active_config_crc32
            .get_or_insert_with(|| self.trail_active_config.crc32())
    }

    pub(in crate::package) fn apply_persisted_trail_config_if_current(
        &mut self,
        loaded: &PersistedValue<TrailConfigV1>,
        expected_revision: u32,
    ) -> bool {
        if self.trail_config_revision != expected_revision {
            return false;
        }
        match self.trail_config_persistence {
            DeferredPersistence::Clean => {}
            DeferredPersistence::Pending(_)
            | DeferredPersistence::Writing(_)
            | DeferredPersistence::Failed(_) => return false,
        }
        let config = *loaded.value();
        self.trail_config = config;
        self.trail_persisted_config_crc32 = Some(config.crc32());
        self.trail_config_sync_state = TrailConfigSyncState::Synced;
        self.set_trail_active_config(config);
        self.trail_config_persistence.supersede(config);
        self.trail_config_persist_retry = TrailPersistRetry::Idle;
        true
    }

    fn apply_decoded_trail_config(&mut self, next: TrailConfigV1) {
        let plant_changed = self.trail_config.mass_kg.to_bits() != next.mass_kg.to_bits()
            || self.trail_config.wheel_radius_m.to_bits() != next.wheel_radius_m.to_bits()
            || self.trail_config.torque_constant_nm_per_a.to_bits()
                != next.torque_constant_nm_per_a.to_bits()
            || self.trail_config.calibration_id != next.calibration_id;
        self.trail_config_revision = self.trail_config_revision.wrapping_add(1);
        self.trail_config_persist_retry = TrailPersistRetry::Idle;
        self.trail_config = next;
        let baseline_crc = self
            .trail_persisted_config_crc32
            .unwrap_or_else(|| TrailConfigV1::DEFAULT.crc32());
        self.trail_config_sync_state = if next.crc32() == baseline_crc {
            TrailConfigSyncState::Synced
        } else {
            TrailConfigSyncState::UnsavedInRam
        };
        if plant_changed {
            self.trail_online_id.reset();
            self.trail_observer.reset();
            self.trail_observer_output = crate::trail::ObserverOutput::default();
            self.trail_telemetry.clear_online_id_validity();
        }
        if self.all_data_payloads.ride_state().run_state()
            != crate::protocol::FloatOutBoyRunState::Running
        {
            self.set_trail_active_config(next);
            self.trail_online_id_output = self.trail_online_id.persisted_output(&next);
            if !self.trail_online_id_output.rls_valid {
                self.trail_telemetry.clear_online_id_validity();
            }
        }
    }

    fn cancel_pending_trail_persistence(&mut self) -> TrailConfigUpdateDisposition {
        if self.trail_config_persistence.is_writing() {
            self.trail_config_persist_retry = TrailPersistRetry::NoRetry;
        }
        self.trail_config_persistence.drop_pending();
        TrailConfigUpdateDisposition::AppliedInMemoryOnly
    }

    fn schedule_trail_config_persistence(
        &mut self,
        next: TrailConfigV1,
        write_mode: float_out_boy_protocol::trail::TrailConfigWriteMode,
        now: TimestampTicks,
    ) -> TrailConfigUpdateDisposition {
        use float_out_boy_protocol::trail::TrailConfigWriteMode;

        let can_persist = self.can_persist_config_immediately(now);
        match write_mode {
            TrailConfigWriteMode::ApplyInMemoryOnly => self.cancel_pending_trail_persistence(),
            TrailConfigWriteMode::SaveWhenParked => {
                if self.trail_config_save_readiness(now).is_parked() {
                    self.trail_config_persist_retry = TrailPersistRetry::NoRetry;
                    let _ = self.trail_config_persistence.request(next, true);
                    TrailConfigUpdateDisposition::PersistNow
                } else {
                    self.cancel_pending_trail_persistence()
                }
            }
            TrailConfigWriteMode::ApplyAndDeferPersist => {
                match self.trail_config_persistence.request(next, can_persist) {
                    Some(_) => TrailConfigUpdateDisposition::PersistNow,
                    None => TrailConfigUpdateDisposition::AppliedInMemoryOnly,
                }
            }
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn prepare_trail_config_update(
        &mut self,
        payload: &[u8],
        now: TimestampTicks,
    ) -> PreparedTrailConfigUpdate {
        let Ok((config_bytes, write_mode)) = TrailConfigV1::split_set_payload(payload) else {
            return PreparedTrailConfigUpdate {
                config: self.trail_config,
                disposition: TrailConfigUpdateDisposition::RejectedInvalidPayload,
            };
        };
        let Ok(next) = TrailConfigV1::decode(config_bytes) else {
            return PreparedTrailConfigUpdate {
                config: self.trail_config,
                disposition: TrailConfigUpdateDisposition::RejectedInvalidPayload,
            };
        };
        self.apply_decoded_trail_config(next);
        let disposition = self.schedule_trail_config_persistence(next, write_mode, now);
        PreparedTrailConfigUpdate {
            config: next,
            disposition,
        }
    }

    pub(in crate::package) fn finish_trail_config_persistence(
        &mut self,
        config: &TrailConfigV1,
        stored: bool,
        now: TimestampTicks,
    ) {
        let no_retry = self.trail_config_persist_retry == TrailPersistRetry::NoRetry;
        if stored {
            let persisted_crc = config.crc32();
            self.trail_persisted_config_crc32 = Some(persisted_crc);
            self.trail_config_sync_state = if self.trail_config.crc32() == persisted_crc {
                TrailConfigSyncState::Synced
            } else {
                TrailConfigSyncState::UnsavedInRam
            };
        } else if no_retry {
            self.trail_config_sync_state = TrailConfigSyncState::SaveFailed;
        }
        self.trail_config_persistence
            .finish(*config, stored || no_retry);
        if no_retry {
            self.trail_config_persist_retry = TrailPersistRetry::Idle;
            return;
        }
        match self.trail_config_persistence {
            DeferredPersistence::Clean
            | DeferredPersistence::Pending(_)
            | DeferredPersistence::Writing(_) => {
                self.trail_config_persist_retry = TrailPersistRetry::Idle;
            }
            DeferredPersistence::Failed(_) => {
                let next_retries = match self.trail_config_persist_retry {
                    TrailPersistRetry::Idle | TrailPersistRetry::NoRetry => 0,
                    TrailPersistRetry::Backoff { retries, .. } => retries,
                    TrailPersistRetry::TerminalFailure => MAX_TRAIL_DEFERRED_PERSIST_RETRIES,
                };
                if next_retries >= MAX_TRAIL_DEFERRED_PERSIST_RETRIES {
                    self.trail_config_persist_retry = TrailPersistRetry::TerminalFailure;
                } else {
                    self.trail_config_persist_retry = TrailPersistRetry::Backoff {
                        retries: next_retries,
                        timer: vescpkg_rs::WrappingTimer::started_at(now),
                    };
                }
            }
        }
    }

    fn failed_trail_retry_due(&self, now: TimestampTicks) -> Option<u8> {
        if !matches!(
            self.trail_config_persistence,
            DeferredPersistence::Failed(_)
        ) {
            return None;
        }
        let TrailPersistRetry::Backoff { retries, timer } = self.trail_config_persist_retry else {
            return None;
        };
        (retries < MAX_TRAIL_DEFERRED_PERSIST_RETRIES
            && timer.older_than(
                now,
                VescSeconds::from_seconds(TRAIL_DEFERRED_PERSIST_BACKOFF_SECS),
            ))
        .then_some(retries)
    }

    pub(in crate::package) fn deferred_trail_config_persistence_ready(
        &self,
        now: TimestampTicks,
    ) -> bool {
        let ready_state = match self.trail_config_persistence {
            DeferredPersistence::Pending(_) => true,
            DeferredPersistence::Failed(_) => self.failed_trail_retry_due(now).is_some(),
            DeferredPersistence::Clean | DeferredPersistence::Writing(_) => false,
        };
        ready_state && self.can_persist_config_immediately(now)
    }

    pub(in crate::package) fn begin_deferred_trail_config_persistence(
        &mut self,
        now: TimestampTicks,
    ) -> Option<TrailConfigV1> {
        let can_begin = self.can_persist_config_immediately(now);
        if !can_begin {
            return None;
        }
        if let Some(retries) = self.failed_trail_retry_due(now) {
            self.trail_config_persist_retry = TrailPersistRetry::Backoff {
                retries: retries.saturating_add(1),
                timer: vescpkg_rs::WrappingTimer::started_at(now),
            };
            self.trail_config_persistence.retry_failed();
        }
        self.trail_config_persistence.begin_pending(can_begin)
    }
}

pub(in crate::package) fn load_companion_trail_config(
    effects: &FirmwareEffects,
) -> PersistedValue<TrailConfigV1> {
    load_persisted_trail_config(effects)
}

pub(in crate::package) fn store_companion_trail_config(
    effects: &FirmwareEffects,
    config: &TrailConfigV1,
) -> bool {
    store_persisted_trail_config(effects, config)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::{
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand,
        FloatOutBoyRunState,
    };
    use crate::trail::{
        TrailMode, decode_get_trail_config_response, decode_set_trail_config_response,
    };

    #[test]
    fn get_and_set_trail_config_defer_persist_when_running_and_reload_when_stopped() {
        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let telemetry = firmware.telemetry();
        let mut payloads = FloatOutBoyAllDataPayloads::default();
        payloads.set_ride_state(
            payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Running),
        );
        let mut state = FloatOutBoyPackageState::new(payloads);
        let mut tick = 100_000_u32;
        let mut replies: std::vec::Vec<std::vec::Vec<u8>> = std::vec::Vec::new();

        // Invalid payload must reject without mutating state.
        let mut bad_reply = |bytes: &[u8]| {
            replies.push(bytes.to_vec());
            true
        };
        assert!(state.handle_command_with_telemetry(
            &telemetry,
            &mut || TimestampTicks::from_ticks(tick),
            &mut bad_reply,
            FloatOutBoyAppDataCommand::SetTrailConfig,
            &[1, 2, 3],
        ));
        let (ack, active) = decode_set_trail_config_response(&replies[0]).unwrap();
        assert_eq!(ack, TrailConfigAckStatus::RejectedInvalidPayload);
        assert_eq!(active, TrailConfigV1::DEFAULT);

        // Valid update while Running applies in memory only.
        replies.clear();
        let updated = TrailConfigV1 {
            calibration_id: 303,
            load_gain_up_deg_per_m_s2: 1.4,
            ..TrailConfigV1::DEFAULT
        };
        let encoded_updated = updated.encode();
        assert!(
            state.handle_packet_with_telemetry(
                &telemetry,
                &mut || TimestampTicks::from_ticks(tick),
                &mut |bytes| {
                    replies.push(bytes.to_vec());
                    true
                },
                &[
                    &[
                        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                        FloatOutBoyAppDataCommand::SetTrailConfig.id(),
                    ],
                    &encoded_updated[..],
                ]
                .concat(),
            )
        );
        let (ack, returned) = decode_set_trail_config_response(&replies[0]).unwrap();
        assert_eq!(ack, TrailConfigAckStatus::AppliedInMemoryOnly);
        assert_eq!(returned, updated);

        // Companion EEPROM has not been written yet while running.
        assert_eq!(
            vescpkg_rs::test_support::with_firmware_effects(load_companion_trail_config).outcome(),
            vescpkg_rs::PersistedLoadOutcome::DefaultAfterReadFailure
        );

        // Transition to Ready and verify deferred persistence waits 1 s after disengage, then flushes.
        state.all_data_payloads.set_ride_state(
            state
                .all_data_payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Ready),
        );
        state
            .disengage_ticks
            .restart(TimestampTicks::from_ticks(tick));
        assert!(
            !state
                .deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(tick + 5_000))
        );
        tick += 20_000; // > 1 s (10_000 ticks/s)
        assert!(state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(tick)));
        let pending = state
            .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(tick))
            .expect("pending trail config must flush");
        let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
            store_companion_trail_config(effects, &pending)
        });
        assert!(stored);
        state.finish_trail_config_persistence(&pending, stored, TimestampTicks::from_ticks(tick));

        // Reload cleanly into a fresh package state and verify GetTrailConfig reports it.
        let reloaded =
            FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
        replies.clear();
        let mut reloaded_mut = reloaded;
        assert!(reloaded_mut.handle_command_with_telemetry(
            &telemetry,
            &mut || TimestampTicks::from_ticks(tick),
            &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            },
            FloatOutBoyAppDataCommand::GetTrailConfig,
            &[],
        ));
        assert_eq!(decode_get_trail_config_response(&replies[0]), Ok(updated));
    }

    #[test]
    fn ram_only_apply_skips_eeprom_and_save_when_parked_persists_only_when_stopped() {
        use float_out_boy_protocol::trail::{
            TrailConfigWriteMode, encode_set_trail_config_with_mode_request,
        };

        let firmware = vescpkg_rs::test_support::FirmwareTest::new();
        let telemetry = firmware.telemetry();
        let mut payloads = FloatOutBoyAllDataPayloads::default();
        payloads.set_ride_state(
            payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Ready),
        );
        let mut state = FloatOutBoyPackageState::new(payloads);
        let tick = 50_000_u32;
        let send_mode = |state: &mut FloatOutBoyPackageState, cfg: &TrailConfigV1, mode, t: u32| {
            let pkt = encode_set_trail_config_with_mode_request(cfg, mode);
            let mut reply = std::vec::Vec::new();
            assert!(state.handle_packet_with_telemetry(
                &telemetry,
                &mut || TimestampTicks::from_ticks(t),
                &mut |bytes| {
                    reply = bytes.to_vec();
                    true
                },
                &pkt,
            ));
            decode_set_trail_config_response(&reply).expect("valid set_trail_config reply")
        };

        let ram_cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.5,
            ..TrailConfigV1::DEFAULT
        };
        assert_eq!(
            send_mode(
                &mut state,
                &ram_cfg,
                TrailConfigWriteMode::ApplyInMemoryOnly,
                tick
            ),
            (TrailConfigAckStatus::AppliedInMemoryOnly, ram_cfg)
        );
        assert_eq!(state.trail_active_config, ram_cfg);
        assert!(
            !state
                .deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(tick + 20_000))
        );
        assert_eq!(
            vescpkg_rs::test_support::with_firmware_effects(load_companion_trail_config).outcome(),
            vescpkg_rs::PersistedLoadOutcome::DefaultAfterReadFailure
        );

        state.all_data_payloads.set_ride_state(
            state
                .all_data_payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Running),
        );
        assert_eq!(
            send_mode(
                &mut state,
                &ram_cfg,
                TrailConfigWriteMode::SaveWhenParked,
                tick
            ),
            (TrailConfigAckStatus::AppliedInMemoryOnly, ram_cfg)
        );
        assert!(
            !state
                .deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(tick + 20_000))
        );

        state.all_data_payloads.set_ride_state(
            state
                .all_data_payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Ready),
        );
        assert_eq!(
            send_mode(
                &mut state,
                &ram_cfg,
                TrailConfigWriteMode::SaveWhenParked,
                tick + 20_000
            ),
            (TrailConfigAckStatus::AppliedAndPersisted, ram_cfg)
        );
        let persisted =
            vescpkg_rs::test_support::with_firmware_effects(load_companion_trail_config);
        assert_eq!(
            persisted.outcome(),
            vescpkg_rs::PersistedLoadOutcome::Persisted
        );
        assert_eq!(*persisted.value(), ram_cfg);
    }

    #[test]
    fn in_flight_write_does_not_persist_ram_only_follow_up_and_save_when_parked_checks_speed() {
        use float_out_boy_protocol::trail::{
            TrailConfigWriteMode, encode_set_trail_config_with_mode_request,
        };

        let mut state = FloatOutBoyPackageState::default();
        let initial = TrailConfigV1::DEFAULT;
        let deferred = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.25,
            ..TrailConfigV1::DEFAULT
        };
        let ram_only = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.75,
            ..TrailConfigV1::DEFAULT
        };

        // Start a synchronous SaveWhenParked write without calling finish_trail_config_persistence yet.
        let save_pkt = encode_set_trail_config_with_mode_request(
            &initial,
            TrailConfigWriteMode::SaveWhenParked,
        );
        let prepared =
            state.prepare_trail_config_update(&save_pkt[2..], TimestampTicks::from_ticks(1_000));
        assert_eq!(
            prepared.disposition,
            TrailConfigUpdateDisposition::PersistNow
        );

        // ApplyInMemoryOnly arriving while Writing must not enqueue `Pending(ram_only)`.
        let ram_pkt = encode_set_trail_config_with_mode_request(
            &ram_only,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        );
        let prepared_ram =
            state.prepare_trail_config_update(&ram_pkt[2..], TimestampTicks::from_ticks(1_100));
        assert_eq!(prepared_ram.config, ram_only);
        assert_eq!(
            prepared_ram.disposition,
            TrailConfigUpdateDisposition::AppliedInMemoryOnly
        );
        state.finish_trail_config_persistence(&initial, false, TimestampTicks::from_ticks(1_200));
        assert!(!state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(50_000)));
        assert!(
            state
                .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(50_000))
                .is_none()
        );

        // Rolling wheel in Ready (> 1s after disengage) must block SaveWhenParked.
        state.all_data_payloads.set_ride_state(
            state
                .all_data_payloads
                .ride_state()
                .with_run_state(FloatOutBoyRunState::Ready),
        );
        state.all_data_payloads =
            state
                .all_data_payloads
                .with_vehicle_speed(vescpkg_rs::VehicleSpeed::new(
                    vescpkg_rs::Speed::from_meters_per_second(0.5),
                ));
        let rolling_pkt = encode_set_trail_config_with_mode_request(
            &deferred,
            TrailConfigWriteMode::SaveWhenParked,
        );
        let prepared_roll = state
            .prepare_trail_config_update(&rolling_pkt[2..], TimestampTicks::from_ticks(60_000));
        assert_eq!(
            prepared_roll.disposition,
            TrailConfigUpdateDisposition::AppliedInMemoryOnly
        );
        assert!(
            state
                .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(80_000))
                .is_none()
        );
    }

    #[test]
    fn failed_save_when_parked_does_not_arm_background_retry() {
        use float_out_boy_protocol::trail::{
            TrailConfigWriteMode, encode_set_trail_config_with_mode_request,
        };

        let mut state = FloatOutBoyPackageState::default();
        let cfg = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.5,
            ..TrailConfigV1::DEFAULT
        };
        let save_pkt =
            encode_set_trail_config_with_mode_request(&cfg, TrailConfigWriteMode::SaveWhenParked);
        let prepared =
            state.prepare_trail_config_update(&save_pkt[2..], TimestampTicks::from_ticks(1_000));
        assert_eq!(
            prepared.disposition,
            TrailConfigUpdateDisposition::PersistNow
        );

        state.finish_trail_config_persistence(&cfg, false, TimestampTicks::from_ticks(1_100));
        assert!(!state.is_trail_config_persist_failed());
        assert!(!state.deferred_trail_config_persistence_ready(TimestampTicks::from_ticks(40_000)));
        assert!(
            state
                .begin_deferred_trail_config_persistence(TimestampTicks::from_ticks(40_000))
                .is_none()
        );
    }

    #[test]
    fn trail_feel_tracks_uphill_load_and_resets_when_inverted() {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::package::threads::tick_float_out_boy_main_thread_with;
        use crate::protocol::{FloatOutBoyDarkRideState, FloatOutBoyMode};
        use vescpkg_rs::*;

        let base_payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        );

        let run_ticks = |inverted: bool| {
            let firmware = vescpkg_rs::test_support::FirmwareTest::new()
                .with_runtime_motor(
                    ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
                    VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                    TotalMotorCurrent::new(Current::from_amps(30.0)),
                    InputCurrent::new(Current::from_amps(10.0)),
                    DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
                )
                .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(
                    30.0,
                )))
                .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
                .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
            firmware.set_imu_ready(true);
            firmware.set_imu_attitude(
                if inverted {
                    Angle::from_degrees(170.0)
                } else {
                    Angle::ZERO
                },
                Angle::ZERO,
                Angle::ZERO,
            );
            let adc = AdcVoltage::new(Voltage::from_volts(3.0));
            let mut state = FloatOutBoyPackageState::new(base_payloads);
            state.seed_trail_config(TrailConfigV1 {
                torque_constant_nm_per_a: 0.4,
                ..TrailConfigV1::DEFAULT
            });
            if inverted {
                let dark = state
                    .all_data_payloads()
                    .ride_state()
                    .with_darkride(FloatOutBoyDarkRideState::Active);
                state.all_data_payloads.set_ride_state(dark);
            }
            let mut ticks = 50_000_u32;
            for _ in 0..60 {
                ticks += 20; // 2 ms = 20 ticks at 10 kHz
                let _ = tick_float_out_boy_main_thread_with(
                    &mut state,
                    &firmware.telemetry(),
                    &firmware.imu(),
                    &firmware.motor(),
                    adc,
                    adc,
                    TimestampTicks::from_ticks(ticks),
                );
            }
            (
                state.trail_observer_output(),
                state.all_data_payloads().setpoints().board(),
            )
        };

        let (obs_out, obs_sp) = run_ticks(false);
        assert!(obs_out.is_primed());
        assert!(obs_out.a_load.as_meters_per_second_squared() > 0.5);
        assert!(obs_sp.as_degrees() > 0.5);

        let (inverted_out, _) = run_ticks(true);
        assert!(!inverted_out.is_primed());
        assert_f32_eq!(inverted_out.a_load.as_meters_per_second_squared(), 0.0);
    }

    #[test]
    fn trail_session_info_and_telemetry_protocol_track_dual_clocks_and_reset_latches() {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::package::threads::tick_float_out_boy_main_thread_with;
        use crate::protocol::FloatOutBoyMode;
        use float_out_boy_protocol::trail_telemetry::{TrailSessionInfoV1, TrailTelemetryV1};
        use vescpkg_rs::*;

        let base_payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        );
        let firmware = vescpkg_rs::test_support::FirmwareTest::new()
            .with_motor_current_limits(
                MotorCurrentLimit::new(Current::from_amps(60.0)),
                MotorCurrentLimit::new(Current::from_amps(-60.0)),
            )
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                TotalMotorCurrent::new(Current::from_amps(30.0)),
                InputCurrent::new(Current::from_amps(10.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(30.0)));
        firmware.set_imu_ready(true);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));
        let mut state = FloatOutBoyPackageState::new(base_payloads);
        let mut config = TrailConfigV1::DEFAULT;
        config.calibration_id = 91;
        config.torque_constant_nm_per_a = 0.4;
        let _ =
            state.prepare_trail_config_update(&config.encode(), TimestampTicks::from_ticks(10_000));

        let mut ticks = 10_000_u32;
        for _ in 0..12 {
            ticks += 20;
            let _ = tick_float_out_boy_main_thread_with(
                &mut state,
                &firmware.telemetry(),
                &firmware.imu(),
                &firmware.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks(ticks),
            );
        }

        let mut replies: std::vec::Vec<std::vec::Vec<u8>> = std::vec::Vec::new();
        assert!(state.handle_command_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(ticks),
            &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            },
            FloatOutBoyAppDataCommand::TrailSessionInfo,
            &[],
        ));
        let info = TrailSessionInfoV1::decode_response(&replies[0]).unwrap();
        assert_eq!(info.calibration_id, 91);
        assert_eq!(info.mode, TrailMode::TrailFeel);
        assert_f32_eq!(info.wheel_radius_m, 0.0825);
        assert_f32_eq!(info.torque_constant_nm_per_a, 0.4);

        replies.clear();
        assert!(state.handle_command_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(ticks + 10),
            &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            },
            FloatOutBoyAppDataCommand::TrailTelemetry,
            &[],
        ));
        let first = TrailTelemetryV1::decode_response(&replies[0]).unwrap();
        assert_eq!(first.interval_sample_count, 12);
        assert_eq!(first.main_seq, 12);
        assert_eq!(first.motor_sample_age_ms, 1);
        assert!(first.device_time_us > 0);
        assert!(first.observer_valid());
        assert_eq!(
            first.observer_status,
            float_out_boy_protocol::trail_telemetry::TrailObserverStatus::PrimedActive
        );
        assert!(first.a_load_m_s2 > 0.0);

        replies.clear();
        assert!(state.handle_command_with_telemetry(
            &firmware.telemetry(),
            &mut || TimestampTicks::from_ticks(ticks + 20),
            &mut |bytes| {
                replies.push(bytes.to_vec());
                true
            },
            FloatOutBoyAppDataCommand::TrailTelemetry,
            &[],
        ));
        let second = TrailTelemetryV1::decode_response(&replies[0]).unwrap();
        assert_eq!(second.interval_sample_count, 0);
        assert_eq!(
            second.latched_gate_mask,
            float_out_boy_protocol::trail_telemetry::TrailGateMask::EMPTY
        );
    }

    #[test]
    fn trail_feel_updates_setpoint_and_suppresses_legacy_modifier_channels() {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::package::threads::tick_float_out_boy_main_thread_with;
        use crate::protocol::FloatOutBoyMode;
        use float_out_boy_protocol::trail_telemetry::TrailTelemetryV1;
        use vescpkg_rs::*;

        let base_payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        );
        let firmware = vescpkg_rs::test_support::FirmwareTest::new()
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                TotalMotorCurrent::new(Current::from_amps(30.0)),
                InputCurrent::new(Current::from_amps(10.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(30.0)))
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
            .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
        firmware.set_imu_ready(true);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));
        let mut state = FloatOutBoyPackageState::from_persisted_config(base_payloads);
        state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
        state.seed_trail_config(TrailConfigV1 {
            torque_constant_nm_per_a: 0.4,
            load_gain_up_deg_per_m_s2: 1.5,
            theta_load_max_up_deg: 4.0,
            ..TrailConfigV1::DEFAULT
        });
        state.balance_loop.softstart_pid_limit =
            MotorCurrent::new(state.motor_config.motor_current_limits.positive().current());
        let mut ticks = 20_000_u32;
        for _ in 0..150 {
            ticks += 20;
            let _ = tick_float_out_boy_main_thread_with(
                &mut state,
                &firmware.telemetry(),
                &firmware.imu(),
                &firmware.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks(ticks),
            );
        }
        let active_tel = state.take_trail_telemetry_snapshot(TimestampTicks::from_ticks(ticks));
        let active_sp = state.all_data_payloads().setpoints();
        assert!(active_tel.theta_load_active_deg > 0.5);
        assert!(active_sp.board() > Angle::from_degrees(0.5));
        assert!(active_sp.torque_tilt().as_degrees().abs() < 1.0e-5);
        assert!(active_sp.atr().as_degrees().abs() < 1.0e-5);
        let _ = TrailTelemetryV1::RESPONSE_BYTES;
    }

    fn make_wheel_radius_test_firmware(
        firmware_diameter_m: f32,
    ) -> vescpkg_rs::test_support::FirmwareTest {
        use vescpkg_rs::*;
        let firmware = vescpkg_rs::test_support::FirmwareTest::new()
            .with_motor_current_limits(
                MotorCurrentLimit::new(Current::from_amps(60.0)),
                MotorCurrentLimit::new(Current::from_amps(-60.0)),
            )
            .with_runtime_motor(
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2_000.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(4.0)),
                TotalMotorCurrent::new(Current::from_amps(20.0)),
                InputCurrent::new(Current::from_amps(10.0)),
                DutyCycle::new(SignedRatio::from_ratio_const(0.2)),
            )
            .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(20.0)))
            .with_input_voltage(InputVoltage::new(Voltage::from_volts(72.0)))
            .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s"));
        firmware.set_imu_ready(true);
        firmware.set_imu_angular_rate(ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::ZERO),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(2.0)),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(0.8)),
        ));
        firmware.with_effects(|effects| {
            effects
                .settings()
                .set_wheel_diameter(Distance::from_meters(firmware_diameter_m))
                .unwrap();
        });
        firmware
    }

    fn assert_runtime_wheel_radius_behavior(
        firmware_diameter_m: f32,
        configured_radius_m: f32,
        expected_radius_m: f32,
    ) {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::package::threads::tick_float_out_boy_main_thread_with;
        use crate::protocol::{
            FloatOutBoyMode, FloatOutBoyRideState, FloatOutBoySetpointAdjustment,
            FloatOutBoyStopCondition,
        };
        use vescpkg_rs::*;

        let base_payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
        );
        let firmware = make_wheel_radius_test_firmware(firmware_diameter_m);
        let adc = AdcVoltage::new(Voltage::from_volts(3.0));

        let mut state = FloatOutBoyPackageState::new(base_payloads);
        state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
        state.seed_trail_config(TrailConfigV1 {
            auto_calibrate_ka_enable: true,
            calibration_id: 1,
            wheel_radius_m: configured_radius_m,
            mass_kg: 50.0,
            torque_constant_nm_per_a: 0.4,
            rolling_resistance_accel_m_s2: 0.0,
            aero_drag_coeff_n_per_mps2: 0.0,
            observer_tau_s: 0.01,
            ff_load_gain: 0.2,
            ..TrailConfigV1::DEFAULT
        });

        let mut ticks = 10_000_u32;
        for _ in 0..80 {
            ticks += 20;
            let _ = tick_float_out_boy_main_thread_with(
                &mut state,
                &firmware.telemetry(),
                &firmware.imu(),
                &firmware.motor(),
                adc,
                adc,
                TimestampTicks::from_ticks(ticks),
            );
        }

        let obs = state.trail_observer_output();
        assert!(obs.is_primed());
        assert!(
            (obs.v_board.as_meters_per_second() - (4.0 - expected_radius_m * 2.0)).abs() < 1.0e-4,
            "v_board={}",
            obs.v_board.as_meters_per_second()
        );
        let expected_a_free = ((0.4 * 20.0) / expected_radius_m) / 50.0;
        assert!(
            (obs.a_free_board.as_meters_per_second_squared() - expected_a_free).abs() < 0.02,
            "a_free={} expected={expected_a_free}",
            obs.a_free_board.as_meters_per_second_squared()
        );
        let expected_k_a = 0.4 / (expected_radius_m * 50.0);
        assert!(
            (state.trail_online_id_output.rls_k_a_est - expected_k_a).abs() < 1.0e-4,
            "rls_k_a_est={} expected={expected_k_a}",
            state.trail_online_id_output.rls_k_a_est
        );
        let session = state.trail_session_info();
        assert_f32_eq!(session.wheel_radius_m, expected_radius_m);
        assert_f32_eq!(session.torque_constant_nm_per_a, 0.4);

        state.trail_observer_output.prime_state = crate::trail::ObserverPrimeState::Primed;
        state.trail_observer_output.r_slow =
            crate::trail::Acceleration::from_meters_per_second_squared(0.40);
        state.trail_observer_output.r_transient = crate::trail::Acceleration::ZERO;
        state.trail_observer_output.s_v = 1.0;
        state.trail_observer_output.confidence = 1.0;
        state.trail_observer_output.held_dir = 1.0;
        state.trail_turn_output.ff_derate = 0.0;
        state.balance_loop.softstart_pid_limit = MotorCurrent::new(Current::from_amps(60.0));
        let ride_state = FloatOutBoyRideState::new(
            FloatOutBoyRunState::Running,
            FloatOutBoyMode::Normal,
            FloatOutBoySetpointAdjustment::None,
            FloatOutBoyStopCondition::None,
        );
        let _ = state.run_trail_feel_imu_control_step(
            ride_state,
            Angle::ZERO,
            Angle::ZERO,
            AngularVelocity::ZERO,
            VescSeconds::from_seconds(0.002),
        );
        let expected_ff_req = (0.2 * 0.40) / expected_k_a;
        assert!(
            (state.trail_allocator_output.i_load_ff_req.as_amps() - expected_ff_req).abs() < 1.0e-3,
            "i_load_ff_req={} expected={expected_ff_req}",
            state.trail_allocator_output.i_load_ff_req.as_amps()
        );
    }

    #[test]
    fn wheel_radius_auto_derives_from_firmware_diameter_and_honors_explicit_override() {
        // 1) Auto (`0.0`) derives `0.40 / 2 = 0.20 m`.
        assert_runtime_wheel_radius_behavior(0.40, 0.0, 0.20);
        // 2) Auto (`0.0`) with out-of-range firmware diameter (`0.08 -> 0.04 m`) falls back to `0.133 m`.
        assert_runtime_wheel_radius_behavior(0.08, 0.0, 0.133);
        // 3) Explicit non-zero override (`0.10 m`) supersedes firmware `0.40 / 2 = 0.20 m`.
        assert_runtime_wheel_radius_behavior(0.40, 0.10, 0.10);
    }

    #[test]
    fn telemetry_classifies_trail_save_readiness_in_rust() {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
        use crate::trail::TrailConfigSaveReadiness;

        let payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        )
        .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(
            vescpkg_rs::Rpm::from_revolutions_per_minute(0.0),
        ))
        .with_vehicle_speed(vescpkg_rs::VehicleSpeed::new(
            vescpkg_rs::Speed::from_meters_per_second(0.0),
        ));
        let mut state = FloatOutBoyPackageState::new(payloads);
        state
            .disengage_ticks
            .restart(TimestampTicks::from_ticks(10_000));

        assert_eq!(
            state
                .take_trail_telemetry_snapshot(TimestampTicks::from_ticks(15_000))
                .config_save_readiness,
            TrailConfigSaveReadiness::SettlingAfterDisengage
        );

        let t_parked = TimestampTicks::from_ticks(25_000);
        assert_eq!(
            state
                .take_trail_telemetry_snapshot(t_parked)
                .config_save_readiness,
            TrailConfigSaveReadiness::ParkedReady
        );

        state.all_data_payloads =
            state
                .all_data_payloads
                .with_vehicle_speed(vescpkg_rs::VehicleSpeed::new(
                    vescpkg_rs::Speed::from_meters_per_second(0.5),
                ));
        assert_eq!(
            state
                .take_trail_telemetry_snapshot(t_parked)
                .config_save_readiness,
            TrailConfigSaveReadiness::WheelMoving
        );
    }

    #[test]
    fn telemetry_classifies_trail_persist_status_in_rust() {
        use crate::package::test_support::sample_all_data_payloads_with_ride_state;
        use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
        use crate::trail::{TrailConfigPersistStatus, TrailConfigSaveReadiness, TrailConfigV1};
        use float_out_boy_protocol::trail::{
            TrailConfigWriteMode, encode_set_trail_config_with_mode_request,
        };

        let payloads = sample_all_data_payloads_with_ride_state(
            FloatOutBoyRunState::Ready,
            FloatOutBoyMode::Normal,
        )
        .with_electrical_speed(vescpkg_rs::ElectricalSpeed::new(
            vescpkg_rs::Rpm::from_revolutions_per_minute(0.0),
        ))
        .with_vehicle_speed(vescpkg_rs::VehicleSpeed::new(
            vescpkg_rs::Speed::from_meters_per_second(0.0),
        ));
        let mut state = FloatOutBoyPackageState::new(payloads);
        state
            .disengage_ticks
            .restart(TimestampTicks::from_ticks(10_000));
        let t_parked = TimestampTicks::from_ticks(25_000);

        state.record_trail_tick_telemetry(&crate::trail::TrailControlCompensationSnapshot {
            config_persist_failed: false,
            ..crate::trail::TrailControlCompensationSnapshot::default()
        });
        assert_eq!(
            state
                .take_trail_telemetry_snapshot(t_parked)
                .config_persist_status,
            TrailConfigPersistStatus::Synced
        );

        let edited = TrailConfigV1 {
            load_gain_up_deg_per_m_s2: 1.45,
            ..TrailConfigV1::DEFAULT
        };
        let ram_req = encode_set_trail_config_with_mode_request(
            &edited,
            TrailConfigWriteMode::ApplyInMemoryOnly,
        );
        let prepared_ram = state.prepare_trail_config_update(&ram_req[2..], t_parked);
        assert_eq!(
            prepared_ram.disposition,
            TrailConfigUpdateDisposition::AppliedInMemoryOnly
        );
        assert_eq!(
            state
                .take_trail_telemetry_snapshot(t_parked)
                .config_persist_status,
            TrailConfigPersistStatus::UnsavedInRam
        );

        let save_req = encode_set_trail_config_with_mode_request(
            &edited,
            TrailConfigWriteMode::SaveWhenParked,
        );
        let prepared_save = state.prepare_trail_config_update(&save_req[2..], t_parked);
        assert_eq!(
            prepared_save.disposition,
            TrailConfigUpdateDisposition::PersistNow
        );
        let snap_saving = state.take_trail_telemetry_snapshot(t_parked);
        assert_eq!(
            snap_saving.config_persist_status,
            TrailConfigPersistStatus::Saving
        );
        assert_eq!(
            snap_saving.config_save_readiness,
            TrailConfigSaveReadiness::EepromBusy
        );
        state.finish_trail_config_persistence(&prepared_save.config, false, t_parked);
        assert_eq!(
            state
                .take_trail_telemetry_snapshot(t_parked)
                .config_persist_status,
            TrailConfigPersistStatus::SaveFailed
        );

        let prepared_ok = state.prepare_trail_config_update(&save_req[2..], t_parked);
        assert_eq!(
            prepared_ok.disposition,
            TrailConfigUpdateDisposition::PersistNow
        );
        state.finish_trail_config_persistence(&prepared_ok.config, true, t_parked);
        let snap_saved = state.take_trail_telemetry_snapshot(t_parked);
        assert_eq!(
            snap_saved.config_persist_status,
            TrailConfigPersistStatus::Synced
        );
        assert_eq!(
            snap_saved.config_save_readiness,
            TrailConfigSaveReadiness::ParkedReady
        );
    }
}
