//! Package-state integration for Trail Feel companion config & persistence.

use super::FloatOutBoyPackageState;
use crate::trail::{
    TrailConfigAckStatus, TrailConfigV1, load_persisted_trail_config, store_persisted_trail_config,
};
use vescpkg_rs::{DeferredPersistence, FirmwareEffects, PersistedValue, TimestampTicks};

pub(super) type DeferredTrailConfigPersistence = DeferredPersistence<TrailConfigV1>;

impl FloatOutBoyPackageState {
    pub(in crate::package) const fn trail_config(&self) -> TrailConfigV1 {
        self.trail_config
    }

    pub(in crate::package) fn apply_persisted_trail_config(
        &mut self,
        loaded: &PersistedValue<TrailConfigV1>,
    ) {
        let config = *loaded.value();
        self.trail_config = config;
        self.trail_config_persistence.supersede(config);
    }

    pub(in crate::package) fn prepare_trail_config_update(
        &mut self,
        payload: &[u8],
        now: TimestampTicks,
    ) -> (TrailConfigV1, bool, TrailConfigAckStatus) {
        let Ok(next) = TrailConfigV1::decode(payload) else {
            return (
                self.trail_config,
                false,
                TrailConfigAckStatus::RejectedInvalidPayload,
            );
        };
        self.trail_config = next;
        let can_persist = self.can_persist_config_immediately(now);
        match self.trail_config_persistence.request(next, can_persist) {
            Some(_) => (next, true, TrailConfigAckStatus::AppliedAndPersisted),
            None => (next, false, TrailConfigAckStatus::AppliedInMemoryOnly),
        }
    }

    pub(in crate::package) fn finish_trail_config_persistence(
        &mut self,
        config: &TrailConfigV1,
        stored: bool,
    ) {
        self.trail_config_persistence.finish(*config, stored);
    }

    pub(in crate::package) fn deferred_trail_config_persistence_ready(
        &self,
        now: TimestampTicks,
    ) -> bool {
        let is_pending = match self.trail_config_persistence {
            DeferredPersistence::Pending(_) => true,
            DeferredPersistence::Clean
            | DeferredPersistence::Writing(_)
            | DeferredPersistence::Failed(_) => false,
        };
        is_pending && self.can_persist_config_immediately(now)
    }

    pub(in crate::package) fn begin_deferred_trail_config_persistence(
        &mut self,
        now: TimestampTicks,
    ) -> Option<TrailConfigV1> {
        let can_begin = self.can_persist_config_immediately(now);
        self.trail_config_persistence.begin_pending(can_begin)
    }

    #[cfg(test)]
    pub(super) fn handle_set_trail_config_for_test(
        &mut self,
        now: TimestampTicks,
        reply: &mut impl FnMut(&[u8]) -> bool,
        payload: &[u8],
    ) -> bool {
        let (active, should_store, mut status) = self.prepare_trail_config_update(payload, now);
        if should_store {
            let stored = vescpkg_rs::test_support::with_firmware_effects(|effects| {
                store_companion_trail_config(effects, &active)
            });
            self.finish_trail_config_persistence(&active, stored);
            status = if stored {
                TrailConfigAckStatus::AppliedAndPersisted
            } else {
                TrailConfigAckStatus::AppliedPersistenceFailed
            };
        }
        let response = crate::trail::encode_set_trail_config_response(status, &active);
        reply(&response)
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
            telemetry,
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
            mode: TrailMode::TrailFeel,
            shadow_eval: true,
            calibration_id: 303,
            load_gain_deg_per_m_s2: 1.4,
            ..TrailConfigV1::DEFAULT
        };
        let encoded_updated = updated.encode();
        assert!(
            state.handle_packet_with_telemetry(
                telemetry,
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
        state.finish_trail_config_persistence(&pending, stored);

        // Reload cleanly into a fresh package state and verify GetTrailConfig reports it.
        let reloaded =
            FloatOutBoyPackageState::from_persisted_config(FloatOutBoyAllDataPayloads::default());
        replies.clear();
        let mut reloaded_mut = reloaded;
        assert!(reloaded_mut.handle_command_with_telemetry(
            telemetry,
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
}
