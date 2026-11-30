use super::FloatOutBoyPackageState;
#[cfg(test)]
use super::float_out_boy_command_payload;
#[cfg(test)]
use crate::protocol::FloatOutBoyAppDataCommand;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_handtest_request(&mut self, enable: bool) -> bool {
        // C map: `cmd_handtest` only applies when the board is READY and mode
        // is NORMAL or HANDTEST at `third_party/float-out-boy/src/main.c:1426-1430`.
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() == FloatOutBoyRunState::Ready
            && matches!(
                ride_state.mode(),
                FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest
            )
        {
            if enable {
                self.set_ride_mode(FloatOutBoyMode::HandTest);
                self.apply_handtest_safety_config();
                false
            } else {
                self.set_ride_mode(FloatOutBoyMode::Normal);
                true
            }
        } else {
            false
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn prepare_handtest_command(&mut self, payload: &[u8]) -> Option<bool> {
        // QML sends `[101, COMMAND_HANDTEST, on]` from `ui.qml.in:764-768`;
        // Float Out Boy C dispatches it at `third_party/float-out-boy/src/main.c:2226-2228`
        // and applies READY/NORMAL/HANDTEST gates at `third_party/float-out-boy/src/main.c:1421-1430`.
        let [on, ..] = payload else {
            return None;
        };
        if self.config_eeprom_operation_in_progress() {
            return None;
        }
        let restore = self.apply_handtest_request(*on != 0);
        if restore {
            let started = self.begin_config_eeprom_read();
            debug_assert!(started);
        }
        Some(restore)
    }

    #[cfg(test)]
    pub(in crate::package) fn prepare_handtest_packet(&mut self, bytes: &[u8]) -> Option<bool> {
        let payload = float_out_boy_command_payload(bytes, FloatOutBoyAppDataCommand::HandTest)?;
        self.prepare_handtest_command(payload)
    }

    #[cfg(test)]
    pub(super) fn handle_handtest_packet(&mut self, bytes: &[u8]) -> bool {
        let Some(restore) = self.prepare_handtest_packet(bytes) else {
            return false;
        };
        if restore {
            let loaded =
                vescpkg_rs::test_support::with_firmware_effects(super::load_persisted_config);
            let now = vescpkg_rs::Firmware::new().clock().now();
            if self.commit_handtest_restore(&loaded, now) {
                self.finish_config_eeprom_read();
                let migration = vescpkg_rs::test_support::with_firmware_effects(
                    super::migrate_legacy_firmware_imu_settings,
                );
                self.finish_configure_active(migration);
            } else {
                self.finish_config_eeprom_read();
            }
        }
        true
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn set_ride_mode(&mut self, mode: FloatOutBoyMode) {
        // HANDTEST changes only `state.mode` in C at `third_party/float-out-boy/src/main.c:1430`;
        // preserve the rest of the packed Rust ride state while swapping mode.
        let ride_state = self.all_data_payloads.ride_state().with_mode(mode);
        self.all_data_payloads = self.all_data_payloads.with_ride_state(ride_state);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_handtest_safety_config(&mut self) {
        // C map: enabling HANDTEST applies temporary safety overrides at
        // `third_party/float-out-boy/src/main.c:1431-1446` and restores from EEPROM on off at
        // `third_party/float-out-boy/src/main.c:1447-1449`.
        let mut config = self.serialized_config;
        if config.editor().apply_handtest_safety_overrides() {
            self.serialized_config = config;
        }
    }

    pub(in crate::package) fn commit_handtest_restore(
        &mut self,
        loaded: &super::FloatOutBoyPersistedConfig,
        now: vescpkg_rs::TimestampTicks,
    ) -> bool {
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Ready
            || ride_state.mode() != FloatOutBoyMode::Normal
        {
            return false;
        }
        self.begin_restore_persisted_config(loaded, now);
        true
    }
}

#[cfg(test)]
mod tests;
