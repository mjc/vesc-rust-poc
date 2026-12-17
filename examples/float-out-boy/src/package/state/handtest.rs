use super::FloatOutBoyPackageState;
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};

impl FloatOutBoyPackageState {
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_handtest_request(&mut self, enable: bool) -> bool {
        // C map: `cmd_handtest` only applies when the board is READY and mode
        // is NORMAL or HANDTEST at `third_party/float-out-boy/src/main.c:1426-1430`.
        let ride_state = self.all_data_payloads.ride_state();
        if ride_state.run_state() != FloatOutBoyRunState::Ready {
            return false;
        }
        match ride_state.mode() {
            FloatOutBoyMode::Normal | FloatOutBoyMode::HandTest => {
                if enable {
                    self.set_ride_mode(FloatOutBoyMode::HandTest);
                    self.apply_handtest_safety_config();
                    false
                } else {
                    self.set_ride_mode(FloatOutBoyMode::Normal);
                    true
                }
            }
            FloatOutBoyMode::Flywheel => false,
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(in crate::package) fn prepare_handtest_command(
        &mut self,
        payload: &[u8],
    ) -> Option<super::PreparedConfigRestore> {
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
            let token = self.begin_config_eeprom_read()?;
            Some(super::PreparedConfigRestore::Read(token))
        } else {
            Some(super::PreparedConfigRestore::AcceptedWithoutRead)
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn set_ride_mode(&mut self, mode: FloatOutBoyMode) {
        // HANDTEST changes only `state.mode` in C at `third_party/float-out-boy/src/main.c:1430`;
        // preserve the rest of the packed Rust ride state while swapping mode.
        let ride_state = self.all_data_payloads.ride_state().with_mode(mode);
        self.all_data_payloads.set_ride_state(ride_state);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn apply_handtest_safety_config(&mut self) {
        // C map: enabling HANDTEST applies temporary safety overrides at
        // `third_party/float-out-boy/src/main.c:1431-1446` and restores from EEPROM on off at
        // `third_party/float-out-boy/src/main.c:1447-1449`.
        self.serialized_config
            .editor()
            .apply_handtest_safety_overrides();
    }

    pub(in crate::package) fn commit_handtest_restore(
        &mut self,
        loaded: &super::FloatOutBoyPersistedConfig,
        now: vescpkg_rs::SystemInstant,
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
