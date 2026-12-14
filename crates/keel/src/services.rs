use crate::{Session, Worker, config_store, control::ControlState, feedback};
use vescpkg_rs::{BeginWrite, Current, Firmware, Voltage, WriteOutcome};

enum ServiceWork {
    Idle(Option<(crate::settings::KeelSettings, u32, vescpkg_rs::WriteToken)>),
    Driving(Option<DrivingReading>),
}

struct DrivingReading {
    reading: crate::Reading,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl Worker {
    pub(super) fn service_output(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<bool> {
        let work = ctx.with_state_mut(|state| match state.control {
            ControlState::Driving { .. } => {
                ServiceWork::Driving(state.reading.map(|reading| DrivingReading {
                    reading,
                    min_voltage: state.settings.min_voltage(),
                    max_voltage: state.settings.max_voltage(),
                }))
            }
            ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. } => {
                state.eeprom_persist.retry_failed();
                let pending = match state.eeprom_persist.begin_pending() {
                    BeginWrite::Started {
                        value: (settings, revision),
                        token,
                    } => Some((settings, revision, token)),
                    BeginWrite::Blocked(_) => None,
                };
                ServiceWork::Idle(pending)
            }
        })?;

        match work {
            ServiceWork::Idle(pending) => {
                self.live_output = None;
                self.shutdown_guard = None;
                self.haptic.silence(fw.audio());
                if let Some((settings, revision, token)) = pending {
                    let stored =
                        ctx.with_effects(|effects| config_store::persist(fw, effects, settings));
                    ctx.with_state_mut(|state| {
                        state.record_persistence_result(
                            token,
                            revision,
                            if stored {
                                WriteOutcome::Stored
                            } else {
                                WriteOutcome::Failed
                            },
                        );
                    })?;
                }
                Some(false)
            }
            ServiceWork::Driving(snapshot) => {
                self.live_output = Some(fw.motor());
                if self.shutdown_guard.is_none() {
                    self.shutdown_guard = fw.inputs().inhibit_shutdown().ok();
                }
                let Some(snapshot) = snapshot else {
                    return Some(false);
                };
                let stamp = fw.clock().now();
                let bms = self.bms.refresh(stamp);
                let reading = snapshot.reading;
                let current = reading.phase_current();
                let current_limit = fw.telemetry().drive_current_limit();
                let warning_conditions = feedback::WarningConditions {
                    pads: reading.frame.pads,
                    margin: reading.margin,
                    duty: reading.duty_ratio().abs(),
                    motor_temp: reading.motor_temp(),
                    fet_temp: reading.fet_temp(),
                    battery_voltage: reading.bus_voltage(),
                    min_voltage: snapshot.min_voltage,
                    max_voltage: snapshot.max_voltage,
                    current,
                    current_limit: Current::from_amps(current_limit.as_amps()),
                    bms: bms.warning_flags(),
                };
                let warning = feedback::HapticFeedback::select_warning_full(
                    &mut self.haptic,
                    warning_conditions,
                    stamp,
                );
                self.haptic
                    .update(warning, reading.wheel_speed(), stamp, fw.audio());
                Some(warning.is_some())
            }
        }
    }
}
