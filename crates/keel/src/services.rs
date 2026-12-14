use crate::{Session, Worker, config_store, control::ControlState, feedback};
use vescpkg_rs::{Current, Firmware, Ratio, Voltage};

enum ServiceWork {
    Idle(Option<(crate::settings::KeelSettings, u32)>),
    Driving(Option<DrivingReading>),
}

struct DrivingReading {
    reading: crate::Reading,
    min_v: f32,
    max_v: f32,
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
                    min_v: state.settings.min_v(),
                    max_v: state.settings.max_v(),
                }))
            }
            ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. } => {
                state.eeprom_persist.retry_failed();
                ServiceWork::Idle(state.eeprom_persist.begin_pending(true))
            }
        })?;

        match work {
            ServiceWork::Idle(pending) => {
                self.live_output = None;
                self.shutdown_guard = None;
                self.haptic.silence(fw.audio());
                if let Some((saved_settings, saved_rev)) = pending {
                    let stored = ctx
                        .with_effects(|effects| config_store::persist(fw, effects, saved_settings));
                    ctx.with_state_mut(|state| {
                        state
                            .eeprom_persist
                            .finish((saved_settings, saved_rev), stored);
                        if stored {
                            state.saved_config_revision = Some(saved_rev);
                        }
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
                    duty: Ratio::clamped(reading.duty_ratio().as_ratio().abs()),
                    motor_temp: reading.motor_temp(),
                    fet_temp: reading.fet_temp(),
                    battery_voltage: reading.bus_voltage(),
                    min_voltage: Voltage::from_volts(snapshot.min_v),
                    max_voltage: Voltage::from_volts(snapshot.max_v),
                    current,
                    current_limit: Current::from_amps(current_limit.as_amps()),
                    bms: bms.warning_flags(),
                };
                let warning = feedback::HapticFeedback::select_warning_full(
                    &mut self.haptic,
                    warning_conditions,
                    stamp,
                );
                self.haptic.update(
                    warning,
                    reading.wheel_speed().as_meters_per_second(),
                    stamp,
                    fw.audio(),
                );
                Some(warning.is_some())
            }
        }
    }
}
