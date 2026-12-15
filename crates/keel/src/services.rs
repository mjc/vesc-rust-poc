use crate::session::{Diagnostics, PendingConfigWrite, Reading};
use crate::{Session, Worker, config_store, control::ControlState, feedback};
use crate::{control::ArmedMode, leds, rt_plot};
use vescpkg_rs::{Firmware, Ratio, Voltage, WriteOutcome};

const PAD_ACTIVE: Voltage = Voltage::from_volts(1.5);

pub(crate) fn status_led_snapshot(
    control: ControlState,
    reading: Option<Reading>,
    warning_active: bool,
    fault: bool,
    battery_fraction: Ratio,
) -> leds::StatusLedSnapshot {
    let activity = match control {
        ControlState::Disarmed { .. } => leds::LedActivity::Disarmed,
        ControlState::Driving { mode, .. } | ControlState::Braking { mode, .. } => {
            leds::LedActivity::Driving {
                ride_mode: mode == ArmedMode::Ride,
                warning: warning_active,
            }
        }
        ControlState::Coasting { .. } => leds::LedActivity::ArmedIdle {
            pad_left: reading.is_some_and(|reading| reading.adc[0] >= PAD_ACTIVE),
            pad_right: reading.is_some_and(|reading| reading.adc[1] >= PAD_ACTIVE),
        },
        ControlState::ArmedIdle { .. } => leds::LedActivity::ArmedIdle {
            pad_left: reading.is_some_and(|reading| reading.adc[0] >= PAD_ACTIVE),
            pad_right: reading.is_some_and(|reading| reading.adc[1] >= PAD_ACTIVE),
        },
    };
    leds::StatusLedSnapshot {
        activity,
        fault,
        battery_fraction,
    }
}

enum ServiceWork {
    Idle(Option<PendingConfigWrite>),
    Driving(Option<DrivingReading>),
}

struct DrivingReading {
    reading: crate::Reading,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl Worker {
    // Run after motor publication. Each pass consumes at most one BMS update,
    // one idle save or driving warning, and one frame per indicator.
    pub(super) fn run_services(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<()> {
        let plot_enabled = ctx.with_state(|session| session.plot_enabled)?;
        self.plot.set_enabled(plot_enabled);
        if let Some(sample) = ctx.with_state_mut(|session| session.bms_sample.take())? {
            self.bms.record_sample(sample, fw.clock().now());
        }
        let warning_active = self.service_output(ctx, fw)?;
        self.update_indicators(ctx, fw, warning_active)
    }

    fn service_output(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<bool> {
        let work = ctx.with_state_mut(|state| match state.control {
            ControlState::Driving { .. } => {
                ServiceWork::Driving(state.reading().map(|reading| DrivingReading {
                    reading,
                    min_voltage: state.settings.min_voltage(),
                    max_voltage: state.settings.max_voltage(),
                }))
            }
            ControlState::Braking { .. } | ControlState::Coasting { .. } => {
                ServiceWork::Driving(None)
            }
            ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. } => {
                ServiceWork::Idle(state.begin_config_save())
            }
        })?;

        match work {
            ServiceWork::Idle(pending) => {
                self.live_output = None;
                self.shutdown_guard = None;
                self.haptic.silence(fw.audio());
                if let Some(write) = pending {
                    save_config(ctx, fw, write)?;
                }
                Some(false)
            }
            ServiceWork::Driving(snapshot) => {
                self.live_output = Some(fw.motor());
                if self.shutdown_guard.is_none() {
                    self.shutdown_guard = fw.inputs().inhibit_shutdown().ok();
                }
                let Some(snapshot) = snapshot else {
                    self.haptic.silence(fw.audio());
                    return Some(false);
                };
                let stamp = fw.clock().now();
                let bms = self.bms.refresh(stamp);
                let reading = snapshot.reading;
                let current = reading.phase_current();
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
                    current_limit: reading.drive_current_limit,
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

    fn update_indicators(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
        warning_active: bool,
    ) -> Option<()> {
        let stamp = fw.clock().now();
        let status = self.bms.refresh(stamp);
        let snapshot = ctx.with_state(|session| IndicatorSnapshot {
            control: session.control,
            reading: session.reading(),
            diagnostics: session.diagnostics,
            min_voltage: session.settings.min_voltage(),
            max_voltage: session.settings.max_voltage(),
        })?;
        let IndicatorSnapshot {
            control,
            reading,
            diagnostics,
            min_voltage,
            max_voltage,
        } = snapshot;
        let volts = reading.map_or(Voltage::ZERO, |reading| reading.volts);
        let voltage_fraction = if max_voltage > min_voltage {
            Ratio::clamped(
                (volts.as_volts() - min_voltage.as_volts())
                    / (max_voltage.as_volts() - min_voltage.as_volts()),
            )
        } else {
            Ratio::ZERO
        };
        let soc = fw.telemetry().battery_level().as_fraction();
        let target_battery = if soc.is_finite() {
            Ratio::clamped(soc)
        } else {
            voltage_fraction
        };
        self.battery_fraction = self.battery_fraction.lerp(target_battery, 0.1);
        let plot_sample = rt_plot::PlotSample {
            pitch_deg: reading.map_or(0.0, |reading| reading.frame.sample.pitch.as_degrees()),
            eq_amps: diagnostics.equilibrium.as_amps(),
            att_amps: diagnostics.attitude.as_amps(),
            margin: diagnostics.margin.as_ratio(),
            pushback_deg: diagnostics.pushback.as_degrees(),
        };
        let _ = self.plot.emit(fw.plot(), stamp, plot_sample);
        let _ = self.leds.paint(status_led_snapshot(
            control,
            reading,
            warning_active,
            status.led_fault(),
            self.battery_fraction,
        ));
        Some(())
    }
}

struct IndicatorSnapshot {
    control: ControlState,
    reading: Option<Reading>,
    diagnostics: Diagnostics,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

fn save_config(
    ctx: &mut vescpkg_rs::ThreadContext<Session>,
    fw: Firmware,
    write: PendingConfigWrite,
) -> Option<()> {
    let stored = ctx.with_effects(|effects| config_store::persist(fw, effects, write.settings()));
    let outcome = if stored {
        WriteOutcome::Stored
    } else {
        WriteOutcome::Failed
    };
    ctx.with_state_mut(|state| state.finish_config_save(write, outcome))
}
