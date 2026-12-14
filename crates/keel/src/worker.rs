use crate::control::{ArmedMode, ControlState};
use crate::session::{Diagnostics, Job, Output, Reading, Session};
use crate::{
    bms_guard, config_store, feedback, leds, now, rt_plot, settings, terminal_cmd, timing,
};
use keel_core::lifecycle::{Decision, Handtest, Rolling, Stop};
use keel_core::{Micros, TimestampUs};
use vescpkg_rs::{Angle, Current, Firmware, Voltage};

const PAD_ACTIVE: Voltage = Voltage::from_volts(1.5);

pub(crate) struct Worker {
    pub(crate) generation: u32,
    pub(crate) last: u32,
    pub(crate) bench: Handtest,
    pub(crate) rolling: Option<Rolling>,
    pub(crate) haptic: feedback::HapticFeedback,
    pub(crate) monitors: Option<feedback::RuntimeMonitors>,
    pub(crate) shutdown_guard: Option<vescpkg_rs::ShutdownInhibit>,
    pub(crate) loop_timing: vescpkg_rs::FixedRateLoopTiming,
    pub(crate) bms: bms_guard::BmsGuard,
    pub(crate) plot: rt_plot::RtPlot,
    pub(crate) leds: leds::StatusLeds,
    pub(crate) battery_fraction: f32,
    pub(crate) terminal:
        Option<vescpkg_rs::StatefulTerminalRegistration<terminal_cmd::KeelTerminal>>,
    pub(crate) live_output: Option<vescpkg_rs::FirmwareMotorOutput>,
    pub(crate) firmware: Option<Firmware>,
    pub(crate) imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
}

impl Default for Worker {
    fn default() -> Self {
        Self {
            generation: 0,
            last: 0,
            bench: Handtest::default(),
            rolling: None,
            haptic: feedback::HapticFeedback::new(),
            monitors: None,
            shutdown_guard: None,
            loop_timing: feedback::worker_loop_timing(),
            bms: bms_guard::BmsGuard::new(),
            plot: rt_plot::RtPlot::new(),
            leds: leds::StatusLeds::new(),
            battery_fraction: 0.0,
            terminal: None,
            live_output: None,
            firmware: None,
            imu_signal: None,
        }
    }
}

impl Worker {
    pub(crate) fn take(
        &mut self,
        state: &mut Session,
        time: TimestampUs,
        motor: &impl Output,
    ) -> Option<Job> {
        state.watchdog_at(time, motor);
        let reading = state.reading?;
        if self.last == state.count {
            return None;
        }
        let skipped = state.count.wrapping_sub(self.last).wrapping_sub(1);
        self.last = state.count;
        // Drain the slot without giving a sample from a previous session a
        // new mode or new limits. The next publication is consecutive.
        if reading.config_generation != state.generation {
            return None;
        }
        state.timing.take(
            time,
            TimestampUs::from_micros(reading.frame.acquired_us),
            skipped,
        );
        state.transient_timing_faults = match (skipped, state.control) {
            (0, _) | (_, ControlState::Disarmed { .. }) => 0,
            (1..=2, ControlState::Driving { .. }) => state
                .transient_timing_faults
                .saturating_add(u8::try_from(skipped).unwrap_or(u8::MAX)),
            (_, ControlState::ArmedIdle { .. } | ControlState::Driving { .. }) => 3,
        };
        if state.transient_timing_faults > 2 {
            state.timing.stop = timing::Cause::Skipped;
            state.lifecycle_stop(Stop::Timing, motor);
            return None;
        }
        Some(Job {
            frame: reading.frame,
            generation: reading.config_generation,
            count: state.count,
            mode: state.armed_mode(),
            settings: state.settings,
            margin: reading.margin,
            unloaded: reading.unloaded,
            speed: reading.wheel_speed(),
            duty: reading.duty,
            motor_temp: reading.motor_temp,
            fet_temp: reading.fet_temp,
        })
    }

    pub(crate) fn solve(&mut self, job: &Job, time: TimestampUs) -> Decision {
        if self.generation != job.generation {
            self.bench = Handtest::with_params(job.settings.board());
            self.rolling = None;
            self.generation = job.generation;
        }
        // Firmware reports rotor travel relative to the pitching deck.
        // The callback keeps the raw wheel speed for its independent trip.
        let mut frame = job.frame;
        frame.sample.speed += job.settings.board().radius_m() * frame.sample.rate;
        match job.mode {
            Some(ArmedMode::Handtest | ArmedMode::Ride) => {
                let rolling = self
                    .rolling
                    .get_or_insert_with(|| Rolling::with_params(job.settings.board()));
                if job.unloaded {
                    rolling.tick_unloaded(frame, time.as_micros())
                } else {
                    rolling.tick(frame, time.as_micros(), job.margin.as_ratio())
                }
            }
            None => self.bench.preview(frame),
        }
    }
    fn process_job(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
    ) -> Option<()> {
        let motor = fw.motor();
        let (job, observation) = ctx.with_state_mut(|s| {
            let last = self.last;
            let job = self.take(s, now(fw), &motor);
            // A fault may invalidate the job in the callback. Still account
            // for that acquisition once in the diagnostic monitors.
            let observation = s
                .reading
                .filter(|_| last != self.last)
                .map(|r| (r.frame.sample.dt, s.firmware_fault));
            (job, observation)
        })?;
        let Some((dt, fault)) = observation else {
            return Some(());
        };
        let stamp = fw.clock().now();
        let monitors = self.monitors.get_or_insert_with(|| {
            feedback::RuntimeMonitors::new(stamp, fw.settings().imu_sample_rate())
        });
        if let Some(fault) = fault {
            monitors.observe_fault(fault, stamp);
        }
        monitors.observe_sample(stamp, dt);
        let observed_hz =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(monitors.observed_hz());
        let active_fault = monitors.active_fault_code();
        let events = u32::try_from(monitors.fault_record_count()).unwrap_or(u32::MAX);

        let solution = job.as_ref().map(|job| {
            let start = fw.clock().timer_now();
            let result = self.solve(job, now(fw));
            let elapsed = Micros::from_micros(vesc_protocol::buffer::saturating_trunc_f32_to_u32(
                fw.clock().timer_elapsed_since(start).as_seconds() * 1e6,
            ));
            (job, result, elapsed, self.diagnostics(job))
        });
        self.live_output = ctx.with_state_mut(|s| {
            if let Some((job, result, elapsed, diagnostics)) = solution {
                s.finish(job, result, now(fw), elapsed, diagnostics, &motor);
            }
            s.observed_hz = observed_hz;
            s.active_fault_code = s.firmware_fault.map_or(active_fault, |fault| {
                fault.active_and_wire_code().1.wire_code()
            });
            s.fault_events = events;
            s.control.command().map(|_| motor)
        })?;
        Some(())
    }

    pub(crate) fn diagnostics(&self, job: &Job) -> Diagnostics {
        let mut diagnostics = Diagnostics {
            speed: job.speed,
            duty: job.duty,
            motor_temp: job.motor_temp,
            fet_temp: job.fet_temp,
            margin: job.margin,
            ..Diagnostics::default()
        };
        if let Some(r) = &self.rolling {
            diagnostics.equilibrium = Current::from_amps(r.equilibrium_amps());
            diagnostics.attitude = Current::from_amps(r.attitude_amps());
            diagnostics.pushback = Angle::from_degrees(r.pushback_deg());
            diagnostics.grade = r.estimated_grade();
        }
        diagnostics
    }

    fn update_indicators(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
        fw: Firmware,
        warning_active: bool,
    ) -> Option<()> {
        let stamp = fw.clock().now();
        let status = self.bms.refresh(stamp);
        let snapshot = ctx.with_state(|s| IndicatorSnapshot {
            control: s.control,
            reading: s.reading,
            diagnostics: s.diagnostics,
            min_voltage: s.settings.min_voltage(),
            max_voltage: s.settings.max_voltage(),
        })?;
        let IndicatorSnapshot {
            control,
            reading,
            diagnostics,
            min_voltage,
            max_voltage,
        } = snapshot;
        let volts = reading.map_or(Voltage::ZERO, |r| r.volts);
        let voltage_fraction = if max_voltage > min_voltage {
            crate::clamp_f32(
                (volts - min_voltage) / (max_voltage - min_voltage),
                0.0,
                1.0,
            )
        } else {
            0.0
        };
        let soc = fw.telemetry().battery_level().as_fraction();
        let target_battery = if soc.is_finite() {
            crate::clamp_f32(soc, 0.0, 1.0)
        } else {
            voltage_fraction
        };
        self.battery_fraction += 0.1 * (target_battery - self.battery_fraction);
        let plot_sample = rt_plot::PlotSample {
            pitch_deg: reading.map_or(0.0, |r| r.frame.sample.pitch.to_degrees()),
            eq_amps: diagnostics.equilibrium.as_amps(),
            att_amps: diagnostics.attitude.as_amps(),
            margin: diagnostics.margin.as_ratio(),
            pushback_deg: diagnostics.pushback.as_degrees(),
        };
        let _ = self.plot.emit(fw.plot(), stamp, plot_sample);
        let activity = match control {
            ControlState::Disarmed { .. } => leds::LedActivity::Disarmed,
            ControlState::Driving { mode, .. } => leds::LedActivity::Driving {
                ride_mode: mode == ArmedMode::Ride,
                warning: warning_active,
            },
            ControlState::ArmedIdle { .. } => leds::LedActivity::ArmedIdle {
                pad_left: reading.is_some_and(|r| r.adc[0] >= PAD_ACTIVE),
                pad_right: reading.is_some_and(|r| r.adc[1] >= PAD_ACTIVE),
            },
        };
        let _ = self.leds.paint(leds::StatusLedSnapshot {
            activity,
            fault: status.led_fault(),
            battery_fraction: self.battery_fraction,
        });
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

impl vescpkg_rs::Worker for Worker {
    type State = Session;
    fn start(ctx: &mut vescpkg_rs::ThreadContext<Session>) -> Option<Self> {
        let mut self_ = Self::default();
        let fw = ctx.firmware();
        let loaded = ctx.with_effects(|effects| config_store::load_or_calibrate(fw, effects));
        ctx.with_state_mut(|s| {
            let (ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. }) = s.control else {
                return;
            };
            if s.eeprom_persist.is_busy() || s.eeprom_persist.has_pending() {
                return;
            }
            if s.settings != loaded.settings {
                s.generation = s.generation.wrapping_add(1);
                s.config_revision = s.config_revision.wrapping_add(1);
            }
            s.settings = loaded.settings;
            s.sync_config_image();
            s.saved_config_revision = match loaded.source {
                settings::SettingsSource::Persisted => Some(s.config_revision),
                settings::SettingsSource::Calibrated => None,
            };
        })?;
        self_.firmware = Some(fw);
        self_.monitors = Some(feedback::RuntimeMonitors::new(
            fw.clock().now(),
            fw.settings().imu_sample_rate(),
        ));
        self_.imu_signal = ctx
            .with_state(|s| {
                s.imu_signal
                    .as_ref()
                    .and_then(vescpkg_rs::FallibleArc::try_clone)
            })
            .flatten();
        let _ = self_
            .leds
            .open(fw, vescpkg_rs::stm32::ws2812::OutputPin::B6);
        self_.plot.set_enabled(false);
        self_.terminal = fw
            .terminal()
            .register_stateful::<terminal_cmd::KeelTerminal>(
                c"keel",
                c"Keel Balance status, config, and plot",
                c"[status|config|plot on|plot off]",
            )
            .ok();
        Some(self_)
    }

    fn step(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
    ) -> Option<core::time::Duration> {
        let fw = ctx.firmware();
        if let Some(sem) = &self.imu_signal
            && ctx.with_state(|s| s.reading.is_none() || s.count == self.last)?
        {
            let _ = sem.wait_timeout(vescpkg_rs::SystemTicks::from_ticks(15));
        }
        self.process_job(ctx, fw)?;
        let plot_enabled = ctx.with_state(|s| s.plot_enabled)?;
        self.plot.set_enabled(plot_enabled);
        if let Some(sample) = ctx.with_state_mut(|s| s.bms_sample.take())? {
            self.bms.record_sample(sample, fw.clock().now());
        }
        let warning_active = self.service_output(ctx, fw)?;
        self.update_indicators(ctx, fw, warning_active)?;
        if self.imu_signal.is_some() {
            Some(core::time::Duration::from_micros(100))
        } else {
            Some(feedback::next_worker_sleep(&self.loop_timing))
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(fw) = self.firmware {
            self.haptic.silence(fw.audio());
        }
        if let Some(motor) = self.live_output.take() {
            motor.release();
        }
        self.shutdown_guard = None;
        self.leds.close();
        self.terminal = None;
    }
}
