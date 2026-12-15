use crate::control::{ArmedMode, ControlState};
use crate::session::{Diagnostics, Job, Output, Reading, Session};
use crate::{
    SystemInstant, bms_guard, config_store, feedback, leds, rt_plot, terminal_cmd, timing,
};
use keel_core::lifecycle::{Decision, Handtest, Rolling, Stop};
use vescpkg_rs::{Firmware, FirmwareThreads, Ratio, Speed, Voltage};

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
        ControlState::Driving { mode, .. } => leds::LedActivity::Driving {
            ride_mode: mode == ArmedMode::Ride,
            warning: warning_active,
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
    pub(crate) battery_fraction: Ratio,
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
            battery_fraction: Ratio::ZERO,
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
        time: SystemInstant,
        motor: &impl Output,
    ) -> Option<Job> {
        state.watchdog_at(time, motor);
        let sample = state.sample_after(self.last)?;
        let reading = sample.value;
        let skipped = sample.missed;
        self.last = sample.sequence;
        // Drain the slot without giving a sample from a previous session a
        // new mode or new limits. The next publication is consecutive.
        if reading.config_generation != state.generation {
            return None;
        }
        state.timing.take(time, reading.frame.acquired, skipped);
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
            count: sample.sequence,
            mode: state.armed_mode(),
            settings: state.settings,
            margin: reading.margin,
            speed: reading.frame.sample.speed,
            duty: reading.duty,
            motor_temp: reading.motor_temp,
            fet_temp: reading.fet_temp,
        })
    }

    pub(crate) fn solve(&mut self, job: &Job, time: SystemInstant) -> Decision {
        if self.generation != job.generation {
            self.bench = Handtest::with_params(job.settings.board());
            self.rolling = None;
            self.generation = job.generation;
        }
        // Firmware reports rotor travel relative to the pitching deck.
        // The callback keeps the raw wheel speed for its independent trip.
        let mut frame = job.frame;
        frame.sample.speed = Speed::from_meters_per_second(
            frame.sample.speed.as_meters_per_second()
                + job.settings.board().radius_m() * frame.sample.rate.as_radians_per_second(),
        );
        match job.mode {
            Some(ArmedMode::Handtest | ArmedMode::Ride) => {
                let rolling = self
                    .rolling
                    .get_or_insert_with(|| Rolling::with_params(job.settings.board()));
                rolling.tick(frame, time, job.margin)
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
        let (job, observation) = ctx.with_state_mut(|session| {
            let last = self.last;
            let job = self.take(session, fw.clock().now(), &motor);
            // A fault may invalidate the job in the callback. Still account
            // for that acquisition once in the diagnostic monitors.
            let observation = session
                .reading()
                .filter(|_| last != self.last)
                .map(|reading| (reading.frame.sample.dt, Some(reading.firmware_fault)));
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
        monitors.observe_sample(stamp, dt.as_seconds());
        let observed_hz =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(monitors.observed_hz());
        let active_fault = monitors.active_fault_code();
        let events = u32::try_from(monitors.fault_record_count()).unwrap_or(u32::MAX);

        let solution = job.as_ref().map(|job| {
            let start = fw.clock().high_res_now();
            let result = self.solve(job, fw.clock().now());
            let elapsed = fw.clock().high_res_elapsed_since(start);
            (job, result, elapsed, self.diagnostics(job))
        });
        self.live_output = ctx.with_state_mut(|session| {
            if let Some((job, result, elapsed, diagnostics)) = solution {
                session.finish(job, result, fw.clock().now(), elapsed, diagnostics, &motor);
            }
            session.record_worker_metrics(observed_hz, active_fault, events);
            session.control.command().map(|_| motor)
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
        if let Some(rolling) = &self.rolling {
            diagnostics.equilibrium = rolling.equilibrium_current();
            diagnostics.attitude = rolling.attitude_current();
            diagnostics.pushback = rolling.pushback();
            diagnostics.grade = rolling.estimated_grade();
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

impl vescpkg_rs::Worker for Worker {
    type State = Session;
    #[cfg_attr(target_arch = "arm", inline(never))]
    fn start(ctx: &mut vescpkg_rs::ThreadContext<Session>) -> Option<Self> {
        let mut self_ = Self::default();
        let fw = ctx.firmware();
        let loaded = ctx.with_effects(|effects| config_store::load_or_calibrate(fw, effects));
        ctx.with_state_mut(|session| session.apply_loaded_settings(loaded))?;
        self_.firmware = Some(fw);
        self_.monitors = Some(feedback::RuntimeMonitors::new(
            fw.clock().now(),
            fw.settings().imu_sample_rate(),
        ));
        self_.imu_signal = ctx
            .with_state(|session| {
                session
                    .imu_signal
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

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        ctx: &mut vescpkg_rs::ThreadContext<Session>,
    ) -> Option<core::time::Duration> {
        let fw = ctx.firmware();
        if fw.threads().should_terminate() {
            return None;
        }
        if let Some(sem) = &self.imu_signal
            && ctx.with_state(|session| !session.has_pending_sample(self.last))?
        {
            let _ = sem.wait_timeout(vescpkg_rs::TickDuration::from_ticks(15));
            if fw.threads().should_terminate() {
                return None;
            }
        }
        self.process_job(ctx, fw)?;
        let plot_enabled = ctx.with_state(|session| session.plot_enabled)?;
        self.plot.set_enabled(plot_enabled);
        if let Some(sample) = ctx.with_state_mut(|session| session.bms_sample.take())? {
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
