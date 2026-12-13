//! Small runtime helpers used by generated package entrypoints.
#![forbid(unsafe_code)]

#[cfg(not(target_arch = "arm"))]
use std::borrow::ToOwned;
#[cfg(not(target_arch = "arm"))]
use std::string::ToString;

/// State exposed to one generated package update callback.
pub struct PackageUpdate<'a, C, T, E> {
    settings: &'a C,
    telemetry: &'a mut T,
    events: &'a mut E,
    tick: crate::Tick,
}

impl<'a, C, T, E> PackageUpdate<'a, C, T, E> {
    /// Construct an update context.
    pub fn new(
        settings: &'a C,
        telemetry: &'a mut T,
        events: &'a mut E,
        tick: crate::Tick,
    ) -> Self {
        Self {
            settings,
            telemetry,
            events,
            tick,
        }
    }
    /// Return the settings with the context's original borrow lifetime.
    #[must_use]
    pub const fn settings(&self) -> &'a C {
        self.settings
    }
    /// Borrow mutable telemetry state.
    pub fn telemetry(&mut self) -> &mut T {
        self.telemetry
    }
    /// Borrow mutable event state.
    pub fn events(&mut self) -> &mut E {
        self.events
    }
    /// Return this update's clock information.
    #[must_use]
    pub const fn tick(&self) -> crate::Tick {
        self.tick
    }
}

impl<C, T, Ev: Copy, const N: usize> PackageUpdate<'_, C, T, crate::EventQueue<Ev, N>> {
    /// Queue an event, returning whether it was retained.
    pub fn emit(&mut self, event: Ev) -> bool {
        self.events.emit(event)
    }
}

/// Sleep in bounded intervals until the period expires or termination is requested.
pub fn wait_periodic_interval(
    threads: &impl crate::FirmwareThreads,
    mut remaining_ms: u32,
) -> bool {
    while remaining_ms != 0 {
        if threads.should_terminate() {
            return false;
        }
        let chunk = remaining_ms.min(25);
        threads.sleep_for(core::time::Duration::from_millis(u64::from(chunk)));
        remaining_ms -= chunk;
    }
    !threads.should_terminate()
}

/// Advance a package clock from firmware time when available, otherwise nominal time.
pub fn advance_periodic_clock(
    firmware: crate::Firmware,
    presence: vescpkg_rs_sys::VescIfPresence,
    clock: &mut crate::PeriodicClock,
    nominal_period: core::time::Duration,
    schedule: crate::SchedulePolicy,
) -> crate::Tick {
    if presence.contains(vescpkg_rs_sys::VescIfAbi::SYSTEM_TIME_TICKS) {
        clock.advance_ticks(firmware.clock().now(), nominal_period, schedule)
    } else {
        clock.advance_nominal(nominal_period)
    }
}

/// Convert an application clock into the wrapping 10 kHz package tick format.
#[must_use]
pub fn tick_from_app_clock(clock: crate::AppClock) -> crate::Tick {
    #[allow(
        clippy::cast_possible_truncation,
        reason = "hardware tick timestamps intentionally wrap at 32 bits"
    )]
    let now = (clock.elapsed.as_secs() as u32)
        .wrapping_mul(10_000)
        .wrapping_add(clock.elapsed.subsec_nanos() / 100_000);
    crate::Tick {
        now: crate::TimestampTicks::from_ticks(now),
        elapsed: clock.elapsed,
        delta: clock.delta,
        sequence: u32::try_from(clock.tick).unwrap_or(u32::MAX),
        missed_deadlines: 0,
    }
}

#[cfg(not(target_arch = "arm"))]
/// Run a raw request handler using the first command-line argument, defaulting to `ping`.
pub fn run_raw_request_cli(handler: impl Fn(&[u8]) -> Option<&[u8]>) -> std::process::ExitCode {
    const MAX_REPLY_LEN: usize = 511;
    let message = std::env::args().nth(1).unwrap_or_else(|| "ping".to_owned());
    if let Some(response) = handler(message.as_bytes()) {
        if response.len() > MAX_REPLY_LEN {
            std::eprintln!("reply exceeds the VESC 511-byte app-data limit");
            return std::process::ExitCode::FAILURE;
        }
        std::println!("{}", std::string::String::from_utf8_lossy(response));
    }
    std::process::ExitCode::SUCCESS
}

#[cfg(not(target_arch = "arm"))]
/// Dispatch host-only package tooling commands.
///
/// # Errors
/// Returns a string describing a selected tooling command failure.
pub fn run_package_tooling_cli(
    preview: Option<fn() -> Result<bool, crate::SettingsPreviewCliError>>,
    message_bundle: Option<&[&str]>,
    simulate: Option<fn() -> Result<bool, crate::SimulationCliError>>,
) -> Result<bool, std::string::String> {
    if let Some(preview) = preview
        && preview().map_err(|error| error.to_string())?
    {
        return Ok(true);
    }
    if let Some(bundle) = message_bundle
        && crate::run_message_bundle_cli(bundle).map_err(|error| error.to_string())?
    {
        return Ok(true);
    }
    if let Some(simulate) = simulate
        && simulate().map_err(|error| error.to_string())?
    {
        return Ok(true);
    }
    Ok(false)
}

#[cfg(not(target_arch = "arm"))]
/// Run host tooling or a short default simulation for a package app.
#[must_use]
pub fn run_package_host_main<A: crate::VescApp>(
    preview: Option<fn() -> Result<bool, crate::SettingsPreviewCliError>>,
    message_bundle: Option<&[&str]>,
    simulate: Option<fn() -> Result<bool, crate::SimulationCliError>>,
) -> std::process::ExitCode {
    match run_package_tooling_cli(preview, message_bundle, simulate) {
        Ok(true) => std::process::ExitCode::SUCCESS,
        Err(error) => {
            std::eprintln!("{error}");
            std::process::ExitCode::from(2)
        }
        Ok(false) => {
            let mut simulator = crate::AppSimulator::<A>::new();
            for duty_cycle in [1_200.0, 18_000.0, 900.0] {
                simulator.step(crate::AppInputs {
                    erpm: Some(duty_cycle),
                    input_voltage: Some(48.0),
                    ..crate::AppInputs::default()
                });
            }
            let snapshot = simulator.snapshots().last().copied();
            let (tick, erpm, events, telemetry) = snapshot.map_or((0, 0.0, 0, 0), |last| {
                (
                    last.clock.tick,
                    last.inputs.erpm.unwrap_or_default(),
                    last.outputs.events().len(),
                    last.outputs.telemetry().len(),
                )
            });
            std::println!("tick={tick} erpm={erpm:.0} events={events} telemetry={telemetry}");
            std::process::ExitCode::SUCCESS
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{EventRecord, EventSchema, EventVariantMeta, MetricSlot, OverflowPolicy};

    #[derive(Clone, Copy)]
    struct Event(u16);
    impl EventSchema for Event {
        const VARIANTS: &'static [EventVariantMeta] = &[];
        fn event_id(self) -> u16 {
            self.0
        }
    }
    impl EventRecord for Event {
        fn event_name(self) -> &'static str {
            "sample"
        }
        fn event_value(self) -> f32 {
            f32::from(self.0)
        }
    }

    #[test]
    fn update_context_keeps_settings_borrow_while_mutating_other_fields() {
        let settings = 7_u8;
        let mut telemetry = MetricSlot::new();
        let mut events = crate::EventQueue::<Event, 2>::new(OverflowPolicy::DropNewest);
        let tick =
            crate::PeriodicClock::new().advance_nominal(core::time::Duration::from_millis(10));
        let mut update = PackageUpdate::new(&settings, &mut telemetry, &mut events, tick);
        let held_settings = update.settings();
        update.telemetry().set(5_u8);
        assert!(update.emit(Event(3)));
        assert_eq!(*held_settings, 7);
        assert_eq!(update.telemetry().get(), Some(5));
    }

    #[test]
    fn app_clock_converts_into_wrapping_system_ticks() {
        let clock = crate::AppClock::new(
            core::time::Duration::new(4, 250_000),
            u64::from(u32::MAX) + 1,
        );
        let tick = tick_from_app_clock(clock);
        assert_eq!(tick.now.as_ticks(), 40_002);
        assert_eq!(tick.sequence, u32::MAX);
        assert_eq!(tick.missed_deadlines, 0);
    }

    #[test]
    fn event_queue_flush_preserves_named_event_data() {
        let mut queue = crate::EventQueue::<Event, 2>::default();
        assert!(queue.emit(Event(12)));
        let mut outputs = crate::AppOutputs::new();
        queue.flush_to_outputs(&mut outputs);
        assert_eq!(outputs.events()[0].code, 12);
        assert_eq!(outputs.events()[0].value, 12.0);
        assert_eq!(outputs.event_name(0), Some("sample"));
    }
}
