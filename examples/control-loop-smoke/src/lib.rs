//! Usage-shaped, no-actuation control-loop example.
//!
//! The loop owns a small state record, updates it under the SDK runtime gate, and sleeps
//! only after releasing the state borrow. App-data commands use the same state gate and
//! expose a bounded status response suitable for a host probe.

#![no_std]
#![deny(warnings, clippy::pedantic)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
// An embedded package cannot unwind or print a useful panic report. Keep
// explicit crash shortcuts out of the production entrypoint and its modules.
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

#[cfg(test)]
extern crate std;

use core::time::Duration;

use vescpkg_rs::prelude::*;

pub use vesc_protocol::control_loop::{
    CommandError, SETPOINT_COMMAND, STATUS_BYTES, STATUS_COMMAND, encode_setpoint_command,
    encode_status_command,
};

/// Owned status returned by the control-loop example's wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = STATUS_COMMAND, endian = "le")]
pub struct ControlLoopStatus {
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
}

const _: () = assert!(ControlLoopStatus::WIRE_LEN == STATUS_BYTES);

impl ControlLoopStatus {
    /// Construct a control-loop status payload from its typed fields.
    #[must_use]
    pub const fn new(setpoint: i16, sampled_input: i16, output: i16, tick_count: u32) -> Self {
        Self {
            setpoint,
            sampled_input,
            output,
            tick_count,
        }
    }

    /// Return the requested setpoint.
    #[must_use]
    pub const fn setpoint(self) -> i16 {
        self.setpoint
    }

    /// Return the synthetic sampled input.
    #[must_use]
    pub const fn sampled_input(self) -> i16 {
        self.sampled_input
    }

    /// Return the computed, non-actuating output.
    #[must_use]
    pub const fn output(self) -> i16 {
        self.output
    }

    /// Return the number of completed loop ticks reported by firmware.
    #[must_use]
    pub const fn tick_count(self) -> u32 {
        self.tick_count
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = SETPOINT_COMMAND, endian = "le")]
struct SetpointRequest {
    setpoint: i16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = SETPOINT_COMMAND)]
struct SetpointAck {
    status: u8,
}

const PERIOD_COMMAND: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct PeriodMs(u8);

impl PeriodMs {
    fn decode(packet: &[u8]) -> Option<Self> {
        match packet {
            [PERIOD_COMMAND, ms @ 10..=250] => Some(Self(*ms)),
            _ => None,
        }
    }
}

/// State shared by the periodic loop and app-data callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopState {
    period: PeriodMs,
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
    #[cfg(feature = "multi-worker")]
    aux_tick_count: u32,
}

impl Default for ControlLoopState {
    fn default() -> Self {
        Self::new()
    }
}

impl ControlLoopState {
    /// Create an idle, no-actuation control state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            period: PeriodMs(33),
            setpoint: 0,
            sampled_input: 0,
            output: 0,
            tick_count: 0,
            #[cfg(feature = "multi-worker")]
            aux_tick_count: 0,
        }
    }

    /// Return the requested setpoint.
    #[must_use]
    pub const fn setpoint(self) -> i16 {
        self.setpoint
    }

    /// Return the synthetic sampled input.
    #[must_use]
    pub const fn sampled_input(self) -> i16 {
        self.sampled_input
    }

    /// Return the computed, non-actuating control output.
    #[must_use]
    pub const fn output(self) -> i16 {
        self.output
    }

    /// Return the number of completed loop ticks.
    #[must_use]
    pub const fn tick_count(self) -> u32 {
        self.tick_count
    }

    /// Return the number of completed auxiliary worker ticks.
    #[cfg(feature = "multi-worker")]
    #[must_use]
    pub const fn aux_tick_count(self) -> u32 {
        self.aux_tick_count
    }

    /// Record one auxiliary worker tick.
    #[cfg(feature = "multi-worker")]
    pub fn aux_tick(&mut self) {
        self.aux_tick_count = self.aux_tick_count.wrapping_add(1);
    }

    /// Replace the requested setpoint without touching the sampled input.
    pub const fn set_setpoint(&mut self, setpoint: i16) {
        self.setpoint = setpoint;
    }

    /// Advance the deliberately simple proportional control step.
    pub fn tick(&mut self) {
        let error = i32::from(self.setpoint).saturating_sub(i32::from(self.sampled_input));
        self.sampled_input = self.sampled_input.saturating_add(saturating_i16(error / 2));
        self.output = saturating_i16(error);
        self.tick_count = self.tick_count.wrapping_add(1);
    }
}

fn saturating_i16(value: i32) -> i16 {
    i16::try_from(value).unwrap_or(if value.is_negative() {
        i16::MIN
    } else {
        i16::MAX
    })
}

/// Handle one host command without touching firmware or performing I/O.
///
/// # Errors
///
/// Returns a typed command error for an unknown command, malformed request, or
/// response buffer that cannot hold the selected reply.
pub fn handle_command(
    state: &mut ControlLoopState,
    packet: &[u8],
    response: &mut [u8],
) -> Result<usize, CommandError> {
    let Some(&command) = packet.first() else {
        return Err(CommandError::InvalidLength);
    };
    match command {
        PERIOD_COMMAND => {
            if packet.len() != 2 {
                return Err(CommandError::InvalidLength);
            }
            let Some(ack) = response.get_mut(..2) else {
                return Err(CommandError::ResponseTooShort);
            };
            let accepted = PeriodMs::decode(packet);
            if let Some(period) = accepted {
                state.period = period;
            }
            ack.copy_from_slice(&[PERIOD_COMMAND, accepted.map_or(0, |period| period.0)]);
            Ok(2)
        }
        SETPOINT_COMMAND => {
            let request = SetpointRequest::decode(packet).ok_or(CommandError::InvalidLength)?;
            let written = SetpointAck { status: 0 }
                .encode(response)
                .ok_or(CommandError::ResponseTooShort)?;
            state.set_setpoint(request.setpoint);
            Ok(written)
        }
        STATUS_COMMAND => {
            if packet.len() != 1 {
                return Err(CommandError::InvalidLength);
            }
            ControlLoopStatus::new(
                state.setpoint,
                state.sampled_input,
                state.output,
                state.tick_count,
            )
            .encode(response)
            .ok_or(CommandError::ResponseTooShort)
        }
        _ => Err(CommandError::UnknownCommand),
    }
}

/// Bounded worker that advances one non-actuating control-loop tick at a time.
pub struct ControlLoopWorker;

impl Worker for ControlLoopWorker {
    type State = ControlLoopState;

    fn start(_ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        Some(Self)
    }

    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        let (period, output) = ctx.with_state_mut(|state| {
            state.tick();
            (state.period, state.output())
        })?;
        #[cfg(feature = "log-output")]
        ctx.with_effects(|effects| {
            let mut log = vescpkg_rs::FirmwareLog::<24>::new();
            log.write_bytes(b"output=");
            log.write_i32(i32::from(output));
            let _ = log.flush(effects);
        });
        #[cfg(not(feature = "log-output"))]
        let _ = output;
        Some(Duration::from_millis(u64::from(period.0)))
    }
}

/// Bounded auxiliary worker used to exercise multiple package threads.
#[cfg(feature = "multi-worker")]
pub struct ControlLoopAuxWorker;

#[cfg(feature = "multi-worker")]
impl Worker for ControlLoopAuxWorker {
    type State = ControlLoopState;

    fn start(ctx: &mut ThreadContext<Self::State>) -> Option<Self> {
        if let Ok(priority) = vescpkg_rs::ThreadPriority::try_new(-1) {
            let _ = ctx.firmware().threads().set_priority(priority);
        }
        Some(Self)
    }

    fn step(&mut self, ctx: &mut ThreadContext<Self::State>) -> Option<Duration> {
        let _ = ctx.with_state_mut(ControlLoopState::aux_tick);
        Some(Duration::from_millis(100))
    }
}

struct ControlLoopAppData;

impl AppDataHandler for ControlLoopAppData {
    type State = ControlLoopState;

    fn handle(
        context: &mut StatefulCallbackContext<'_, Self::State>,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
    ) {
        let mut bytes = [0_u8; STATUS_BYTES];
        let Ok(response_len) =
            context.with_state_mut(|state| handle_command(state, packet.as_bytes(), &mut bytes))
        else {
            return;
        };
        let _ = reply.write_prefix(&bytes, response_len);
    }
}

/// VESC package entrypoint for the control-loop smoke example.
pub struct ControlLoopPackage;

impl VescPackage for ControlLoopPackage {
    type State = ControlLoopState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        let mut started = start.install_runtime_state(ControlLoopState::new())?;
        crate::start(&mut started)?;
        Ok(started)
    }
}

vescpkg_rs::vesc_package!(
    ControlLoopPackage,
    state = ControlLoopState,
    app_data = ControlLoopAppData,
    library
);

/// Initialize the example package.
///
/// # Errors
///
/// Returns an error when thread creation or app-data callback registration fails.
pub fn start(
    start: &mut StatefulPackageStart<'_, ControlLoopState>,
) -> Result<(), PackageStartError> {
    const STACK_BYTES: usize = 1_024;
    #[cfg(feature = "multi-worker")]
    start.spawn_threads((
        ThreadSpec::worker::<ControlLoopWorker, STACK_BYTES>(vescpkg_rs::thread_name!(
            "Control Loop"
        )),
        ThreadSpec::worker::<ControlLoopAuxWorker, STACK_BYTES>(vescpkg_rs::thread_name!(
            "Control Aux"
        )),
    ))?;
    #[cfg(not(feature = "multi-worker"))]
    start.spawn_threads([ThreadSpec::worker::<ControlLoopWorker, STACK_BYTES>(
        vescpkg_rs::thread_name!("Control Loop"),
    )])?;
    start.register_app_data::<ControlLoopAppData>()
}

#[cfg(test)]
mod tests {
    use super::{
        CommandError, ControlLoopPackage, ControlLoopState, ControlLoopStatus, ControlLoopWorker,
        SETPOINT_COMMAND, STATUS_BYTES, STATUS_COMMAND, encode_setpoint_command,
        encode_status_command, handle_command,
    };
    use core::time::Duration;
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn period_command_validates_before_changing_the_worker_schedule() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<ControlLoopPackage>().unwrap();
        let mut worker = pkg.worker::<ControlLoopWorker>().unwrap();
        for ms in [10, 250, 33] {
            let reply = pkg.dispatch_app_data(&[3, ms]).unwrap();
            assert_eq!(reply.as_bytes(), Some(&[3, ms][..]));
            for invalid in [9, 251] {
                assert_eq!(
                    pkg.dispatch_app_data(&[3, invalid]).unwrap().as_bytes(),
                    Some(&[3, 0][..])
                );
                assert_eq!(worker.step(), Some(Duration::from_millis(u64::from(ms))));
            }
            for bad in [&[3][..], &[3, ms, 1]] {
                assert_eq!(pkg.dispatch_app_data(bad).unwrap().as_bytes(), None);
                assert_eq!(worker.step(), Some(Duration::from_millis(u64::from(ms))));
            }
        }
        #[cfg(feature = "log-output")]
        {
            let mut line = [0; 32];
            let len = fw.copy_last_log(&mut line);
            assert_eq!(&line[..len], b"output=0");
        }
        assert!(pkg.stop());
    }

    #[test]
    fn control_step_moves_sample_and_reports_error_output() {
        let mut state = ControlLoopState::new();
        state.set_setpoint(100);
        state.tick();

        assert_eq!(state.sampled_input(), 50);
        assert_eq!(state.output(), 100);
        assert_eq!(state.tick_count(), 1);
    }

    #[test]
    fn control_step_saturates_extreme_errors() {
        let mut state = ControlLoopState {
            setpoint: i16::MAX,
            sampled_input: i16::MIN,
            ..ControlLoopState::new()
        };
        state.tick();
        assert_eq!(state.output(), i16::MAX);

        state.setpoint = i16::MIN;
        state.sampled_input = i16::MAX;
        state.tick();
        assert_eq!(state.output(), i16::MIN);
    }

    #[test]
    fn setpoint_and_status_commands_share_state() {
        let mut state = ControlLoopState::new();
        let mut response = [0_u8; STATUS_BYTES];

        assert_eq!(
            handle_command(&mut state, &encode_setpoint_command(100), &mut response,),
            Ok(2)
        );
        state.tick();
        let len =
            handle_command(&mut state, &encode_status_command(), &mut response).expect("status");

        assert_eq!(len, STATUS_BYTES);
        let status = ControlLoopStatus::decode(&response).expect("decode status");
        assert_eq!(status.setpoint(), 100);
        assert_eq!(status.sampled_input(), 50);
        assert_eq!(status.output(), 100);
        assert_eq!(status.tick_count(), 1);
    }

    #[test]
    fn command_decoder_rejects_malformed_requests_and_buffers() {
        let mut state = ControlLoopState::new();
        let mut response = [0_u8; STATUS_BYTES];

        assert_eq!(
            handle_command(&mut state, &[1, 1], &mut response),
            Err(CommandError::InvalidLength)
        );
        assert_eq!(
            handle_command(&mut state, &[99], &mut response),
            Err(CommandError::UnknownCommand)
        );
        assert_eq!(
            handle_command(&mut state, &[2], &mut [0_u8; 2]),
            Err(CommandError::ResponseTooShort)
        );
    }

    #[test]
    fn status_decoder_rejects_wrong_command_and_length() {
        assert_eq!(ControlLoopStatus::decode(&[STATUS_COMMAND]), None);
        let mut response = [0_u8; STATUS_BYTES];
        response[0] = SETPOINT_COMMAND;
        assert_eq!(ControlLoopStatus::decode(&response), None);
    }

    #[test]
    fn derived_status_matches_vesc_protocol_wire_format() {
        let status = ControlLoopStatus::new(-100, 50, -150, 42);
        let wire = status.to_wire_bytes();
        let expected = vesc_protocol::control_loop::ControlLoopStatus::new(-100, 50, -150, 42);
        assert_eq!(wire, expected.encode());
        assert_eq!(ControlLoopStatus::decode(&expected.encode()), Some(status));
        let decoded_proto =
            vesc_protocol::control_loop::ControlLoopStatus::decode(&wire).expect("protocol decode");
        assert_eq!(decoded_proto, expected);
    }

    #[test]
    fn package_start_installs_the_shared_state_on_host() {
        use vescpkg_rs::test_support::FirmwareTest;

        let firmware = FirmwareTest::new();
        let package = firmware
            .start_package::<super::ControlLoopPackage>()
            .expect("start control-loop package");

        assert!(package.is_state_installed());
        let outcome = package
            .app_data::<super::ControlLoopAppData>(&encode_setpoint_command(120))
            .expect("dispatch setpoint");
        assert_eq!(outcome.reply(), Some(&[SETPOINT_COMMAND, 0][..]));
        assert_eq!(package.with_state(|state| state.setpoint()), Some(120));
        assert!(package.stop());
    }

    #[test]
    fn firmware_test_dispatches_registered_command_and_advances_worker() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<ControlLoopPackage>().expect("start");
        let mut worker = pkg.worker::<ControlLoopWorker>().expect("spawned worker");

        let command = encode_setpoint_command(100);
        let reply = pkg
            .dispatch_app_data(&command)
            .expect("registered callback");
        assert_eq!(reply.as_bytes(), Some(&[SETPOINT_COMMAND, 0][..]));

        fw.advance_us(33_000);
        assert_eq!(worker.step(), Some(Duration::from_millis(33)));

        let reply = pkg
            .dispatch_app_data(&encode_status_command())
            .expect("registered callback");
        let status = ControlLoopStatus::decode(reply.as_bytes().expect("status reply"))
            .expect("decode status");
        assert_eq!(status.setpoint(), 100);
        assert_eq!(status.sampled_input(), 50);
        assert_eq!(status.output(), 100);
        assert_eq!(status.tick_count(), 1);
        assert!(pkg.stop());
    }

    #[cfg(feature = "multi-worker")]
    #[test]
    fn firmware_test_runs_two_workers_on_shared_state_and_dispatches_commands() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<ControlLoopPackage>().expect("start");
        let mut worker = pkg.worker::<ControlLoopWorker>().expect("control worker");
        let mut aux_worker = pkg
            .worker::<super::ControlLoopAuxWorker>()
            .expect("auxiliary worker");

        let reply = pkg
            .dispatch_app_data(&encode_setpoint_command(100))
            .expect("dispatch setpoint");
        assert_eq!(reply.as_bytes(), Some(&[SETPOINT_COMMAND, 0][..]));

        assert_eq!(worker.step(), Some(Duration::from_millis(33)));
        assert_eq!(aux_worker.step(), Some(Duration::from_millis(100)));
        assert_eq!(aux_worker.step(), Some(Duration::from_millis(100)));
        assert_eq!(pkg.with_state(|state| state.tick_count()), Some(1));
        assert_eq!(pkg.with_state(|state| state.aux_tick_count()), Some(2));

        let reply = pkg
            .dispatch_app_data(&encode_status_command())
            .expect("dispatch status");
        let status = ControlLoopStatus::decode(reply.as_bytes().expect("status reply"))
            .expect("decode status");
        assert_eq!(status.setpoint(), 100);
        assert_eq!(status.sampled_input(), 50);
        assert_eq!(status.output(), 100);
        assert_eq!(status.tick_count(), 1);
        assert!(pkg.stop());
    }
}
