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
    CommandError, ControlLoopStatus, SETPOINT_COMMAND, STATUS_BYTES, STATUS_COMMAND,
    encode_setpoint_command, encode_status_command,
};

const ACK_BYTES: usize = 2;

/// State shared by the periodic loop and app-data callback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopState {
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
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
            setpoint: 0,
            sampled_input: 0,
            output: 0,
            tick_count: 0,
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
    let command = packet.first().copied().ok_or(CommandError::InvalidLength)?;
    match command {
        SETPOINT_COMMAND => {
            let [_, lo, hi] = *packet else {
                return Err(CommandError::InvalidLength);
            };
            let ack = response
                .get_mut(..ACK_BYTES)
                .ok_or(CommandError::ResponseTooShort)?;
            state.set_setpoint(i16::from_le_bytes([lo, hi]));
            ack.copy_from_slice(&[SETPOINT_COMMAND, 0]);
            Ok(ACK_BYTES)
        }
        STATUS_COMMAND => {
            if packet.len() != 1 {
                return Err(CommandError::InvalidLength);
            }
            let status = response
                .get_mut(..STATUS_BYTES)
                .ok_or(CommandError::ResponseTooShort)?;
            let [s0, s1] = state.setpoint.to_le_bytes();
            let [i0, i1] = state.sampled_input.to_le_bytes();
            let [o0, o1] = state.output.to_le_bytes();
            let [t0, t1, t2, t3] = state.tick_count.to_le_bytes();
            status.copy_from_slice(&[STATUS_COMMAND, s0, s1, i0, i1, o0, o1, t0, t1, t2, t3]);
            Ok(STATUS_BYTES)
        }
        _ => Err(CommandError::UnknownCommand),
    }
}

#[derive(Default)]
struct ControlLoopThread;

impl FirmwareThread for ControlLoopThread {
    type State = ControlLoopState;

    fn run(self, ctx: &mut ThreadContext<Self::State>) {
        let firmware = ctx.firmware();
        let threads = firmware.threads();
        while !threads.should_terminate() {
            let _ = ctx.with_state_mut(ControlLoopState::tick);
            threads.sleep_for(Duration::from_millis(33));
        }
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
    const STACK: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(1_024);
    start.spawn_threads([ThreadSpec::new::<ControlLoopThread>(
        STACK,
        vescpkg_rs::thread_name!("Control Loop"),
    )])?;
    start.register_app_data::<ControlLoopAppData>()
}

#[cfg(test)]
mod tests {
    use super::{
        CommandError, ControlLoopState, ControlLoopStatus, SETPOINT_COMMAND, STATUS_BYTES,
        STATUS_COMMAND, encode_setpoint_command, encode_status_command, handle_command,
    };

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
            output: 0,
            tick_count: 0,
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
        assert_eq!(
            ControlLoopStatus::decode(&[STATUS_COMMAND]),
            Err(CommandError::InvalidLength)
        );
        let mut response = [0_u8; STATUS_BYTES];
        response[0] = SETPOINT_COMMAND;
        assert_eq!(
            ControlLoopStatus::decode(&response),
            Err(CommandError::UnexpectedResponse)
        );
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
}
