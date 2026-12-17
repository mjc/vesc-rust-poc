//! Live `vescpkg-client` transport adapter with `KEEL\x02` reply classification.

use std::io::Write;
use std::time::Duration;

use keel_protocol::{Request, TraceRequest, TraceTargetsReply};
use vescpkg_client::{
    AppDataExchangeError, AppDataReply, DeviceArgs, VescClientFailure, VescSession,
    open_vesc_session,
};

use crate::cli::Command;
use crate::commands::{KeelCliError, execute_command};
use crate::protocol::{
    ConfigOpcode, KeelExchange, ProtocolDecodeError, TransportError, decode_config,
    decode_config_persistence, decode_diagnostics, decode_status, decode_timing,
};
use crate::trace::{decode_trace_summary_reply, validate_resume_ack};

/// Default per-request reply timeout for live Keel `KEEL\x02` exchanges.
pub const DEFAULT_EXCHANGE_TIMEOUT: Duration = Duration::from_secs(2);

const KEEL_V2_PREFIX: &[u8; 5] = b"KEEL\x02";

/// Live [`KeelExchange`] adapter wrapping one [`VescSession`].
#[derive(Debug)]
pub struct SessionTransport {
    session: VescSession,
    timeout: Duration,
}

impl SessionTransport {
    /// Wrap an open [`VescSession`] with [`DEFAULT_EXCHANGE_TIMEOUT`].
    #[must_use]
    pub const fn new(session: VescSession) -> Self {
        Self::with_timeout(session, DEFAULT_EXCHANGE_TIMEOUT)
    }

    /// Wrap an open [`VescSession`] with an explicit per-request reply timeout.
    #[must_use]
    pub const fn with_timeout(session: VescSession, timeout: Duration) -> Self {
        Self { session, timeout }
    }

    /// Open a live BLE or USB serial [`VescSession`] for `device`.
    ///
    /// # Errors
    ///
    /// Returns [`TransportError`] if device flags conflict or opening the
    /// session fails.
    pub fn open(device: &DeviceArgs) -> Result<Self, TransportError> {
        let target = device
            .clone()
            .try_into_target()
            .map_err(TransportError::InvalidTarget)?;
        let session = open_vesc_session(&target)?;
        Ok(Self::new(session))
    }

    /// Borrow the underlying [`VescSession`].
    #[must_use]
    pub const fn session(&self) -> &VescSession {
        &self.session
    }

    /// Mutably borrow the underlying [`VescSession`].
    #[must_use]
    pub const fn session_mut(&mut self) -> &mut VescSession {
        &mut self.session
    }

    /// Explicitly disconnect the underlying [`VescSession`], surfacing any disconnect error.
    ///
    /// # Errors
    ///
    /// Returns [`TransportError`] if closing the BLE or serial session fails.
    pub fn disconnect(self) -> Result<(), TransportError> {
        self.session.disconnect().map_err(TransportError::from)
    }

    fn exchange_raw(&mut self, request: &[u8]) -> Result<Vec<u8>, TransportError> {
        let parsed = Request::parse(request)?;
        self.session
            .app_data_exchange_with(request, self.timeout, |frame| {
                classify_reply(&parsed, frame)
            })
            .map_err(|error| match error {
                AppDataExchangeError::Client(client) => TransportError::Client(client),
                AppDataExchangeError::Rejected(decode) => TransportError::ReplyRejected(decode),
            })
    }
}

impl KeelExchange for SessionTransport {
    fn exchange(&mut self, request: &[u8]) -> Result<Vec<u8>, TransportError> {
        self.exchange_raw(request)
    }

    fn exchange_optional(&mut self, request: &[u8]) -> Result<Option<Vec<u8>>, TransportError> {
        match self.exchange_raw(request) {
            Ok(reply) => Ok(Some(reply)),
            Err(TransportError::Client(error))
                if error.step() == VescClientFailure::ReplyTimeout =>
            {
                Ok(None)
            }
            Err(error) => Err(error),
        }
    }
}

/// Execute `command` against one owned [`SessionTransport`] and explicitly disconnect it.
///
/// Any disconnect error is surfaced even when the command itself succeeds.
///
/// # Errors
///
/// Returns [`KeelCliError`] if executing the command or disconnecting the session fails.
pub fn execute_on_session(
    command: &Command,
    mut transport: SessionTransport,
    stdout: &mut impl Write,
    stderr: &mut impl Write,
) -> Result<(), KeelCliError> {
    let outcome = execute_command(command, &mut transport, stdout, stderr);
    let disconnect = transport.disconnect();
    match (outcome, disconnect) {
        (Ok(()), Ok(())) => Ok(()),
        (Err(error), Ok(())) => Err(error),
        (Ok(()), Err(error)) => Err(KeelCliError::Transport(error)),
        (Err(command), Err(disconnect)) => Err(KeelCliError::DisconnectAfterFailure {
            command: Box::new(command),
            disconnect,
        }),
    }
}

fn classify_reply(expected: &Request, frame: &[u8]) -> AppDataReply<Vec<u8>, ProtocolDecodeError> {
    if !frame.starts_with(KEEL_V2_PREFIX) {
        return AppDataReply::Ignore;
    }

    let check = match expected {
        Request::Status | Request::Stop | Request::Arm { .. } => decode_status(frame).map(|_| ()),
        Request::Timing => decode_timing(frame).map(|_| ()),
        Request::Trace(TraceRequest::Summary) => {
            decode_trace_summary_reply(frame).and_then(|reply| {
                if reply.offset == 0 {
                    Ok(())
                } else {
                    Err(ProtocolDecodeError::TraceSummaryOffsetMismatch {
                        actual: reply.offset,
                    })
                }
            })
        }
        Request::Trace(TraceRequest::Page { id, offset }) => decode_trace_summary_reply(frame)
            .and_then(|reply| {
                if reply.id == *id && reply.offset == *offset {
                    Ok(())
                } else {
                    Err(ProtocolDecodeError::TracePageMismatch)
                }
            }),
        Request::Trace(TraceRequest::Resume { id }) => validate_resume_ack(frame, *id),
        Request::Trace(TraceRequest::Targets { id, offset }) => TraceTargetsReply::decode(frame)
            .filter(|reply| reply.id == *id && reply.offset == *offset)
            .map(|_| ())
            .ok_or(ProtocolDecodeError::TraceTargetsMismatch),
        Request::ConfigRead => decode_config(frame, ConfigOpcode::Read).map(|_| ()),
        Request::ConfigWrite { .. } => decode_config(frame, ConfigOpcode::Write).map(|_| ()),
        Request::Diagnostics => decode_diagnostics(frame).map(|_| ()),
        Request::Persistence => decode_config_persistence(frame).map(|_| ()),
    };

    match check {
        Ok(()) => AppDataReply::Match(frame.to_vec()),
        Err(error) => AppDataReply::Reject(error),
    }
}
