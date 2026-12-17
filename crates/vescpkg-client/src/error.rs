//! Typed error and reply-classification primitives for [`crate::VescSession`].

use std::fmt;

/// Failure stage for a reusable host VESC client operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VescClientFailure {
    /// Device discovery failed.
    Discovery,
    /// Opening the selected transport failed.
    Connect,
    /// BLE service or MTU setup failed.
    MtuServiceSetup,
    /// The firmware identity handshake failed.
    FirmwareHandshake,
    /// Sending a command or payload failed.
    Write,
    /// The expected firmware reply did not arrive before its deadline.
    ReplyTimeout,
    /// A reply arrived but did not match the expected protocol.
    ProtocolDecode,
    /// Closing the transport failed.
    Disconnect,
}

/// Typed client failure with a stage and human-readable detail.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VescClientError {
    step: VescClientFailure,
    detail: String,
}

impl VescClientError {
    /// Creates a new client error from a failure stage and detail message.
    #[must_use]
    pub fn new(step: VescClientFailure, detail: impl Into<String>) -> Self {
        Self {
            step,
            detail: detail.into(),
        }
    }

    /// Returns the operation stage that failed.
    #[must_use]
    pub const fn step(&self) -> VescClientFailure {
        self.step
    }

    /// Returns diagnostic detail for the failure.
    #[must_use]
    pub fn detail(&self) -> &str {
        &self.detail
    }
}

impl fmt::Display for VescClientError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}: {}", self.step, self.detail)
    }
}

impl std::error::Error for VescClientError {}

/// Classification decision returned by a caller-supplied app-data reply decoder.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AppDataReply<T, E> {
    /// The frame matched the active request and decoded into `T`.
    Match(T),
    /// The frame is unrelated traffic; queue it as unsolicited and keep waiting.
    Ignore,
    /// The frame is a malformed or stale reply for the active request; stop waiting and return `E`.
    Reject(E),
}

/// Error returned by classified app-data exchange or receive operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AppDataExchangeError<E> {
    /// Transport write, timeout, disconnect, or UART framing failure.
    Client(VescClientError),
    /// The caller-supplied reply classifier rejected a candidate app-data frame.
    Rejected(E),
}

impl<E> From<VescClientError> for AppDataExchangeError<E> {
    fn from(error: VescClientError) -> Self {
        Self::Client(error)
    }
}

impl<E: fmt::Display> fmt::Display for AppDataExchangeError<E> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Client(error) => error.fmt(f),
            Self::Rejected(error) => write!(f, "reply rejected: {error}"),
        }
    }
}

impl<E: fmt::Display + fmt::Debug> std::error::Error for AppDataExchangeError<E> {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Client(error) => Some(error),
            Self::Rejected(_) => None,
        }
    }
}
