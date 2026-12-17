use std::fmt;

use vesc_protocol::WireCommand;
use vesc_protocol::ble_loopback::LoopbackError;

pub use vescpkg_client::LoopbackTarget;

/// Errors returned by loopback transports.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum LoopbackTransportError {
    /// A loopback protocol frame was invalid or unexpected.
    Protocol(LoopbackError),
    /// The device or transport reported a human-readable failure.
    Device(String),
}

impl fmt::Display for LoopbackTransportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Protocol(error) => write!(f, "protocol error: {error}"),
            Self::Device(reason) => write!(f, "device error: {reason}"),
        }
    }
}

impl std::error::Error for LoopbackTransportError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Protocol(error) => Some(error),
            Self::Device(_) => None,
        }
    }
}

/// Successful loopback run summary.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoopbackReport {
    target: LoopbackTarget,
    commands: Vec<WireCommand>,
}

impl LoopbackReport {
    /// Creates a loopback report from the selected target and observed commands.
    #[must_use]
    pub fn new(target: LoopbackTarget, commands: Vec<WireCommand>) -> Self {
        Self { target, commands }
    }

    /// Returns the target used by the loopback run.
    #[must_use]
    pub fn target(&self) -> &LoopbackTarget {
        &self.target
    }

    /// Returns the response commands decoded during the loopback run.
    #[must_use]
    pub fn commands(&self) -> &[WireCommand] {
        &self.commands
    }
}
