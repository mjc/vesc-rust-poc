//! Compatibility re-exports for the shared Keel v2 wire contract.

pub use keel_protocol::{
    ConfigReply, ConfigWritePayload, DiagnosticsReply, PersistenceReply, StatusReply, TimingReply,
    TraceRow, TraceSummaryReply,
};

#[cfg(test)]
pub use keel_protocol::TracePageHeader;

#[cfg(test)]
mod tests;
