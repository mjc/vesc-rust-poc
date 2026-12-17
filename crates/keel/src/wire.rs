//! Compatibility re-exports for the shared Keel v2 wire contract.

pub use keel_protocol::{
    ConfigReply, DiagnosticsReply, PersistenceReply, StatusReply, TimingReply, TraceRow,
    TraceSummaryReply,
};

#[cfg(test)]
pub use keel_protocol::{ConfigWritePayload, TracePageHeader};

#[cfg(test)]
mod tests;
