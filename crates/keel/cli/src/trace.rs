//! Consolidated Keel trace snapshot decoder and CSV exporter.
//!
//! Decodes `KEEL\x02\x06` / `KEEL\x02\x07` snapshots via `keel_protocol` wire
//! definitions using the exact fixed-point scales emitted by `crates/keel/src/trace.rs`.

use std::fmt;
use std::path::{Path, PathBuf};

use keel_protocol::{
    TracePageHeader, TraceResumeReply, TraceResumeRequest, TraceSummaryReply, TraceTargetsHeader,
    TraceTargetsReply,
};
pub use keel_trace::{
    DecodedTraceRow, TraceActionMarker, TraceError, TraceSnapshot, TraceStopState, decode_trace_row,
};
use keel_trace::{
    align_trace_snapshot, write_aligned_trace_csv, write_trace_csv as write_shared_trace_csv,
};

use crate::protocol::{
    EmptyRequest, KeelExchange, ProtocolDecodeError, ReplyKind, TransportError, empty_request,
};

/// Error returned while downloading, validating, aligning, or saving a Keel trace snapshot.
#[derive(Debug)]
pub enum TraceDownloadError {
    /// Transport exchange failed.
    Transport(TransportError),
    /// Protocol reply validation failed.
    Protocol(ProtocolDecodeError),
    /// Trace row decoding, alignment, or CSV formatting failed.
    Trace(TraceError),
    /// File system I/O failed while creating or syncing the output CSV.
    Io {
        /// Destination file path.
        path: PathBuf,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// Firmware did not answer target page requests (`--aligned` unsupported).
    AlignedTargetsUnsupportedTransport(TransportError),
    /// Firmware returned an unparseable action 14 target page reply.
    AlignedTargetsUnsupportedReply,
    /// Snapshot row count exceeded `u16::MAX` wire page offsets.
    OffsetOverflow {
        /// Row index that overflowed `u16`.
        offset: usize,
    },
    /// Downloaded trace row count did not match the snapshot header.
    IncompleteTraceSnapshot {
        /// Row count announced by snapshot header.
        expected: usize,
        /// Actual rows received.
        actual: usize,
    },
    /// Downloaded target count did not match the snapshot row count.
    IncompleteTargetSnapshot {
        /// Row count announced by snapshot.
        expected: usize,
        /// Actual targets received.
        actual: usize,
    },
}

impl fmt::Display for TraceDownloadError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transport(error) => error.fmt(formatter),
            Self::Protocol(error) => error.fmt(formatter),
            Self::Trace(error) => error.fmt(formatter),
            Self::Io { path, source } => write!(formatter, "{}: {source}", path.display()),
            Self::AlignedTargetsUnsupportedTransport(error) => write!(
                formatter,
                "--aligned requires newer firmware with KEEL v2 target pages; retry without --aligned for a plain trace export ({error})"
            ),
            Self::AlignedTargetsUnsupportedReply => formatter.write_str(
                "--aligned requires newer firmware with KEEL v2 action 14 target pages; retry without --aligned for a plain trace export",
            ),
            Self::OffsetOverflow { offset } => {
                write!(formatter, "Keel trace row offset {offset} overflowed u16")
            }
            Self::IncompleteTraceSnapshot { expected, actual } => write!(
                formatter,
                "incomplete Keel trace snapshot (expected {expected} rows, got {actual})"
            ),
            Self::IncompleteTargetSnapshot { expected, actual } => write!(
                formatter,
                "incomplete Keel target snapshot (expected {expected} targets, got {actual})"
            ),
        }
    }
}

impl std::error::Error for TraceDownloadError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Transport(error) | Self::AlignedTargetsUnsupportedTransport(error) => Some(error),
            Self::Protocol(error) => Some(error),
            Self::Trace(error) => Some(error),
            Self::Io { source, .. } => Some(source),
            Self::AlignedTargetsUnsupportedReply
            | Self::OffsetOverflow { .. }
            | Self::IncompleteTraceSnapshot { .. }
            | Self::IncompleteTargetSnapshot { .. } => None,
        }
    }
}

impl From<TransportError> for TraceDownloadError {
    fn from(error: TransportError) -> Self {
        Self::Transport(error)
    }
}

impl From<ProtocolDecodeError> for TraceDownloadError {
    fn from(error: ProtocolDecodeError) -> Self {
        Self::Protocol(error)
    }
}

impl From<TraceError> for TraceDownloadError {
    fn from(error: TraceError) -> Self {
        Self::Trace(error)
    }
}

/// Decode and validate a 64-byte trace summary or page reply (`KEEL\x02\x06`).
///
/// # Errors
///
/// Returns [`ProtocolDecodeError::InvalidReplyShape`] if the length, prefix, or boolean field is invalid.
pub fn decode_trace_summary_reply(bytes: &[u8]) -> Result<TraceSummaryReply, ProtocolDecodeError> {
    TraceSummaryReply::decode(bytes).ok_or(ProtocolDecodeError::InvalidReplyShape {
        kind: ReplyKind::TraceSummary,
    })
}

/// Encode a 12-byte `KEEL\x02\x07` trace page request.
#[must_use]
pub fn encode_page_request(id: u32, offset: u16) -> [u8; 12] {
    TracePageHeader { id, offset }.to_wire_bytes()
}

/// Encode a 12-byte target page request (`KEEL\x02\x0e`).
#[must_use]
pub fn encode_targets_request(id: u32, offset: u16) -> [u8; 12] {
    TraceTargetsHeader { id, offset }.to_wire_bytes()
}

const SUMMARY_PAGE_ROWS: usize = 2;
const TARGETS_PAGE_ROWS: usize = 24;

#[derive(Clone, Copy, PartialEq, Eq)]
struct PageIdentity {
    id: u32,
    row_count: u16,
    stopped: bool,
    stop: u8,
    offset: u16,
}

fn page_offset(index: usize) -> Result<u16, TraceDownloadError> {
    u16::try_from(index).map_err(|_| TraceDownloadError::OffsetOverflow { offset: index })
}

fn write_csv_file(
    path: &Path,
    sync: bool,
    write: impl FnOnce(&mut std::io::BufWriter<std::fs::File>) -> Result<(), TraceError>,
) -> Result<(), TraceDownloadError> {
    let file = std::fs::File::create(path).map_err(|source| TraceDownloadError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    let mut out = std::io::BufWriter::new(file);
    write(&mut out)?;
    if sync {
        out.get_ref()
            .sync_all()
            .map_err(|source| TraceDownloadError::Io {
                path: path.to_path_buf(),
                source,
            })?;
    }
    Ok(())
}

/// Download aligned targets for the validated v2 snapshot.
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if a page times out, is malformed, or has mismatched
/// snapshot metadata.
pub fn download_targets(
    exchange: &mut impl KeelExchange,
    snapshot: &TraceSnapshot,
) -> Result<Vec<Option<i16>>, TraceDownloadError> {
    let total = snapshot.count();
    let expected_row_count =
        u16::try_from(total).map_err(|_| TraceDownloadError::OffsetOverflow { offset: total })?;
    let mut targets = Vec::with_capacity(total);
    for index in (0..total).step_by(TARGETS_PAGE_ROWS) {
        let offset = page_offset(index)?;
        let request = encode_targets_request(snapshot.id, offset);
        let bytes = exchange
            .exchange(&request)
            .map_err(TraceDownloadError::AlignedTargetsUnsupportedTransport)?;
        let page = TraceTargetsReply::decode(&bytes)
            .ok_or(TraceDownloadError::AlignedTargetsUnsupportedReply)?;
        let expected = PageIdentity {
            id: snapshot.id,
            row_count: expected_row_count,
            stopped: snapshot.stop.is_stopped(),
            stop: snapshot.stop.wire_code(),
            offset,
        };
        let actual = PageIdentity {
            id: page.id,
            row_count: page.row_count,
            stopped: page.stopped,
            stop: page.stop,
            offset: page.offset,
        };
        if actual != expected {
            return Err(ProtocolDecodeError::TraceTargetsMismatch.into());
        }
        let valid = total.saturating_sub(index).min(TARGETS_PAGE_ROWS);
        for &raw in page.rows.as_chunks::<2>().0.iter().take(valid) {
            let value = i16::from_le_bytes(raw);
            targets.push((value != i16::MIN).then_some(value));
        }
    }
    if targets.len() != total {
        return Err(TraceDownloadError::IncompleteTargetSnapshot {
            expected: total,
            actual: targets.len(),
        });
    }
    Ok(targets)
}

/// Encode a 10-byte `KEEL\x02\x08` trace resume request.
#[must_use]
pub fn encode_resume_request(id: u32) -> [u8; 10] {
    TraceResumeRequest { id }.to_wire_bytes()
}

/// Validate a 64-byte `KEEL\x02\x08` trace resume acknowledgment against `expected_id`.
///
/// # Errors
///
/// Returns [`ProtocolDecodeError`] if the reply length, prefix, reserved bytes, or
/// echoed snapshot ID do not match `expected_id`.
pub fn validate_resume_ack(ack: &[u8], expected_id: u32) -> Result<(), ProtocolDecodeError> {
    if ack.len() != TraceResumeReply::WIRE_LEN {
        return Err(ProtocolDecodeError::TraceResumeAckLength { actual: ack.len() });
    }
    let Some(reply) = TraceResumeReply::decode(ack) else {
        return Err(ProtocolDecodeError::TraceResumeAckPrefix);
    };
    if reply.reserved_head != [0; 2] || reply.reserved_tail != [0; 52] {
        return Err(ProtocolDecodeError::TraceResumeAckReserved);
    }
    if reply.id != expected_id {
        return Err(ProtocolDecodeError::TraceResumeAckIdMismatch {
            expected: expected_id,
            actual: reply.id,
        });
    }
    Ok(())
}

/// Download and validate a complete frozen trace snapshot before writing or resuming.
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if the transport fails, any summary/page reply is malformed,
/// `header.offset != 0`, or any subsequent page mismatches snapshot ID, row count,
/// stop flags, or offset progression.
pub fn download_trace_snapshot(
    exchange: &mut impl KeelExchange,
) -> Result<TraceSnapshot, TraceDownloadError> {
    let summary_bytes = exchange.exchange(&empty_request(EmptyRequest::TraceSummary))?;
    let header = decode_trace_summary_reply(&summary_bytes)?;
    if header.offset != 0 {
        return Err(ProtocolDecodeError::TraceSummaryOffsetMismatch {
            actual: header.offset,
        }
        .into());
    }

    let total = usize::from(header.row_count);
    let mut rows = Vec::with_capacity(total);

    for index in (0..total).step_by(SUMMARY_PAGE_ROWS) {
        let offset = page_offset(index)?;
        let page = if index == 0 {
            header
        } else {
            let req = encode_page_request(header.id, offset);
            let reply = exchange.exchange(&req)?;
            decode_trace_summary_reply(&reply)?
        };

        let expected = PageIdentity {
            id: header.id,
            row_count: header.row_count,
            stopped: header.stopped,
            stop: header.stop,
            offset,
        };
        let actual = PageIdentity {
            id: page.id,
            row_count: page.row_count,
            stopped: page.stopped,
            stop: page.stop,
            offset: page.offset,
        };
        if actual != expected {
            return Err(ProtocolDecodeError::TracePageMismatch.into());
        }

        let valid_in_page = total.saturating_sub(index).min(SUMMARY_PAGE_ROWS);
        for raw in page.rows.as_chunks::<24>().0.iter().take(valid_in_page) {
            rows.push(decode_trace_row(raw)?);
        }
    }

    if rows.len() != total {
        return Err(TraceDownloadError::IncompleteTraceSnapshot {
            expected: total,
            actual: rows.len(),
        });
    }

    Ok(TraceSnapshot {
        id: header.id,
        stop: TraceStopState::from_wire(header.stopped, header.stop),
        rows,
    })
}

/// Acknowledge a downloaded snapshot ID to resume passive capture (`KEEL\x02\x08`).
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if the transport fails or the resume ACK does not match `id`.
pub fn resume_trace(exchange: &mut impl KeelExchange, id: u32) -> Result<(), TraceDownloadError> {
    let req = encode_resume_request(id);
    let ack = exchange.exchange(&req)?;
    validate_resume_ack(&ack, id)?;
    Ok(())
}

/// Write a validated [`TraceSnapshot`] to any [`std::io::Write`] sink using canonical CSV columns.
///
/// # Errors
///
/// Returns [`TraceError`] if float fields are non-finite or writing/flushing fails.
pub fn write_trace_csv(
    out: &mut impl std::io::Write,
    snapshot: &TraceSnapshot,
) -> Result<(), TraceError> {
    write_shared_trace_csv(out, snapshot)
}

/// Write a validated [`TraceSnapshot`] to `path` on disk.
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if the file cannot be created or written.
pub fn write_trace_csv_file(
    path: &Path,
    snapshot: &TraceSnapshot,
) -> Result<(), TraceDownloadError> {
    write_csv_file(path, false, |out| write_trace_csv(out, snapshot))
}

/// Download and validate the full trace snapshot, write it to `path`, and only then
/// send `KEEL\x02\x08` resume if `resume` is true.
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if snapshot download/validation, file writing, or resume ACK
/// validation fails.
pub fn download_and_save_trace(
    exchange: &mut impl KeelExchange,
    path: &Path,
    resume: bool,
) -> Result<TraceSnapshot, TraceDownloadError> {
    let snapshot = download_trace_snapshot(exchange)?;
    write_trace_csv_file(path, &snapshot)?;
    if resume {
        resume_trace(exchange, snapshot.id)?;
    }
    Ok(snapshot)
}

/// Download, align and save; resume is sent only after the aligned file is durable.
///
/// # Errors
///
/// Returns [`TraceDownloadError`] if trace/target download, alignment, writing, syncing, or
/// resume fails.
pub fn download_and_save_aligned_trace(
    exchange: &mut impl KeelExchange,
    path: &Path,
    resume: bool,
) -> Result<TraceSnapshot, TraceDownloadError> {
    let mut snapshot = download_trace_snapshot(exchange)?;
    let targets = download_targets(exchange, &snapshot)?;
    align_trace_snapshot(&mut snapshot, &targets)?;
    write_csv_file(path, true, |out| write_aligned_trace_csv(out, &snapshot))?;
    if resume {
        resume_trace(exchange, snapshot.id)?;
    }
    Ok(snapshot)
}
