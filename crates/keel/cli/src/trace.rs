//! Consolidated Keel trace snapshot decoder and CSV exporter.
//!
//! Decodes `KEEL\x02\x06` / `KEEL\x02\x07` snapshots via `keel_protocol` wire
//! definitions using the exact fixed-point scales emitted by `crates/keel/src/trace.rs`.

use std::path::Path;

use keel_protocol::{
    KeelRequest, TracePageHeader, TraceSummaryReply, TraceTargetsHeader, TraceTargetsReply,
};
pub use keel_trace::{DecodedTraceRow, TraceSnapshot, decode_trace_row};
use keel_trace::{
    align_trace_snapshot, write_aligned_trace_csv, write_trace_csv as write_shared_trace_csv,
};

use crate::protocol::{DecodeError, KeelExchange, empty_request};

/// Decode and validate a 64-byte trace summary or page reply (`KEEL\x02\x06`).
///
/// # Errors
///
/// Returns [`DecodeError`] if the length, prefix, or boolean field is invalid.
pub fn decode_trace_summary_reply(bytes: &[u8]) -> Result<TraceSummaryReply, DecodeError> {
    TraceSummaryReply::decode(bytes)
        .ok_or_else(|| DecodeError::new("invalid Keel trace summary or page reply"))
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

/// Download aligned targets for the validated v2 snapshot.
///
/// # Errors
///
/// Returns an error if a page times out, is malformed, or has mismatched snapshot metadata.
pub fn download_targets(
    exchange: &mut impl KeelExchange,
    snapshot: &TraceSnapshot,
) -> Result<Vec<Option<i16>>, String> {
    let mut targets = Vec::with_capacity(snapshot.count);
    for index in (0..snapshot.count).step_by(24) {
        let offset =
            u16::try_from(index).map_err(|_| "Keel target row offset overflowed u16".to_owned())?;
        let request = encode_targets_request(snapshot.id, offset);
        let bytes = exchange.exchange(&request).map_err(|error| format!("--aligned requires newer firmware with KEEL v2 target pages; retry without --aligned for a plain trace export ({error})"))?;
        let page = TraceTargetsReply::decode(&bytes).ok_or_else(|| "--aligned requires newer firmware with KEEL v2 action 14 target pages; retry without --aligned for a plain trace export".to_owned())?;
        if page.id != snapshot.id
            || usize::from(page.row_count) != snapshot.count
            || page.offset != offset
            || page.stopped != snapshot.stopped
            || page.stop != snapshot.stop_reason
        {
            return Err("stale or out-of-order Keel target page".to_owned());
        }
        let valid = snapshot.count.saturating_sub(index).min(24);
        for raw in page.rows.chunks_exact(2).take(valid) {
            let value = i16::from_le_bytes([raw[0], raw[1]]);
            targets.push((value != i16::MIN).then_some(value));
        }
    }
    if targets.len() != snapshot.count {
        return Err("incomplete Keel target snapshot".to_owned());
    }
    Ok(targets)
}

/// Encode a 10-byte `KEEL\x02\x08` trace resume request.
#[must_use]
pub fn encode_resume_request(id: u32) -> [u8; 10] {
    let mut body = [0; 49];
    body[..4].copy_from_slice(&id.to_le_bytes());
    let bytes = KeelRequest { action: 8, body }.to_wire_bytes();
    [
        bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7], bytes[8],
        bytes[9],
    ]
}

/// Validate a 64-byte `KEEL\x02\x08` trace resume acknowledgment against `expected_id`.
///
/// # Errors
///
/// Returns [`DecodeError`] if the reply length, prefix, reserved bytes, or
/// echoed snapshot ID do not match `expected_id`.
pub fn validate_resume_ack(ack: &[u8], expected_id: u32) -> Result<(), DecodeError> {
    if ack.len() != 64 {
        return Err(DecodeError::new("invalid Keel trace resume reply length"));
    }
    if ack[..6] != *b"KEEL\x02\x08" {
        return Err(DecodeError::new("invalid Keel trace resume reply prefix"));
    }
    if ack[6..8] != [0, 0] || ack[12..] != [0; 52] {
        return Err(DecodeError::new(
            "invalid Keel trace resume reply reserved bytes",
        ));
    }
    if ack[8..12] != expected_id.to_le_bytes() {
        return Err(DecodeError::new(
            "Keel trace resume acknowledgment snapshot ID mismatch",
        ));
    }
    Ok(())
}

/// Download and validate a complete frozen trace snapshot before writing or resuming.
///
/// # Errors
///
/// Returns an error if the transport fails, any summary/page reply is malformed,
/// `header.offset != 0`, or any subsequent page mismatches snapshot ID, row count,
/// stop flags, or offset progression.
pub fn download_trace_snapshot(exchange: &mut impl KeelExchange) -> Result<TraceSnapshot, String> {
    let summary_bytes = exchange.exchange(&empty_request(6))?;
    let header = decode_trace_summary_reply(&summary_bytes)?;
    if header.offset != 0 {
        return Err("invalid Keel trace summary offset (expected 0)".to_owned());
    }

    let total = usize::from(header.row_count);
    let mut rows = Vec::with_capacity(total);

    for index in (0..total).step_by(2) {
        let offset =
            u16::try_from(index).map_err(|_| "Keel trace row offset overflowed u16".to_owned())?;
        let page = if index == 0 {
            header
        } else {
            let req = encode_page_request(header.id, offset);
            let reply = exchange.exchange(&req)?;
            decode_trace_summary_reply(&reply)?
        };

        if page.id != header.id
            || page.row_count != header.row_count
            || page.stopped != header.stopped
            || page.stop != header.stop
            || page.offset != offset
        {
            return Err("stale or out-of-order Keel trace page".to_owned());
        }

        let valid_in_page = total.saturating_sub(index).min(2);
        for raw in page.rows.chunks_exact(24).take(valid_in_page) {
            rows.push(decode_trace_row(raw).map_err(|error| error.to_string())?);
        }
    }

    if rows.len() != total {
        return Err("incomplete Keel trace snapshot".to_owned());
    }

    Ok(TraceSnapshot {
        id: header.id,
        count: total,
        stopped: header.stopped,
        stop_reason: header.stop,
        rows,
    })
}

/// Acknowledge a downloaded snapshot ID to resume passive capture (`KEEL\x02\x08`).
///
/// # Errors
///
/// Returns an error if the transport fails or the resume ACK does not match `id`.
pub fn resume_trace(exchange: &mut impl KeelExchange, id: u32) -> Result<(), String> {
    let req = encode_resume_request(id);
    let ack = exchange.exchange(&req)?;
    validate_resume_ack(&ack, id).map_err(String::from)
}

/// Write a validated [`TraceSnapshot`] to any [`std::io::Write`] sink using canonical CSV columns.
///
/// # Errors
///
/// Returns an error if writing or flushing fails.
pub fn write_trace_csv(
    out: &mut impl std::io::Write,
    snapshot: &TraceSnapshot,
) -> Result<(), String> {
    write_shared_trace_csv(out, snapshot).map_err(|error| error.to_string())
}

/// Write a validated [`TraceSnapshot`] to `path` on disk.
///
/// # Errors
///
/// Returns an error if the file cannot be created or written.
pub fn write_trace_csv_file(path: &Path, snapshot: &TraceSnapshot) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = std::io::BufWriter::new(file);
    write_trace_csv(&mut out, snapshot)
}

/// Download and validate the full trace snapshot, write it to `path`, and only then
/// send `KEEL\x02\x08` resume if `resume` is true.
///
/// # Errors
///
/// Returns an error if snapshot download/validation, file writing, or resume ACK
/// validation fails.
pub fn download_and_save_trace(
    exchange: &mut impl KeelExchange,
    path: &Path,
    resume: bool,
) -> Result<TraceSnapshot, String> {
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
/// Returns an error if trace/target download, alignment, writing, syncing, or resume fails.
pub fn download_and_save_aligned_trace(
    exchange: &mut impl KeelExchange,
    path: &Path,
    resume: bool,
) -> Result<TraceSnapshot, String> {
    let mut snapshot = download_trace_snapshot(exchange)?;
    let targets = download_targets(exchange, &snapshot)?;
    align_trace_snapshot(&mut snapshot, &targets).map_err(|error| error.to_string())?;
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = std::io::BufWriter::new(file);
    write_aligned_trace_csv(&mut out, &snapshot).map_err(|e| e.to_string())?;
    out.get_ref()
        .sync_all()
        .map_err(|e| format!("{}: {e}", path.display()))?;
    if resume {
        resume_trace(exchange, snapshot.id)?;
    }
    Ok(snapshot)
}
