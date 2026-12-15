//! Consolidated Keel trace snapshot decoder and CSV exporter.
//!
//! Decodes `KEEL\x02\x06` / `KEEL\x02\x07` snapshots via `keel_protocol` wire
//! definitions using the exact fixed-point scales emitted by `crates/keel/src/trace.rs`.

use std::io::Write;
use std::path::Path;

use keel_protocol::{KeelRequest, TracePageHeader, TraceRow as WireTraceRow, TraceSummaryReply};

use crate::protocol::{DecodeError, KeelExchange, empty_request};

const PITCH_COUNTS_PER_RAD: f32 = 10_000.0;
const RATE_COUNTS_PER_RAD_S: f32 = 1_000.0;
const SPEED_COUNTS_PER_MPS: f32 = 1_000.0;
const CURRENT_COUNTS_PER_AMP: f32 = 200.0;
const ADC_COUNTS_PER_VOLT: f32 = 1_000.0;
const MICROS_PER_SECOND: f32 = 1_000_000.0;

/// One decoded 24-byte Keel trace row in physical SI/VESC units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DecodedTraceRow {
    /// Acquisition timestamp in 10 kHz system ticks.
    pub time_ticks: u32,
    /// Sample period in seconds.
    pub dt_s: f32,
    /// Age of previous issued command in ticks, or `None` when absent (`u16::MAX`).
    pub cmd_age_ticks: Option<u16>,
    /// Pitch angle in radians.
    pub pitch_rad: f32,
    /// Pitch angular rate in rad/s.
    pub rate_rad_s: f32,
    /// Wheel linear speed in m/s.
    pub speed_mps: f32,
    /// Electrical RPM.
    pub erpm: f32,
    /// Measured motor phase current in amps.
    pub iq_a: f32,
    /// Previous issued motor current command in amps.
    pub cmd_a: f32,
    /// Left footpad ADC voltage in volts.
    pub adc0_v: f32,
    /// Right footpad ADC voltage in volts.
    pub adc1_v: f32,
}

/// Complete, validated Keel trace snapshot downloaded from firmware.
#[derive(Clone, Debug, PartialEq)]
pub struct TraceSnapshot {
    /// Snapshot identifier assigned by firmware when frozen.
    pub id: u32,
    /// Total number of rows in the snapshot.
    pub count: usize,
    /// Whether the snapshot was frozen due to a stop condition.
    pub stopped: bool,
    /// Firmware stop code, or `0` when passive.
    pub stop_reason: u8,
    /// Decoded trace rows ordered oldest-first.
    pub rows: Vec<DecodedTraceRow>,
}

/// Decode one 24-byte `keel_protocol::TraceRow` using exact firmware quantization scales.
///
/// # Errors
///
/// Returns [`DecodeError`] when `bytes.len() != TraceRow::WIRE_LEN`.
pub fn decode_trace_row(bytes: &[u8]) -> Result<DecodedTraceRow, DecodeError> {
    let row = WireTraceRow::decode(bytes)
        .ok_or_else(|| DecodeError::new("invalid Keel trace row length"))?;
    Ok(DecodedTraceRow {
        time_ticks: row.time_ticks,
        dt_s: f32::from(row.period_us) / MICROS_PER_SECOND,
        cmd_age_ticks: (row.command_age_ticks != u16::MAX).then_some(row.command_age_ticks),
        pitch_rad: f32::from(row.pitch) / PITCH_COUNTS_PER_RAD,
        rate_rad_s: f32::from(row.rate) / RATE_COUNTS_PER_RAD_S,
        speed_mps: f32::from(row.speed) / SPEED_COUNTS_PER_MPS,
        erpm: f32::from(row.erpm),
        iq_a: f32::from(row.iq) / CURRENT_COUNTS_PER_AMP,
        cmd_a: f32::from(row.amps) / CURRENT_COUNTS_PER_AMP,
        adc0_v: f32::from(row.adc0) / ADC_COUNTS_PER_VOLT,
        adc1_v: f32::from(row.adc1) / ADC_COUNTS_PER_VOLT,
    })
}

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
            rows.push(decode_trace_row(raw)?);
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

/// Write a validated [`TraceSnapshot`] to any [`Write`] sink using canonical CSV columns.
///
/// # Errors
///
/// Returns an error if writing or flushing fails.
pub fn write_trace_csv(out: &mut impl Write, snapshot: &TraceSnapshot) -> Result<(), String> {
    writeln!(
        out,
        "# snapshot_id={} count={} stop_stage={} stop_reason={}",
        snapshot.id, snapshot.count, snapshot.stopped, snapshot.stop_reason
    )
    .map_err(|e| e.to_string())?;
    writeln!(
        out,
        "time_ticks,dt_s,cmd_age_ticks,pitch_rad,rate_rad_s,speed_mps,erpm,iq_a,cmd_a,adc0_v,adc1_v"
    )
    .map_err(|e| e.to_string())?;
    for row in &snapshot.rows {
        writeln!(
            out,
            "{},{:.6},{},{:.6},{:.6},{:.6},{:.3},{:.3},{:.3},{:.3},{:.3}",
            row.time_ticks,
            row.dt_s,
            row.cmd_age_ticks.map_or(String::new(), |v| v.to_string()),
            row.pitch_rad,
            row.rate_rad_s,
            row.speed_mps,
            row.erpm,
            row.iq_a,
            row.cmd_a,
            row.adc0_v,
            row.adc1_v
        )
        .map_err(|e| e.to_string())?;
    }
    out.flush().map_err(|e| e.to_string())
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
