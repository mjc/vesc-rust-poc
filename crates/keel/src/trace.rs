//! Fixed storage allocated once at package start. The IMU producer never waits
//! on BLE. Only frozen, disarmed captures can be paged out, oldest row first.
use super::wire::{TraceRow, TraceSummaryReply};
use super::{Current, PackageStartError, Reading, SystemInstant};
use alloc::vec::Vec;
use keel_core::lifecycle::RollingLimit;
use keel_protocol::TraceTargetsReply;
use vesc_protocol::buffer::saturating_trunc_f32_to_i16 as quantize;
use vescpkg_rs::{Angle, FirmwareDataRecorderBuffer, FixedRecordRing, FixedRecordStorage};

const CAPACITY: usize = (448 * 24) / ROW_BYTES;
const RUNDOWN_DENSE_SAMPLES: usize = 12;
const RUNDOWN_INTERVAL_TICKS: u32 = 200;

fn quantize_nearest(value: f32) -> i16 {
    if value.is_finite() {
        quantize(value + 0.5_f32.copysign(value))
    } else {
        quantize(value)
    }
}

fn copy_into(dst: &mut [u8], src: &[u8]) {
    for (out, &byte) in dst.iter_mut().zip(src) {
        *out = byte;
    }
}

fn encode_row(
    packed: &mut [u8; ROW_BYTES],
    reading: Reading,
    previous: Option<(SystemInstant, Current)>,
    target: TraceTarget,
) -> bool {
    let sample = reading.frame.sample;
    let time = reading.frame.acquired;
    let max_age = u16::MAX.saturating_sub(1);
    let (age, amps, valid_age) =
        previous.map_or((u16::MAX, Current::ZERO, false), |(issued, amps)| {
            let age_ticks = time.wrapping_duration_since(issued).as_ticks();
            (
                u16::try_from(age_ticks).unwrap_or(max_age).min(max_age),
                amps,
                age_ticks < u32::from(max_age),
            )
        });
    let target = match target {
        TraceTarget::Brake => keel_protocol::TRACE_BRAKE_6A,
        TraceTarget::Park => keel_protocol::TRACE_PARK_ZERO_DUTY,
        TraceTarget::Pitch(value) if valid_age => {
            let pitch = value.as_radians() * 10_000.;
            if pitch.is_finite() {
                let quantized = quantize_nearest(pitch);
                if quantized == keel_protocol::TRACE_BRAKE_6A
                    || quantized == keel_protocol::TRACE_PARK_ZERO_DUTY
                {
                    i16::MIN
                } else {
                    quantized
                }
            } else {
                i16::MIN
            }
        }
        TraceTarget::Absent | TraceTarget::Pitch(_) => i16::MIN,
    };
    let row = TraceRow {
        time_ticks: time.as_ticks(),
        period_us: quantize(sample.dt.as_seconds() * 1e6),
        command_age_ticks: age,
        pitch: quantize_nearest(sample.pitch.as_radians() * 10_000.),
        rate: quantize_nearest(sample.rate.as_radians_per_second() * 1_000.),
        speed: quantize(sample.speed.as_meters_per_second() * 1_000.),
        erpm: quantize(reading.erpm.as_revolutions_per_minute()),
        iq: quantize(sample.iq.as_amps() * 200.),
        amps: quantize(amps.as_amps() * 200.),
        adc0: quantize(reading.adc[0].as_volts() * 1000.),
        adc1: quantize(reading.adc[1].as_volts() * 1000.),
    };
    if row.encode(&mut packed[..LEGACY_ROW_BYTES]).is_none() {
        return false;
    }
    copy_into(&mut packed[LEGACY_ROW_BYTES..], &target.to_le_bytes());
    true
}

enum Storage {
    Heap(Vec<u8>),
    Recorder(FirmwareDataRecorderBuffer),
}

impl FixedRecordStorage for Storage {
    fn len(&self) -> usize {
        match self {
            Self::Heap(bytes) => bytes.len(),
            Self::Recorder(buffer) => (buffer.len() / ROW_BYTES)
                .min(usize::from(u16::MAX))
                .saturating_mul(ROW_BYTES),
        }
    }

    fn write(&mut self, offset: usize, row: &[u8]) -> bool {
        match self {
            Self::Heap(bytes) => offset
                .checked_add(row.len())
                .and_then(|end| bytes.get_mut(offset..end))
                .is_some_and(|target| {
                    copy_into(target, row);
                    true
                }),
            Self::Recorder(buffer) => buffer.write(offset, row),
        }
    }

    fn read(&self, offset: usize, row: &mut [u8]) -> bool {
        match self {
            Self::Heap(bytes) => offset
                .checked_add(row.len())
                .and_then(|end| bytes.get(offset..end))
                .is_some_and(|source| {
                    copy_into(row, source);
                    true
                }),
            Self::Recorder(buffer) => buffer.read(offset, row),
        }
    }
}

const ROW_BYTES: usize = 26;
const LEGACY_ROW_BYTES: usize = 24;

pub(crate) const fn limit_code(reason: RollingLimit) -> u8 {
    match reason {
        RollingLimit::Invalid => keel_protocol::StopReason::Invalid.id(),
        RollingLimit::Firmware => keel_protocol::StopReason::Firmware.id(),
        RollingLimit::OutputDisabled => keel_protocol::StopReason::OutputDisabled.id(),
        RollingLimit::Calibration => keel_protocol::StopReason::Calibration.id(),
        RollingLimit::ImuInitializing => keel_protocol::StopReason::ImuInitializing.id(),
        RollingLimit::Traction => keel_protocol::StopReason::Traction.id(),
        RollingLimit::UnderVoltage => keel_protocol::StopReason::UnderVoltage.id(),
        RollingLimit::OverVoltage => keel_protocol::StopReason::OverVoltage.id(),
        RollingLimit::MotorTemperature => keel_protocol::StopReason::MotorTemperature.id(),
        RollingLimit::FetTemperature => keel_protocol::StopReason::FetTemperature.id(),
        RollingLimit::Supply => keel_protocol::StopReason::Supply.id(),
        RollingLimit::Duty => keel_protocol::StopReason::Duty.id(),
        RollingLimit::Unloaded => keel_protocol::StopReason::Unloaded.id(),
        RollingLimit::Bounds => keel_protocol::StopReason::Bounds.id(),
        RollingLimit::RequestedCurrent => keel_protocol::StopReason::RequestedCurrent.id(),
        RollingLimit::HandtestCurrent => keel_protocol::StopReason::HandtestCurrent.id(),
        RollingLimit::BrakeAuthority => keel_protocol::StopReason::BrakeAuthority.id(),
        RollingLimit::Bms => keel_protocol::StopReason::Bms.id(),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum TraceRequest {
    Summary,
    Page { id: u32, start: u16, count: u8 },
    Resume { id: u32 },
    Targets { id: u32, offset: u16 },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum CaptureState {
    #[default]
    Capturing,
    Frozen {
        id: u32,
        stop: Option<u8>,
        terminal: TerminalSlot,
    },
    Rundown {
        stop: u8,
        rows: usize,
        limit: usize,
        last_time: Option<SystemInstant>,
        last_target: Option<u8>,
    },
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum TerminalSlot {
    #[default]
    Closed,
    InFlight,
}

pub(super) struct Trace {
    records: Option<FixedRecordRing<Storage, ROW_BYTES>>,
    state: CaptureState,
    pending_terminal: [u8; ROW_BYTES],
    pending_valid: bool,
    next_id: u32,
}

impl Default for Trace {
    fn default() -> Self {
        Self {
            records: None,
            state: CaptureState::Capturing,
            pending_terminal: [0; ROW_BYTES],
            pending_valid: false,
            next_id: 0,
        }
    }
}

impl Trace {
    #[cfg(test)]
    pub fn new() -> Result<Self, PackageStartError> {
        Self::new_with_recorder(None)
    }

    #[cfg(test)]
    pub(super) fn new_with_recorder(
        recorder: Option<FirmwareDataRecorderBuffer>,
    ) -> Result<Self, PackageStartError> {
        let mut trace = Self::default();
        trace.attach_recorder(recorder)?;
        Ok(trace)
    }

    pub(super) fn attach_recorder(
        &mut self,
        recorder: Option<FirmwareDataRecorderBuffer>,
    ) -> Result<(), PackageStartError> {
        match recorder {
            Some(buffer) if buffer.len() >= ROW_BYTES => {
                self.records = Some(FixedRecordRing::new(Storage::Recorder(buffer)));
            }
            other => {
                drop(other);
                let storage_bytes = CAPACITY.saturating_mul(ROW_BYTES);
                let mut rows = Vec::new();
                rows.try_reserve_exact(storage_bytes)
                    .map_err(|_| PackageStartError::AllocationFailed)?;
                rows.resize(storage_bytes, 0);
                self.records = Some(FixedRecordRing::new(Storage::Heap(rows)));
            }
        }
        self.reset();
        Ok(())
    }

    pub fn reset(&mut self) {
        if let Some(records) = self.records.as_mut() {
            records.clear();
        }
        self.state = CaptureState::Capturing;
        self.pending_valid = false;
    }

    pub fn frozen(&self) -> bool {
        match self.state {
            CaptureState::Frozen { .. } => true,
            CaptureState::Capturing | CaptureState::Rundown { .. } => false,
        }
    }

    pub(super) fn begin_rundown(&mut self, stop: u8) {
        if self.records.is_some() && self.state == CaptureState::Capturing {
            self.state = CaptureState::Rundown {
                stop,
                rows: 0,
                limit: self
                    .records
                    .as_ref()
                    .map_or(0, |records| records.capacity() / 3),
                last_time: None,
                last_target: None,
            };
        }
    }

    pub(super) fn close_rundown(&mut self) {
        let CaptureState::Rundown { stop, .. } = self.state else {
            return;
        };
        self.freeze(Some(stop));
    }

    pub fn freeze(&mut self, stop: Option<u8>) {
        let stop = match self.state {
            CaptureState::Frozen { .. } => return,
            CaptureState::Rundown { stop, .. } => Some(stop),
            CaptureState::Capturing => stop,
        };
        if self.records.is_none() {
            return;
        }
        self.next_id = self.next_id.wrapping_add(1);
        self.state = CaptureState::Frozen {
            id: self.next_id,
            stop,
            terminal: TerminalSlot::InFlight,
        };
    }

    #[cfg(test)]
    pub fn record(&mut self, reading: Reading, previous: Option<(SystemInstant, Current)>) {
        if !self.frozen() {
            self.record_with_reference(reading, previous, TraceTarget::Absent);
        }
    }

    #[cfg(test)]
    pub fn record_with_target(
        &mut self,
        reading: Reading,
        previous: Option<(SystemInstant, Current)>,
        target: Option<Angle>,
    ) {
        let reference = target.map_or(TraceTarget::Absent, TraceTarget::Pitch);
        if !self.frozen() {
            self.record_with_reference(reading, previous, reference);
        }
    }

    pub(super) fn record_with_reference(
        &mut self,
        reading: Reading,
        previous: Option<(SystemInstant, Current)>,
        target: TraceTarget,
    ) {
        if self.records.is_none() {
            return;
        }
        let time = reading.frame.acquired;
        let transition_tag = target.transition_tag();
        if !encode_row(&mut self.pending_terminal, reading, previous, target) {
            return;
        }
        match &mut self.state {
            CaptureState::Capturing => {
                if let Some(records) = self.records.as_mut() {
                    let _ = records.push(&self.pending_terminal);
                }
            }
            CaptureState::Frozen { terminal, .. } => {
                if *terminal == TerminalSlot::InFlight {
                    if let Some(records) = self.records.as_mut() {
                        let _ = records.push(&self.pending_terminal);
                    }
                    self.pending_valid = false;
                    *terminal = TerminalSlot::Closed;
                }
            }
            CaptureState::Rundown {
                rows,
                limit,
                last_time,
                last_target,
                ..
            } => {
                let transition = last_target.is_some_and(|last| last != transition_tag);
                let due = *rows < RUNDOWN_DENSE_SAMPLES
                    || last_time.is_none_or(|last| {
                        time.wrapping_duration_since(last).as_ticks() >= RUNDOWN_INTERVAL_TICKS
                    });
                if (transition && *rows < limit.saturating_sub(2))
                    || (due && *rows < limit.saturating_sub(3))
                {
                    if let Some(records) = self.records.as_mut() {
                        let _ = records.push(&self.pending_terminal);
                    }
                    *rows = rows.saturating_add(1);
                    *last_time = Some(time);
                    *last_target = Some(transition_tag);
                    self.pending_valid = false;
                } else if *rows < limit.saturating_sub(1) {
                    self.pending_valid = true;
                }
            }
        }
    }

    // 06 freezes a passive snapshot or returns the existing stop. 07 reads
    // two rows. 08 resumes passive capture only for the specified snapshot.
    pub(super) fn packet(&mut self, request: TraceRequest) -> Option<[u8; 64]> {
        if self.frozen() {
            self.flush_pending_terminal();
        }
        let (index, row_count) = match request {
            TraceRequest::Summary => {
                self.freeze(None);
                self.flush_pending_terminal();
                (0, 2)
            }
            TraceRequest::Page { id, start, count } if self.frozen_id() == Some(id) => {
                if usize::from(start) >= self.records.as_ref()?.len() {
                    return None;
                }
                (start, usize::from(count))
            }
            TraceRequest::Resume { id } if self.frozen_id() == Some(id) => {
                self.reset();
                let mut ack = [0; 64];
                copy_into(&mut ack, b"KEEL\x02\x08");
                if let Some(id_slot) = ack.get_mut(8..) {
                    copy_into(id_slot, &id.to_le_bytes());
                }
                return Some(ack);
            }
            TraceRequest::Targets { id, offset } if self.frozen_id() == Some(id) => {
                let records = self.records.as_ref()?;
                if usize::from(offset) >= records.len() {
                    return None;
                }
                let CaptureState::Frozen { id, stop, .. } = self.state else {
                    return None;
                };
                let mut rows = [0u8; 48];
                for slot in rows.chunks_exact_mut(2) {
                    copy_into(slot, &i16::MIN.to_le_bytes());
                }
                for (i, chunk) in (usize::from(offset)..records.len())
                    .take(24)
                    .zip(rows.chunks_exact_mut(2))
                {
                    let mut packed = [0u8; ROW_BYTES];
                    if !records.read_into(i, &mut packed) {
                        return None;
                    }
                    copy_into(chunk, &packed[LEGACY_ROW_BYTES..]);
                }
                let reply = TraceTargetsReply {
                    stopped: stop.is_some(),
                    stop: stop.unwrap_or(0),
                    id,
                    row_count: u16::try_from(records.len()).ok()?,
                    offset,
                    rows,
                };
                let mut out = [0; 64];
                reply.encode(&mut out)?;
                return Some(out);
            }
            _ => return None,
        };
        let records = self.records.as_ref()?;
        let mut rows = [0; 48];
        for (i, chunk) in (usize::from(index)..records.len())
            .take(row_count)
            .zip(rows.chunks_exact_mut(LEGACY_ROW_BYTES))
        {
            let mut packed = [0u8; ROW_BYTES];
            if !records.read_into(i, &mut packed) {
                return None;
            }
            copy_into(chunk, &packed[..LEGACY_ROW_BYTES]);
        }
        let CaptureState::Frozen { id, stop, .. } = self.state else {
            return None;
        };
        let reply = TraceSummaryReply {
            stopped: stop.is_some(),
            stop: stop.unwrap_or(0),
            id,
            row_count: u16::try_from(records.len()).ok()?,
            offset: index,
            rows,
        };
        let mut out = [0; 64];
        reply.encode(&mut out)?;
        Some(out)
    }

    fn frozen_id(&self) -> Option<u32> {
        match self.state {
            CaptureState::Frozen { id, .. } => Some(id),
            CaptureState::Capturing | CaptureState::Rundown { .. } => None,
        }
    }

    fn flush_pending_terminal(&mut self) {
        if self.pending_valid {
            if let Some(records) = self.records.as_mut() {
                let _ = records.push(&self.pending_terminal);
            }
            self.pending_valid = false;
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum TraceTarget {
    Absent,
    Pitch(Angle),
    Brake,
    Park,
}

impl TraceTarget {
    const fn transition_tag(self) -> u8 {
        match self {
            Self::Brake => 1,
            Self::Park => 2,
            Self::Absent | Self::Pitch(_) => 0,
        }
    }
}

#[cfg(test)]
mod limit_code_tests {
    use super::*;

    #[test]
    fn specific_limits_map_to_the_protocol_trace_codes() {
        for (limit, expected) in [
            (RollingLimit::Invalid, keel_protocol::StopReason::Invalid),
            (RollingLimit::Firmware, keel_protocol::StopReason::Firmware),
            (
                RollingLimit::OutputDisabled,
                keel_protocol::StopReason::OutputDisabled,
            ),
            (
                RollingLimit::Calibration,
                keel_protocol::StopReason::Calibration,
            ),
            (
                RollingLimit::ImuInitializing,
                keel_protocol::StopReason::ImuInitializing,
            ),
            (RollingLimit::Traction, keel_protocol::StopReason::Traction),
            (
                RollingLimit::UnderVoltage,
                keel_protocol::StopReason::UnderVoltage,
            ),
            (
                RollingLimit::OverVoltage,
                keel_protocol::StopReason::OverVoltage,
            ),
            (
                RollingLimit::MotorTemperature,
                keel_protocol::StopReason::MotorTemperature,
            ),
            (
                RollingLimit::FetTemperature,
                keel_protocol::StopReason::FetTemperature,
            ),
            (RollingLimit::Supply, keel_protocol::StopReason::Supply),
            (RollingLimit::Unloaded, keel_protocol::StopReason::Unloaded),
            (RollingLimit::Bounds, keel_protocol::StopReason::Bounds),
            (
                RollingLimit::RequestedCurrent,
                keel_protocol::StopReason::RequestedCurrent,
            ),
            (
                RollingLimit::HandtestCurrent,
                keel_protocol::StopReason::HandtestCurrent,
            ),
            (
                RollingLimit::BrakeAuthority,
                keel_protocol::StopReason::BrakeAuthority,
            ),
            (RollingLimit::Bms, keel_protocol::StopReason::Bms),
        ] {
            assert_eq!(limit_code(limit), expected.id());
        }
    }

    #[test]
    #[expect(
        clippy::too_many_lines,
        reason = "Keep the complete protocol-to-label mapping in one focused assertion"
    )]
    fn rolling_limit_labels_match_protocol_stop_reason_names() {
        for (limit, reason, label, protocol_name) in [
            (
                RollingLimit::Invalid,
                keel_protocol::StopReason::Invalid,
                b"invalid".as_slice(),
                "invalid",
            ),
            (
                RollingLimit::Firmware,
                keel_protocol::StopReason::Firmware,
                b"firmware".as_slice(),
                "firmware",
            ),
            (
                RollingLimit::OutputDisabled,
                keel_protocol::StopReason::OutputDisabled,
                b"output_disabled".as_slice(),
                "output_disabled",
            ),
            (
                RollingLimit::Calibration,
                keel_protocol::StopReason::Calibration,
                b"calibration".as_slice(),
                "calibration",
            ),
            (
                RollingLimit::ImuInitializing,
                keel_protocol::StopReason::ImuInitializing,
                b"imu_initializing".as_slice(),
                "imu_initializing",
            ),
            (
                RollingLimit::Traction,
                keel_protocol::StopReason::Traction,
                b"traction".as_slice(),
                "traction",
            ),
            (
                RollingLimit::UnderVoltage,
                keel_protocol::StopReason::UnderVoltage,
                b"under_voltage".as_slice(),
                "under_voltage",
            ),
            (
                RollingLimit::OverVoltage,
                keel_protocol::StopReason::OverVoltage,
                b"over_voltage".as_slice(),
                "over_voltage",
            ),
            (
                RollingLimit::MotorTemperature,
                keel_protocol::StopReason::MotorTemperature,
                b"motor_temp".as_slice(),
                "motor_temperature",
            ),
            (
                RollingLimit::FetTemperature,
                keel_protocol::StopReason::FetTemperature,
                b"fet_temp".as_slice(),
                "fet_temperature",
            ),
            (
                RollingLimit::Supply,
                keel_protocol::StopReason::Supply,
                b"supply".as_slice(),
                "supply",
            ),
            (
                RollingLimit::Bounds,
                keel_protocol::StopReason::Bounds,
                b"bounds".as_slice(),
                "bounds",
            ),
            (
                RollingLimit::RequestedCurrent,
                keel_protocol::StopReason::RequestedCurrent,
                b"requested_current".as_slice(),
                "requested_current",
            ),
            (
                RollingLimit::HandtestCurrent,
                keel_protocol::StopReason::HandtestCurrent,
                b"handtest_current".as_slice(),
                "handtest_current",
            ),
            (
                RollingLimit::BrakeAuthority,
                keel_protocol::StopReason::BrakeAuthority,
                b"brake_authority".as_slice(),
                "brake_authority",
            ),
            (
                RollingLimit::Bms,
                keel_protocol::StopReason::Bms,
                b"bms".as_slice(),
                "bms",
            ),
            (
                RollingLimit::Unloaded,
                keel_protocol::StopReason::Unloaded,
                b"unloaded".as_slice(),
                "unloaded",
            ),
            (
                RollingLimit::Duty,
                keel_protocol::StopReason::Duty,
                b"duty".as_slice(),
                "duty",
            ),
        ] {
            assert_eq!(limit.name(), label);
            assert_eq!(reason.as_str(), protocol_name);
            assert_eq!(limit_code(limit), reason.id());
        }
    }
}
