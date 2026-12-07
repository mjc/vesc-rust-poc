use core::num::NonZeroU16;

use super::FloatOutBoyPackageState;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyRunState, FloatOutBoyWheelSlipState,
    counted_item_ids_len, realtime_value, write_counted_item_ids,
};
use float_out_boy_protocol::trail_contact::{
    CONTACT_TELEMETRY_SCHEMA_VERSION, ContactFlags, TRAIL_CONTACT_SAMPLE_BYTES,
    TRAIL_CONTACT_TRIGGER_SUBCOMMAND, TrailContactHeaderV1, TrailContactSampleV1,
};
use float_out_boy_protocol::trail_telemetry::{
    DATA_RECORDER_PROFILE_SUBCOMMAND, DataRecorderProfile, TRAIL_TELEMETRY_SCHEMA_VERSION,
    TRAIL_TUNING_SAMPLE_BYTES, TrailTuningFastFields, TrailTuningHeaderV1,
    encode_data_recorder_profile_ack, encode_trail_tuning_sample_with_fast_fields,
};
use vescpkg_rs::{DataRecorder, DataRecorderFlags, SampleRate, TimestampTicks};

const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
pub(in crate::package) const DATA_RESPONSE_CAPACITY: usize = 511;
pub(in crate::package) const DATA_RESPONSE_HEADER_LEN: usize = 6;
const DEFAULT_SAMPLE_RATE_HZ: NonZeroU16 = NonZeroU16::new(620).unwrap();
const CONTACT_SAMPLE_RATE_HZ: NonZeroU16 = NonZeroU16::new(500).unwrap();
const TARGET_RECORDING_SECONDS: u16 = 10;
#[cfg(test)]
const TEST_SAMPLE_CAPACITY: usize = 24;

type DataRecorderStorage = Option<vescpkg_rs::FirmwareDataRecorderBuffer>;

pub(super) type FloatOutBoyDataRecorder = DataRecorder<DataRecorderStorage, SAMPLE_SIZE>;
pub(super) type FloatOutBoyContactDataRecorder =
    DataRecorder<DataRecorderStorage, TRAIL_CONTACT_SAMPLE_BYTES>;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(super) struct ContactRecorderCaptureMeta {
    config_crc32: crate::trail::ConfigCrc32,
    wheel_radius: crate::trail::WheelRadius,
    rho_body: crate::trail::BodyLeverArmM,
    trail_mode: float_out_boy_protocol::trail::TrailMode,
}

impl ContactRecorderCaptureMeta {
    fn matches_signature(&self, other: &Self) -> bool {
        let lhs_rho = self.rho_body.as_array();
        let rhs_rho = other.rho_body.as_array();
        self.config_crc32 == other.config_crc32
            && self.wheel_radius.as_meters().to_bits() == other.wheel_radius.as_meters().to_bits()
            && lhs_rho[0].to_bits() == rhs_rho[0].to_bits()
            && lhs_rho[1].to_bits() == rhs_rho[1].to_bits()
            && lhs_rho[2].to_bits() == rhs_rho[2].to_bits()
    }
}

#[cfg(test)]
pub(super) fn test_data_recorder_buffer() -> vescpkg_rs::FirmwareDataRecorderBuffer {
    vescpkg_rs::FirmwareDataRecorderBuffer::for_test(TEST_SAMPLE_CAPACITY * SAMPLE_SIZE)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum DataRecorderReplySnapshot {
    None,
    ProfileAck(DataRecorderProfile),
    Status {
        capability: u8,
        flags: u8,
        decimation: u8,
        duration: u16,
    },
    Header {
        count: u32,
    },
    TrailTuningHeader(TrailTuningHeaderV1),
    TrailContactHeader(TrailContactHeaderV1),
    Data {
        offset: u32,
        sample_len: usize,
    },
}

impl DataRecorderReplySnapshot {
    pub(in crate::package) fn write_to(
        self,
        response: &mut [u8; DATA_RESPONSE_CAPACITY],
    ) -> Option<usize> {
        match self {
            Self::None => None,
            Self::ProfileAck(profile) => {
                let bytes = encode_data_recorder_profile_ack(profile);
                response.get_mut(..bytes.len())?.copy_from_slice(&bytes);
                Some(bytes.len())
            }
            Self::Status {
                capability,
                flags,
                decimation,
                duration,
            } => {
                let duration = duration.to_be_bytes();
                let bytes = [
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::DataRecordRequest.id(),
                    capability,
                    flags,
                    decimation,
                    duration[0],
                    duration[1],
                ];
                response.get_mut(..bytes.len())?.copy_from_slice(&bytes);
                Some(bytes.len())
            }
            Self::Header { count } => {
                response[..HEADER_RESPONSE_LEN].copy_from_slice(&DATA_RECORD_HEADER_BYTES);
                response[2..6].copy_from_slice(&count.to_be_bytes());
                Some(HEADER_RESPONSE_LEN)
            }
            Self::TrailTuningHeader(header) => header.encode_response_into(response),
            Self::TrailContactHeader(header) => header.encode_response_into(response),
            Self::Data { offset, sample_len } => {
                response[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
                response[1] = FloatOutBoyAppDataCommand::DataRecordData.id();
                response[2..6].copy_from_slice(&offset.to_be_bytes());
                DATA_RESPONSE_HEADER_LEN
                    .checked_add(sample_len)
                    .filter(|length| *length <= response.len())
            }
        }
    }
}

pub(super) const fn default_data_recorder() -> FloatOutBoyDataRecorder {
    DataRecorder::new(None, DEFAULT_SAMPLE_RATE_HZ)
}

pub(super) const fn default_trail_contact_recorder() -> FloatOutBoyContactDataRecorder {
    DataRecorder::new(None, CONTACT_SAMPLE_RATE_HZ)
}

pub(super) const fn default_data_recorder_profile() -> DataRecorderProfile {
    DataRecorderProfile::Compact
}

impl FloatOutBoyPackageState {
    pub(super) fn data_recorder_available_flags(&self) -> DataRecorderFlags {
        match self.data_recorder_profile {
            DataRecorderProfile::Compact | DataRecorderProfile::TrailTuning => {
                self.data_recorder.available_flags()
            }
            DataRecorderProfile::TrailContactInput => self.trail_contact_recorder.available_flags(),
        }
    }

    pub(super) fn data_recorder_has_capability(&self) -> bool {
        match self.data_recorder_profile {
            DataRecorderProfile::Compact | DataRecorderProfile::TrailTuning => {
                self.data_recorder.has_capability()
            }
            DataRecorderProfile::TrailContactInput => self.trail_contact_recorder.has_capability(),
        }
    }

    #[cfg(test)]
    pub(super) fn trail_contact_recorder_len(&self) -> usize {
        self.trail_contact_recorder.records().len()
    }

    pub(crate) fn stop_data_recorder(&mut self) {
        let _ = self.data_recorder.take_storage();
        let _ = self.trail_contact_recorder.take_storage();
        self.trail_contact_trigger_holdoff_remaining_us = None;
        self.trail_contact_capture_meta = None;
    }

    pub(crate) fn initialize_data_recorder(
        &mut self,
        buffer: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) {
        let _ = self.data_recorder.take_storage();
        let _ = self.trail_contact_recorder.take_storage();
        self.trail_contact_trigger_holdoff_remaining_us = None;
        self.trail_contact_capture_meta = None;
        match self.data_recorder_profile {
            DataRecorderProfile::Compact | DataRecorderProfile::TrailTuning => {
                self.data_recorder.initialize(
                    buffer.filter(|buffer| buffer.len() >= SAMPLE_SIZE),
                    TARGET_RECORDING_SECONDS,
                );
            }
            DataRecorderProfile::TrailContactInput => {
                let _ = self.trail_contact_recorder.swap_storage(
                    buffer.filter(|buffer| buffer.len() >= TRAIL_CONTACT_SAMPLE_BYTES),
                );
                self.configure_contact_recorder_fixed_500hz();
            }
        }
    }

    fn configure_contact_recorder_fixed_500hz(&mut self) {
        let records = self.trail_contact_recorder.records_mut();
        records.set_decimation(core::num::NonZeroU8::MIN);
        records.configure_sample_rate(
            SampleRate::from_hertz(f32::from(CONTACT_SAMPLE_RATE_HZ.get())),
            None,
        );
        records.set_decimation(core::num::NonZeroU8::MIN);
    }

    fn current_contact_recorder_capture_meta(&mut self) -> ContactRecorderCaptureMeta {
        let config_crc32 = self.cached_trail_active_config_crc32();
        let plant = self.trail_plant_params(&self.trail_active_config);
        ContactRecorderCaptureMeta {
            config_crc32,
            wheel_radius: plant.wheel_radius,
            rho_body: self.trail_rho_body,
            trail_mode: self.trail_active_config.mode,
        }
    }

    pub(crate) fn configure_data_recorder_sample_rate(&mut self, sample_rate: SampleRate) {
        let hz = sample_rate.as_hertz();
        let effective_hz = if hz.is_finite() && hz > 0.0 {
            let clamped =
                vesc_protocol::buffer::saturating_round_f32_to_i16(hz.clamp(1.0, 10_000.0)).max(1);
            u16::try_from(clamped).unwrap_or(DEFAULT_SAMPLE_RATE_HZ.get())
        } else {
            DEFAULT_SAMPLE_RATE_HZ.get()
        };
        self.data_recorder_sample_rate_hz = effective_hz;
        self.data_recorder.records_mut().configure_sample_rate(
            SampleRate::from_hertz(f32::from(effective_hz)),
            Some(TARGET_RECORDING_SECONDS),
        );
        if self.data_recorder.records().is_empty()
            || self
                .data_recorder
                .flags()
                .contains(DataRecorderFlags::RECORDING)
        {
            self.data_recorder_capture_decimation = self.data_recorder.records().decimation();
        }
    }

    pub(crate) fn sample_data_recorder(&mut self, timestamp: TimestampTicks) {
        match self.data_recorder_profile {
            DataRecorderProfile::Compact => self.sample_compact_data_recorder(timestamp),
            DataRecorderProfile::TrailTuning => self.sample_trail_tuning_data_recorder(timestamp),
            DataRecorderProfile::TrailContactInput => {}
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn sample_trail_contact_data_recorder(&mut self, sample: TrailContactSampleV1) {
        if self.data_recorder_profile != DataRecorderProfile::TrailContactInput
            || !self
                .trail_contact_recorder
                .flags()
                .contains(DataRecorderFlags::RECORDING)
        {
            return;
        }
        let current_meta = self.current_contact_recorder_capture_meta();
        if let Some(armed_meta) = self.trail_contact_capture_meta {
            if !armed_meta.matches_signature(&current_meta) {
                self.trail_contact_recorder.stop();
                self.trail_contact_trigger_holdoff_remaining_us = None;
                return;
            }
        } else {
            self.trail_contact_capture_meta = Some(current_meta);
        }

        let _ = self.trail_contact_recorder.sample_raw(sample.encode());

        if let Some(rem_us) = self.trail_contact_trigger_holdoff_remaining_us {
            let next_us = rem_us.saturating_sub(u32::from(sample.dt_us));
            if next_us == 0 {
                self.trail_contact_recorder.stop();
                self.trail_contact_trigger_holdoff_remaining_us = None;
            } else {
                self.trail_contact_trigger_holdoff_remaining_us = Some(next_us);
            }
        } else if !self.trail_contact_trigger_mask.is_empty()
            && self
                .trail_contact_output
                .flags
                .intersects(self.trail_contact_trigger_mask)
        {
            let holdoff_us = u32::from(self.trail_contact_trigger_holdoff_ms).saturating_mul(1_000);
            if holdoff_us == 0 {
                self.trail_contact_recorder.stop();
                self.trail_contact_trigger_holdoff_remaining_us = None;
            } else {
                self.trail_contact_trigger_holdoff_remaining_us = Some(holdoff_us);
            }
        }
    }

    fn sample_compact_data_recorder(&mut self, timestamp: TimestampTicks) {
        let ride_state = self.all_data_payloads.ride_state();
        let flags = ride_state.setpoint_adjustment().id() << 4
            | self.all_data_payloads.footpad().state().id() << 2
            | u8::from(ride_state.wheelslip() == FloatOutBoyWheelSlipState::Detected) << 1
            | u8::from(ride_state.run_state() == FloatOutBoyRunState::Running);
        let live_values = self.realtime_live_values();
        let ts = timestamp.as_ticks().to_be_bytes();
        let mut sample = [0_u8; SAMPLE_SIZE];
        sample[0] = ts[0];
        sample[1] = ts[1];
        sample[2] = ts[2];
        sample[3] = ts[3];
        sample[4] = flags;
        for (target, item) in sample[5..]
            .as_chunks_mut::<2>()
            .0
            .iter_mut()
            .zip(FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS)
        {
            *target = vescpkg_rs::protocol_buffer::float16_auto_bits(realtime_value(
                &self.all_data_payloads,
                item,
                live_values,
            ))
            .to_be_bytes();
        }
        let _ = self.data_recorder.sample(sample);
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn sample_trail_tuning_data_recorder(&mut self, timestamp: TimestampTicks) {
        let ride_state = self.all_data_payloads.ride_state();
        let fast = TrailTuningFastFields {
            mode: self.trail_active_config.mode,
            running: ride_state.run_state() == FloatOutBoyRunState::Running,
            shadow_eval: self.trail_active_config.shadow_eval,
            i_q_meas_a: self
                .all_data_payloads
                .directional_motor_current()
                .current()
                .as_amps(),
            setpoint_active_deg: self.all_data_payloads.setpoints().board().as_degrees(),
            i_cmd_active_a: self.balance_loop.balance_current.current().as_amps(),
        };
        let sample = encode_trail_tuning_sample_with_fast_fields(
            timestamp.as_ticks(),
            self.trail_telemetry.latest(),
            fast,
        );
        let _ = self.data_recorder.sample(sample);
    }

    pub(super) fn trigger_data_recorder(&mut self, engage: bool) {
        match self.data_recorder_profile {
            DataRecorderProfile::Compact | DataRecorderProfile::TrailTuning => {
                let starting = engage
                    && self
                        .data_recorder
                        .flags()
                        .contains(DataRecorderFlags::AUTOSTART);
                self.data_recorder.trigger(engage);
                if starting {
                    self.data_recorder_capture_decimation =
                        self.data_recorder.records().decimation();
                }
            }
            DataRecorderProfile::TrailContactInput => {
                let starting = engage
                    && self
                        .trail_contact_recorder
                        .flags()
                        .contains(DataRecorderFlags::AUTOSTART);
                let stopping = !engage
                    && self
                        .trail_contact_recorder
                        .flags()
                        .contains(DataRecorderFlags::AUTOSTOP);
                self.trail_contact_recorder.trigger(engage);
                if starting {
                    self.trail_contact_trigger_holdoff_remaining_us = None;
                    self.trail_contact_capture_meta =
                        Some(self.current_contact_recorder_capture_meta());
                } else if stopping {
                    self.trail_contact_trigger_holdoff_remaining_us = None;
                }
            }
        }
    }

    fn handle_profile_subcommand(&mut self, rest: &[u8]) -> DataRecorderReplySnapshot {
        if let [profile_byte] = rest
            && let Ok(next_profile) = DataRecorderProfile::try_from(*profile_byte)
            && next_profile != self.data_recorder_profile
        {
            let prev_is_contact =
                self.data_recorder_profile == DataRecorderProfile::TrailContactInput;
            let next_is_contact = next_profile == DataRecorderProfile::TrailContactInput;
            if prev_is_contact != next_is_contact {
                if next_is_contact {
                    let storage = self.data_recorder.take_storage();
                    let fits_contact = storage
                        .as_ref()
                        .is_some_and(|buf| buf.len() >= TRAIL_CONTACT_SAMPLE_BYTES);
                    if !fits_contact {
                        let _ = self.data_recorder.swap_storage(storage);
                        return DataRecorderReplySnapshot::ProfileAck(self.data_recorder_profile);
                    }
                    let _ = self.trail_contact_recorder.swap_storage(storage);
                    self.configure_contact_recorder_fixed_500hz();
                } else {
                    let storage = self
                        .trail_contact_recorder
                        .take_storage()
                        .filter(|buf| buf.len() >= SAMPLE_SIZE);
                    let _ = self.data_recorder.swap_storage(storage);
                    self.data_recorder.records_mut().configure_sample_rate(
                        SampleRate::from_hertz(f32::from(self.data_recorder_sample_rate_hz)),
                        Some(TARGET_RECORDING_SECONDS),
                    );
                }
            }
            if prev_is_contact {
                self.trail_contact_recorder.stop();
                self.trail_contact_recorder.records_mut().reset();
            } else {
                self.data_recorder.stop();
                self.data_recorder.records_mut().reset();
            }
            self.trail_contact_trigger_holdoff_remaining_us = None;
            self.trail_contact_capture_meta = None;
            self.data_recorder_profile = next_profile;
            self.data_recorder_capture_decimation = if next_is_contact {
                self.trail_contact_recorder.records().decimation()
            } else {
                self.data_recorder.records().decimation()
            };
        }
        DataRecorderReplySnapshot::ProfileAck(self.data_recorder_profile)
    }

    fn handle_contact_trigger_subcommand(&mut self, rest: &[u8]) -> DataRecorderReplySnapshot {
        if let [mask_0, mask_1, holdoff_0, holdoff_1] = rest {
            let mask_bits = u16::from_le_bytes([*mask_0, *mask_1]);
            let holdoff_ms = u16::from_le_bytes([*holdoff_0, *holdoff_1]);
            self.trail_contact_trigger_mask = ContactFlags::from_bits(mask_bits);
            self.trail_contact_trigger_holdoff_ms = holdoff_ms;
            self.trail_contact_trigger_holdoff_remaining_us = None;
        }
        self.contact_recorder_status_snapshot()
    }

    fn contact_recorder_status_snapshot(&self) -> DataRecorderReplySnapshot {
        let duration = self
            .trail_contact_recorder
            .records()
            .recording_duration_centiseconds();
        DataRecorderReplySnapshot::Status {
            capability: u8::from(self.trail_contact_recorder.has_capability()),
            flags: self.trail_contact_recorder.flags().bits(),
            decimation: self.trail_contact_recorder.records().decimation().get(),
            duration,
        }
    }

    pub(in crate::package) fn prepare_data_recorder_reply(
        &mut self,
        payload: &[u8],
        data_buffer: &mut [u8],
    ) -> DataRecorderReplySnapshot {
        if !self.data_recorder_has_capability() {
            return DataRecorderReplySnapshot::None;
        }
        if let [1, subcommand, rest @ ..] = payload {
            if *subcommand == DATA_RECORDER_PROFILE_SUBCOMMAND {
                return self.handle_profile_subcommand(rest);
            }
            if *subcommand == TRAIL_CONTACT_TRIGGER_SUBCOMMAND {
                return self.handle_contact_trigger_subcommand(rest);
            }
        }
        if self.data_recorder_profile == DataRecorderProfile::TrailContactInput {
            return self.prepare_trail_contact_recorder_reply(payload, data_buffer);
        }
        let was_recording = self
            .data_recorder
            .flags()
            .contains(DataRecorderFlags::RECORDING);
        let prev_decimation = self.data_recorder.records().decimation();
        let reply = self.data_recorder.handle_request(payload);
        if let [1, 1, value, ..] = payload
            && *value > 0
        {
            self.data_recorder_capture_decimation = self.data_recorder.records().decimation();
        } else if let [1, 4, ..] = payload
            && was_recording
            && self.data_recorder.records().decimation() != prev_decimation
        {
            self.data_recorder.start();
            self.data_recorder_capture_decimation = self.data_recorder.records().decimation();
        }
        match reply {
            vescpkg_rs::DataRecorderReply::None => DataRecorderReplySnapshot::None,
            vescpkg_rs::DataRecorderReply::Status => {
                let duration = self
                    .data_recorder
                    .records()
                    .recording_duration_centiseconds();
                DataRecorderReplySnapshot::Status {
                    capability: u8::from(self.data_recorder.has_capability()),
                    flags: self.data_recorder.flags().bits(),
                    decimation: self.data_recorder.records().decimation().get(),
                    duration,
                }
            }
            vescpkg_rs::DataRecorderReply::Header => {
                let count = u32::try_from(self.data_recorder.records().len()).unwrap_or(u32::MAX);
                match self.data_recorder_profile {
                    DataRecorderProfile::Compact => DataRecorderReplySnapshot::Header { count },
                    DataRecorderProfile::TrailTuning => {
                        DataRecorderReplySnapshot::TrailTuningHeader(TrailTuningHeaderV1 {
                            sample_count: count,
                            schema_version: u8::try_from(TRAIL_TELEMETRY_SCHEMA_VERSION)
                                .unwrap_or(1),
                            sample_size: u8::try_from(TRAIL_TUNING_SAMPLE_BYTES).unwrap_or(31),
                            sample_rate_hz: self.data_recorder_sample_rate_hz,
                            decimation: self.data_recorder_capture_decimation,
                        })
                    }
                    DataRecorderProfile::TrailContactInput => DataRecorderReplySnapshot::None,
                }
            }
            vescpkg_rs::DataRecorderReply::Data(offset) => {
                if self.data_recorder_profile == DataRecorderProfile::TrailTuning
                    && self
                        .data_recorder
                        .flags()
                        .contains(DataRecorderFlags::RECORDING)
                {
                    return DataRecorderReplySnapshot::None;
                }
                let mut sample_len = 0_usize;
                let mut index = usize::try_from(offset).unwrap_or(usize::MAX);
                for target in data_buffer.as_chunks_mut::<SAMPLE_SIZE>().0 {
                    if !self.data_recorder.records().read_into(index, target) {
                        break;
                    }
                    sample_len = sample_len.saturating_add(SAMPLE_SIZE);
                    index = index.saturating_add(1);
                }
                if self.data_recorder.records().is_empty() {
                    DataRecorderReplySnapshot::None
                } else {
                    DataRecorderReplySnapshot::Data { offset, sample_len }
                }
            }
        }
    }

    fn prepare_trail_contact_recorder_reply(
        &mut self,
        payload: &[u8],
        data_buffer: &mut [u8],
    ) -> DataRecorderReplySnapshot {
        let reply = self.trail_contact_recorder.handle_request(payload);
        if let [1, 1, value, ..] = payload {
            self.trail_contact_trigger_holdoff_remaining_us = None;
            if *value > 0 {
                self.trail_contact_capture_meta =
                    Some(self.current_contact_recorder_capture_meta());
                self.configure_contact_recorder_fixed_500hz();
            }
        } else if let [1, 4, ..] = payload {
            self.trail_contact_recorder
                .records_mut()
                .set_decimation(core::num::NonZeroU8::MIN);
        } else if let [2, 1, ..] = payload {
            self.trail_contact_trigger_holdoff_remaining_us = None;
        }
        match reply {
            vescpkg_rs::DataRecorderReply::None => DataRecorderReplySnapshot::None,
            vescpkg_rs::DataRecorderReply::Status => self.contact_recorder_status_snapshot(),
            vescpkg_rs::DataRecorderReply::Header => {
                let count =
                    u32::try_from(self.trail_contact_recorder.records().len()).unwrap_or(u32::MAX);
                let meta = if count > 0 {
                    match self.trail_contact_capture_meta {
                        Some(frozen) => frozen,
                        None => self.current_contact_recorder_capture_meta(),
                    }
                } else {
                    self.current_contact_recorder_capture_meta()
                };
                DataRecorderReplySnapshot::TrailContactHeader(TrailContactHeaderV1 {
                    sample_count: count,
                    schema_version: u8::try_from(CONTACT_TELEMETRY_SCHEMA_VERSION).unwrap_or(1),
                    sample_size: u8::try_from(TRAIL_CONTACT_SAMPLE_BYTES).unwrap_or(54),
                    sample_rate_hz: CONTACT_SAMPLE_RATE_HZ.get(),
                    decimation: self.trail_contact_recorder.records().decimation().get(),
                    config_crc32: meta.config_crc32,
                    wheel_radius_m: meta.wheel_radius.as_meters(),
                    rho_body_m: meta.rho_body.as_array(),
                    trail_mode: meta.trail_mode,
                })
            }
            vescpkg_rs::DataRecorderReply::Data(offset) => {
                if self
                    .trail_contact_recorder
                    .flags()
                    .contains(DataRecorderFlags::RECORDING)
                {
                    return DataRecorderReplySnapshot::None;
                }
                let mut sample_len = 0_usize;
                let mut index = usize::try_from(offset).unwrap_or(usize::MAX);
                for target in data_buffer.as_chunks_mut::<TRAIL_CONTACT_SAMPLE_BYTES>().0 {
                    if !self
                        .trail_contact_recorder
                        .records()
                        .read_into(index, target)
                    {
                        break;
                    }
                    sample_len = sample_len.saturating_add(TRAIL_CONTACT_SAMPLE_BYTES);
                    index = index.saturating_add(1);
                }
                if sample_len == 0 {
                    DataRecorderReplySnapshot::None
                } else {
                    DataRecorderReplySnapshot::Data { offset, sample_len }
                }
            }
        }
    }

    #[cfg(test)]
    pub(in crate::package) fn handle_data_recorder_packet(
        &mut self,
        reply: &mut impl FnMut(&[u8]) -> bool,
        payload: &[u8],
    ) -> bool {
        let mut bytes = [0; DATA_RESPONSE_CAPACITY];
        let data_buffer = bytes
            .get_mut(DATA_RESPONSE_HEADER_LEN..)
            .unwrap_or_default();
        let snapshot = self.prepare_data_recorder_reply(payload, data_buffer);
        if let Some(len) = snapshot.write_to(&mut bytes) {
            let _ = reply(bytes.get(..len).unwrap_or_default());
        }
        true
    }
}

const fn build_data_record_header() -> [u8; HEADER_RESPONSE_LEN] {
    let mut bytes = [0; HEADER_RESPONSE_LEN];
    bytes[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    bytes[1] = FloatOutBoyAppDataCommand::DataRecordHeader.id();
    let (bytes, _) = write_counted_item_ids(bytes, 6, &FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
    bytes
}

const DATA_RECORD_HEADER_BYTES: [u8; HEADER_RESPONSE_LEN] = build_data_record_header();
