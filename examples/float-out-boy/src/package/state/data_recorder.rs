use super::FloatOutBoyPackageState;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyRunState, FloatOutBoyWheelSlipState,
    counted_item_ids_len, realtime_value, write_counted_item_ids,
};
use vescpkg_rs::{DataRecorder, SampleRate, TimestampTicks};

const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
pub(in crate::package) const DATA_RESPONSE_CAPACITY: usize = 511;
pub(in crate::package) const DATA_RESPONSE_HEADER_LEN: usize = 6;
const DEFAULT_SAMPLE_RATE_HZ: u16 = 620;
const DEFAULT_SAMPLE_RATE: core::num::NonZeroU16 =
    match core::num::NonZeroU16::new(DEFAULT_SAMPLE_RATE_HZ) {
        Some(rate) => rate,
        None => core::num::NonZeroU16::MIN,
    };
const TARGET_RECORDING_SECONDS: u16 = 10;
#[cfg(test)]
const TEST_SAMPLE_CAPACITY: usize = 24;

#[cfg(test)]
type DataRecorderStorage = Option<[u8; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]>;
#[cfg(not(test))]
type DataRecorderStorage = Option<vescpkg_rs::FirmwareDataRecorderBuffer>;

pub(super) type FloatOutBoyDataRecorder = DataRecorder<DataRecorderStorage, SAMPLE_SIZE>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::package) enum DataRecorderReplySnapshot {
    None,
    Status {
        capability: u8,
        flags: u8,
        decimation: u8,
        duration: u16,
    },
    Header {
        count: u32,
    },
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
    DataRecorder::new(
        #[cfg(test)]
        Some([0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]),
        #[cfg(not(test))]
        None,
        DEFAULT_SAMPLE_RATE,
    )
}

impl FloatOutBoyPackageState {
    pub(crate) fn stop_data_recorder(&mut self) {
        self.data_recorder.replace_storage(None);
    }

    pub(crate) fn initialize_data_recorder(
        &mut self,
        buffer: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) {
        #[cfg(not(test))]
        self.data_recorder.initialize(
            buffer.filter(|buffer| buffer.len() >= SAMPLE_SIZE),
            TARGET_RECORDING_SECONDS,
        );
        #[cfg(test)]
        {
            let storage = buffer
                .filter(|buffer| buffer.len() >= SAMPLE_SIZE)
                .map(|_| [0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]);
            self.data_recorder
                .initialize(storage, TARGET_RECORDING_SECONDS);
        }
    }

    pub(crate) fn configure_data_recorder_sample_rate(&mut self, sample_rate: SampleRate) {
        self.data_recorder
            .records_mut()
            .configure_sample_rate(sample_rate, Some(TARGET_RECORDING_SECONDS));
    }

    pub(crate) fn sample_data_recorder(&mut self, timestamp: TimestampTicks) {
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

    pub(super) fn trigger_data_recorder(&mut self, engage: bool) {
        self.data_recorder.trigger(engage);
    }

    pub(in crate::package) fn prepare_data_recorder_reply(
        &mut self,
        payload: &[u8],
        data_buffer: &mut [u8],
    ) -> DataRecorderReplySnapshot {
        if !self.data_recorder.has_capability() {
            return DataRecorderReplySnapshot::None;
        }
        #[cfg(test)]
        let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
        #[cfg(not(test))]
        let reported_capacity = None;
        match self.data_recorder.handle_request(payload) {
            vescpkg_rs::DataRecorderReply::None => DataRecorderReplySnapshot::None,
            vescpkg_rs::DataRecorderReply::Status => {
                let duration = reported_capacity.map_or_else(
                    || {
                        self.data_recorder
                            .records()
                            .recording_duration_centiseconds()
                    },
                    |capacity| {
                        self.data_recorder
                            .records()
                            .recording_duration_centiseconds_at_capacity(capacity)
                    },
                );
                DataRecorderReplySnapshot::Status {
                    capability: u8::from(self.data_recorder.has_capability()),
                    flags: self.data_recorder.flags().bits(),
                    decimation: self.data_recorder.records().decimation().get(),
                    duration,
                }
            }
            vescpkg_rs::DataRecorderReply::Header => DataRecorderReplySnapshot::Header {
                count: u32::try_from(self.data_recorder.records().len()).unwrap_or(u32::MAX),
            },
            vescpkg_rs::DataRecorderReply::Data(offset) => {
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
