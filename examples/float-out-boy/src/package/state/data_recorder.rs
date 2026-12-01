use super::FloatOutBoyPackageState;
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FloatOutBoyAppDataCommand, FloatOutBoyRunState, FloatOutBoyWheelSlipState,
    counted_item_ids_len, realtime_value, write_counted_item_ids,
};
use vescpkg_rs::{DataRecorder, DataRecorderProtocol, SampleRate, TimestampTicks};

const RECORDED_VALUE_COUNT: usize = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.len();
const SAMPLE_SIZE: usize = 4 + 1 + 2 * RECORDED_VALUE_COUNT;
const HEADER_RESPONSE_LEN: usize = 6 + counted_item_ids_len(&FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
const DATA_RESPONSE_CAPACITY: usize = 511;
const DEFAULT_SAMPLE_RATE_HZ: u16 = 620;
const TARGET_RECORDING_SECONDS: u16 = 10;
#[cfg(test)]
const TEST_SAMPLE_CAPACITY: usize = 24;

#[cfg(test)]
type DataRecorderStorage = Option<[u8; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]>;
#[cfg(not(test))]
type DataRecorderStorage = Option<vescpkg_rs::FirmwareDataRecorderBuffer>;

pub(super) type FloatOutBoyDataRecorder = DataRecorder<DataRecorderStorage, SAMPLE_SIZE>;

pub(super) const fn default_data_recorder() -> FloatOutBoyDataRecorder {
    DataRecorder::new(
        #[cfg(test)]
        Some([0; TEST_SAMPLE_CAPACITY * SAMPLE_SIZE]),
        #[cfg(not(test))]
        None,
        DEFAULT_SAMPLE_RATE_HZ,
    )
}

impl FloatOutBoyPackageState {
    pub(crate) fn stop_data_recorder(&mut self) {
        self.data_recorder.replace_storage(None);
    }

    #[cfg(not(test))]
    pub(crate) fn initialize_data_recorder(
        &mut self,
        buffer: Option<vescpkg_rs::FirmwareDataRecorderBuffer>,
    ) {
        self.data_recorder.initialize(
            buffer.filter(|buffer| buffer.len() >= SAMPLE_SIZE),
            TARGET_RECORDING_SECONDS,
        );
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
        let values = FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.map(|item| {
            vescpkg_rs::protocol_buffer::float16_auto_bits(realtime_value(
                &self.all_data_payloads,
                item,
                live_values,
            ))
        });
        let mut sample = [0; SAMPLE_SIZE];
        sample[..4].copy_from_slice(&timestamp.as_ticks().to_be_bytes());
        sample[4] = flags;
        for (target, value) in sample[5..].chunks_exact_mut(2).zip(values) {
            target.copy_from_slice(&value.to_be_bytes());
        }
        let _ = self.data_recorder.sample(sample);
    }

    pub(super) fn trigger_data_recorder(&mut self, engage: bool) {
        self.data_recorder.trigger(engage);
    }

    pub(in crate::package) fn handle_data_recorder_packet(
        &mut self,
        reply: &mut impl FnMut(&[u8]) -> bool,
        payload: &[u8],
    ) -> bool {
        if !self.data_recorder.has_capability() {
            return true;
        }
        #[cfg(test)]
        let reported_capacity = Some(TEST_SAMPLE_CAPACITY);
        #[cfg(not(test))]
        let reported_capacity = None;
        self.data_recorder.reply_to_request(
            payload,
            &DATA_RECORDER_PROTOCOL,
            reported_capacity,
            reply,
        );
        true
    }
}

const fn build_data_record_header() -> [u8; HEADER_RESPONSE_LEN] {
    let mut bytes = [0; HEADER_RESPONSE_LEN];
    bytes[0] = FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID;
    let (bytes, _) = write_counted_item_ids(bytes, 6, &FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS);
    bytes
}

const DATA_RECORD_HEADER_BYTES: [u8; HEADER_RESPONSE_LEN] = build_data_record_header();

const DATA_RECORDER_PROTOCOL: DataRecorderProtocol<HEADER_RESPONSE_LEN, DATA_RESPONSE_CAPACITY> =
    DataRecorderProtocol::new(
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::DataRecordRequest.id(),
        FloatOutBoyAppDataCommand::DataRecordHeader.id(),
        FloatOutBoyAppDataCommand::DataRecordData.id(),
        DATA_RECORD_HEADER_BYTES,
    );
