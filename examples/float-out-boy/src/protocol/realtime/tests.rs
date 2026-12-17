use crate::package::test_support::sample_all_data_payloads;
use crate::protocol::{
    FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY, FloatOutBoyAllDataPayloads,
    FloatOutBoyRealtimeAtrAccelerationDiff, FloatOutBoyRealtimeAtrSpeedBoost,
    FloatOutBoyRealtimeAtrTransitionBoost, FloatOutBoyRealtimeControlLatency,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail,
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_realtime_data_response_with_runtime,
    encode_float_out_boy_realtime_selected_response, realtime_value,
};
use vescpkg_rs::{
    Angle, FirmwareFaultWireCode, SampleRate, SignedRatio, Speed, SystemInstant, VehicleSpeed,
    VescSeconds,
};

fn live_values(
    remote: SignedRatio,
    period: f32,
    frequency: f32,
    transition_boost: f32,
) -> FloatOutBoyRealtimeLiveValues {
    FloatOutBoyRealtimeLiveValues::new(
        VescSeconds::from_seconds(period),
        SampleRate::from_hertz(frequency),
        FloatOutBoyRealtimeControlLatency::from_milliseconds(0.0),
        remote,
        FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(0.0),
        FloatOutBoyRealtimeAtrSpeedBoost::from_units(0.0),
        FloatOutBoyRealtimeAtrTransitionBoost::from_factor(transition_boost),
    )
}

fn selected_request(flags: u8, mask1: u32, mask2: u32) -> FloatOutBoyRealtimeSelectedRequest {
    let mut payload = [0; 9];
    payload[0] = flags;
    payload[1..5].copy_from_slice(&mask1.to_be_bytes());
    payload[5..].copy_from_slice(&mask2.to_be_bytes());
    FloatOutBoyRealtimeSelectedRequest::parse(&payload).expect("selected request")
}

fn selected_header(payloads: &FloatOutBoyAllDataPayloads) -> FloatOutBoyRealtimeDataHeader {
    FloatOutBoyRealtimeDataHeader::new(
        SystemInstant::from_ticks(0x0102_0304),
        payloads.ride_state(),
        payloads.footpad().state(),
        payloads.beep_reason(),
    )
}

fn selected_live_values() -> FloatOutBoyRealtimeLiveValues {
    live_values(SignedRatio::from_ratio_const(0.5), 0.004, 250.0, 1.0)
}

fn encode_float_out_boy_get_realtime_data_response(
    payloads: &FloatOutBoyAllDataPayloads,
) -> [u8; 72] {
    encode_float_out_boy_get_realtime_data_response_with_remote(
        payloads,
        SignedRatio::from_ratio_const(0.0),
        0.0,
    )
}

fn encode_float_out_boy_realtime_data_response(
    payloads: &FloatOutBoyAllDataPayloads,
    timestamp: SystemInstant,
) -> crate::protocol::FloatOutBoyRealtimeDataResponse {
    encode_float_out_boy_realtime_data_response_with_runtime(
        payloads,
        FloatOutBoyRealtimeDataHeader::new(
            timestamp,
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        ),
        FloatOutBoyRealtimeTail::new(0, FirmwareFaultWireCode::from_wire_code(0)),
        live_values(SignedRatio::from_ratio_const(0.0), 0.002, 500.0, 1.0),
    )
}

fn sample_payloads_with_speed(meters_per_second: f32) -> FloatOutBoyAllDataPayloads {
    sample_all_data_payloads().with_vehicle_speed(VehicleSpeed::new(Speed::from_meters_per_second(
        meters_per_second,
    )))
}

#[test]
fn app_data_processes_legacy_get_rtdata_like_float_out_boy() {
    let bytes = encode_float_out_boy_get_realtime_data_response(&sample_all_data_payloads());

    // Upstream dispatches `COMMAND_GET_RTDATA` at `third_party/float-out-boy/src/main.c:2162-2164`;
    // `send_realtime_data` writes this 72-byte response at
    // `third_party/float-out-boy/src/main.c:1267-1310`.
    assert_eq!(bytes.len(), 72);
    assert_eq!(&bytes[..2], &[101, 1]);
    assert_f32_be(&bytes, 2, 9.0);
    assert_f32_be(&bytes, 6, Angle::from_radians(1.2).as_degrees());
    assert_f32_be(&bytes, 10, Angle::from_radians(-0.5).as_degrees());
    assert_eq!(bytes[14], 0x21);
    assert_eq!(bytes[15], 0x12);
    assert_f32_be(&bytes, 16, 0.60);
    assert_f32_be(&bytes, 20, 0.40);
    assert_f32_be(&bytes, 24, 1.0);
    assert_f32_be(&bytes, 32, -1.0);
    assert_f32_be(&bytes, 44, 3.0);
    assert_f32_be(&bytes, 48, Angle::from_radians(2.3).as_degrees());
    assert_f32_be(&bytes, 52, 5.0);
    assert_f32_be(&bytes, 56, 0.0);
    assert_f32_be(&bytes, 60, 4.0);
    assert_f32_be(&bytes, 64, 5.0);
    assert_f32_be(&bytes, 68, 0.0);
}

#[test]
fn booster_telemetry_reports_newton_meters_separately_from_motor_current() {
    let payloads = sample_all_data_payloads();
    let remote = SignedRatio::from_ratio_const(0.0);

    assert_f32_eq!(payloads.booster_torque().as_newton_meters(), 4.0);
    assert_f32_eq!(payloads.motor_current().current().as_amps(), 5.0);
    assert_f32_eq!(
        realtime_value(
            &payloads,
            FloatOutBoyRealtimeDataItem::BoosterTorque,
            live_values(remote, 0.002, 500.0, 1.0),
        ),
        4.0,
    );
    let legacy = encode_float_out_boy_get_realtime_data_response(&payloads);
    assert_f32_be(&legacy, 60, 4.0);
}

#[test]
fn realtime_encoders_use_live_remote_input_like_float_out_boy() {
    let payloads = sample_all_data_payloads();
    let input = vescpkg_rs::SignedRatio::from_ratio_const(0.5);
    let legacy =
        encode_float_out_boy_get_realtime_data_response_with_remote(&payloads, input, 0.25);

    assert_f32_be(&legacy, 56, 0.25);
    assert_f32_be(&legacy, 68, 0.5);
    assert_f32_eq!(
        realtime_value(
            &payloads,
            FloatOutBoyRealtimeDataItem::RemoteInput,
            live_values(input, 0.002, 500.0, 1.0),
        ),
        0.5,
    );
}

#[test]
fn legacy_and_internal_realtime_encode_every_live_modifier_with_source_signs() {
    let payloads = sample_all_data_payloads();
    let legacy = encode_float_out_boy_get_realtime_data_response(&payloads);

    for (offset, expected) in [
        (24, 1.0),
        (28, 0.0),
        (32, -1.0),
        (36, 2.0),
        (40, -2.0),
        (44, 3.0),
    ] {
        assert_f32_be(&legacy, offset, expected);
    }

    let command_31 =
        encode_float_out_boy_realtime_data_response(&payloads, SystemInstant::from_ticks(0));
    let bytes = command_31.as_bytes();
    assert!((decode_normal_float16([bytes[50], bytes[51]]) - 1.0).abs() < 0.001);
    assert_eq!(&bytes[52..54], &[0, 0]);
    assert!((decode_normal_float16([bytes[54], bytes[55]]) + 1.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[56], bytes[57]]) - 2.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[58], bytes[59]]) + 2.0).abs() < 0.001);
    assert!((decode_normal_float16([bytes[60], bytes[61]]) - 3.0).abs() < 0.001);
}

#[test]
fn float32_auto_zeros_small_normal_like_float_out_boy() {
    let value = 1.25e-38_f32;
    let mut packet = crate::protocol::FloatOutBoyPacket::<4>::new();

    packet.push_float32_auto(value);

    assert_eq!((value.is_normal(), packet.into_bytes()), (true, [0; 4]));
}

#[test]
fn app_data_processes_non_running_realtime_data_like_float_out_boy_qml() {
    let response = encode_float_out_boy_realtime_data_response(
        &FloatOutBoyAllDataPayloads::default(),
        SystemInstant::from_ticks(0),
    );
    let bytes = response.as_bytes();

    // QML reads `c_REALTIME_DATA` at `ui.qml.in:853-925`; upstream
    // `cmd_realtime_data` writes this non-running packet shape at
    // `third_party/float-out-boy/src/main.c:1904-1960`.
    assert_eq!(bytes.len(), 59);
    assert_eq!(&bytes[..2], &[101, 31]);
    assert_eq!(bytes[2], 0x04);
    assert_eq!(bytes[3], 0);
    assert_eq!(&bytes[4..8], &[0, 0, 0, 0]);
    assert_eq!(&bytes[8..12], &[1, 0, 0, 0]);
    assert!((decode_normal_float16([bytes[12], bytes[13]]) - 2.0).abs() < 0.01);
    assert!((decode_normal_float16([bytes[14], bytes[15]]) - 500.0).abs() < 0.1);
    assert_eq!(&bytes[16..18], &[0, 0]);
    assert!(bytes[18..50].iter().all(|byte| *byte == 0));
    assert_eq!(&bytes[50..58], &[0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(bytes[58], 0);
}

#[test]
fn internal_realtime_encodes_typed_control_timing_and_atr_transition_boost() {
    let payloads = sample_all_data_payloads();
    let response = encode_float_out_boy_realtime_data_response_with_runtime(
        &payloads,
        FloatOutBoyRealtimeDataHeader::new(
            SystemInstant::from_ticks(7),
            payloads.ride_state(),
            payloads.footpad().state(),
            payloads.beep_reason(),
        ),
        FloatOutBoyRealtimeTail::new(0, FirmwareFaultWireCode::from_wire_code(0)),
        live_values(SignedRatio::from_ratio_const(0.0), 0.004, 250.0, 1.75),
    );
    let bytes = response.as_bytes();

    assert!((decode_normal_float16([bytes[12], bytes[13]]) - 4.0).abs() < 0.01);
    assert!((decode_normal_float16([bytes[14], bytes[15]]) - 250.0).abs() < 0.1);
    assert!((decode_normal_float16([bytes[68], bytes[69]]) - 1.75).abs() < 0.001);
}

#[test]
fn selected_realtime_echoes_unknown_bits_with_an_exact_empty_response() {
    let payloads = sample_all_data_payloads();
    let response = encode_float_out_boy_realtime_selected_response(
        selected_request(0xfe, 1 << 2, 1 << 31),
        &payloads,
        selected_header(&payloads),
        selected_live_values(),
        None,
    );

    assert_eq!(
        response.as_bytes(),
        &[101, 33, 0xfe, 0, 0, 0, 4, 0x80, 0, 0, 0, 1, 2, 3, 4]
    );
}

#[test]
fn selected_realtime_float16_fields_follow_mask1_wire_order() {
    let payloads = sample_all_data_payloads();
    let header = selected_header(&payloads);
    let response = encode_float_out_boy_realtime_selected_response(
        selected_request(0, (1 << 0) | (1 << 1) | (1 << 6) | (1 << 14) | (1 << 30), 0),
        &payloads,
        header,
        selected_live_values(),
        None,
    );
    let bytes = response.as_bytes();

    assert_eq!(bytes.len(), 26);
    assert_eq!(bytes[15], header.extra_flags_compat());
    assert_eq!(&bytes[16..20], &header.state_flags_compat().to_be_bytes());
    assert!((decode_normal_float16([bytes[20], bytes[21]]) - 10.8).abs() < 0.01);
    assert!((decode_normal_float16([bytes[22], bytes[23]]) - 0.72).abs() < 0.001);
    assert!((decode_normal_float16([bytes[24], bytes[25]]) - 250.0).abs() < 0.1);
}

#[test]
fn selected_realtime_float32_fields_keep_mask1_width_and_order() {
    let payloads = sample_all_data_payloads();
    let response = encode_float_out_boy_realtime_selected_response(
        selected_request(1, (1 << 6) | (1 << 8) | (1 << 14), 0),
        &payloads,
        selected_header(&payloads),
        selected_live_values(),
        None,
    );
    let bytes = response.as_bytes();

    assert_eq!(bytes.len(), 27);
    assert_eq!(&bytes[15..19], &0x412c_cccc_u32.to_be_bytes());
    assert_f32_auto_be(bytes, 19, 5.0);
    assert_f32_auto_be(bytes, 23, 0.72);
}

#[test]
fn selected_realtime_mask1_bits_project_the_typed_realtime_inventory() {
    let payloads = sample_all_data_payloads();
    let header = selected_header(&payloads);
    let live = selected_live_values();
    let items = [
        FloatOutBoyRealtimeDataItem::MotorSpeed,
        FloatOutBoyRealtimeDataItem::MotorErpm,
        FloatOutBoyRealtimeDataItem::MotorCurrent,
        FloatOutBoyRealtimeDataItem::MotorDirectionalCurrent,
        FloatOutBoyRealtimeDataItem::MotorFilteredCurrent,
        FloatOutBoyRealtimeDataItem::MotorDutyCycle,
        FloatOutBoyRealtimeDataItem::MotorBatteryVoltage,
        FloatOutBoyRealtimeDataItem::MotorBatteryCurrent,
        FloatOutBoyRealtimeDataItem::MotorMosfetTemperature,
        FloatOutBoyRealtimeDataItem::MotorTemperature,
        FloatOutBoyRealtimeDataItem::ImuPitch,
        FloatOutBoyRealtimeDataItem::ImuBalancePitch,
        FloatOutBoyRealtimeDataItem::ImuRoll,
        FloatOutBoyRealtimeDataItem::FootpadAdc1,
        FloatOutBoyRealtimeDataItem::FootpadAdc2,
        FloatOutBoyRealtimeDataItem::RemoteInput,
        FloatOutBoyRealtimeDataItem::Setpoint,
        FloatOutBoyRealtimeDataItem::AtrSetpoint,
        FloatOutBoyRealtimeDataItem::BrakeTiltSetpoint,
        FloatOutBoyRealtimeDataItem::TorqueTiltSetpoint,
        FloatOutBoyRealtimeDataItem::TurnTiltSetpoint,
        FloatOutBoyRealtimeDataItem::RemoteSetpoint,
        FloatOutBoyRealtimeDataItem::BalanceCurrent,
        FloatOutBoyRealtimeDataItem::ControlFrequency,
    ];

    for (offset, item) in items.into_iter().enumerate() {
        let bit = if offset < 8 { offset + 6 } else { offset + 7 };
        let response = encode_float_out_boy_realtime_selected_response(
            selected_request(1, 1 << bit, 0),
            &payloads,
            header,
            live,
            None,
        );

        assert_eq!(response.as_bytes().len(), 19, "mask1 bit {bit}");
        assert_f32_auto_be(
            response.as_bytes(),
            15,
            realtime_value(&payloads, item, live),
        );
    }
}

#[test]
fn selected_realtime_mask2_keeps_odometer_integer_and_numeric_order() {
    let payloads = sample_all_data_payloads();
    let response = encode_float_out_boy_realtime_selected_response(
        selected_request(1, 0, 0x01ff),
        &payloads,
        selected_header(&payloads),
        selected_live_values(),
        None,
    );
    let bytes = response.as_bytes();

    assert_eq!(bytes.len(), 51);
    assert_eq!(&bytes[15..19], &123_456_u32.to_be_bytes());
    for (offset, expected) in [
        (19, 64.0),
        (23, 82.4),
        (27, 1.2),
        (31, 3.2),
        (35, 0.8),
        (39, 170.0),
        (43, 18.5),
        (47, 2.0),
    ] {
        assert_f32_auto_be(bytes, offset, expected);
    }
}

#[test]
fn selected_realtime_gnss_keeps_float64_coordinates_and_converts_speed() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gnss = firmware.gnss().snapshot().expect("GNSS snapshot");
    let payloads = sample_all_data_payloads();
    let mask = 0x0000_7e00;

    for (flags, expected_len, scalar_width) in [(0, 41, 2), (1, 47, 4)] {
        let response = encode_float_out_boy_realtime_selected_response(
            selected_request(flags, 0, mask),
            &payloads,
            selected_header(&payloads),
            selected_live_values(),
            Some(gnss),
        );
        let bytes = response.as_bytes();

        assert_eq!(bytes.len(), expected_len);
        assert_eq!(&bytes[15..23], &40.0_f64.to_be_bytes());
        assert_eq!(&bytes[23..31], &(-105.0_f64).to_be_bytes());
        if scalar_width == 2 {
            assert!((decode_normal_float16([bytes[33], bytes[34]]) - 12.6).abs() < 0.01);
        } else {
            assert_eq!(&bytes[35..39], &0x4149_9999_u32.to_be_bytes());
        }
        assert_eq!(&bytes[expected_len - 4..], &42_u32.to_be_bytes());
    }
}

#[test]
fn selected_realtime_all_current_float32_fields_fit_the_exact_capacity() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let payloads = sample_all_data_payloads();
    let response = encode_float_out_boy_realtime_selected_response(
        selected_request(1, 0x7fff_ffc3, 0x0000_7fff),
        &payloads,
        selected_header(&payloads),
        selected_live_values(),
        Some(firmware.gnss().snapshot().expect("GNSS snapshot")),
    );

    assert_eq!(
        response.as_bytes().len(),
        FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY
    );
}

#[test]
fn command_31_motor_speed_encodes_kilometres_per_hour_like_float_out_boy() {
    let baseline = encode_float_out_boy_realtime_data_response(
        &sample_payloads_with_speed(0.0),
        SystemInstant::from_ticks(0),
    );

    for (meters_per_second, expected) in [
        (0.0, [0x00, 0x00]),
        (1.0, [0x43, 0x33]),
        (-1.0, [0xc3, 0x33]),
        (0.5, [0x3f, 0x33]),
        (65_504.0 / 3.6, [0x7b, 0xff]),
    ] {
        let response = encode_float_out_boy_realtime_data_response(
            &sample_payloads_with_speed(meters_per_second),
            SystemInstant::from_ticks(0),
        );
        let bytes = response.as_bytes();

        // C map: Float Out Boy converts m/s to km/h at
        // `third_party/float-out-boy/src/motor_data.c:119`; VESC Tool reads the
        // first command-31 data item at `ui.qml.in:853-925` as speed.
        assert_eq!(bytes.len(), baseline.as_bytes().len());
        assert_eq!(&bytes[..12], &baseline.as_bytes()[..12]);
        assert_eq!(&bytes[18..20], &expected);
        assert_eq!(&bytes[20..], &baseline.as_bytes()[20..]);
    }
}

#[test]
fn command_31_qml_visible_motor_speed_is_kilometres_per_hour() {
    let response = encode_float_out_boy_realtime_data_response(
        &sample_payloads_with_speed(1.0),
        SystemInstant::from_ticks(0),
    );
    let bytes = response.as_bytes();
    let qml_value = decode_normal_float16([bytes[18], bytes[19]]);

    assert!((qml_value - 3.6).abs() < 0.001);
}

fn decode_normal_float16(bytes: [u8; 2]) -> f32 {
    let bits = u16::from_be_bytes(bytes);
    let sign = if bits & 0x8000 == 0 { 1.0 } else { -1.0 };
    let exponent = i32::from((bits >> 10) & 0x1f) - 15;
    let significand = 1.0 + f32::from(bits & 0x03ff) / 1024.0;
    sign * significand * 2.0_f32.powi(exponent)
}

#[track_caller]
fn assert_f32_be(bytes: &[u8], offset: usize, expected: f32) {
    assert_eq!(
        u32::from_be_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]),
        expected.to_bits(),
    );
}

#[track_caller]
fn assert_f32_auto_be(bytes: &[u8], offset: usize, expected: f32) {
    assert_eq!(
        u32::from_be_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]),
        vescpkg_rs::protocol_buffer::float32_auto_bits(expected),
    );
}

#[cfg(not(target_arch = "arm"))]
mod proptests {
    use proptest::prelude::{
        BoxedStrategy, Just, ProptestConfig, Strategy, any, prop_assert, prop_assert_eq,
        prop_oneof, proptest,
    };
    use vescpkg_rs::{
        AmpHoursCharged, AmpHoursDischarged, Angle, BatteryCurrent, BatteryLevel, BatteryVoltage,
        Charge, Current, DirectionalMotorCurrent, Distance, DutyCycle, ElectricalSpeed, Energy,
        FirmwareFaultWireCode, MosfetTemperature, MotorCurrent, MotorTemperature, OdometerMeters,
        Rpm, SampleRate, SignedRatio, Speed, SystemInstant, Temperature, TripDistance,
        VehicleSpeed, VescSeconds, Voltage, WattHoursCharged, WattHoursDischarged,
    };

    use crate::motor_torque::MotorTorque;
    use crate::protocol::{
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
        FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY,
        FloatOutBoyAllDataPayloads, FloatOutBoyAppDataCommand, FloatOutBoyBeepReason,
        FloatOutBoyChargingState, FloatOutBoyDarkRideState, FloatOutBoyDataRecorderFlags,
        FloatOutBoyFootpadSample, FloatOutBoyFootpadState, FloatOutBoyMode,
        FloatOutBoyRealtimeAtrAccelerationDiff, FloatOutBoyRealtimeAtrSpeedBoost,
        FloatOutBoyRealtimeAtrTransitionBoost, FloatOutBoyRealtimeControlLatency,
        FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeLiveValues,
        FloatOutBoyRealtimeMotorCurrents, FloatOutBoyRealtimeMotorTemperatures,
        FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeRuntimeSetpoints,
        FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail, FloatOutBoyRideState,
        FloatOutBoyRunState, FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
        FloatOutBoyWheelSlipState, encode_float_out_boy_get_realtime_data_response_with_remote,
        encode_float_out_boy_realtime_data_response_with_runtime,
        encode_float_out_boy_realtime_selected_response,
    };

    const REALTIME_DATA_CAPACITY: usize = 85;

    fn arb_telemetry_f32() -> impl Strategy<Value = f32> {
        prop_oneof![
            4 => any::<f32>(),
            1 => Just(f32::NAN),
            1 => Just(f32::INFINITY),
            1 => Just(f32::NEG_INFINITY),
            1 => Just(f32::MAX),
            1 => Just(f32::MIN),
            1 => Just(1.25e-38_f32),
            1 => Just(0.0_f32),
            1 => Just(-0.0_f32),
        ]
    }

    fn arb_ride_state() -> impl Strategy<Value = FloatOutBoyRideState> {
        let arb_run = (0_u8..=3).prop_map(|id| {
            FloatOutBoyRunState::try_from(id).unwrap_or(FloatOutBoyRunState::Startup)
        });
        let arb_mode = (0_u8..=2)
            .prop_map(|id| FloatOutBoyMode::try_from(id).unwrap_or(FloatOutBoyMode::Normal));
        let arb_adj = prop_oneof![
            Just(FloatOutBoySetpointAdjustment::None),
            Just(FloatOutBoySetpointAdjustment::Centering),
            Just(FloatOutBoySetpointAdjustment::ReverseStop),
            Just(FloatOutBoySetpointAdjustment::PushbackSpeed),
            Just(FloatOutBoySetpointAdjustment::PushbackDuty),
            Just(FloatOutBoySetpointAdjustment::PushbackError),
            Just(FloatOutBoySetpointAdjustment::PushbackHighVoltage),
            Just(FloatOutBoySetpointAdjustment::PushbackLowVoltage),
            Just(FloatOutBoySetpointAdjustment::PushbackTemperature),
        ];
        let arb_stop = (0_u8..=7).prop_map(|id| {
            FloatOutBoyStopCondition::try_from(id).unwrap_or(FloatOutBoyStopCondition::None)
        });
        let arb_charging = prop_oneof![
            Just(FloatOutBoyChargingState::NotCharging),
            Just(FloatOutBoyChargingState::Charging),
        ];
        let arb_wheelslip = prop_oneof![
            Just(FloatOutBoyWheelSlipState::None),
            Just(FloatOutBoyWheelSlipState::Detected),
        ];
        let arb_darkride = prop_oneof![
            Just(FloatOutBoyDarkRideState::Upright),
            Just(FloatOutBoyDarkRideState::Active),
        ];

        (
            arb_run,
            arb_mode,
            arb_adj,
            arb_stop,
            arb_charging,
            arb_wheelslip,
            arb_darkride,
        )
            .prop_map(
                |(run_state, mode, adjustment, stop, charging, wheelslip, darkride)| {
                    FloatOutBoyRideState::new(run_state, mode, adjustment, stop)
                        .with_charging(charging)
                        .with_wheelslip(wheelslip)
                        .with_darkride(darkride)
                },
            )
            .boxed()
    }

    fn arb_all_data_payloads() -> BoxedStrategy<FloatOutBoyAllDataPayloads> {
        (
            proptest::collection::vec(arb_telemetry_f32(), 32),
            arb_ride_state(),
            0_u8..=19,
            0_u8..=3,
            any::<bool>(),
            any::<bool>(),
            any::<u64>(),
        )
            .prop_map(
                |(f, ride_state, beep_id, footpad_id, has_opt_curr, has_opt_temp, odometer)| {
                    let footpad = FloatOutBoyFootpadSample::new(
                        Voltage::from_volts(f[0]),
                        Voltage::from_volts(f[1]),
                        FloatOutBoyFootpadState::try_from(footpad_id)
                            .unwrap_or(FloatOutBoyFootpadState::None),
                    );
                    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
                        Angle::from_degrees(f[2]),
                        Angle::from_degrees(f[3]),
                        Angle::from_degrees(f[4]),
                        Angle::from_degrees(f[5]),
                        Angle::from_degrees(f[6]),
                        Angle::from_degrees(f[7]),
                    );
                    let currents = FloatOutBoyRealtimeMotorCurrents::new(
                        MotorCurrent::new(Current::from_amps(f[8])),
                        DirectionalMotorCurrent::new(Current::from_amps(f[9])),
                        DirectionalMotorCurrent::new(Current::from_amps(f[10])),
                        BatteryCurrent::new(Current::from_amps(f[11])),
                    );
                    let temps = FloatOutBoyRealtimeMotorTemperatures::new(
                        MosfetTemperature::new(Temperature::from_degrees_celsius(f[12])),
                        MotorTemperature::new(Temperature::from_degrees_celsius(f[13])),
                    );
                    let beep = FloatOutBoyBeepReason::try_from(beep_id)
                        .unwrap_or(FloatOutBoyBeepReason::None);
                    FloatOutBoyAllDataPayloads::new(
                        MotorCurrent::new(Current::from_amps(f[14])),
                        Angle::from_radians(f[15]),
                        Angle::from_radians(f[16]),
                        Angle::from_radians(f[17]),
                        ride_state,
                        beep,
                        footpad,
                        setpoints,
                        MotorTorque::from_newton_meters(f[18]),
                        BatteryVoltage::new(Voltage::from_volts(f[19])),
                        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(f[20])),
                        VehicleSpeed::new(Speed::from_meters_per_second(f[21])),
                        currents,
                        DutyCycle::new(SignedRatio::clamped(f[22])),
                        has_opt_curr.then(|| MotorCurrent::new(Current::from_amps(f[23]))),
                        TripDistance::new(Distance::from_meters(f[24])),
                        temps,
                        has_opt_temp.then(|| Temperature::from_degrees_celsius(f[25])),
                        OdometerMeters::from_meters(odometer),
                        AmpHoursDischarged::new(Charge::from_amp_hours(f[26])),
                        AmpHoursCharged::new(Charge::from_amp_hours(f[27])),
                        WattHoursDischarged::new(Energy::from_watt_hours(f[28])),
                        WattHoursCharged::new(Energy::from_watt_hours(f[29])),
                        BatteryLevel::from_fraction(f[30]),
                        BatteryCurrent::new(Current::from_amps(f[31])),
                        BatteryVoltage::new(Voltage::from_volts(f[19])),
                    )
                },
            )
            .boxed()
    }

    fn arb_live_values() -> BoxedStrategy<FloatOutBoyRealtimeLiveValues> {
        proptest::collection::vec(arb_telemetry_f32(), 7)
            .prop_map(|f| {
                FloatOutBoyRealtimeLiveValues::new(
                    VescSeconds::from_seconds(f[0]),
                    SampleRate::from_hertz(f[1]),
                    FloatOutBoyRealtimeControlLatency::from_milliseconds(f[2]),
                    SignedRatio::clamped(f[3]),
                    FloatOutBoyRealtimeAtrAccelerationDiff::from_erpm_delta(f[4]),
                    FloatOutBoyRealtimeAtrSpeedBoost::from_units(f[5]),
                    FloatOutBoyRealtimeAtrTransitionBoost::from_factor(f[6]),
                )
            })
            .boxed()
    }

    #[inline(never)]
    fn sample_gnss_snapshot() -> vescpkg_rs::GnssSnapshot {
        static SNAPSHOT: std::sync::OnceLock<vescpkg_rs::GnssSnapshot> = std::sync::OnceLock::new();
        *SNAPSHOT.get_or_init(|| {
            std::thread::Builder::new()
                .stack_size(8 * 1024 * 1024)
                .spawn(|| {
                    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
                    firmware.gnss().snapshot().expect("GNSS snapshot")
                })
                .expect("spawn gnss fixture thread")
                .join()
                .expect("join gnss fixture thread")
        })
    }

    proptest! {
        #![proptest_config(ProptestConfig {
            cases: 128,
            failure_persistence: None,
            ..ProptestConfig::default()
        })]

        #[test]
        fn realtime_and_legacy_encoders_never_panic_and_match_exact_lengths(
            payloads in arb_all_data_payloads(),
            live_values in arb_live_values(),
            ticks in any::<u32>(),
            alert_mask in any::<u32>(),
            fault_code in any::<u8>(),
            fatal_error in any::<bool>(),
            recording in any::<bool>(),
            remote_raw in arb_telemetry_f32(),
            atr_diff in arb_telemetry_f32(),
        ) {
            let legacy = encode_float_out_boy_get_realtime_data_response_with_remote(
                &payloads,
                SignedRatio::clamped(remote_raw),
                atr_diff,
            );
            prop_assert_eq!(
                &legacy[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::GetRealtimeData.id(),
                ],
                "legacy realtime packet header prefix mismatch"
            );
            prop_assert!(
                legacy.len() <= REALTIME_DATA_CAPACITY,
                "legacy realtime length {} exceeded {REALTIME_DATA_CAPACITY} B",
                legacy.len()
            );

            let recorder = if recording {
                FloatOutBoyDataRecorderFlags::RECORDING
            } else {
                FloatOutBoyDataRecorderFlags::empty()
            };
            let header = FloatOutBoyRealtimeDataHeader::new(
                SystemInstant::from_ticks(ticks),
                payloads.ride_state(),
                payloads.footpad().state(),
                payloads.beep_reason(),
            )
            .with_fatal_error(fatal_error)
            .with_data_recorder(recorder);
            let tail = FloatOutBoyRealtimeTail::new(
                alert_mask,
                FirmwareFaultWireCode::from_wire_code(fault_code),
            );

            let response = encode_float_out_boy_realtime_data_response_with_runtime(
                &payloads,
                header,
                tail,
                live_values,
            );
            let bytes = response.as_bytes();

            let running = payloads.ride_state().run_state() == FloatOutBoyRunState::Running;
            let charging = payloads.ride_state().charging() == FloatOutBoyChargingState::Charging;
            let runtime_bytes = if running {
                FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS.len() * 2
            } else {
                0
            };
            let charging_bytes = if charging { 4 } else { 0 };
            let expected_len = 12
                + FLOAT_OUT_BOY_REALTIME_DATA_ITEMS.len() * 2
                + runtime_bytes
                + charging_bytes
                + 9;

            prop_assert_eq!(
                &bytes[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::RealtimeData.id(),
                ],
                "command-31 header prefix mismatch"
            );
            prop_assert_eq!(
                bytes.len(),
                expected_len,
                "command-31 length mismatch (running={}, charging={})",
                running,
                charging
            );
            prop_assert!(
                bytes.len() <= REALTIME_DATA_CAPACITY,
                "command-31 length {} exceeded {REALTIME_DATA_CAPACITY} B cap",
                bytes.len()
            );
        }

        #[test]
        fn selected_realtime_encoder_never_panics_and_matches_exact_length_formula(
            flags in any::<u8>(),
            primary_mask in any::<u32>(),
            secondary_mask in any::<u32>(),
            ticks in any::<u32>(),
            include_gnss in any::<bool>(),
            payloads in arb_all_data_payloads(),
            live_values in arb_live_values(),
        ) {
            let mut request_bytes = [0_u8; 9];
            request_bytes[0] = flags;
            request_bytes[1..5].copy_from_slice(&primary_mask.to_be_bytes());
            request_bytes[5..9].copy_from_slice(&secondary_mask.to_be_bytes());
            let request = FloatOutBoyRealtimeSelectedRequest::parse(&request_bytes)
                .expect("9-byte command-33 request must parse");

            let header = FloatOutBoyRealtimeDataHeader::new(
                SystemInstant::from_ticks(ticks),
                payloads.ride_state(),
                payloads.footpad().state(),
                payloads.beep_reason(),
            );
            let gnss = include_gnss.then(sample_gnss_snapshot);

            let response = encode_float_out_boy_realtime_selected_response(
                request,
                &payloads,
                header,
                live_values,
                gnss,
            );
            let bytes = response.as_bytes();

            let scalar_width = match request.precision() {
                FloatOutBoyRealtimePrecision::Float16 => 2_usize,
                FloatOutBoyRealtimePrecision::Float32 => 4_usize,
            };
            let mask_one_bytes = usize::from(primary_mask & 1 != 0)
                + if primary_mask & (1 << 1) != 0 { 4 } else { 0 }
                + usize::try_from((primary_mask & 0x7fff_ffc0).count_ones())
                    .unwrap_or_default()
                    * scalar_width;
            let gnss_bytes = if gnss.is_some() {
                (if secondary_mask & (1 << 9) != 0 { 8 } else { 0 })
                    + (if secondary_mask & (1 << 10) != 0 { 8 } else { 0 })
                    + usize::try_from((secondary_mask & 0x0000_3800).count_ones())
                        .unwrap_or_default()
                        * scalar_width
                    + (if secondary_mask & (1 << 14) != 0 { 4 } else { 0 })
            } else {
                0
            };
            let mask_two_bytes = (if secondary_mask & 1 != 0 { 4 } else { 0 })
                + usize::try_from((secondary_mask & 0x0000_01fe).count_ones())
                    .unwrap_or_default()
                    * scalar_width
                + gnss_bytes;
            let expected_len = 15 + mask_one_bytes + mask_two_bytes;

            prop_assert_eq!(
                &bytes[..2],
                &[
                    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                    FloatOutBoyAppDataCommand::RealtimeDataSelected.id(),
                ],
                "command-33 header prefix mismatch"
            );
            prop_assert_eq!(
                bytes.len(),
                expected_len,
                "command-33 length mismatch for masks ({:#010x}, {:#010x})",
                primary_mask,
                secondary_mask
            );
            prop_assert!(
                bytes.len() <= FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY,
                "command-33 length {} exceeded selected-realtime cap {FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY}",
                bytes.len()
            );
        }
    }
}
