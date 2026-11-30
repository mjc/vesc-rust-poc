use crate::domain::encode_float_out_boy_all_data_fault_response;
use crate::domain::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FLOAT_OUT_BOY_REALTIME_DATA_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS, FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS,
    FloatOutBoyAllDataAttitude, FloatOutBoyAllDataBasePayload, FloatOutBoyAllDataMode,
    FloatOutBoyAllDataMode2Payload, FloatOutBoyAllDataMode3Payload, FloatOutBoyAllDataMode4Payload,
    FloatOutBoyAllDataMotorPayload, FloatOutBoyAllDataPayloads, FloatOutBoyAllDataRequest,
    FloatOutBoyAllDataRequestError, FloatOutBoyAllDataStatus, FloatOutBoyAppDataCommand,
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyDarkRideState,
    FloatOutBoyDataRecorderFlags, FloatOutBoyFatalErrorState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeBalanceCurrent,
    FloatOutBoyRealtimeBalancePitch, FloatOutBoyRealtimeBoosterTorque,
    FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem,
    FloatOutBoyRealtimeFilteredMotorCurrent, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimeMotorTemperatures, FloatOutBoyRealtimeRuntimeSetpoint,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRealtimeTail, FloatOutBoyRideState,
    FloatOutBoyRunState, FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition,
    FloatOutBoyWheelSlipState,
};
use crate::leds::{
    FloatOutBoyLedAnimationMode, FloatOutBoyLedBarConfig, FloatOutBoyLedColor,
    FloatOutBoyLedColorOrder, FloatOutBoyLedPin, FloatOutBoyLedPinConfig,
    FloatOutBoyLedStripConfig, FloatOutBoyLedStripOrder, FloatOutBoyLedTransition,
    FloatOutBoyLedsConfig, FloatOutBoyStatusBarConfig,
};
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::LoaderInfo;

#[test]
fn test_package_lib_init_installs_state_and_runs_startup() {
    let _runtime_state = crate::package::test_support::lock_float_out_boy_runtime_state();
    let _firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let mut info = LoaderInfo::new();

    assert!(crate::package_lib_init(&raw mut info));
    // Upstream Float Out Boy v1.2.1 installs `stop`/`Data *` at
    // `third_party/float-out-boy/src/main.c:2431-2432` before the registration tail at
    // `third_party/float-out-boy/src/main.c:2456-2459`; host test builds run
    // the full startup sequence against the `test-support` firmware shims.
    assert!(info.has_stop_handler());
    assert!(info.argument().is_some());
    assert!(vescpkg_rs::test_support::stop_package(&mut info));
}

#[test]
fn package_author_builds_source_startup_all_data_payload() {
    let payloads = FloatOutBoyAllDataPayloads::source_startup();
    assert_eq!(payloads, FloatOutBoyAllDataPayloads::source_startup());
    let response = payloads.encode_response(FloatOutBoyAllDataRequest::new(
        FloatOutBoyAllDataMode::from_source_id(4),
    ));

    assert_eq!(
        payloads.base().status(),
        FloatOutBoyAllDataStatus::new(
            FloatOutBoyRideState::new(
                FloatOutBoyRunState::Startup,
                FloatOutBoyMode::Normal,
                FloatOutBoySetpointAdjustment::None,
                FloatOutBoyStopCondition::None,
            ),
            FloatOutBoyBeepReason::None,
        )
    );
    assert_eq!(
        payloads.base().footpad().state(),
        FloatOutBoyFootpadState::None
    );
    assert_eq!(
        response.as_bytes(),
        &[
            101, 10, 4, 0, 0, 0, 0, 0, 0, 32, 0, 0, 0, 128, 128, 128, 128, 128, 128, 0, 0, 128, 0,
            0, 0, 0, 0, 0, 0, 0, 0, 0, 128, 222, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0, 0,
        ],
    );
}

#[test]
fn package_author_models_float_out_boy_ride_inputs_without_raw_float_handoff() {
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.65),
        Voltage::from_volts(0.72),
        FloatOutBoyFootpadState::Both,
    );
    let attitude = ImuAttitude::new(
        AngleRadians::from_radians(-0.01),
        AngleRadians::from_radians(0.03),
        AngleRadians::from_radians(1.25),
    );
    let angular_rate = ImuAngularRate::from_axes(
        ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(12.0)),
        ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(0.0)),
        ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(-1.0)),
    );
    let electrical_speed = ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2400.0));
    let motor_current = DirectionalMotorCurrent::new(Current::from_amps(8.0));
    let battery_current = BatteryCurrent::new(Current::from_amps(3.0));

    assert_eq!(footpad.state(), FloatOutBoyFootpadState::Both);
    assert_f32_eq!(attitude.pitch().as_radians(), 0.03);
    assert_f32_eq!(angular_rate.roll().as_degrees_per_second(), 12.0);
    assert_f32_eq!(electrical_speed.rpm().as_revolutions_per_minute(), 2400.0);
    assert_f32_eq!(motor_current.current().as_amps(), 8.0);
    assert_f32_eq!(battery_current.current().as_amps(), 3.0);
}

#[test]
fn package_author_reads_float_out_boy_state_as_enums_not_bool_or_integer_flags() {
    let ready_pitch_fault = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::Pitch,
    );
    let running_tiltback = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::PushbackHighVoltage,
        FloatOutBoyStopCondition::None,
    );

    assert_eq!(ready_pitch_fault.float_state_compat(), 6);
    assert_eq!(running_tiltback.float_state_compat(), 2);
    assert_eq!(running_tiltback.setpoint_adjustment_compat(), 4);
    assert_eq!(
        running_tiltback
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .float_state_compat(),
        2
    );
    assert_eq!(
        running_tiltback
            .with_charging(FloatOutBoyChargingState::Charging)
            .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
            .float_state_compat(),
        14
    );
}

#[test]
fn package_author_reads_every_float_out_boy_state_wire_id() {
    for (value, id) in [
        (FloatOutBoyRunState::Disabled, 0),
        (FloatOutBoyRunState::Startup, 1),
        (FloatOutBoyRunState::Ready, 2),
        (FloatOutBoyRunState::Running, 3),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyRunState::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyMode::Normal, 0),
        (FloatOutBoyMode::HandTest, 1),
        (FloatOutBoyMode::Flywheel, 2),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyMode::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyStopCondition::None, 0),
        (FloatOutBoyStopCondition::Pitch, 1),
        (FloatOutBoyStopCondition::Roll, 2),
        (FloatOutBoyStopCondition::SwitchHalf, 3),
        (FloatOutBoyStopCondition::SwitchFull, 4),
        (FloatOutBoyStopCondition::ReverseStop, 5),
        (FloatOutBoyStopCondition::QuickStop, 6),
        (FloatOutBoyStopCondition::ImuTimeout, 7),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyStopCondition::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoySetpointAdjustment::None, 0),
        (FloatOutBoySetpointAdjustment::Centering, 1),
        (FloatOutBoySetpointAdjustment::ReverseStop, 2),
        (FloatOutBoySetpointAdjustment::PushbackSpeed, 5),
        (FloatOutBoySetpointAdjustment::PushbackDuty, 6),
        (FloatOutBoySetpointAdjustment::PushbackError, 7),
        (FloatOutBoySetpointAdjustment::PushbackHighVoltage, 10),
        (FloatOutBoySetpointAdjustment::PushbackLowVoltage, 11),
        (FloatOutBoySetpointAdjustment::PushbackTemperature, 12),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoySetpointAdjustment::try_from(id), Ok(value));
    }
    for (value, id) in [
        (FloatOutBoyBeepReason::None, 0),
        (FloatOutBoyBeepReason::LowVoltage, 1),
        (FloatOutBoyBeepReason::HighVoltage, 2),
        (FloatOutBoyBeepReason::MosfetTemperature, 3),
        (FloatOutBoyBeepReason::MotorTemperature, 4),
        (FloatOutBoyBeepReason::Current, 5),
        (FloatOutBoyBeepReason::Duty, 6),
        (FloatOutBoyBeepReason::Sensors, 7),
        (FloatOutBoyBeepReason::LowBattery, 8),
        (FloatOutBoyBeepReason::Idle, 9),
        (FloatOutBoyBeepReason::Error, 10),
        (FloatOutBoyBeepReason::Speed, 11),
        (FloatOutBoyBeepReason::CellUnderTemperature, 12),
        (FloatOutBoyBeepReason::CellOverTemperature, 13),
        (FloatOutBoyBeepReason::CellLowVoltage, 14),
        (FloatOutBoyBeepReason::CellHighVoltage, 15),
        (FloatOutBoyBeepReason::CellBalance, 16),
        (FloatOutBoyBeepReason::BmsConnection, 17),
        (FloatOutBoyBeepReason::BmsOverTemperature, 18),
        (FloatOutBoyBeepReason::FirmwareFault, 19),
    ] {
        assert_eq!(value.id(), id);
        assert_eq!(FloatOutBoyBeepReason::try_from(id), Ok(value));
    }
}

#[test]
fn package_author_parses_float_out_boy_app_data_commands_as_domain_enum() {
    let commands = [
        (0, FloatOutBoyAppDataCommand::Info),
        (1, FloatOutBoyAppDataCommand::GetRealtimeData),
        (2, FloatOutBoyAppDataCommand::RuntimeTune),
        (3, FloatOutBoyAppDataCommand::TuneDefaults),
        (4, FloatOutBoyAppDataCommand::ConfigSave),
        (5, FloatOutBoyAppDataCommand::ConfigRestore),
        (6, FloatOutBoyAppDataCommand::TuneOther),
        (8, FloatOutBoyAppDataCommand::Booster),
        (9, FloatOutBoyAppDataCommand::PrintInfo),
        (10, FloatOutBoyAppDataCommand::GetAllData),
        (11, FloatOutBoyAppDataCommand::Experiment),
        (12, FloatOutBoyAppDataCommand::Lock),
        (13, FloatOutBoyAppDataCommand::HandTest),
        (14, FloatOutBoyAppDataCommand::TuneTilt),
        (15, FloatOutBoyAppDataCommand::Remote),
        (20, FloatOutBoyAppDataCommand::LightsControl),
        (22, FloatOutBoyAppDataCommand::Flywheel),
        (24, FloatOutBoyAppDataCommand::LcmPoll),
        (25, FloatOutBoyAppDataCommand::LcmLightInfo),
        (26, FloatOutBoyAppDataCommand::LcmLightControl),
        (27, FloatOutBoyAppDataCommand::LcmDeviceInfo),
        (28, FloatOutBoyAppDataCommand::ChargingState),
        (29, FloatOutBoyAppDataCommand::LcmGetBattery),
        (31, FloatOutBoyAppDataCommand::RealtimeData),
        (32, FloatOutBoyAppDataCommand::RealtimeDataIds),
        (33, FloatOutBoyAppDataCommand::RealtimeDataSelected),
        (35, FloatOutBoyAppDataCommand::AlertsList),
        (36, FloatOutBoyAppDataCommand::AlertsControl),
        (41, FloatOutBoyAppDataCommand::DataRecordRequest),
        (42, FloatOutBoyAppDataCommand::DataRecordHeader),
        (43, FloatOutBoyAppDataCommand::DataRecordData),
        (99, FloatOutBoyAppDataCommand::LcmDebug),
    ];

    assert_eq!(FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, 101);
    assert!(commands.into_iter().all(|(id, command)| {
        FloatOutBoyAppDataCommand::try_from(id)
            .is_ok_and(|parsed| parsed == command && parsed.id() == id)
    }));
    assert_eq!(
        FloatOutBoyAppDataCommand::try_from(200)
            .expect_err("unstable command should stay explicit"),
        200
    );
}

#[test]
fn package_author_parses_all_data_requests_without_raw_packet_checks() {
    let request = FloatOutBoyAllDataRequest::parse(&[
        FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
        FloatOutBoyAppDataCommand::GetAllData.id(),
        4,
    ])
    .expect("all-data mode 4 request should parse");

    assert_eq!(request.mode(), FloatOutBoyAllDataMode::from_source_id(4));
    assert_eq!(request.mode().source_id(), 4);
    assert!(request.mode().includes_mode2());
    assert!(request.mode().includes_mode3());
    assert!(request.mode().includes_mode4());
    assert_eq!(
        FloatOutBoyAllDataRequest::parse(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id()
        ])
        .expect_err("truncated request should be rejected"),
        FloatOutBoyAllDataRequestError::Length { actual: 2 }
    );
    assert_eq!(
        FloatOutBoyAllDataRequest::parse(&[102, FloatOutBoyAppDataCommand::GetAllData.id(), 4])
            .expect_err("wrong package ID should be rejected"),
        FloatOutBoyAllDataRequestError::PackageId { value: 102 }
    );
    assert_eq!(
        FloatOutBoyAllDataRequest::parse(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::PrintInfo.id(),
            4
        ])
        .expect_err("wrong command should be rejected"),
        FloatOutBoyAllDataRequestError::Command { value: 9 }
    );
    assert_eq!(
        FloatOutBoyAllDataRequest::parse(&[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::GetAllData.id(),
            9
        ])
        .expect("Float Out Boy source accepts high all-data modes")
        .mode()
        .source_id(),
        9
    );
}

#[test]
fn package_author_builds_realtime_data_header_without_raw_bit_flags() {
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Flywheel,
        FloatOutBoySetpointAdjustment::PushbackLowVoltage,
        FloatOutBoyStopCondition::QuickStop,
    )
    .with_charging(FloatOutBoyChargingState::Charging)
    .with_wheelslip(FloatOutBoyWheelSlipState::Detected)
    .with_darkride(FloatOutBoyDarkRideState::Active);
    let recorder = FloatOutBoyDataRecorderFlags::RECORDING | FloatOutBoyDataRecorderFlags::AUTOSTOP;
    let header = FloatOutBoyRealtimeDataHeader::new(
        TimestampTicks::from_ticks(123_456),
        ride_state,
        FloatOutBoyFootpadState::Both,
        FloatOutBoyBeepReason::FirmwareFault,
    )
    .with_data_recorder(recorder)
    .with_fatal_error(FloatOutBoyFatalErrorState::Present);

    assert_eq!(header.timestamp().as_ticks(), 123_456);
    assert_eq!(header.data_mask_compat(), 0b0000_0111);
    assert_eq!(header.extra_flags_compat(), 1);
    assert_eq!(header.state_flags_compat(), 0x23f3_b613);
}

#[test]
fn package_author_reads_realtime_data_item_ids_as_typed_contract() {
    assert_eq!(
        FLOAT_OUT_BOY_REALTIME_DATA_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
            "control.dt",
            "control.freq",
            "control.latency",
            "speed",
            "erpm",
            "current",
            "dir_current",
            "filt_current",
            "duty_cycle",
            "batt_voltage",
            "batt_current",
            "mosfet_temp",
            "motor_temp",
            "pitch",
            "balance_pitch",
            "roll",
            "adc_left",
            "adc_right",
            "remote.input",
        ]
    );
    assert_eq!(
        FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
            "setpoint",
            "atr.setpoint",
            "brake_tilt.setpoint",
            "torque_tilt.setpoint",
            "turn_tilt.setpoint",
            "remote.setpoint",
            "balance_current",
            "atr.accel_diff",
            "atr.speed_boost",
            "atr.transition_boost",
            "booster.torque",
        ]
    );
    assert_eq!(
        FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS.map(FloatOutBoyRealtimeDataItem::id),
        [
            "control.dt",
            "control.freq",
            "erpm",
            "dir_current",
            "duty_cycle",
            "batt_voltage",
            "pitch",
            "balance_pitch",
            "setpoint",
            "atr.setpoint",
            "torque_tilt.setpoint",
            "balance_current",
            "atr.transition_boost",
        ]
    );
}

#[test]
fn package_author_builds_realtime_tail_without_raw_values() {
    let tail = FloatOutBoyRealtimeTail::new(true, FirmwareFaultWireCode::from_wire_code(12));

    assert!(tail.firmware_fault_active());
    assert_eq!(tail.firmware_fault_code().wire_code(), 12);
}

#[test]
fn package_author_builds_all_data_base_payload_without_raw_values() {
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.62),
        Voltage::from_volts(0.57),
        FloatOutBoyFootpadState::Both,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(1.5)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(0.25)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-0.5)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(0.75)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-0.125)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(2.0)),
    );
    let motor = FloatOutBoyAllDataMotorPayload::new(
        BatteryVoltage::new(Voltage::from_volts(73.5)),
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(2420.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(3.4)),
        FloatOutBoyRealtimeMotorCurrents::new(
            MotorCurrent::new(Current::from_amps(8.25)),
            DirectionalMotorCurrent::new(Current::from_amps(8.25)),
            FloatOutBoyRealtimeFilteredMotorCurrent::new(DirectionalMotorCurrent::new(
                Current::from_amps(8.25),
            )),
            BatteryCurrent::new(Current::from_amps(3.75)),
        ),
        DutyCycle::new(SignedRatio::from_ratio_const(0.34)),
        Some(MotorCurrent::new(Current::from_amps(1.5))),
    );
    let payload = FloatOutBoyAllDataBasePayload::new(
        FloatOutBoyRealtimeBalanceCurrent::new(MotorCurrent::new(Current::from_amps(9.5))),
        FloatOutBoyAllDataAttitude::new(
            FloatOutBoyRealtimeBalancePitch::new(AngleRadians::from_radians(0.03)),
            AngleRadians::from_radians(-0.02),
            AngleRadians::from_radians(0.04),
        ),
        FloatOutBoyAllDataStatus::new(ride_state, FloatOutBoyBeepReason::LowVoltage),
        footpad,
        setpoints,
        FloatOutBoyRealtimeBoosterTorque::new(MotorTorque::from_newton_meters(1.25)),
        motor,
    );

    assert_eq!(payload.status().ride_state().float_state_compat(), 1);
    assert_eq!(payload.status().beep_reason().id(), 1);
    assert_eq!(payload.footpad().state(), FloatOutBoyFootpadState::Both);
    assert_f32_eq!(payload.setpoints().remote().angle().as_degrees(), 2.0);
    assert_f32_eq!(payload.attitude().pitch().as_radians(), 0.04);
    assert_f32_eq!(payload.balance_current().current().current().as_amps(), 9.5);
    assert_f32_eq!(payload.booster_torque().torque().as_newton_meters(), 1.25);
    assert_f32_eq!(
        payload
            .motor()
            .vehicle_speed()
            .speed()
            .as_meters_per_second(),
        3.4
    );
    assert_f32_eq!(
        payload
            .motor()
            .foc_id_current()
            .expect("FOC ID current should be measured")
            .current()
            .as_amps(),
        1.5
    );
}

#[test]
fn package_author_builds_all_data_extension_payloads_without_raw_values() {
    let mode2 = FloatOutBoyAllDataMode2Payload::new(
        TripDistance::new(Distance::from_meters(42.5)),
        FloatOutBoyRealtimeMotorTemperatures::new(
            MosfetTemperature::new(Temperature::from_degrees_celsius(44.0)),
            MotorTemperature::new(Temperature::from_degrees_celsius(51.5)),
        ),
        None,
    );
    let mode3 = FloatOutBoyAllDataMode3Payload::new(
        OdometerMeters::from_meters(123_456),
        AmpHoursDischarged::new(Charge::from_amp_hours(3.2)),
        AmpHoursCharged::new(Charge::from_amp_hours(0.8)),
        WattHoursDischarged::new(Energy::from_watt_hours(170.0)),
        WattHoursCharged::new(Energy::from_watt_hours(18.5)),
        BatteryLevel::from_fraction(0.72),
    );
    let mode4 = FloatOutBoyAllDataMode4Payload::new(
        BatteryCurrent::new(Current::from_amps(1.2)),
        BatteryVoltage::new(Voltage::from_volts(82.4)),
    );

    assert_f32_eq!(mode2.distance_abs().distance().as_meters(), 42.5);
    assert_f32_eq!(
        mode2
            .temperatures()
            .mosfet()
            .temperature()
            .as_degrees_celsius(),
        44.0
    );
    assert!(mode2.battery_temperature().is_none());
    assert_eq!(mode3.odometer().as_meters(), 123_456);
    assert_f32_eq!(mode3.discharged_charge().charge().as_amp_hours(), 3.2);
    assert_f32_eq!(mode3.charged_charge().charge().as_amp_hours(), 0.8);
    assert_f32_eq!(mode3.discharged_energy().energy().as_watt_hours(), 170.0);
    assert_f32_eq!(mode3.charged_energy().energy().as_watt_hours(), 18.5);
    assert_f32_eq!(mode3.battery_level().as_fraction(), 0.72);
    assert_f32_eq!(mode4.current().current().as_amps(), 1.2);
    assert_f32_eq!(mode4.voltage().voltage().as_volts(), 82.4);
}

#[test]
fn package_author_encodes_all_data_base_response_like_float_out_boy_v1_2_1() {
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.60),
        Voltage::from_volts(0.40),
        FloatOutBoyFootpadState::Both,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(1.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(0.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-1.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(2.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-2.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(3.0)),
    );
    let payload = FloatOutBoyAllDataBasePayload::new(
        FloatOutBoyRealtimeBalanceCurrent::new(MotorCurrent::new(Current::from_amps(9.0))),
        FloatOutBoyAllDataAttitude::new(
            FloatOutBoyRealtimeBalancePitch::new(AngleRadians::from_radians(1.2)),
            AngleRadians::from_radians(-0.5),
            AngleRadians::from_radians(2.3),
        ),
        FloatOutBoyAllDataStatus::new(ride_state, FloatOutBoyBeepReason::LowVoltage),
        footpad,
        setpoints,
        FloatOutBoyRealtimeBoosterTorque::new(MotorTorque::from_newton_meters(4.0)),
        FloatOutBoyAllDataMotorPayload::new(
            BatteryVoltage::new(Voltage::from_volts(72.0)),
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
            FloatOutBoyRealtimeMotorCurrents::new(
                MotorCurrent::new(Current::from_amps(5.0)),
                DirectionalMotorCurrent::new(Current::from_amps(5.0)),
                FloatOutBoyRealtimeFilteredMotorCurrent::new(DirectionalMotorCurrent::new(
                    Current::from_amps(5.0),
                )),
                BatteryCurrent::new(Current::from_amps(-2.0)),
            ),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.25)),
            Some(MotorCurrent::new(Current::from_amps(2.0))),
        ),
    );

    assert_eq!(
        payload.encode_base_response(1),
        [
            101, 10, 1, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6,
        ]
    );
}

#[test]
fn package_author_encodes_all_data_fault_response_like_float_out_boy_v1_2_1() {
    assert_eq!(
        encode_float_out_boy_all_data_fault_response(FirmwareFaultWireCode::from_wire_code(5))
            .as_bytes(),
        &[101, 10, 69, 5]
    );
}

fn sample_all_data_response_payloads() -> FloatOutBoyAllDataPayloads {
    let ride_state = FloatOutBoyRideState::new(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
        FloatOutBoySetpointAdjustment::None,
        FloatOutBoyStopCondition::None,
    );
    let footpad = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.60),
        Voltage::from_volts(0.40),
        FloatOutBoyFootpadState::Both,
    );
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(1.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(0.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-1.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(2.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(-2.0)),
        FloatOutBoyRealtimeRuntimeSetpoint::new(AngleDegrees::from_degrees(3.0)),
    );
    FloatOutBoyAllDataPayloads::from_groups(
        FloatOutBoyAllDataBasePayload::new(
            FloatOutBoyRealtimeBalanceCurrent::new(MotorCurrent::new(Current::from_amps(9.0))),
            FloatOutBoyAllDataAttitude::new(
                FloatOutBoyRealtimeBalancePitch::new(AngleRadians::from_radians(1.2)),
                AngleRadians::from_radians(-0.5),
                AngleRadians::from_radians(2.3),
            ),
            FloatOutBoyAllDataStatus::new(ride_state, FloatOutBoyBeepReason::LowVoltage),
            footpad,
            setpoints,
            FloatOutBoyRealtimeBoosterTorque::new(MotorTorque::from_newton_meters(4.0)),
            FloatOutBoyAllDataMotorPayload::new(
                BatteryVoltage::new(Voltage::from_volts(72.0)),
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1200.0)),
                VehicleSpeed::new(Speed::from_meters_per_second(3.0)),
                FloatOutBoyRealtimeMotorCurrents::new(
                    MotorCurrent::new(Current::from_amps(5.0)),
                    DirectionalMotorCurrent::new(Current::from_amps(5.0)),
                    FloatOutBoyRealtimeFilteredMotorCurrent::new(DirectionalMotorCurrent::new(
                        Current::from_amps(5.0),
                    )),
                    BatteryCurrent::new(Current::from_amps(-2.0)),
                ),
                DutyCycle::new(SignedRatio::from_ratio_const(-0.25)),
                Some(MotorCurrent::new(Current::from_amps(2.0))),
            ),
        ),
        FloatOutBoyAllDataMode2Payload::new(
            TripDistance::new(Distance::from_meters(64.0)),
            FloatOutBoyRealtimeMotorTemperatures::new(
                MosfetTemperature::new(Temperature::from_degrees_celsius(44.0)),
                MotorTemperature::new(Temperature::from_degrees_celsius(51.5)),
            ),
            None,
        ),
        FloatOutBoyAllDataMode3Payload::new(
            OdometerMeters::from_meters(123_456),
            AmpHoursDischarged::new(Charge::from_amp_hours(3.2)),
            AmpHoursCharged::new(Charge::from_amp_hours(0.8)),
            WattHoursDischarged::new(Energy::from_watt_hours(170.0)),
            WattHoursCharged::new(Energy::from_watt_hours(18.5)),
            BatteryLevel::from_fraction(0.72),
        ),
        FloatOutBoyAllDataMode4Payload::new(
            BatteryCurrent::new(Current::from_amps(1.2)),
            BatteryVoltage::new(Voltage::from_volts(82.4)),
        ),
    )
}

#[test]
fn package_author_dispatches_all_data_responses_from_typed_request_mode() {
    let payloads = sample_all_data_response_payloads();

    assert_eq!(
        payloads
            .encode_response(FloatOutBoyAllDataRequest::new(
                FloatOutBoyAllDataMode::from_source_id(1)
            ))
            .as_bytes(),
        &[
            101, 10, 1, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6,
        ]
    );
    assert_eq!(
        payloads
            .encode_response(FloatOutBoyAllDataRequest::new(
                FloatOutBoyAllDataMode::from_source_id(2)
            ))
            .as_bytes(),
        &[
            101, 10, 2, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0,
        ]
    );
    assert_eq!(
        payloads
            .encode_response(FloatOutBoyAllDataRequest::new(
                FloatOutBoyAllDataMode::from_source_id(3)
            ))
            .as_bytes(),
        &[
            101, 10, 3, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0, 0,
            1, 226, 64, 0, 32, 0, 8, 0, 170, 0, 19, 144,
        ]
    );
    assert_eq!(
        payloads
            .encode_response(FloatOutBoyAllDataRequest::new(
                FloatOutBoyAllDataMode::from_source_id(9)
            ))
            .as_bytes(),
        &[
            101, 10, 9, 0, 90, 2, 176, 254, 226, 33, 18, 30, 20, 133, 128, 123, 138, 118, 143, 5,
            38, 132, 2, 208, 4, 176, 0, 30, 0, 50, 255, 236, 103, 6, 66, 128, 0, 0, 88, 103, 0, 0,
            1, 226, 64, 0, 32, 0, 8, 0, 170, 0, 19, 144, 0, 12, 3, 56,
        ]
    );
}

#[test]
fn package_author_reads_led_wiring_config_without_raw_numbers() {
    let strip = FloatOutBoyLedStripConfig {
        order: FloatOutBoyLedStripOrder::Second,
        count: 24,
        color_order: FloatOutBoyLedColorOrder::Grbw,
        reverse: true,
    };

    assert_eq!(FloatOutBoyLedPin::B6.id(), 0);
    assert_eq!(FloatOutBoyLedPin::B7.id(), 1);
    assert_eq!(FloatOutBoyLedPin::C9.id(), 2);
    assert_eq!(FloatOutBoyLedPinConfig::PullupTo5v.id(), 0);
    assert_eq!(FloatOutBoyLedPinConfig::NoPullup.id(), 1);
    assert_eq!(FloatOutBoyLedColorOrder::Grb.id(), 0);
    assert_eq!(FloatOutBoyLedColorOrder::Grbw.id(), 1);
    assert_eq!(FloatOutBoyLedColorOrder::Rgb.id(), 2);
    assert_eq!(FloatOutBoyLedColorOrder::Wrgb.id(), 3);
    assert_eq!(FloatOutBoyLedStripOrder::None.id(), 0);
    assert_eq!(FloatOutBoyLedStripOrder::First.id(), 1);
    assert_eq!(FloatOutBoyLedStripOrder::Second.id(), 2);
    assert_eq!(FloatOutBoyLedStripOrder::Third.id(), 3);
    assert_eq!(strip.order, FloatOutBoyLedStripOrder::Second);
    assert_eq!(strip.count, 24);
    assert_eq!(strip.color_order, FloatOutBoyLedColorOrder::Grbw);
    assert!(strip.reverse);
}

#[test]
fn package_author_reads_led_bar_config_without_raw_ids() {
    let bar = FloatOutBoyLedBarConfig {
        brightness: Ratio::from_ratio_const(0.8),
        primary_color: FloatOutBoyLedColor::Gold,
        secondary_color: FloatOutBoyLedColor::Black,
        animation_mode: FloatOutBoyLedAnimationMode::Pulse,
        animation_speed: 1.5,
    };

    let color_ids = [
        (FloatOutBoyLedColor::Black, 0),
        (FloatOutBoyLedColor::WhiteFull, 1),
        (FloatOutBoyLedColor::WhiteRgb, 2),
        (FloatOutBoyLedColor::WhiteSingle, 3),
        (FloatOutBoyLedColor::Red, 4),
        (FloatOutBoyLedColor::Ferrari, 5),
        (FloatOutBoyLedColor::Flame, 6),
        (FloatOutBoyLedColor::Coral, 7),
        (FloatOutBoyLedColor::Sunset, 8),
        (FloatOutBoyLedColor::Sunrise, 9),
        (FloatOutBoyLedColor::Gold, 10),
        (FloatOutBoyLedColor::Orange, 11),
        (FloatOutBoyLedColor::Yellow, 12),
        (FloatOutBoyLedColor::Banana, 13),
        (FloatOutBoyLedColor::Lime, 14),
        (FloatOutBoyLedColor::Acid, 15),
        (FloatOutBoyLedColor::Sage, 16),
        (FloatOutBoyLedColor::Green, 17),
        (FloatOutBoyLedColor::Mint, 18),
        (FloatOutBoyLedColor::Tiffany, 19),
        (FloatOutBoyLedColor::Cyan, 20),
        (FloatOutBoyLedColor::Steel, 21),
        (FloatOutBoyLedColor::Sky, 22),
        (FloatOutBoyLedColor::Azure, 23),
        (FloatOutBoyLedColor::Sapphire, 24),
        (FloatOutBoyLedColor::Blue, 25),
        (FloatOutBoyLedColor::Violet, 26),
        (FloatOutBoyLedColor::Amethyst, 27),
        (FloatOutBoyLedColor::Magenta, 28),
        (FloatOutBoyLedColor::Pink, 29),
        (FloatOutBoyLedColor::Fuchsia, 30),
        (FloatOutBoyLedColor::Lavender, 31),
    ];
    let animation_ids = [
        (FloatOutBoyLedAnimationMode::Solid, 0),
        (FloatOutBoyLedAnimationMode::Fade, 1),
        (FloatOutBoyLedAnimationMode::Pulse, 2),
        (FloatOutBoyLedAnimationMode::Strobe, 3),
        (FloatOutBoyLedAnimationMode::KnightRider, 4),
        (FloatOutBoyLedAnimationMode::Felony, 5),
        (FloatOutBoyLedAnimationMode::RainbowCycle, 6),
        (FloatOutBoyLedAnimationMode::RainbowFade, 7),
        (FloatOutBoyLedAnimationMode::RainbowRoll, 8),
    ];
    let transition_ids = [
        (FloatOutBoyLedTransition::Fade, 0),
        (FloatOutBoyLedTransition::FadeOutIn, 1),
        (FloatOutBoyLedTransition::Cipher, 2),
        (FloatOutBoyLedTransition::MonoCipher, 3),
    ];

    assert!(
        color_ids
            .iter()
            .all(|(color, expected)| color.id() == *expected)
    );
    assert!(
        animation_ids
            .iter()
            .all(|(mode, expected)| mode.id() == *expected)
    );
    assert!(
        transition_ids
            .iter()
            .all(|(transition, expected)| transition.id() == *expected)
    );
    assert!((bar.brightness.as_ratio() - 0.8).abs() < f32::EPSILON);
    assert_eq!(bar.primary_color, FloatOutBoyLedColor::Gold);
    assert_eq!(bar.secondary_color, FloatOutBoyLedColor::Black);
    assert_eq!(bar.animation_mode, FloatOutBoyLedAnimationMode::Pulse);
    assert!((bar.animation_speed - 1.5).abs() < f32::EPSILON);
}

#[test]
fn package_author_reads_status_bar_config_without_raw_scalars() {
    let status = FloatOutBoyStatusBarConfig {
        idle_timeout: 30,
        duty_threshold: Ratio::from_ratio_const(0.12),
        red_bar_percentage: Ratio::from_ratio_const(0.25),
        show_sensors_while_running: true,
        brightness_headlights_on: Ratio::from_ratio_const(0.70),
        brightness_headlights_off: Ratio::from_ratio_const(0.20),
    };

    assert_eq!(status.idle_timeout, 30);
    assert!((status.duty_threshold.as_ratio() - 0.12).abs() < f32::EPSILON);
    assert!((status.red_bar_percentage.as_ratio() - 0.25).abs() < f32::EPSILON);
    assert!(status.show_sensors_while_running);
    assert!((status.brightness_headlights_on.as_ratio() - 0.70).abs() < f32::EPSILON);
    assert!((status.brightness_headlights_off.as_ratio() - 0.20).abs() < f32::EPSILON);
}

#[test]
fn package_author_composes_leds_config_without_raw_flags() {
    let headlights = FloatOutBoyLedBarConfig {
        brightness: Ratio::from_ratio_const(0.9),
        primary_color: FloatOutBoyLedColor::WhiteFull,
        secondary_color: FloatOutBoyLedColor::Black,
        animation_mode: FloatOutBoyLedAnimationMode::Solid,
        animation_speed: 1.0,
    };
    let taillights = FloatOutBoyLedBarConfig {
        brightness: Ratio::from_ratio_const(0.5),
        primary_color: FloatOutBoyLedColor::Red,
        secondary_color: FloatOutBoyLedColor::Black,
        animation_mode: FloatOutBoyLedAnimationMode::Pulse,
        animation_speed: 1.5,
    };
    let status = FloatOutBoyStatusBarConfig {
        idle_timeout: 45,
        duty_threshold: Ratio::from_ratio_const(0.10),
        red_bar_percentage: Ratio::from_ratio_const(0.20),
        show_sensors_while_running: false,
        brightness_headlights_on: Ratio::from_ratio_const(0.75),
        brightness_headlights_off: Ratio::from_ratio_const(0.25),
    };

    let leds = FloatOutBoyLedsConfig {
        on: true,
        headlights_on: true,
        headlights_transition: FloatOutBoyLedTransition::FadeOutIn,
        direction_transition: FloatOutBoyLedTransition::Cipher,
        lifted: crate::leds::FloatOutBoyLiftedLedsConfig {
            lights_off: true,
            status_on_front: true,
        },
        headlights,
        taillights,
        front: headlights,
        rear: taillights,
        status,
        status_idle: taillights,
    };

    assert!(leds.on);
    assert!(leds.headlights_on);
    assert_eq!(
        leds.headlights_transition,
        FloatOutBoyLedTransition::FadeOutIn
    );
    assert_eq!(leds.direction_transition, FloatOutBoyLedTransition::Cipher);
    assert!(leds.lifted.lights_off);
    assert!(leds.lifted.status_on_front);
    assert_eq!(
        leds.headlights.primary_color,
        FloatOutBoyLedColor::WhiteFull
    );
    assert_eq!(leds.taillights.primary_color, FloatOutBoyLedColor::Red);
    assert_eq!(
        leds.front.animation_mode,
        FloatOutBoyLedAnimationMode::Solid
    );
    assert_eq!(leds.rear.animation_mode, FloatOutBoyLedAnimationMode::Pulse);
    assert_eq!(leds.status.idle_timeout, 45);
    assert_eq!(leds.status_idle.primary_color, FloatOutBoyLedColor::Red);
}
