use super::FloatOutBoyPackageState;
use crate::motor_torque::REFLOAT_COMPAT_TORQUE_CONSTANT;
use crate::package::test_support::{
    run_stationary_imu_tick, sample_all_data_payloads, sample_all_data_payloads_with_ride_state,
};
use crate::protocol::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataMode, FloatOutBoyAllDataPayloads,
    FloatOutBoyAppDataCommand, FloatOutBoyDarkRideState, FloatOutBoyFootpadSample,
    FloatOutBoyFootpadState, FloatOutBoyMode, FloatOutBoyRealtimeRuntimeSetpoints,
    FloatOutBoyRunState, FloatOutBoyWheelSlipState,
};
use std::vec::Vec;
use vescpkg_rs::prelude::*;
use vescpkg_rs::test_support::FirmwareTest;

#[test]
fn zero_current_filter_frequency_uses_refloat_twenty_hertz_fallback() {
    let mut filter = vescpkg_rs::BiquadLowPass::default();
    filter.configure(
        super::motor_runtime::current_filter_frequency(Frequency::ZERO),
        SampleRate::from_hertz(832.0),
        0.707,
    );

    let directional = -6.75;
    let filtered = filter.process(directional);
    assert!(filtered < 0.0);
    assert!(filtered > directional);
}

fn handle_all_data_mode(
    state: &mut FloatOutBoyPackageState,
    now: TimestampTicks,
    telemetry: &impl vescpkg_rs::MotorTelemetry,
    mode: u8,
) -> Option<Vec<u8>> {
    let mut packet = None;
    let mut now = || now;
    let mut reply = |bytes: &[u8]| {
        packet = Some(Vec::from(bytes));
        true
    };

    state
        .handle_packet_with_telemetry(
            telemetry,
            &mut now,
            &mut reply,
            &[
                FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
                FloatOutBoyAppDataCommand::GetAllData.id(),
                mode,
            ],
        )
        .then_some(packet)
        .flatten()
}

#[test]
fn mode2_distance_refreshes_from_motor_telemetry() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings =
        FirmwareTest::new().with_trip_distance(TripDistance::new(Distance::from_meters(12.5)));
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let packet = handle_all_data_mode(&mut state, app_data, &telemetry, 2).unwrap();
    assert_eq!(packet.len(), 41);
    assert_eq!(
        u32::from_be_bytes(packet[34..38].try_into().unwrap()),
        12.5_f32.to_bits()
    );
}

#[test]
fn mode2_temperatures_refresh_from_motor_telemetry() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings = FirmwareTest::new().with_temperatures(
        MosfetTemperature::new(Temperature::from_degrees_celsius(37.0)),
        MotorTemperature::new(Temperature::from_degrees_celsius(48.5)),
    );
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let packet = handle_all_data_mode(&mut state, app_data, &telemetry, 2).unwrap();
    assert_eq!(packet.len(), 41);
    assert_eq!(&packet[38..40], &[74, 97]);
}

#[test]
fn motor_temperature_limit_starts_are_typed_firmware_config() {
    let firmware = FirmwareTest::new().with_temperature_limit_starts(
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(82.0)),
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(91.0)),
    );

    assert_eq!(
        firmware.telemetry().mosfet_temperature_limit_start(),
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(82.0))
    );
    assert_eq!(
        firmware.telemetry().motor_temperature_limit_start(),
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(91.0))
    );
}

#[test]
fn mode3_ride_totals_refresh_from_motor_telemetry() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings = FirmwareTest::new().with_ride_totals(
        OdometerMeters::from_meters(123_456),
        AmpHoursDischarged::new(Charge::from_amp_hours(3.2)),
        AmpHoursCharged::new(Charge::from_amp_hours(0.8)),
        WattHoursDischarged::new(Energy::from_watt_hours(170.0)),
        WattHoursCharged::new(Energy::from_watt_hours(18.5)),
        BatteryLevel::from_fraction(1.10),
    );
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let packet = handle_all_data_mode(&mut state, app_data, &telemetry, 3).unwrap();
    assert_eq!(packet.len(), 54);
    assert_eq!(
        &packet[41..54],
        &[0, 1, 226, 64, 0, 32, 0, 8, 0, 170, 0, 19, 220]
    );
}

#[test]
fn fault_response_skips_mode_telemetry_refresh() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings = FirmwareTest::new()
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let packet = handle_all_data_mode(&mut state, app_data, &telemetry, 4).unwrap();
    assert_eq!(packet, &[101, 10, 69, 5]);
}

#[test]
fn unknown_fault_fails_closed_without_emitting_normal_data() {
    let app_data = TimestampTicks::from_ticks(0);
    let bindings = FirmwareTest::new().with_firmware_fault(FirmwareFault::Unknown);
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    assert_eq!(
        handle_all_data_mode(&mut state, app_data, &telemetry, 4),
        None
    );
}

#[test]
fn base_all_data_does_not_refresh_distance_or_temperatures() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings =
        FirmwareTest::new().with_trip_distance(TripDistance::new(Distance::from_meters(12.5)));
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    assert_eq!(
        handle_all_data_mode(
            &mut state,
            app_data,
            &telemetry,
            FloatOutBoyAllDataMode::from_source_id(1).source_id(),
        )
        .unwrap()
        .len(),
        34
    );
}

#[test]
fn base_battery_voltage_refreshes_from_motor_telemetry() {
    let app_data = TimestampTicks::from_ticks(0);

    let bindings =
        FirmwareTest::new().with_input_voltage(InputVoltage::new(Voltage::from_volts(84.2)));
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    let packet = handle_all_data_mode(
        &mut state,
        app_data,
        &telemetry,
        FloatOutBoyAllDataMode::from_source_id(1).source_id(),
    )
    .unwrap();
    assert_eq!(packet.len(), 34);
    assert_eq!(&packet[22..24], &[3, 74]);
}

#[test]
fn motor_runtime_tracks_typed_float_out_boy_wheelslip_duty_inputs() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::ZERO),
            VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
            TotalMotorCurrent::new(Current::ZERO),
            InputCurrent::new(Current::ZERO),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.84)),
        )
        .with_duty_cycle_limit(DutyCycleLimit::new(Ratio::from_ratio_const(0.95)));
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    state.refresh_motor_runtime_state(&firmware.telemetry());

    assert_eq!(state.motor_duty_raw, Ratio::from_ratio_const(0.84));
    assert_eq!(
        state.motor_config.duty_max_with_margin,
        DutyCycleLimit::new(Ratio::from_ratio_const(0.90))
    );
}

#[test]
fn auxiliary_tick_refreshes_only_motor_config_after_strict_half_second() {
    let firmware = FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1_234.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(5.5)),
            TotalMotorCurrent::new(Current::from_amps(12.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(0.25)),
        )
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(42.0)),
            MotorCurrentLimit::new(Current::from_amps(17.0)),
        )
        .with_temperature_limit_starts(
            TemperatureLimitStart::new(Temperature::from_degrees_celsius(82.0)),
            TemperatureLimitStart::new(Temperature::from_degrees_celsius(91.0)),
        )
        .with_duty_cycle_limit(DutyCycleLimit::new(Ratio::from_ratio_const(0.93)))
        .with_battery_cell_count(BatteryCellCount::try_new(18).expect("18s battery"));
    let settings = firmware.settings();
    firmware.with_effects(|effects| {
        settings
            .set_input_current_max(effects, InputCurrent::new(Current::from_amps(31.0)))
            .unwrap();
        settings
            .set_input_current_min(effects, InputCurrent::new(Current::from_amps(13.0)))
            .unwrap();
    });
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let initial_electrical_speed = state.all_data_payloads.electrical_speed();
    state.initialize_aux_odometer(OdometerMeters::from_meters(0));
    let mut tick = crate::package::threads::prepare_float_out_boy_aux_thread_tick(
        &mut state,
        TimestampTicks::from_ticks(5_000),
    );
    tick.run(&firmware.telemetry(), 0.5, |_| {});
    state.finish_internal_led_tick(tick);
    assert!(!state.aux_backup_due(OdometerMeters::from_meters(0)));
    assert!(!state.aux_motor_config_refresh_due(TimestampTicks::from_ticks(5_000)));
    assert_eq!(
        state.motor_config.motor_current_limits.positive(),
        MotorCurrentLimit::new(Current::ZERO)
    );

    let mut tick = crate::package::threads::prepare_float_out_boy_aux_thread_tick(
        &mut state,
        TimestampTicks::from_ticks(5_001),
    );
    tick.run(&firmware.telemetry(), 0.501, |_| {});
    state.finish_internal_led_tick(tick);
    assert!(!state.aux_backup_due(OdometerMeters::from_meters(0)));
    let now = TimestampTicks::from_ticks(5_001);
    assert!(state.aux_motor_config_refresh_due(now));
    let config = super::snapshot_motor_config(&firmware.telemetry(), firmware.settings());
    state.finish_aux_motor_config_refresh(config, now);
    assert_eq!(
        state.motor_config.motor_current_limits.positive(),
        MotorCurrentLimit::new(Current::from_amps(42.0))
    );
    assert_eq!(
        state.motor_config.motor_current_limits.negative(),
        MotorCurrentLimit::new(Current::from_amps(17.0))
    );
    assert_eq!(
        state.motor_config.duty_max_with_margin,
        DutyCycleLimit::new(Ratio::from_ratio_const(0.88))
    );
    assert_eq!(
        state.motor_config.battery_current_limits.positive(),
        InputCurrent::new(Current::from_amps(31.0))
    );
    assert_eq!(
        state.motor_config.battery_current_limits.negative(),
        InputCurrent::new(Current::from_amps(13.0))
    );
    assert_eq!(
        state.motor_config.mosfet_temperature_limit_start,
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(82.0))
    );
    assert_eq!(
        state.motor_config.motor_temperature_limit_start,
        TemperatureLimitStart::new(Temperature::from_degrees_celsius(91.0))
    );
    assert_eq!(
        state.motor_config.battery_cell_count,
        BatteryCellCount::try_new(18).ok()
    );
    assert_eq!(
        state.all_data_payloads.electrical_speed(),
        initial_electrical_speed
    );
    assert_f32_eq!(
        state.motor_torque_constant().as_newton_meters_per_amp(),
        0.042
    );
}

#[test]
fn old_firmware_flux_uses_refloat_compatibility_torque_after_config_refresh() {
    let firmware = FirmwareTest::new();
    firmware.with_effects(|effects| {
        effects
            .settings()
            .set_foc_motor_flux_linkage(FluxLinkage::from_webers(0.001))
            .unwrap();
    });
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());

    assert_eq!(
        state.motor_torque_constant(),
        REFLOAT_COMPAT_TORQUE_CONSTANT
    );
}

#[test]
fn snapshot_motor_config_captures_valid_firmware_wheel_radius_and_rejects_out_of_range() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    assert_eq!(state.motor_config.wheel_radius, None);
    assert_f32_eq!(
        state
            .effective_wheel_radius(&crate::trail::TrailConfigV1::DEFAULT)
            .as_meters(),
        0.133
    );

    firmware.with_effects(|effects| {
        effects
            .settings()
            .set_wheel_diameter(Distance::from_meters(0.2921))
            .unwrap();
    });
    state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
    assert_f32_eq!(
        state.motor_config.wheel_radius.unwrap().as_meters(),
        0.14605
    );
    assert_f32_eq!(
        state
            .effective_wheel_radius(&crate::trail::TrailConfigV1::DEFAULT)
            .as_meters(),
        0.14605
    );

    for out_of_range_diameter_m in [0.08_f32, 1.2] {
        firmware.with_effects(|effects| {
            effects
                .settings()
                .set_wheel_diameter(Distance::from_meters(out_of_range_diameter_m))
                .unwrap();
        });
        state.refresh_motor_config_runtime_state(&firmware.telemetry(), firmware.settings());
        assert_eq!(
            state.motor_config.wheel_radius, None,
            "expected None for firmware wheel diameter {out_of_range_diameter_m}"
        );
        assert_f32_eq!(
            state
                .effective_wheel_radius(&crate::trail::TrailConfigV1::DEFAULT)
                .as_meters(),
            0.133
        );
    }

    for invalid_diameter_m in [0.0_f32, -0.25, 0.08, 1.2, f32::NAN, f32::INFINITY] {
        assert_eq!(
            super::motor_runtime::wheel_radius_from_firmware_diameter(Distance::from_meters(
                invalid_diameter_m
            )),
            None,
            "expected None for wheel diameter {invalid_diameter_m}"
        );
    }
}

#[test]
fn realtime_voltage_and_temperatures_refresh_from_motor_telemetry() {
    let now = TimestampTicks::from_ticks(0);
    let bindings = FirmwareTest::new().with_input_voltage_and_temperatures(
        InputVoltage::new(Voltage::from_volts(84.2)),
        MosfetTemperature::new(Temperature::from_degrees_celsius(37.0)),
        MotorTemperature::new(Temperature::from_degrees_celsius(48.5)),
    );
    let telemetry = bindings.telemetry();
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    let mut packet = Vec::new();
    let mut now = || now;
    let mut reply = |bytes: &[u8]| {
        packet.extend_from_slice(bytes);
        true
    };

    assert!(state.handle_packet_with_telemetry(
        &telemetry,
        &mut now,
        &mut reply,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    // Float Out Boy writes realtime values as float16 at `third_party/float-out-boy/src/main.c:1943-1954`
    // using `buffer_append_float16_auto` from `third_party/float-out-boy/src/conf/buffer.c:143-145`.
    assert_eq!(packet.len(), 59);
    assert_eq!(&packet[..3], &[101, 31, 4]);
    assert_eq!(&packet[30..32], &[85, 67]);
    assert_eq!(&packet[34..38], &[80, 160, 82, 16]);
}

#[test]
fn darkride_traction_loss_refreshes_like_float_out_boy_loop() {
    let now = TimestampTicks::from_ticks(1_234);
    let firmware = FirmwareTest::new().with_runtime_motor(
        ElectricalSpeed::new(Rpm::from_revolutions_per_minute(-3_000.0)),
        VehicleSpeed::new(Speed::from_meters_per_second(0.0)),
        TotalMotorCurrent::new(Current::from_amps(0.0)),
        InputCurrent::new(Current::from_amps(0.0)),
        DutyCycle::new(SignedRatio::from_ratio_const(0.5)),
    );
    firmware.set_imu_ready(true);
    firmware.set_imu_attitude(
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
        Angle::from_radians(0.0),
    );
    let telemetry = firmware.telemetry();
    let imu = firmware.imu();
    let payloads = sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Running,
        FloatOutBoyMode::Normal,
    );
    let ride_state = payloads
        .ride_state()
        .with_darkride(FloatOutBoyDarkRideState::Active);
    let no_footpads = FloatOutBoyFootpadSample::new(
        Voltage::from_volts(0.0),
        Voltage::from_volts(0.0),
        FloatOutBoyFootpadState::None,
    );
    let setpoint = Angle::from_degrees(1.0);
    let setpoints = FloatOutBoyRealtimeRuntimeSetpoints::new(
        setpoint, setpoint, setpoint, setpoint, setpoint, setpoint,
    );
    let mut state = FloatOutBoyPackageState::new(
        payloads
            .with_balance_current(MotorCurrent::new(Current::from_amps(10.0)))
            .with_balance_pitch(Angle::from_radians(0.0))
            .with_ride_state(ride_state)
            .with_footpad(no_footpads)
            .with_setpoints(setpoints)
            .with_booster_torque(crate::motor_torque::MotorTorque::from_newton_meters(0.0))
            .with_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.5))),
    );

    state.refresh_runtime_state(&telemetry, &imu, now);
    let expected_wheelslip_ticks = now;
    let mut now = || now;
    let mut discard = |_bytes: &[u8]| true;
    assert!(state.handle_packet_with_runtime(
        &telemetry,
        &imu,
        &mut now,
        &mut discard,
        &[
            FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
            FloatOutBoyAppDataCommand::RealtimeData.id(),
        ],
    ));
    run_stationary_imu_tick(&mut state, Angle::ZERO);

    let ride_state = state.all_data_payloads().ride_state();
    // Upstream detects traction loss from acceleration, ERPM, and duty at
    // `third_party/float-out-boy/src/main.c:551-562`, then freewheels while traction control is set at
    // `third_party/float-out-boy/src/main.c:949-954`.
    assert_eq!(ride_state.wheelslip(), FloatOutBoyWheelSlipState::Detected);
    assert_eq!(
        ride_state.setpoint_adjustment(),
        crate::protocol::FloatOutBoySetpointAdjustment::None
    );
    assert_eq!(state.wheelslip_ticks.started(), expected_wheelslip_ticks);
    assert_f32_eq!(firmware.commanded_current().current().as_amps(), 0.0);
}

#[test]
fn main_frequency_drift_reconfigures_filters_through_frequency_tracking() {
    let firmware = FirmwareTest::new()
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-6.75)));
    let telemetry = super::motor_runtime::snapshot_motor_runtime(&firmware.telemetry());
    let mut state_500hz = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state_500hz.reconfigure_active_config();
    state_500hz.refresh_motor_runtime_state_elapsed(
        &telemetry,
        crate::config::FLOAT_OUT_BOY_MAIN_THREAD_PERIOD,
    );

    let mut state_250hz = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state_250hz.reconfigure_active_config();
    state_250hz
        .frequency_trackers
        .main
        .recalibrate(SampleRate::from_hertz(250.0), TimestampTicks::from_ticks(0));
    state_250hz.check_frequency_tracking(false, TimestampTicks::from_ticks(10_001));
    state_250hz.check_frequency_tracking(false, TimestampTicks::from_ticks(20_002));
    state_250hz.refresh_motor_runtime_state_elapsed(&telemetry, VescSeconds::from_seconds(0.004));

    assert!(
        state_250hz
            .all_data_payloads()
            .filtered_motor_current()
            .current()
            .as_amps()
            < state_500hz
                .all_data_payloads()
                .filtered_motor_current()
                .current()
                .as_amps()
    );
}

#[test]
fn trail_plant_params_and_session_info_agree_on_out_of_band_firmware_torque_constant() {
    let mut state = FloatOutBoyPackageState::new(FloatOutBoyAllDataPayloads::default());
    state.trail_active_config = crate::trail::TrailConfigV1 {
        torque_constant_nm_per_a: 0.0,
        ..crate::trail::TrailConfigV1::DEFAULT
    };

    // Out-of-band firmware K_t (< 0.05 N*m/A) falls back to TorqueConstant::DEFAULT in both
    // Trail runtime physics and reported session metadata.
    state.motor_config.motor_torque_constant = Some(
        crate::motor_torque::MotorTorqueConstant::try_from_newton_meters_per_amp(0.042).unwrap(),
    );
    let plant = state.trail_plant_params(&state.trail_active_config);
    let info = state.trail_session_info();
    assert_eq!(plant.torque_constant, crate::trail::TorqueConstant::DEFAULT);
    assert_f32_eq!(
        info.torque_constant_nm_per_a,
        plant.torque_constant.as_nm_per_a()
    );

    // Valid firmware K_t propagates identically to both runtime plant params and session info.
    state.motor_config.motor_torque_constant = Some(
        crate::motor_torque::MotorTorqueConstant::try_from_newton_meters_per_amp(0.62775).unwrap(),
    );
    let plant_fw = state.trail_plant_params(&state.trail_active_config);
    let info_fw = state.trail_session_info();
    assert_f32_eq!(plant_fw.torque_constant.as_nm_per_a(), 0.62775);
    assert_f32_eq!(info_fw.torque_constant_nm_per_a, 0.62775);

    // Explicit config override takes precedence over firmware K_t.
    state.trail_active_config.torque_constant_nm_per_a = 0.45;
    let plant_override = state.trail_plant_params(&state.trail_active_config);
    let info_override = state.trail_session_info();
    assert_f32_eq!(plant_override.torque_constant.as_nm_per_a(), 0.45);
    assert_f32_eq!(info_override.torque_constant_nm_per_a, 0.45);
}
