#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for typed motor handbrake commands.

use vescpkg_rs::{
    ActiveMotor, ActiveMotorError, AmpHoursCharged, AmpHoursDischarged, Angle,
    AverageMosfetTemperature, AverageMotorTemperature, BatteryCellCount, BatteryLevel,
    BrakeCurrent, BrakeCurrentRelative, Charge, Current, CurrentOffDelay, CurrentRelative,
    DCurrent, DirectionalMotorCurrent, Distance, DutyCycle, DutyCycleLimit, ElectricalSpeed,
    Energy, EnergyCounterReset, FirmwareFault, FirmwareFaultId, FirmwareFaultWireCode,
    HandbrakeCurrent, HandbrakeRelative, InputCurrent, InputError, MosfetTemperature,
    MotorCommandError, MotorCommandSession, MotorCurrent, MotorCurrentLimit, MotorReleaseOutcome,
    MotorSelection, MotorSessionError, MotorTemperature, OdometerMeters, OpenLoopCurrent,
    OpenLoopPhase, PackageStart, PackageStartError, PeakMosfetTemperature, PeakMotorTemperature,
    PidPosition, PidPositionOffsetPersistence, PwmCallbackError, Ratio, Rpm, SignedRatio,
    SignedTripDistance, Speed, StatefulPackageStart, TachometerReset, TachometerSteps, Temperature,
    TemperatureLimitEnd, TemperatureLimitStart, TotalMotorCurrent, TripDistance, VehicleSpeed,
    VescIfPresence, VescPackage, VescSeconds, WattHoursRemaining,
};

unsafe extern "C" fn test_pwm_callback() {}

#[test]
fn motor_and_temperature_defaults_are_semantic_zeroes() {
    assert_eq!(FirmwareFaultWireCode::default().wire_code(), 0);
    assert_eq!(MotorCurrentLimit::default().current(), Current::ZERO);
    let temperatures = [
        MotorTemperature::default().temperature(),
        MosfetTemperature::default().temperature(),
        AverageMosfetTemperature::default().temperature(),
        PeakMosfetTemperature::default().temperature(),
        AverageMotorTemperature::default().temperature(),
        PeakMotorTemperature::default().temperature(),
        TemperatureLimitStart::default().temperature(),
        TemperatureLimitEnd::default().temperature(),
    ];
    assert!(
        temperatures
            .into_iter()
            .all(|value| value == Temperature::ZERO)
    );
}

#[test]
#[allow(clippy::too_many_lines)]
fn motor_exposes_typed_handbrake_commands() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new()
        .with_runtime_motor(
            ElectricalSpeed::new(Rpm::from_revolutions_per_minute(1500.0)),
            VehicleSpeed::new(Speed::from_meters_per_second(4.5)),
            TotalMotorCurrent::new(Current::from_amps(10.0)),
            InputCurrent::new(Current::from_amps(6.0)),
            DutyCycle::new(SignedRatio::from_ratio_const(-0.2)),
        )
        .with_motor_current_limits(
            MotorCurrentLimit::new(Current::from_amps(40.0)),
            MotorCurrentLimit::new(Current::from_amps(30.0)),
        )
        .with_duty_cycle_limit(DutyCycleLimit::new(Ratio::from_ratio_const(0.85)))
        .with_temperature_limit_starts(
            TemperatureLimitStart::new(Temperature::from_degrees_celsius(70.0)),
            TemperatureLimitStart::new(Temperature::from_degrees_celsius(80.0)),
        )
        .with_battery_cell_count(BatteryCellCount::try_new(12).unwrap())
        .with_ride_totals(
            OdometerMeters::from_meters(0),
            AmpHoursDischarged::new(Charge::from_amp_hours(1.25)),
            AmpHoursCharged::new(Charge::from_amp_hours(2.5)),
            vescpkg_rs::WattHoursDischarged::new(Energy::from_watt_hours(10.0)),
            vescpkg_rs::WattHoursCharged::new(Energy::from_watt_hours(4.0)),
            BatteryLevel::from_fraction(0.0),
        )
        .with_battery_level_remaining(WattHoursRemaining::new(Energy::from_watt_hours(321.0)))
        .with_trip_distance(TripDistance::new(Distance::from_meters(7.0)))
        .with_signed_trip_distance(SignedTripDistance::new(Distance::from_meters(-3.5)))
        .with_directional_motor_current(DirectionalMotorCurrent::new(Current::from_amps(-11.0)))
        .with_d_axis_current(Some(DCurrent::new(Current::from_amps(1.5))))
        .with_firmware_fault(FirmwareFault::Active(FirmwareFaultId::OverTemperatureFet));
    firmware
        .motor()
        .set_handbrake(HandbrakeCurrent::new(Current::from_amps(2.0)))
        .unwrap();
    firmware
        .motor()
        .set_handbrake_relative(HandbrakeRelative::new(Ratio::from_ratio_const(0.25)));
    firmware
        .motor()
        .set_current_relative(CurrentRelative::new(SignedRatio::from_ratio_const(0.4)));
    firmware
        .motor()
        .set_brake_current_relative(BrakeCurrentRelative::new(Ratio::from_ratio_const(0.3)));

    let telemetry = firmware.telemetry();
    assert!(firmware.motor().dc_calibration_done());
    assert_eq!(firmware.motor().selected_motor().unwrap().index(), 1);
    assert_eq!(
        telemetry
            .electrical_speed()
            .rpm()
            .as_revolutions_per_minute(),
        1500.0
    );
    assert_eq!(
        telemetry.vehicle_speed().speed().as_meters_per_second(),
        4.5
    );
    assert_eq!(telemetry.motor_current().current().as_amps(), 10.0);
    assert_eq!(telemetry.d_axis_current().unwrap().current().as_amps(), 1.5);
    assert_eq!(telemetry.q_axis_current().unwrap().current().as_amps(), 2.5);
    assert_eq!(
        telemetry.d_axis_voltage().unwrap().voltage().as_volts(),
        3.5
    );
    assert_eq!(
        telemetry.q_axis_voltage().unwrap().voltage().as_volts(),
        4.5
    );
    assert_eq!(
        telemetry.directional_motor_current().current().as_amps(),
        -11.0
    );
    assert_eq!(telemetry.drive_current_limit().current().as_amps(), 40.0);
    assert_eq!(telemetry.brake_current_limit().current().as_amps(), 30.0);
    assert_eq!(
        telemetry
            .mosfet_temperature_limit_start()
            .temperature()
            .as_degrees_celsius(),
        70.0
    );
    assert_eq!(
        telemetry
            .motor_temperature_limit_start()
            .temperature()
            .as_degrees_celsius(),
        80.0
    );
    assert_eq!(telemetry.duty_cycle_limit().ratio().as_ratio(), 0.85);
    assert_eq!(telemetry.battery_cell_count().unwrap().as_u16(), 12);
    assert_eq!(telemetry.battery_current().current().as_amps(), 6.0);
    assert_eq!(
        telemetry
            .amp_hours_discharged_with(EnergyCounterReset::Reset)
            .charge()
            .as_amp_hours(),
        1.25
    );
    assert_eq!(
        telemetry
            .amp_hours_charged_with(EnergyCounterReset::Reset)
            .charge()
            .as_amp_hours(),
        2.5
    );
    assert_eq!(
        telemetry
            .watt_hours_discharged_with(EnergyCounterReset::Reset)
            .energy()
            .as_watt_hours(),
        10.0
    );
    assert_eq!(
        telemetry
            .watt_hours_charged_with(EnergyCounterReset::Reset)
            .energy()
            .as_watt_hours(),
        4.0
    );
    assert_eq!(
        telemetry
            .amp_hours_discharged_with(EnergyCounterReset::Preserve)
            .charge()
            .as_amp_hours(),
        0.0
    );
    assert_eq!(
        telemetry
            .amp_hours_charged_with(EnergyCounterReset::Preserve)
            .charge()
            .as_amp_hours(),
        0.0
    );
    assert_eq!(
        telemetry
            .watt_hours_discharged_with(EnergyCounterReset::Preserve)
            .energy()
            .as_watt_hours(),
        0.0
    );
    assert_eq!(
        telemetry
            .watt_hours_charged_with(EnergyCounterReset::Preserve)
            .energy()
            .as_watt_hours(),
        0.0
    );
    let battery = telemetry.battery_level_snapshot();
    assert_eq!(battery.level().as_fraction(), 0.0);
    assert_eq!(
        battery.watt_hours_remaining().energy().as_watt_hours(),
        321.0
    );
    assert_eq!(telemetry.duty_cycle().ratio().as_ratio(), -0.2);
    let pwm_lease = unsafe {
        firmware
            .motor()
            .register_pwm_callback(test_pwm_callback)
            .unwrap()
    };
    drop(pwm_lease);
    assert_eq!(
        telemetry.firmware_fault_description(),
        Some("FAULT_CODE_OVER_TEMP_FET"),
    );
    assert_eq!(
        telemetry.firmware_fault_description_for(FirmwareFaultId::OverVoltage.wire_code()),
        Some("FAULT_CODE_OVER_VOLTAGE"),
    );
    assert_eq!(
        telemetry.motor_current_unfiltered().current().as_amps(),
        12.0
    );
    assert_eq!(
        telemetry
            .directional_motor_current_unfiltered()
            .current()
            .as_amps(),
        -12.5
    );
    assert_eq!(
        telemetry.battery_current_unfiltered().current().as_amps(),
        8.0
    );
    assert_eq!(telemetry.average_power().power().as_watts(), 120.0);
    assert_eq!(telemetry.peak_power().power().as_watts(), 240.0);
    assert_eq!(
        telemetry.average_speed().speed().as_meters_per_second(),
        4.0
    );
    assert_eq!(telemetry.peak_speed().speed().as_meters_per_second(), 8.0);
    assert_eq!(telemetry.average_motor_current().current().as_amps(), 6.0);
    assert_eq!(telemetry.peak_motor_current().current().as_amps(), 18.0);
    assert_eq!(
        telemetry
            .average_mosfet_temperature()
            .temperature()
            .as_degrees_celsius(),
        45.0
    );
    assert_eq!(
        telemetry
            .peak_mosfet_temperature()
            .temperature()
            .as_degrees_celsius(),
        60.0
    );
    assert_eq!(
        telemetry
            .average_motor_temperature()
            .temperature()
            .as_degrees_celsius(),
        40.0
    );
    assert_eq!(
        telemetry
            .peak_motor_temperature()
            .temperature()
            .as_degrees_celsius(),
        55.0
    );
    assert_eq!(telemetry.statistics_count_time().as_seconds(), 90.0);
    assert_eq!(
        telemetry.signed_trip_distance().distance().as_meters(),
        -3.5
    );
    assert_eq!(telemetry.trip_distance().distance().as_meters(), 7.0);
    assert_eq!(telemetry.pid_position_setpoint().angle().as_degrees(), 42.0);
    assert_eq!(telemetry.pid_position().angle().as_degrees(), 12.0);
    assert_eq!(telemetry.d_axis_current().unwrap().current().as_amps(), 1.5);
    assert_eq!(telemetry.q_axis_current().unwrap().current().as_amps(), 2.5);
    assert_eq!(
        telemetry.d_axis_voltage().unwrap().voltage().as_volts(),
        3.5
    );
    assert_eq!(
        telemetry.q_axis_voltage().unwrap().voltage().as_volts(),
        4.5
    );
    assert_eq!(
        telemetry.tachometer(TachometerReset::Preserve).as_steps(),
        1234
    );
    assert_eq!(
        telemetry
            .absolute_tachometer(TachometerReset::Reset)
            .steps()
            .as_steps(),
        5678
    );
    assert_eq!(
        firmware
            .telemetry()
            .absolute_tachometer(TachometerReset::Preserve)
            .steps()
            .as_steps(),
        0
    );
    assert_eq!(telemetry.sampling_frequency().as_hertz(), 20_000.0);
    firmware.motor().release_motor();
    assert_eq!(
        firmware
            .motor()
            .wait_for_motor_release(VescSeconds::from_seconds(0.1)),
        Ok(MotorReleaseOutcome::Released)
    );
    firmware.motor().reset_statistics();
    firmware.motor().update_pid_position_offset(
        PidPosition::new(Angle::from_degrees(5.0)),
        PidPositionOffsetPersistence::Persistent,
    );
    assert_eq!(firmware.pid_position_offset().angle().as_degrees(), 5.0);
    assert!(firmware.pid_position_offset_was_stored());
    firmware.motor().update_pid_position_offset(
        PidPosition::new(Angle::from_degrees(6.0)),
        PidPositionOffsetPersistence::Volatile,
    );
    assert_eq!(firmware.pid_position_offset().angle().as_degrees(), 6.0);
    assert!(!firmware.pid_position_offset_was_stored());
    firmware
        .motor()
        .set_odometer(OdometerMeters::from_meters(12_345));
    assert_eq!(firmware.telemetry().odometer().as_meters(), 12_345);
    assert_eq!(
        firmware
            .motor()
            .set_tachometer(TachometerSteps::from_steps(777))
            .as_steps(),
        1234
    );
    assert_eq!(
        firmware
            .telemetry()
            .tachometer(TachometerReset::Preserve)
            .as_steps(),
        777
    );
    firmware
        .motor()
        .set_pid_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(
            1500.0,
        )))
        .unwrap();
    firmware
        .motor()
        .set_pid_position(PidPosition::new(Angle::from_degrees(90.0)))
        .unwrap();
    firmware.motor().select_motor(MotorSelection::LastUsed);
    assert_eq!(
        firmware.motor().selected_motor().unwrap(),
        MotorSelection::LastUsed
    );
    assert_eq!(
        firmware.motor().active_motor().unwrap(),
        ActiveMotor::Motor1
    );

    firmware.motor().select_motor(MotorSelection::Motor2);
    assert_eq!(
        firmware.motor().selected_motor().unwrap(),
        MotorSelection::Motor2
    );
    assert_eq!(
        firmware.motor().active_motor().unwrap(),
        ActiveMotor::Motor2
    );

    firmware.set_isr_active_motor(Some(ActiveMotor::Motor1));
    assert_eq!(
        firmware.motor().selected_motor().unwrap(),
        MotorSelection::Motor2
    );
    assert_eq!(
        firmware.motor().active_motor().unwrap(),
        ActiveMotor::Motor1
    );
    firmware.set_isr_active_motor(None);
    assert_eq!(
        firmware.motor().active_motor().unwrap(),
        ActiveMotor::Motor2
    );

    assert_eq!(ActiveMotor::try_from(0), Err(ActiveMotorError(0)));
    assert_eq!(ActiveMotor::try_from(3), Err(ActiveMotorError(3)));
    assert_eq!(
        MotorSelection::from(ActiveMotor::Motor2),
        MotorSelection::Motor2
    );
    firmware
        .motor()
        .set_duty_cycle_without_ramping(DutyCycle::new(SignedRatio::from_ratio_const(0.2)));
    let advanced = firmware.advanced_foc();
    unsafe {
        advanced
            .set_open_loop_current(
                OpenLoopCurrent::new(Current::from_amps(3.0)),
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(300.0)),
            )
            .unwrap();
        advanced
            .set_open_loop_phase(
                OpenLoopCurrent::new(Current::from_amps(2.0)),
                OpenLoopPhase::new(Angle::from_degrees(45.0)),
            )
            .unwrap();
        advanced
            .set_open_loop_duty(
                DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(200.0)),
            )
            .unwrap();
        advanced
            .set_open_loop_duty_phase(
                DutyCycle::new(SignedRatio::from_ratio_const(0.15)),
                OpenLoopPhase::new(Angle::from_degrees(90.0)),
            )
            .unwrap();
    }
}

#[test]
fn motor_release_outcomes_have_named_predicates() {
    assert!(MotorReleaseOutcome::Released.is_released());
    assert!(!MotorReleaseOutcome::Released.is_timed_out());
    assert!(!MotorReleaseOutcome::TimedOut.is_released());
    assert!(MotorReleaseOutcome::TimedOut.is_timed_out());
}

#[test]
fn motor_selection_rejects_values_outside_the_firmware_contract() {
    assert_eq!(MotorSelection::try_from(0), Ok(MotorSelection::LastUsed));
    assert_eq!(MotorSelection::try_from(1), Ok(MotorSelection::Motor1));
    assert_eq!(MotorSelection::try_from(2), Ok(MotorSelection::Motor2));
    assert!(MotorSelection::try_from(3).is_err());
    assert!(MotorSelection::try_from(-1).is_err());
}

#[test]
fn motor_control_rejects_non_finite_commands_before_ffi() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let motor = firmware.motor();

    assert_eq!(
        motor.set_current(MotorCurrent::new(Current::from_amps(f32::NAN))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.set_current_off_delay(CurrentOffDelay::new(VescSeconds::from_seconds(
            f32::INFINITY,
        ))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.set_brake_current(BrakeCurrent::new(Current::from_amps(f32::NEG_INFINITY))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.set_handbrake(HandbrakeCurrent::new(Current::from_amps(f32::NAN))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.set_pid_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(
            f32::INFINITY,
        ))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.set_pid_position(PidPosition::new(Angle::from_degrees(f32::NAN))),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.wait_for_motor_release(VescSeconds::from_seconds(f32::NAN)),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.wait_for_motor_release(VescSeconds::from_seconds(f32::INFINITY)),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );
    assert_eq!(
        motor.wait_for_motor_release(VescSeconds::from_seconds(f32::NEG_INFINITY)),
        Err(vescpkg_rs::MotorCommandError::NonFinite)
    );

    assert_eq!(firmware.current_command_count(), 0);
    assert_eq!(firmware.current_off_delay_count(), 0);
    assert_eq!(firmware.brake_current_command_count(), 0);
}

#[test]
fn motor_output_preserves_typed_command_forwarding() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.motor().reset_timeout();
    firmware
        .motor()
        .set_current_off_delay(CurrentOffDelay::new(VescSeconds::from_seconds(0.05)))
        .unwrap();
    firmware
        .motor()
        .set_current(vescpkg_rs::MotorCurrent::new(Current::from_amps(8.0)))
        .unwrap();
    firmware
        .motor()
        .set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(-0.25)));
    firmware
        .motor()
        .set_brake_current(BrakeCurrent::new(Current::from_amps(3.0)))
        .unwrap();

    assert_eq!(firmware.reset_timeout_count(), 1);
    assert_eq!(firmware.current_off_delay_count(), 1);
    assert_eq!(
        firmware
            .commanded_current_off_delay()
            .duration()
            .as_seconds(),
        0.05
    );
    assert_eq!(firmware.current_command_count(), 1);
    assert_eq!(firmware.commanded_current().current().as_amps(), 8.0);
    assert_eq!(firmware.duty_command_count(), 1);
    assert_eq!(firmware.commanded_duty().ratio().as_ratio(), -0.25);
    assert_eq!(firmware.brake_current_command_count(), 1);
    assert_eq!(firmware.commanded_brake_current().current().as_amps(), 3.0);
}

#[test]
fn pwm_registration_reports_absent_optional_slot() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_pwm_available(false);

    assert!(matches!(
        unsafe { firmware.motor().register_pwm_callback(test_pwm_callback) },
        Err(PwmCallbackError::Unavailable)
    ));
}

#[test]
fn advanced_foc_reports_absent_optional_slots() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_open_loop_foc_available(false);
    let advanced = firmware.advanced_foc();

    assert_eq!(
        unsafe {
            advanced.set_open_loop_current(
                OpenLoopCurrent::new(Current::from_amps(1.0)),
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(100.0)),
            )
        },
        Err(vescpkg_rs::AdvancedFocError::Unavailable)
    );
    assert_eq!(
        unsafe {
            advanced.set_open_loop_phase(
                OpenLoopCurrent::new(Current::from_amps(1.0)),
                OpenLoopPhase::new(Angle::from_degrees(30.0)),
            )
        },
        Err(vescpkg_rs::AdvancedFocError::Unavailable)
    );
    assert_eq!(
        unsafe {
            advanced.set_open_loop_duty(
                DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
                ElectricalSpeed::new(Rpm::from_revolutions_per_minute(100.0)),
            )
        },
        Err(vescpkg_rs::AdvancedFocError::Unavailable)
    );
    assert_eq!(
        unsafe {
            advanced.set_open_loop_duty_phase(
                DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
                OpenLoopPhase::new(Angle::from_degrees(30.0)),
            )
        },
        Err(vescpkg_rs::AdvancedFocError::Unavailable)
    );
}

#[test]
fn field_weakening_override_is_explicitly_unsafe_and_firmware_7_optional() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let advanced = firmware.advanced_foc();

    assert_eq!(
        unsafe { advanced.set_field_weakening_override(Current::from_amps(4.25)) },
        Ok(())
    );

    firmware.set_field_weakening_override_available(false);
    assert_eq!(
        unsafe { advanced.set_field_weakening_override(Current::from_amps(4.25)) },
        Err(vescpkg_rs::AdvancedFocError::Unavailable)
    );
}

#[test]
fn advanced_foc_rejects_non_finite_commands_before_ffi() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_open_loop_foc_available(false);
    firmware.set_field_weakening_override_available(false);
    let advanced = firmware.advanced_foc();

    for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        assert_eq!(
            unsafe {
                advanced.set_open_loop_current(
                    OpenLoopCurrent::new(Current::from_amps(bad)),
                    ElectricalSpeed::new(Rpm::from_revolutions_per_minute(100.0)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe {
                advanced.set_open_loop_current(
                    OpenLoopCurrent::new(Current::from_amps(1.0)),
                    ElectricalSpeed::new(Rpm::from_revolutions_per_minute(bad)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe {
                advanced.set_open_loop_phase(
                    OpenLoopCurrent::new(Current::from_amps(bad)),
                    OpenLoopPhase::new(Angle::from_degrees(30.0)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe {
                advanced.set_open_loop_phase(
                    OpenLoopCurrent::new(Current::from_amps(1.0)),
                    OpenLoopPhase::new(Angle::from_degrees(bad)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe {
                advanced.set_open_loop_duty(
                    DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
                    ElectricalSpeed::new(Rpm::from_revolutions_per_minute(bad)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe {
                advanced.set_open_loop_duty_phase(
                    DutyCycle::new(SignedRatio::from_ratio_const(0.1)),
                    OpenLoopPhase::new(Angle::from_degrees(bad)),
                )
            },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
        assert_eq!(
            unsafe { advanced.set_field_weakening_override(Current::from_amps(bad)) },
            Err(vescpkg_rs::AdvancedFocError::NonFinite)
        );
    }
}

fn motor_command_trace(
    firmware: &vescpkg_rs::test_support::FirmwareTest,
) -> (usize, usize, usize, usize, usize) {
    (
        firmware.current_command_count(),
        firmware.duty_command_count(),
        firmware.brake_current_command_count(),
        firmware.current_off_delay_count(),
        firmware.reset_timeout_count(),
    )
}

#[test]
fn motor_session_rejects_failed_preconditions_without_stray_inhibit_or_commands() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let motor = firmware.motor();
    let inputs = firmware.inputs();

    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    assert_eq!(firmware.motor_release_count(), 0);
    assert!(!firmware.shutdown_disabled());

    // Missing motor ABI capabilities.
    firmware.set_presence(VescIfPresence::empty());
    assert_eq!(
        motor.begin_session(inputs).err(),
        Some(MotorSessionError::CapabilityUnavailable)
    );
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    assert_eq!(firmware.motor_release_count(), 0);
    drop(firmware);

    // Missing shutdown-inhibit capability.
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_shutdown_disable_supported(false);
    assert_eq!(
        firmware.motor().begin_session(firmware.inputs()).err(),
        Some(MotorSessionError::CapabilityUnavailable)
    );
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    drop(firmware);

    // Missing output-disabled capability.
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_output_disabled_available(false);
    assert_eq!(
        firmware.motor().begin_session(firmware.inputs()).err(),
        Some(MotorSessionError::CapabilityUnavailable)
    );
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    drop(firmware);

    // Firmware reports output disabled.
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    assert_eq!(
        MotorCommandSession::acquire_with_output_probe(firmware.motor(), firmware.inputs(), || Ok(
            true
        ),)
        .err(),
        Some(MotorSessionError::OutputDisabled)
    );
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    assert_eq!(firmware.motor_release_count(), 0);
    drop(firmware);

    // Exclusive ownership: already owned by another session or shutdown guard.
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let active = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("initial motor session");
    assert!(firmware.shutdown_disabled());
    assert_eq!(
        firmware.motor().begin_session(firmware.inputs()).err(),
        Some(MotorSessionError::AlreadyOwned)
    );
    assert!(firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    drop(active);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(firmware.motor_release_count(), 1);

    let external_inhibit = firmware.inputs().inhibit_shutdown().expect("inhibit");
    assert_eq!(
        MotorCommandSession::acquire(firmware.motor(), firmware.inputs()).err(),
        Some(MotorSessionError::AlreadyOwned)
    );
    assert!(firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));
    assert_eq!(firmware.motor_release_count(), 1);
    drop(external_inhibit);
    assert!(!firmware.shutdown_disabled());
}

#[test]
fn motor_session_commands_and_consuming_end_verify_live_ownership() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));

    let mut session = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("begin motor session");
    assert!(session.is_active());
    assert!(firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));

    session.reset_timeout().expect("reset timeout");
    session
        .set_current_off_delay(CurrentOffDelay::new(VescSeconds::from_seconds(0.05)))
        .expect("off delay");
    session
        .set_current(MotorCurrent::new(Current::from_amps(6.5)))
        .expect("set current");
    session
        .set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.3)))
        .expect("set duty");
    session
        .set_brake_current(BrakeCurrent::new(Current::from_amps(2.5)))
        .expect("set brake");
    session
        .set_handbrake(HandbrakeCurrent::new(Current::from_amps(1.5)))
        .expect("set handbrake");
    session
        .set_pid_speed(ElectricalSpeed::new(Rpm::from_revolutions_per_minute(
            1200.0,
        )))
        .expect("set pid speed");
    session
        .set_pid_position(PidPosition::new(Angle::from_degrees(45.0)))
        .expect("set pid pos");
    session
        .select_motor(MotorSelection::Motor1)
        .expect("select motor");

    assert_eq!(
        session.set_current(MotorCurrent::new(Current::from_amps(f32::NAN))),
        Err(MotorCommandError::NonFinite)
    );
    assert!(session.is_active());

    let trace_before_end = motor_command_trace(&firmware);
    assert_eq!(trace_before_end, (1, 1, 1, 1, 1));
    assert_eq!(firmware.commanded_current().current().as_amps(), 6.5);
    assert_eq!(firmware.commanded_duty().ratio().as_ratio(), 0.3);
    assert_eq!(firmware.commanded_brake_current().current().as_amps(), 2.5);

    let outcome = session
        .end(VescSeconds::from_seconds(0.1))
        .expect("consuming end");
    assert_eq!(outcome, MotorReleaseOutcome::Released);
    assert_eq!(firmware.motor_release_count(), 1);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), trace_before_end);

    let next = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("reacquire after end");
    drop(next);
    assert_eq!(firmware.motor_release_count(), 2);
    assert!(!firmware.shutdown_disabled());
}

#[test]
fn motor_session_handles_timed_out_and_non_finite_release_without_leaking_inhibit() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let mut session = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("begin session");
    session
        .set_current(MotorCurrent::new(Current::from_amps(4.0)))
        .expect("set current");
    let trace_after_command = motor_command_trace(&firmware);

    let outcome = session
        .end_with_release_wait(VescSeconds::from_seconds(0.05), |_, _| {
            Ok(MotorReleaseOutcome::TimedOut)
        })
        .expect("timed-out release returns outcome");
    assert_eq!(outcome, MotorReleaseOutcome::TimedOut);
    assert_eq!(firmware.motor_release_count(), 1);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), trace_after_command);

    let session = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("reacquire after timeout");
    assert_eq!(
        session.end(VescSeconds::from_seconds(f32::NAN)),
        Err(MotorCommandError::NonFinite)
    );
    assert_eq!(firmware.motor_release_count(), 2);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), trace_after_command);
}

#[test]
fn motor_session_drop_cleans_up_on_handler_failure_and_unwind() {
    fn failing_handler(
        firmware: &vescpkg_rs::test_support::FirmwareTest,
    ) -> Result<(), InputError> {
        let mut session = firmware
            .motor()
            .begin_session(firmware.inputs())
            .expect("begin session");
        session
            .set_current(MotorCurrent::new(Current::from_amps(3.0)))
            .expect("set current");
        Err(InputError::FirmwareRejected)
    }

    let firmware = vescpkg_rs::test_support::FirmwareTest::new();

    let result = failing_handler(&firmware);
    assert_eq!(result, Err(InputError::FirmwareRejected));
    assert_eq!(firmware.motor_release_count(), 1);
    assert!(!firmware.shutdown_disabled());

    let trace_before_unwind = motor_command_trace(&firmware);
    let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let mut session = firmware
            .motor()
            .begin_session(firmware.inputs())
            .expect("begin session before panic");
        session
            .set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(-0.15)))
            .expect("set duty");
        panic!("simulated handler failure");
    }));
    assert!(panicked.is_err());
    assert_eq!(firmware.motor_release_count(), 2);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(
        motor_command_trace(&firmware),
        (
            trace_before_unwind.0,
            trace_before_unwind.1 + 1,
            trace_before_unwind.2,
            trace_before_unwind.3,
            trace_before_unwind.4,
        )
    );

    let recovered = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("reacquire after panic cleanup");
    drop(recovered);
    assert_eq!(firmware.motor_release_count(), 3);
    assert!(!firmware.shutdown_disabled());
}

#[derive(Default)]
struct MotorSessionPackageState {
    session: Option<MotorCommandSession>,
}

struct MotorSessionPackage;

impl VescPackage for MotorSessionPackage {
    type State = MotorSessionPackageState;

    fn start(
        start: PackageStart<'_>,
    ) -> Result<StatefulPackageStart<'_, Self::State>, PackageStartError> {
        start.install_runtime_state(MotorSessionPackageState::default())
    }
}

vescpkg_rs::vesc_package!(
    MotorSessionPackage,
    state = MotorSessionPackageState,
    library
);

#[test]
fn package_unload_drops_motor_session_and_restores_shutdown_inhibition() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    assert_eq!(motor_command_trace(&firmware), (0, 0, 0, 0, 0));

    let pkg = firmware
        .start_package::<MotorSessionPackage>()
        .expect("start motor package");
    pkg.with_state_mut(|state| {
        let mut session = firmware
            .motor()
            .begin_session(firmware.inputs())
            .expect("acquire motor session in package");
        session
            .set_current(MotorCurrent::new(Current::from_amps(5.0)))
            .expect("apply motor current");
        state.session = Some(session);
    })
    .expect("state access");

    assert!(firmware.shutdown_disabled());
    assert_eq!(firmware.motor_release_count(), 0);
    let trace_while_active = motor_command_trace(&firmware);
    assert_eq!(trace_while_active, (1, 0, 0, 0, 0));

    assert!(pkg.stop());
    assert_eq!(firmware.motor_release_count(), 1);
    assert!(!firmware.shutdown_disabled());
    assert_eq!(motor_command_trace(&firmware), trace_while_active);

    let next = firmware
        .motor()
        .begin_session(firmware.inputs())
        .expect("reacquire after package unload");
    drop(next);
    assert_eq!(firmware.motor_release_count(), 2);
    assert!(!firmware.shutdown_disabled());
}
