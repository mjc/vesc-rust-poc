use super::*;
use vescpkg_rs::{Rpm, SystemInstant};

#[test]
fn both_channels_must_cross_the_active_threshold() {
    for (left, right, expected) in [
        (0., 0., Pads::Released),
        (0., 2., Pads::Indeterminate),
        (2., 0., Pads::Indeterminate),
        (1.49, 2., Pads::Indeterminate),
        (2., 1.49, Pads::Indeterminate),
        (1., 1., Pads::Indeterminate),
        (1., 0.2, Pads::Indeterminate),
        (2., 2., Pads::Indeterminate),
        (2.001, 0., Pads::One),
        (0., 2.001, Pads::One),
        (2., 2.001, Pads::One),
        (2.001, 2., Pads::One),
        (2.001, 2.001, Pads::Both),
        (f32::NAN, 2., Pads::Invalid),
        (-0.01, 2., Pads::Invalid),
        (2., 3.5, Pads::Invalid),
    ] {
        assert_eq!(
            pads([
                Some(AdcVoltage::from_volts(left)),
                Some(AdcVoltage::from_volts(right))
            ]),
            expected
        );
    }
    assert_eq!(
        pads([None, Some(AdcVoltage::from_volts(2.0))]),
        Pads::Invalid
    );
    assert_eq!(
        pads([Some(AdcVoltage::from_volts(2.0)), None]),
        Pads::Invalid
    );
    assert_eq!(pads([None, None]), Pads::Invalid);
}

#[test]
fn assessment_maps_each_electrical_state_to_frame_fields() {
    let attitude = AttitudeEstimate {
        pitch_rad: 0.0,
        roll_rad: 0.0,
        vertical_mps2: 0.0,
        pitch_rate_rad_s: 0.0,
    };
    let bounds = Bounds::try_symmetric(15.0).unwrap();

    let available = Assessment {
        attitude,
        electrical: ElectricalAssessment::Available {
            bounds,
            margin: Ratio::from_ratio_const(0.42),
            brake_margin: BrakeMargin::Full,
        },
    };
    let (protection, margin, brake_margin) = available.into_frame_fields();
    assert!(
        match protection {
            Protection::Available(_) => true,
            Protection::Unloaded | Protection::Blocked(_) => false,
        },
        "expected Protection::Available, got {protection:?}"
    );
    assert_eq!(margin.as_ratio().to_bits(), 0.42_f32.to_bits());
    assert_eq!(brake_margin, BrakeMargin::Full);

    let unloaded_safe = Assessment {
        attitude,
        electrical: ElectricalAssessment::UnloadedSafe,
    };
    let (protection, margin, brake_margin) = unloaded_safe.into_frame_fields();
    assert!(
        match protection {
            Protection::Unloaded => true,
            Protection::Available(_) | Protection::Blocked(_) => false,
        },
        "expected Protection::Unloaded, got {protection:?}"
    );
    assert_eq!(margin.as_ratio().to_bits(), 0.0_f32.to_bits());
    assert_eq!(brake_margin, BrakeMargin::Inhibited(RollingLimit::Unloaded));

    let (protection, margin, brake_margin) = Assessment::blocked(attitude).into_frame_fields();
    assert!(
        matches!(protection, Protection::Blocked(RollingLimit::Invalid)),
        "expected Protection::Blocked(Invalid), got {protection:?}"
    );
    assert_eq!(margin.as_ratio().to_bits(), 0.0_f32.to_bits());
    assert_eq!(brake_margin, BrakeMargin::Inhibited(RollingLimit::Invalid));
}

#[test]
fn reject_validates_contact_sensors_and_protection_individually() {
    let base = Reading {
        frame: Frame {
            sample: Observation {
                pitch: Angle::ZERO,
                rate: AngularVelocity::ZERO,
                speed: Speed::ZERO,
                iq: Current::ZERO,
                dt: VescSeconds::from_seconds(0.002),
            },
            vertical: Acceleration::ZERO,
            roll: Angle::ZERO,
            acquired: SystemInstant::from_ticks(0),
            pads: Pads::Both,
            protection: Protection::Available(Bounds::try_symmetric(10.0).unwrap()),
        },
        adc: [Voltage::from_volts(2.0); 2],
        volts: Voltage::from_volts(58.0),
        erpm: Rpm::ZERO,
        margin: Ratio::from_ratio_const(0.5),
        duty: SignedRatio::ZERO,
        motor_temp: Temperature::from_degrees_celsius(30.0),
        fet_temp: Temperature::from_degrees_celsius(30.0),
        drive_current_limit: Current::ZERO,
        firmware_fault: vescpkg_rs::FirmwareFault::None,
        brake_margin: BrakeMargin::Full,
        config_generation: 0,
    };
    assert_eq!(base.reject(super::super::Motion::Idle), None);

    let mut invalid_pads = base;
    invalid_pads.frame.pads = Pads::Invalid;
    assert_eq!(
        invalid_pads.reject(super::super::Motion::Idle),
        Some(Stop::Contact)
    );

    let mut bad_rate = base;
    bad_rate.frame.sample.rate = AngularVelocity::from_radians_per_second(MAX_RATE_RAD_S + 0.1);
    assert_eq!(
        bad_rate.reject(super::super::Motion::Idle),
        Some(Stop::Sensor)
    );

    let mut bad_iq = base;
    bad_iq.frame.sample.iq = Current::from_amps(-(MAX_IQ_AMPS + 0.1));
    assert_eq!(
        bad_iq.reject(super::super::Motion::Idle),
        Some(Stop::Sensor)
    );

    let mut bad_dt = base;
    bad_dt.frame.sample.dt = VescSeconds::from_seconds(0.01);
    assert_eq!(
        bad_dt.reject(super::super::Motion::Idle),
        Some(Stop::Sensor)
    );

    let mut blocked = base;
    blocked.frame.protection = Protection::Blocked(RollingLimit::Invalid);
    assert_eq!(
        blocked.reject(super::super::Motion::Idle),
        Some(Stop::Limit(RollingLimit::Invalid))
    );
    assert_eq!(
        blocked.reject(super::super::Motion::Driving),
        Some(Stop::Limit(RollingLimit::Invalid))
    );

    let mut unloaded = base;
    unloaded.frame.protection = Protection::Unloaded;
    assert_eq!(
        unloaded.reject(super::super::Motion::Idle),
        Some(Stop::Limit(RollingLimit::Unloaded))
    );
    assert_eq!(unloaded.reject(super::super::Motion::Driving), None);
}

#[test]
fn caps_non_finite_measurements_and_respects_ceilings() {
    assert_eq!(
        cap_current(Current::from_amps(42.0), Current::from_amps(30.0))
            .as_amps()
            .to_bits(),
        30.0_f32.to_bits()
    );
    assert_eq!(
        cap_current(Current::from_amps(-5.0), Current::from_amps(30.0))
            .as_amps()
            .to_bits(),
        (-5.0_f32).to_bits()
    );
    assert_eq!(
        cap_current(Current::from_amps(f32::NAN), Current::from_amps(30.0)),
        Current::ZERO
    );
    assert_eq!(
        cap_temp(
            Temperature::from_degrees_celsius(90.0),
            Temperature::from_degrees_celsius(75.0)
        )
        .as_degrees_celsius()
        .to_bits(),
        75.0_f32.to_bits()
    );
    assert_eq!(
        cap_temp(
            Temperature::from_degrees_celsius(f32::INFINITY),
            Temperature::from_degrees_celsius(75.0)
        ),
        Temperature::ZERO
    );
}

#[test]
fn ride_duty_limit_respects_the_configured_ceiling() {
    for (configured, expected) in [
        (Ratio::from_ratio_const(0.85), 0.85_f32),
        (Ratio::FULL, 0.95_f32),
        (Ratio::from_ratio_const(0.3), 0.3_f32),
        (Ratio::ZERO, 0.95_f32),
    ] {
        assert_eq!(ride_duty_limit(configured).to_bits(), expected.to_bits());
    }
}

#[test]
fn representative_pintv_duty_curve_preserves_opposing_authority() {
    let settings = super::super::settings::KeelSettings::DEFAULT;
    let attitude = AttitudeEstimate {
        pitch_rad: 0.0,
        roll_rad: 0.0,
        vertical_mps2: 0.0,
        pitch_rate_rad_s: 0.0,
    };
    let motor = MotorLimitsObservation {
        drive_current: settings.drive_current(),
        brake_current: settings.brake_current(),
        motor_temp: MAX_MOTOR_TEMP,
        fet_temp: MAX_FET_TEMP,
        duty: Ratio::FULL,
    };
    assert_eq!(
        ride_duty_limit(motor.duty).to_bits(),
        MAX_RIDE_DUTY.to_bits()
    );

    for (duty, expected_margin) in [
        (0.69, Ratio::FULL),
        (-0.69, Ratio::FULL),
        (0.75, Ratio::from_ratio_const(0.5)),
        (-0.75, Ratio::from_ratio_const(0.5)),
        (0.85, Ratio::ZERO),
        (-0.85, Ratio::ZERO),
        (0.98, Ratio::ZERO),
        (-0.98, Ratio::ZERO),
    ] {
        let speed = Speed::from_meters_per_second(9.28_f32.copysign(duty));
        let result = InertialSample::ready(
            speed,
            1.0,
            attitude,
            &settings,
            Some(super::super::ArmedMode::Ride),
            &motor,
            RawElectrical {
                volts: Voltage::from_volts(58.0),
                motor_temp: Temperature::from_degrees_celsius(30.0),
                fet_temp: Temperature::from_degrees_celsius(30.0),
                duty,
                traction: false,
                firmware_fault: false,
            },
        );
        let (protection, margin, brake_margin) = result.into_frame_fields();
        let Protection::Available(bounds) = protection else {
            panic!("duty {duty} should preserve rolling authority: {protection:?}");
        };
        assert!(
            (margin.as_ratio() - expected_margin.as_ratio()).abs() <= 1e-5,
            "duty {duty}: expected {}, got {}",
            expected_margin.as_ratio(),
            margin.as_ratio()
        );
        assert_eq!(brake_margin, BrakeMargin::Full, "duty {duty}");
        if duty.is_sign_positive() {
            assert!(bounds.low() <= -6.0, "duty {duty}: {bounds:?}");
        } else {
            assert!(bounds.high() >= 6.0, "duty {duty}: {bounds:?}");
        }
    }

    for duty in [-0.98, 0.98] {
        let result = InertialSample::ready(
            Speed::ZERO,
            1.0,
            attitude,
            &settings,
            Some(super::super::ArmedMode::Handtest),
            &motor,
            RawElectrical {
                volts: Voltage::from_volts(58.0),
                motor_temp: Temperature::from_degrees_celsius(30.0),
                fet_temp: Temperature::from_degrees_celsius(30.0),
                duty,
                traction: false,
                firmware_fault: false,
            },
        );
        let ElectricalAssessment::Blocked(RollingLimit::Duty) = result.electrical else {
            panic!("duty {duty} should be the blocking limit");
        };
    }
}

#[test]
fn brake_margin_reports_voltage_and_each_thermal_cause_independently_of_duty() {
    let settings = super::super::settings::KeelSettings::DEFAULT;
    let attitude = AttitudeEstimate {
        pitch_rad: 0.0,
        roll_rad: 0.0,
        vertical_mps2: 0.0,
        pitch_rate_rad_s: 0.0,
    };
    let motor = MotorLimitsObservation {
        drive_current: settings.drive_current(),
        brake_current: settings.brake_current(),
        motor_temp: MAX_MOTOR_TEMP,
        fet_temp: MAX_FET_TEMP,
        duty: Ratio::FULL,
    };
    for (volts, motor_temp, fet_temp, reason) in [
        (
            Voltage::from_volts(settings.min_voltage().as_volts() + 2.0),
            Temperature::from_degrees_celsius(30.0),
            Temperature::from_degrees_celsius(30.0),
            RollingLimit::UnderVoltage,
        ),
        (
            Voltage::from_volts(settings.max_voltage().as_volts() - 2.0),
            Temperature::from_degrees_celsius(30.0),
            Temperature::from_degrees_celsius(30.0),
            RollingLimit::OverVoltage,
        ),
        (
            Voltage::from_volts(58.0),
            Temperature::from_degrees_celsius(82.0),
            Temperature::from_degrees_celsius(30.0),
            RollingLimit::MotorTemperature,
        ),
        (
            Voltage::from_volts(58.0),
            Temperature::from_degrees_celsius(30.0),
            Temperature::from_degrees_celsius(72.0),
            RollingLimit::FetTemperature,
        ),
    ] {
        let result = InertialSample::ready(
            Speed::ZERO,
            1.0,
            attitude,
            &settings,
            Some(super::super::ArmedMode::Ride),
            &motor,
            RawElectrical {
                volts,
                motor_temp,
                fet_temp,
                duty: 0.69,
                traction: false,
                firmware_fault: false,
            },
        );
        let (protection, margin, brake_margin) = result.into_frame_fields();
        assert!(matches!(protection, Protection::Available(_)), "{reason:?}");
        assert!(margin.as_ratio() > 0.0, "{reason:?}: {margin:?}");
        assert_eq!(brake_margin, BrakeMargin::Inhibited(reason));
    }
}

#[test]
fn firmware_vetoes_preserve_the_specific_cause() {
    let attitude = AttitudeEstimate {
        pitch_rad: 0.0,
        pitch_rate_rad_s: 0.0,
        roll_rad: 0.0,
        vertical_mps2: 0.0,
    };
    for reason in [
        RollingLimit::Firmware,
        RollingLimit::OutputDisabled,
        RollingLimit::Calibration,
        RollingLimit::ImuInitializing,
    ] {
        let (protection, _, _) = Assessment::blocked_for(attitude, reason).into_frame_fields();
        assert!(matches!(protection, Protection::Blocked(actual) if actual == reason));
    }
}

#[test]
fn reading_exposes_typed_units_without_changing_values() {
    let reading = Reading {
        frame: Frame {
            sample: Observation {
                pitch: Angle::ZERO,
                rate: AngularVelocity::ZERO,
                speed: Speed::from_meters_per_second(4.25),
                iq: Current::from_amps(-12.5),
                dt: VescSeconds::from_seconds(0.002),
            },
            vertical: Acceleration::ZERO,
            roll: Angle::ZERO,
            acquired: SystemInstant::from_ticks(0),
            pads: Pads::Both,
            protection: Protection::Blocked(RollingLimit::Invalid),
        },
        adc: [Voltage::ZERO; 2],
        volts: Voltage::from_volts(58.0),
        erpm: Rpm::ZERO,
        margin: Ratio::ZERO,
        duty: SignedRatio::from_ratio_const(-0.25),
        motor_temp: Temperature::from_degrees_celsius(42.0),
        fet_temp: Temperature::from_degrees_celsius(51.0),
        drive_current_limit: Current::ZERO,
        firmware_fault: vescpkg_rs::FirmwareFault::None,
        brake_margin: BrakeMargin::Inhibited(RollingLimit::Invalid),
        config_generation: 0,
    };
    assert_eq!(
        reading.bus_voltage().as_volts().to_bits(),
        58.0_f32.to_bits()
    );
    assert_eq!(
        reading.wheel_speed().as_meters_per_second().to_bits(),
        4.25_f32.to_bits()
    );
    assert_eq!(
        reading.duty_ratio().as_ratio().to_bits(),
        (-0.25_f32).to_bits()
    );
    assert_eq!(
        reading.motor_temp().as_degrees_celsius().to_bits(),
        42.0_f32.to_bits()
    );
    assert_eq!(
        reading.fet_temp().as_degrees_celsius().to_bits(),
        51.0_f32.to_bits()
    );
    assert_eq!(reading.assistance_limit(), Some(RollingLimit::Invalid));
    assert_eq!(
        reading.phase_current().as_amps().to_bits(),
        (-12.5_f32).to_bits()
    );
}

#[test]
fn banked_yaw_is_neither_a_bump_nor_a_pitch_request() {
    // A 3-4-5 triangle describes world up in board coordinates.
    let (vertical, rate) = project(
        [3., 1., 0., 0.].map(|v| v / 10_f32.sqrt()),
        [0.2, 0.6, 0.8],
        1.2,
        1.6,
    );
    assert!(vertical.abs() < 1e-5 && rate.abs() < 1e-5);
}

#[test]
fn pitch_rate_projection_is_exact_with_pitch_roll_and_yaw() {
    let pitch = 10_f32.to_radians();
    let roll = 35_f32.to_radians();
    let (sp, cp) = (pitch / 2.).sin_cos();
    let (sr, cr) = (roll / 2.).sin_cos();
    let q = [cr * cp, sr * cp, cr * sp, -sr * sp];
    let rate = 20_f32.to_radians();
    let yaw = 1.2;
    let uy = 2. * (q[0] * q[1] + q[2] * q[3]);
    let uz = 1. - 2. * (q[1] * q[1] + q[2] * q[2]);
    let gy = (-rate * (uy * uy + uz * uz).sqrt() + yaw * uy) / uz;
    let (_, projected) = project(q, [0., 0., 1.], gy, yaw);
    assert!((projected - rate).abs() < 1e-4, "{projected} != {rate}");
}
