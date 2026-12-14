use super::{
    Firmware, Frame, HANDTEST_AMPS, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext, now,
};
use keel_core::lifecycle::{
    Electrical, Envelope, Handtest, IMU_PERIOD, RawElectrical, RawEnvelope, RawSupply, Supply,
};
use vescpkg_rs::{
    AdcVoltage, AnalogPin, Current, ImuReadHandler, ImuReadSample, Temperature, Voltage,
};

fn pads(adc: [Option<AdcVoltage>; 2]) -> Pads {
    let [a, b] = adc;
    let (Some(a), Some(b)) = (a, b) else {
        return Pads::Invalid;
    };
    let (a, b) = (a.voltage(), b.voltage());
    if ![a, b].iter().all(|v| (0.0..=3.35).contains(&v.as_volts())) {
        return Pads::Invalid;
    }
    let active = Voltage::from_volts(1.5);
    let released = Voltage::from_volts(0.6);
    if a >= active && b >= active {
        Pads::Both
    } else if a <= released && b <= released {
        Pads::Released
    } else if a >= active || b >= active {
        Pads::One
    } else {
        Pads::Indeterminate
    }
}

fn cap_current(measured: Current, ceiling: Current) -> Current {
    if measured.as_amps().is_finite() {
        Current::from_amps(measured.as_amps().min(ceiling.as_amps()))
    } else {
        Current::ZERO
    }
}

fn cap_temp(measured: Temperature, ceiling: Temperature) -> Temperature {
    if measured.as_degrees_celsius().is_finite() {
        Temperature::from_degrees_celsius(
            measured
                .as_degrees_celsius()
                .min(ceiling.as_degrees_celsius()),
        )
    } else {
        Temperature::ZERO
    }
}

fn project(q: [f32; 4], acc: [f32; 3], gy: f32, gz: f32) -> (f32, f32) {
    vescpkg_rs::CentripetalAttitude::project_exact(q, acc, gy, gz)
}

fn ride_duty_limit(configured: f32) -> f32 {
    if configured.is_finite() && configured > 0.0 {
        crate::clamp_f32(configured, 0.50, 0.95)
    } else {
        0.95
    }
}

#[derive(Clone, Copy)]
struct CalibrationState {
    imu_ready: bool,
    dc_cal_ready: bool,
}

fn firmware_faulted(
    calibration: CalibrationState,
    fault_active: bool,
    output_disabled: bool,
) -> bool {
    !calibration.imu_ready || fault_active || output_disabled || !calibration.dc_cal_ready
}

impl Reading {
    pub(super) fn bus_voltage(&self) -> Voltage {
        Voltage::from_volts(self.volts)
    }
    pub(super) fn wheel_speed(&self) -> vescpkg_rs::Speed {
        vescpkg_rs::Speed::from_meters_per_second(self.frame.sample.speed)
    }
    pub(super) fn duty_ratio(&self) -> vescpkg_rs::SignedRatio {
        vescpkg_rs::SignedRatio::from_ratio_const(self.duty)
    }
    pub(super) fn motor_temp(&self) -> Temperature {
        Temperature::from_degrees_celsius(self.motor_c)
    }
    pub(super) fn fet_temp(&self) -> Temperature {
        Temperature::from_degrees_celsius(self.fet_c)
    }
    pub(super) fn phase_current(&self) -> Current {
        Current::from_amps(self.frame.sample.iq)
    }
    #[allow(clippy::many_single_char_names, clippy::too_many_lines)]
    fn read(
        fw: Firmware,
        imu: ImuReadSample,
        settings: &super::settings::KeelSettings,
        ride: bool,
        config_generation: u32,
        attitude_obs: &mut vescpkg_rs::CentripetalAttitude,
    ) -> Self {
        let acquired_us = now(fw);
        let imu_state = fw.imu();
        let motor = fw.telemetry();
        let firmware_fault = fw.telemetry().firmware_fault();
        let fault_active = firmware_fault.active_and_wire_code().0;
        let output_disabled = fw.inputs().output_disabled().unwrap_or(false);
        let dc_cal_ready = fw.motor().dc_calibration_done();
        let configured_duty = motor.duty_cycle_limit().ratio().as_ratio();
        let gpio = fw.gpio();
        let adc_typed =
            [AnalogPin::ADC1, AnalogPin::ADC2].map(|pin| gpio.sample_analog(pin).ok().flatten());
        let adc = adc_typed.map(|v| v.map_or(0.0, AdcVoltage::as_volts));
        let erpm = motor.electrical_speed().rpm().as_revolutions_per_minute();
        let q = imu_state.orientation().quaternion();
        let q = [
            q.w().as_f32(),
            q.x().as_f32(),
            q.y().as_f32(),
            q.z().as_f32(),
        ];
        let acc = imu.acceleration();
        let accel_g = [acc.x().as_g(), acc.y().as_g(), acc.z().as_g()];
        let gyro = imu.angular_rate();
        let gyro = [
            gyro.roll().as_radians_per_second(),
            gyro.pitch().as_radians_per_second(),
            gyro.yaw().as_radians_per_second(),
        ];
        let speed = motor.vehicle_speed().speed().as_meters_per_second();
        let dt = imu.period().as_seconds();
        let (pitch, roll, vertical, rate) =
            if ride && imu_state.is_ready() && attitude_obs.update(gyro, accel_g, speed, dt, q) {
                (
                    attitude_obs.pitch_rad(),
                    attitude_obs.roll_rad(),
                    attitude_obs.vertical_mps2(accel_g),
                    attitude_obs.pitch_rate_rad_s(gyro),
                )
            } else {
                let _ = attitude_obs.sync(q, speed);
                (
                    -imu_state.pitch().as_radians(),
                    imu_state.roll().as_radians(),
                    project(q, accel_g, gyro[1], gyro[2]).0,
                    project(q, accel_g, gyro[1], gyro[2]).1,
                )
            };
        let sample = Observation {
            pitch,
            rate,
            speed,
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq: motor.directional_motor_current().current().as_amps(),
            dt,
        };
        let volts = motor.input_voltage().voltage().as_volts();
        let limits = Envelope::parse(RawEnvelope {
            drive_a: cap_current(
                Current::from_amps(motor.drive_current_limit().as_amps()),
                Current::from_amps(if ride {
                    settings.drive_a()
                } else {
                    HANDTEST_AMPS
                }),
            )
            .as_amps(),
            brake_a: cap_current(
                Current::from_amps(motor.brake_current_limit().as_amps()),
                Current::from_amps(if ride {
                    settings.brake_a()
                } else {
                    HANDTEST_AMPS
                }),
            )
            .as_amps(),
            min_v: if ride { settings.min_v() } else { 50. },
            max_v: if ride { settings.max_v() } else { 65. },
            max_motor_c: cap_temp(
                motor.motor_temperature_limit_start().temperature(),
                Temperature::from_degrees_celsius(if ride { 85. } else { 65. }),
            )
            .as_degrees_celsius(),
            max_fet_c: cap_temp(
                motor.mosfet_temperature_limit_start().temperature(),
                Temperature::from_degrees_celsius(if ride { 75. } else { 60. }),
            )
            .as_degrees_celsius(),
            max_abs_duty: if ride {
                ride_duty_limit(configured_duty)
            } else {
                0.12
            },
        });
        let a = imu.acceleration();
        let (ax, ay, az) = (a.x().as_g(), a.y().as_g(), a.z().as_g());
        let n2 = ax * ax + ay * ay + az * az;
        let electrical = Electrical::parse(RawElectrical {
            volts,
            motor_c: motor.motor_temperature().temperature().as_degrees_celsius(),
            fet_c: motor
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            duty: motor.duty_cycle().ratio().as_ratio(),
            // Reject abnormal vertical acceleration. This cannot prove tire contact.
            traction: if ride {
                n2.is_finite() && (0.25..=64.).contains(&n2)
            } else {
                (0.7..=1.3).contains(&imu.acceleration().z().as_g())
            },
            firmware_fault: firmware_faulted(
                CalibrationState {
                    imu_ready: imu_state.is_ready(),
                    dc_cal_ready,
                },
                fault_active,
                output_disabled,
            ),
        });
        let unloaded_safe = match (&limits, &electrical) {
            (Ok(limits), Ok(electrical)) => {
                electrical.motor_c().is_finite()
                    && electrical.motor_c() <= limits.max_motor_c()
                    && electrical.fet_c().is_finite()
                    && electrical.fet_c() <= limits.max_fet_c()
                    && electrical.duty().is_finite()
                    && electrical.duty().abs() <= limits.max_abs_duty()
                    && !electrical.firmware_fault()
            }
            _ => false,
        };
        let (protection, margin) = if let (Ok(limits), Ok(electrical)) = (limits, electrical) {
            if ride {
                match Supply::parse(RawSupply {
                    discharge_a: settings.discharge_a(),
                    charge_a: settings.charge_a(),
                    resistance_ohm: settings.resistance_ohm(),
                }) {
                    Ok(supply) => limits.rolling_with_params(
                        electrical,
                        supply,
                        sample.speed,
                        settings.board(),
                    ),
                    Err(_) => (super::Protection::Blocked, 0.0),
                }
            } else {
                (limits.check(electrical, sample.speed), 1.)
            }
        } else {
            (super::Protection::Blocked, 0.0)
        };
        Self {
            frame: Frame {
                sample,
                vertical,
                roll,
                acquired_us,
                pads: pads(adc_typed),
                protection,
            },
            adc,
            volts,
            erpm,
            margin,
            duty: motor.duty_cycle().ratio().as_ratio(),
            motor_c: motor.motor_temperature().temperature().as_degrees_celsius(),
            fet_c: motor
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            unloaded: ride && n2.is_finite() && n2 < 0.25 && volts.is_finite() && unloaded_safe,
            config_generation,
        }
    }

    pub(super) fn reject(&self, driving: bool, ride: bool) -> Option<u8> {
        let f = self.frame;
        let s = f.sample;
        if f.pads == Pads::Invalid || (!ride && driving && f.pads != Pads::Both) {
            return Some(8);
        }
        if !(s.pitch.is_finite()
            && f.vertical.is_finite()
            && s.rate.is_finite()
            && s.rate.abs() <= if ride { 12. } else { 3. }
            && f.roll.is_finite()
            && s.iq.is_finite()
            && s.iq.abs() <= if ride { 150. } else { 9. }
            && IMU_PERIOD.contains(&s.dt))
        {
            return Some(6);
        }
        if !(ride || self.erpm.abs() <= 800. && s.speed.abs() <= Handtest::SPEED_LIMIT) {
            return Some(10);
        }
        if !ride && driving && (s.pitch.abs() > 0.12 || f.roll.abs() > 0.12) {
            return Some(9);
        }
        if let Protection::Blocked = f.protection {
            if ride && driving && self.unloaded {
                return None;
            }
            return Some(7);
        }
        None
    }
}

impl ImuReadHandler for Sample {
    type State = Session;
    fn read(ctx: &mut StatefulCallbackContext<'_, Session>, sample: ImuReadSample) {
        let fw = ctx.firmware();
        let (ride, generation, mut attitude) =
            ctx.with_state(|s| (s.is_ride(), s.generation, s.attitude));
        let reading = ctx.with_state(|s| {
            Reading::read(fw, sample, &s.settings, ride, generation, &mut attitude)
        });
        ctx.with_state_mut(|s| {
            let fault = fw.telemetry().firmware_fault();
            s.firmware_fault = Some(fault);
            s.firmware_fault_code = fault.active_and_wire_code().1.wire_code();
            s.attitude = attitude;
            s.publish_at(reading, now(fw), Some(fw.clock().now()), &fw.motor());
        });
    }
}

#[test]
fn both_channels_must_cross_the_active_threshold() {
    for (left, right, expected) in [
        (0., 0., Pads::Released),
        (0., 2., Pads::One),
        (2., 0., Pads::One),
        (1.49, 2., Pads::One),
        (2., 1.49, Pads::One),
        (1., 1., Pads::Indeterminate),
        (1., 0.2, Pads::Indeterminate),
        (2., 2., Pads::Both),
        (f32::NAN, 2., Pads::Invalid),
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
        (0.85_f32, 0.85_f32),
        (1.0_f32, 0.95_f32),
        (0.3_f32, 0.50_f32),
        (f32::NAN, 0.95_f32),
        (0.0_f32, 0.95_f32),
    ] {
        assert_eq!(ride_duty_limit(configured).to_bits(), expected.to_bits());
    }
}

#[test]
fn incomplete_dc_calibration_is_a_firmware_fault() {
    assert!(firmware_faulted(
        CalibrationState {
            imu_ready: true,
            dc_cal_ready: false,
        },
        false,
        false,
    ));
    assert!(!firmware_faulted(
        CalibrationState {
            imu_ready: true,
            dc_cal_ready: true,
        },
        false,
        false,
    ));
}

#[test]
fn reading_exposes_typed_units_without_changing_values() {
    let reading = Reading {
        frame: Frame {
            sample: Observation {
                pitch: 0.0,
                rate: 0.0,
                speed: 4.25,
                iq: -12.5,
                dt: 0.002,
            },
            vertical: 0.0,
            roll: 0.0,
            acquired_us: 0,
            pads: Pads::Both,
            protection: Protection::Blocked,
        },
        adc: [0.0; 2],
        volts: 58.0,
        erpm: 0.0,
        margin: 0.0,
        duty: -0.25,
        motor_c: 42.0,
        fet_c: 51.0,
        unloaded: false,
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
