use super::{
    Firmware, Frame, HANDTEST_AMPS, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext, now,
};
use keel_core::lifecycle::{Electrical, Envelope, Handtest, IMU_PERIOD, Supply};
use vescpkg_rs::{AnalogPin, ImuReadHandler, ImuReadSample};

pub(super) struct VescMath;

impl keel_core::attitude::Math for VescMath {
    #[inline]
    fn sqrt(x: f32) -> f32 {
        vescpkg_rs::sqrt(x)
    }
    #[inline]
    fn asin(x: f32) -> f32 {
        vescpkg_rs::asin(x)
    }
    #[inline]
    fn atan2(y: f32, x: f32) -> f32 {
        vescpkg_rs::atan2(y, x)
    }
}

fn pads(adc: [f32; 2]) -> Pads {
    let [a, b] = adc;
    if !adc.iter().all(|v| (0. ..=3.35).contains(v)) {
        return Pads::Invalid;
    }
    if a >= 1.5 && b >= 1.5 {
        Pads::Both
    } else if a <= 0.6 && b <= 0.6 {
        Pads::Released
    } else if a >= 1.5 || b >= 1.5 {
        Pads::One
    } else {
        Pads::Indeterminate
    }
}

fn positive_cap(value: f32, ceiling: f32) -> f32 {
    if value.is_finite() {
        value.min(ceiling)
    } else {
        0.
    }
}

fn project(q: [f32; 4], acc: [f32; 3], gy: f32, gz: f32) -> (f32, f32) {
    keel_core::attitude::Attitude::project_exact::<VescMath>(q, acc, gy, gz)
}

impl Reading {
    #[allow(clippy::many_single_char_names, clippy::too_many_lines)]
    fn read(
        fw: Firmware,
        imu: ImuReadSample,
        config: &super::Config,
        resistance_ohm: f32,
        ride: bool,
        config_generation: u32,
        attitude_obs: &mut keel_core::attitude::Attitude,
    ) -> Self {
        let acquired_us = now(fw);
        let imu_state = fw.imu();
        let motor = fw.telemetry();
        let firmware_fault = fw.telemetry().firmware_fault();
        let fault_active = firmware_fault.active_and_wire_code().0;
        let output_disabled = fw.inputs().output_disabled().unwrap_or(false);
        let gpio = fw.gpio();
        let adc = [AnalogPin::ADC1, AnalogPin::ADC2].map(|pin| {
            gpio.sample_analog(pin)
                .ok()
                .flatten()
                .map_or(f32::NAN, vescpkg_rs::AdcVoltage::as_volts)
        });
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
        let (pitch, roll, vertical, rate) = if ride
            && imu_state.is_ready()
            && attitude_obs.update::<VescMath>(gyro, accel_g, speed, dt, q)
        {
            (
                attitude_obs.pitch_rad::<VescMath>(),
                attitude_obs.roll_rad::<VescMath>(),
                attitude_obs.vertical_mps2(accel_g),
                attitude_obs.pitch_rate_rad_s::<VescMath>(gyro),
            )
        } else {
            let _ = attitude_obs.sync::<VescMath>(q, speed);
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
        let limits = Envelope {
            drive_a: positive_cap(
                motor.drive_current_limit().as_amps(),
                if ride { config.drive_a } else { HANDTEST_AMPS },
            ),
            brake_a: positive_cap(
                motor.brake_current_limit().as_amps(),
                if ride { config.brake_a } else { HANDTEST_AMPS },
            ),
            min_v: if ride { config.min_v } else { 50. },
            max_v: if ride { config.max_v } else { 65. },
            max_motor_c: positive_cap(
                motor
                    .motor_temperature_limit_start()
                    .temperature()
                    .as_degrees_celsius(),
                if ride { 85. } else { 65. },
            ),
            max_fet_c: positive_cap(
                motor
                    .mosfet_temperature_limit_start()
                    .temperature()
                    .as_degrees_celsius(),
                if ride { 75. } else { 60. },
            ),
            max_abs_duty: if ride { 0.95 } else { 0.12 },
        };
        let a = imu.acceleration();
        let (ax, ay, az) = (a.x().as_g(), a.y().as_g(), a.z().as_g());
        let n2 = ax * ax + ay * ay + az * az;
        let electrical = Electrical {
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
            firmware_fault: !imu_state.is_ready() || fault_active || output_disabled,
        };
        let (protection, margin) = if ride {
            limits.rolling_with_params(
                electrical,
                Supply {
                    discharge_a: config.discharge_a,
                    charge_a: config.charge_a,
                    resistance_ohm,
                },
                sample.speed,
                config.board,
            )
        } else {
            (limits.check(electrical, sample.speed), 1.)
        };
        Self {
            frame: Frame {
                sample,
                vertical,
                roll,
                acquired_us,
                pads: pads(adc),
                protection,
            },
            adc,
            volts,
            erpm,
            margin,
            duty: electrical.duty,
            motor_c: electrical.motor_c,
            fet_c: electrical.fet_c,
            unloaded: ride
                && n2.is_finite()
                && n2 < 0.25
                && electrical.volts.is_finite()
                && electrical.volts >= limits.min_v
                && electrical.volts <= limits.max_v
                && electrical.motor_c.is_finite()
                && electrical.motor_c <= limits.max_motor_c
                && electrical.fet_c.is_finite()
                && electrical.fet_c <= limits.max_fet_c
                && electrical.duty.is_finite()
                && electrical.duty.abs() <= limits.max_abs_duty
                && !electrical.firmware_fault,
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
        let (ride, generation, resistance, mut attitude) = ctx.with_state(|s| {
            (
                s.mode == super::ArmMode::Ride,
                s.generation,
                s.resistance_ohm,
                s.attitude,
            )
        });
        let reading = ctx.with_state(|s| {
            Reading::read(
                fw,
                sample,
                &s.config,
                resistance,
                ride,
                generation,
                &mut attitude,
            )
        });
        ctx.with_state_mut(|s| {
            let fault = fw.telemetry().firmware_fault();
            s.firmware_fault = Some(fault);
            s.firmware_fault_code = fault.active_and_wire_code().1.wire_code();
            s.attitude = attitude;
            s.publish(reading, now(fw), &fw.motor());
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
        assert_eq!(pads([left, right]), expected);
    }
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
