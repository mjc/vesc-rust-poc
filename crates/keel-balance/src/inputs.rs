use super::{
    Firmware, Frame, HANDTEST_AMPS, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext, now,
};
use keel_core::lifecycle::{Electrical, Envelope, Handtest, IMU_PERIOD, Supply};
use vescpkg_rs::{AnalogPin, ImuReadHandler, ImuReadSample};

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

// Third row of the body-to-world rotation. Divide by the squared norm
// so projecting specific force and rejecting yaw need no trig or square root.
fn project([w, x, y, z]: [f32; 4], [ax, ay, az]: [f32; 3], gy: f32, gz: f32) -> (f32, f32) {
    let norm = w * w + x * x + y * y + z * z;
    let ux = 2. * (x * z - w * y);
    let uy = 2. * (w * x + y * z);
    let uz = norm - 2. * (x * x + y * y);
    let yz = uy * uy + uz * uz;
    if !(0.5..=1.5).contains(&norm) || yz < 0.01 {
        return (f32::NAN, f32::NAN);
    }
    let vertical = 9.81 * ((ux * ax + uy * ay + uz * az) / norm - 1.);
    // Remove the component of body Y rate caused by turning while banked.
    (vertical, -(gy * uz - gz * uy) * uz / yz)
}

impl Reading {
    #[allow(clippy::many_single_char_names, clippy::too_many_lines)]
    fn read(
        fw: Firmware,
        imu: ImuReadSample,
        config: super::Config,
        ride: bool,
        config_generation: u32,
    ) -> Self {
        let acquired_us = now(fw);
        let attitude = fw.imu();
        let pitch = -attitude.pitch().as_radians();
        let roll = attitude.roll().as_radians();
        let motor = fw.telemetry();
        let gpio = fw.gpio();
        let adc = [AnalogPin::ADC1, AnalogPin::ADC2].map(|pin| {
            gpio.sample_analog(pin)
                .ok()
                .flatten()
                .map_or(f32::NAN, vescpkg_rs::AdcVoltage::as_volts)
        });
        let erpm = motor.electrical_speed().rpm().as_revolutions_per_minute();
        let q = attitude.orientation().quaternion();
        let acc = imu.acceleration();
        let gyro = imu.angular_rate();
        let (vertical, rate) = project(
            [
                q.w().as_f32(),
                q.x().as_f32(),
                q.y().as_f32(),
                q.z().as_f32(),
            ],
            [acc.x().as_g(), acc.y().as_g(), acc.z().as_g()],
            gyro.pitch().as_radians_per_second(),
            gyro.yaw().as_radians_per_second(),
        );
        let sample = Observation {
            pitch,
            rate,
            speed: motor.vehicle_speed().speed().as_meters_per_second(),
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq: motor.directional_motor_current().current().as_amps(),
            dt: imu.period().as_seconds(),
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
            max_v: if ride { config.max_v } else { 62. },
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
            firmware_fault: !attitude.is_ready() || motor.firmware_fault().active_and_wire_code().0,
        };
        let (protection, margin) = if ride {
            limits.rolling_with_params(
                electrical,
                Supply {
                    discharge_a: config.discharge_a,
                    charge_a: config.charge_a,
                    resistance_ohm: 0.05,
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

    pub(super) fn reject(self, driving: bool, ride: bool) -> Option<u8> {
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
        let (config, ride, generation) =
            ctx.with_state(|s| (s.config, s.mode == super::ArmMode::Ride, s.generation));
        let reading = Reading::read(fw, sample, config, ride, generation);
        ctx.with_state_mut(|s| s.publish(reading, now(fw), &fw.motor()));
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
