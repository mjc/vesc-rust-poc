use super::{
    Firmware, Frame, HANDTEST_AMPS, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext, now,
};
use keel_core::lifecycle::{Electrical, Envelope, Handtest, IMU_PERIOD};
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
    } else {
        Pads::One
    }
}

fn positive_cap(value: f32, ceiling: f32) -> f32 {
    if value.is_finite() {
        value.min(ceiling)
    } else {
        0.
    }
}

impl Reading {
    fn read(fw: Firmware, imu: ImuReadSample) -> Self {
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
        let sample = Observation {
            pitch,
            rate: -imu.angular_rate().pitch().as_radians_per_second(),
            speed: motor.vehicle_speed().speed().as_meters_per_second(),
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq: motor.directional_motor_current().current().as_amps(),
            dt: imu.period().as_seconds(),
        };
        let volts = motor.input_voltage().voltage().as_volts();
        let limits = Envelope {
            drive_a: positive_cap(motor.drive_current_limit().as_amps(), HANDTEST_AMPS),
            brake_a: positive_cap(motor.brake_current_limit().as_amps(), HANDTEST_AMPS),
            min_v: 50.,
            max_v: 62.,
            max_motor_c: positive_cap(
                motor
                    .motor_temperature_limit_start()
                    .temperature()
                    .as_degrees_celsius(),
                65.,
            ),
            max_fet_c: positive_cap(
                motor
                    .mosfet_temperature_limit_start()
                    .temperature()
                    .as_degrees_celsius(),
                60.,
            ),
            max_abs_duty: 0.12,
        };
        let electrical = Electrical {
            volts,
            motor_c: motor.motor_temperature().temperature().as_degrees_celsius(),
            fet_c: motor
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            duty: motor.duty_cycle().ratio().as_ratio(),
            // Reject abnormal vertical acceleration. This cannot prove tire contact.
            traction: (0.7..=1.3).contains(&imu.acceleration().z().as_g()),
            firmware_fault: !attitude.is_ready() || motor.firmware_fault().active_and_wire_code().0,
        };
        Self {
            frame: Frame {
                sample,
                roll,
                acquired_us,
                pads: pads(adc),
                protection: limits.check(electrical, sample.speed),
            },
            adc,
            volts,
            erpm,
        }
    }

    pub(super) fn reject(self, driving: bool) -> Option<u8> {
        let f = self.frame;
        let s = f.sample;
        if f.pads == Pads::Invalid || (driving && f.pads != Pads::Both) {
            return Some(8);
        }
        if !(s.pitch.is_finite()
            && s.rate.abs() <= 3.
            && f.roll.is_finite()
            && s.iq.abs() <= 9.
            && IMU_PERIOD.contains(&s.dt))
        {
            return Some(6);
        }
        if !(self.erpm.abs() <= 800. && s.speed.abs() <= Handtest::SPEED_LIMIT) {
            return Some(10);
        }
        if driving && (s.pitch.abs() > 0.12 || f.roll.abs() > 0.12) {
            return Some(9);
        }
        if let Protection::Blocked = f.protection {
            return Some(7);
        }
        None
    }
}

impl ImuReadHandler for Sample {
    type State = Session;
    fn read(ctx: &mut StatefulCallbackContext<'_, Session>, sample: ImuReadSample) {
        let fw = ctx.firmware();
        let reading = Reading::read(fw, sample);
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
        (2., 2., Pads::Both),
        (f32::NAN, 2., Pads::Invalid),
        (2., 3.5, Pads::Invalid),
    ] {
        assert_eq!(pads([left, right]), expected);
    }
}
