use super::{
    Firmware, Frame, HANDTEST_CURRENT, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext,
};
use keel_core::balance::Bounds;
use keel_core::lifecycle::{
    Electrical, Envelope, IMU_PERIOD, RawElectrical, RawEnvelope, RawSupply, Stop, Supply,
};
use vescpkg_rs::{
    Acceleration, AdcVoltage, AnalogPin, Angle, AngularVelocity, AttitudeEstimate, AttitudeStep,
    CentripetalAttitude, Current, FirmwareFault, FirmwareImu, ImuReadHandler, ImuReadSample,
    ImuReadiness, Ratio, ReadyFirmwareImu, SignedRatio, Speed, Temperature, VescSeconds, Voltage,
};

const PAD_MIN_V: Voltage = Voltage::ZERO;
const PAD_MAX_V: Voltage = Voltage::from_volts(3.35);
const PAD_ACTIVE: Voltage = Voltage::from_volts(1.5);
const PAD_RELEASED: Voltage = Voltage::from_volts(0.6);

const MAX_RIDE_DUTY: f32 = 0.95;
const MAX_MOTOR_TEMP: Temperature = Temperature::from_degrees_celsius(85.0);
const MAX_FET_TEMP: Temperature = Temperature::from_degrees_celsius(75.0);
const MIN_TRACTION_ACCEL_G2: f32 = 0.25;
const MAX_TRACTION_ACCEL_G2: f32 = 64.0;

const MAX_RATE_RAD_S: f32 = 12.0;
const MAX_IQ_AMPS: f32 = 150.0;

#[derive(Clone, Copy)]
enum PadChannel {
    Released,
    Indeterminate,
    Active,
}

fn parse_pad_channel(adc: Option<AdcVoltage>) -> Option<PadChannel> {
    let v = adc?.voltage();
    if !(PAD_MIN_V..=PAD_MAX_V).contains(&v) {
        return None;
    }
    if v >= PAD_ACTIVE {
        Some(PadChannel::Active)
    } else if v <= PAD_RELEASED {
        Some(PadChannel::Released)
    } else {
        Some(PadChannel::Indeterminate)
    }
}

fn pads([a, b]: [Option<AdcVoltage>; 2]) -> Pads {
    match (parse_pad_channel(a), parse_pad_channel(b)) {
        (Some(PadChannel::Active), Some(PadChannel::Active)) => Pads::Both,
        (Some(PadChannel::Released), Some(PadChannel::Released)) => Pads::Released,
        (Some(PadChannel::Active), Some(PadChannel::Released | PadChannel::Indeterminate))
        | (Some(PadChannel::Released | PadChannel::Indeterminate), Some(PadChannel::Active)) => {
            Pads::One
        }
        (
            Some(PadChannel::Indeterminate),
            Some(PadChannel::Released | PadChannel::Indeterminate),
        )
        | (Some(PadChannel::Released), Some(PadChannel::Indeterminate)) => Pads::Indeterminate,
        (None, _) | (_, None) => Pads::Invalid,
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
        configured.min(MAX_RIDE_DUTY)
    } else {
        MAX_RIDE_DUTY
    }
}

fn firmware_faulted(dc_cal_ready: bool, fault_active: bool, output_disabled: bool) -> bool {
    fault_active || output_disabled || !dc_cal_ready
}

struct InertialSample {
    q: [f32; 4],
    accel_g: [f32; 3],
    gyro: [f32; 3],
    speed: Speed,
    dt: VescSeconds,
}

enum ElectricalAssessment {
    Available { bounds: Bounds, margin: Ratio },
    UnloadedSafe,
    Blocked,
}

struct Assessment {
    attitude: AttitudeEstimate,
    electrical: ElectricalAssessment,
}

impl Assessment {
    const fn blocked(attitude: AttitudeEstimate) -> Self {
        Self {
            attitude,
            electrical: ElectricalAssessment::Blocked,
        }
    }

    const fn into_frame_fields(self) -> (Protection, Ratio, bool) {
        match self.electrical {
            ElectricalAssessment::Available { bounds, margin } => {
                (Protection::Available(bounds), margin, false)
            }
            ElectricalAssessment::UnloadedSafe => (Protection::Blocked, Ratio::ZERO, true),
            ElectricalAssessment::Blocked => (Protection::Blocked, Ratio::ZERO, false),
        }
    }
}

impl InertialSample {
    #[cfg_attr(target_arch = "arm", inline(always))]
    #[allow(
        clippy::inline_always,
        reason = "a separate diagnostic frame exceeds the 640-byte IMU stack budget on Cortex-M"
    )]
    fn diagnostic(&self, imu: FirmwareImu, observer: &mut CentripetalAttitude) -> AttitudeEstimate {
        let _ = observer.sync(self.q, self.speed.as_meters_per_second());
        let (vertical_mps2, pitch_rate_rad_s) =
            project(self.q, self.accel_g, self.gyro[1], self.gyro[2]);
        AttitudeEstimate {
            pitch_rad: -imu.pitch().as_radians(),
            roll_rad: imu.roll().as_radians(),
            vertical_mps2,
            pitch_rate_rad_s,
        }
    }

    fn ready(
        &self,
        imu: ReadyFirmwareImu,
        fw: Firmware,
        session: &Session,
        observer: &mut CentripetalAttitude,
        raw: RawElectrical,
    ) -> Assessment {
        let attitude = match observer.step(
            self.gyro,
            self.accel_g,
            self.speed.as_meters_per_second(),
            self.dt.as_seconds(),
            self.q,
        ) {
            AttitudeStep::Updated(estimate) => estimate,
            AttitudeStep::Rejected => self.diagnostic(imu.as_imu(), observer),
        };
        let motor = fw.telemetry();
        let settings = &session.settings;
        let currents = match session.control.mode() {
            Some(super::ArmedMode::Ride) => (settings.drive_current(), settings.brake_current()),
            Some(super::ArmedMode::Handtest) | None => (HANDTEST_CURRENT, HANDTEST_CURRENT),
        };
        let configured_duty = motor.duty_cycle_limit().ratio().as_ratio();
        let limits = Envelope::parse(RawEnvelope {
            drive_a: cap_current(
                Current::from_amps(motor.drive_current_limit().as_amps()),
                currents.0,
            )
            .as_amps(),
            brake_a: cap_current(
                Current::from_amps(motor.brake_current_limit().as_amps()),
                currents.1,
            )
            .as_amps(),
            min_v: settings.min_voltage().as_volts(),
            max_v: settings.max_voltage().as_volts(),
            max_motor_c: cap_temp(
                motor.motor_temperature_limit_start().temperature(),
                MAX_MOTOR_TEMP,
            )
            .as_degrees_celsius(),
            max_fet_c: cap_temp(
                motor.mosfet_temperature_limit_start().temperature(),
                MAX_FET_TEMP,
            )
            .as_degrees_celsius(),
            max_abs_duty: ride_duty_limit(configured_duty),
        });
        let [ax, ay, az] = self.accel_g;
        let n2 = ax * ax + ay * ay + az * az;
        let electrical = Electrical::parse(RawElectrical {
            traction: (MIN_TRACTION_ACCEL_G2..=MAX_TRACTION_ACCEL_G2).contains(&n2),
            ..raw
        });
        let (Ok(limits), Ok(electrical)) = (limits, electrical) else {
            return Assessment::blocked(attitude);
        };
        let electrical = if n2 < MIN_TRACTION_ACCEL_G2 && limits.unloaded_safe(electrical) {
            ElectricalAssessment::UnloadedSafe
        } else {
            match Supply::parse(RawSupply {
                discharge_a: settings.discharge_current().as_amps(),
                charge_a: settings.charge_current().as_amps(),
                resistance_ohm: settings.resistance().as_ohms(),
            }) {
                Ok(supply) => match limits.rolling_with_params(
                    electrical,
                    supply,
                    self.speed,
                    settings.board(),
                ) {
                    (Protection::Available(bounds), margin) => {
                        ElectricalAssessment::Available { bounds, margin }
                    }
                    (Protection::Blocked, _) => ElectricalAssessment::Blocked,
                },
                Err(_) => ElectricalAssessment::Blocked,
            }
        };
        Assessment {
            attitude,
            electrical,
        }
    }
}

impl Reading {
    pub(super) fn bus_voltage(&self) -> Voltage {
        self.volts
    }
    pub(super) fn wheel_speed(&self) -> Speed {
        self.frame.sample.speed
    }
    pub(super) fn duty_ratio(&self) -> SignedRatio {
        self.duty
    }
    pub(super) fn motor_temp(&self) -> Temperature {
        self.motor_temp
    }
    pub(super) fn fet_temp(&self) -> Temperature {
        self.fet_temp
    }
    pub(super) fn phase_current(&self) -> Current {
        self.frame.sample.iq
    }
    fn read(
        fw: Firmware,
        imu: ImuReadSample,
        session: &Session,
        observer: &mut CentripetalAttitude,
    ) -> (Self, FirmwareFault) {
        let acquired = fw.clock().now();
        let imu_state = fw.imu();
        let readiness = imu_state.readiness();
        let motor = fw.telemetry();
        let firmware_fault = motor.firmware_fault();
        let gpio = fw.gpio();
        let adc_typed =
            [AnalogPin::ADC1, AnalogPin::ADC2].map(|pin| gpio.sample_analog(pin).ok().flatten());
        let adc = adc_typed.map(|v| v.map_or(Voltage::ZERO, AdcVoltage::voltage));
        let erpm = motor.electrical_speed().rpm();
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
        let speed = motor.vehicle_speed().speed();
        let dt = imu.period();
        let inertial = InertialSample {
            q,
            accel_g,
            gyro,
            speed,
            dt,
        };
        let volts = motor.input_voltage().voltage();
        let motor_temp = motor.motor_temperature().temperature();
        let fet_temp = motor.mosfet_temperature().temperature();
        let duty = motor.duty_cycle().ratio();
        let raw = RawElectrical {
            volts: volts.as_volts(),
            motor_c: motor_temp.as_degrees_celsius(),
            fet_c: fet_temp.as_degrees_celsius(),
            duty: duty.as_ratio(),
            traction: false,
            firmware_fault: firmware_faulted(
                fw.motor().dc_calibration_done(),
                firmware_fault.active_and_wire_code().0,
                fw.inputs().output_disabled().unwrap_or(false),
            ),
        };
        let assessment = match readiness {
            ImuReadiness::Initializing(handle) => {
                Assessment::blocked(inertial.diagnostic(handle, observer))
            }
            ImuReadiness::Ready(ready) => inertial.ready(ready, fw, session, observer, raw),
        };
        let attitude = assessment.attitude;
        let (protection, margin, unloaded) = assessment.into_frame_fields();
        let iq = motor.directional_motor_current().current();
        let sample = Observation {
            pitch: Angle::from_radians(attitude.pitch_rad),
            rate: AngularVelocity::from_radians_per_second(attitude.pitch_rate_rad_s),
            speed,
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq,
            dt,
        };
        (
            Self {
                frame: Frame {
                    sample,
                    vertical: Acceleration::from_meters_per_second_squared(attitude.vertical_mps2),
                    roll: Angle::from_radians(attitude.roll_rad),
                    acquired,
                    pads: pads(adc_typed),
                    protection,
                },
                adc,
                volts,
                erpm,
                margin,
                duty,
                motor_temp,
                fet_temp,
                unloaded,
                config_generation: session.generation,
            },
            firmware_fault,
        )
    }

    fn validate(&self, contact: super::Motion) -> Result<(), Stop> {
        let f = self.frame;
        let s = f.sample;
        check_pads(f.pads)?;
        check_finite(s.pitch.as_radians())?;
        check_finite(f.vertical.as_meters_per_second_squared())?;
        check_bounded_abs(s.rate.as_radians_per_second(), MAX_RATE_RAD_S)?;
        check_finite(f.roll.as_radians())?;
        check_bounded_abs(s.iq.as_amps(), MAX_IQ_AMPS)?;
        check_imu_period(s.dt)?;
        check_protection(f.protection, self.unloaded, contact)
    }

    pub(super) fn reject(&self, contact: super::Motion) -> Option<Stop> {
        self.validate(contact).err()
    }
}

const fn check_pads(pads: Pads) -> Result<(), Stop> {
    match pads {
        Pads::Invalid => Err(Stop::Contact),
        Pads::Released | Pads::One | Pads::Both | Pads::Indeterminate => Ok(()),
    }
}

fn check_finite(value: f32) -> Result<(), Stop> {
    if value.is_finite() {
        Ok(())
    } else {
        Err(Stop::Sensor)
    }
}

fn check_bounded_abs(value: f32, max_abs: f32) -> Result<(), Stop> {
    if value.is_finite() && value.abs() <= max_abs {
        Ok(())
    } else {
        Err(Stop::Sensor)
    }
}

fn check_imu_period(dt: VescSeconds) -> Result<(), Stop> {
    if IMU_PERIOD.contains(&dt) {
        Ok(())
    } else {
        Err(Stop::Sensor)
    }
}

const fn check_protection(
    protection: Protection,
    unloaded: bool,
    contact: super::Motion,
) -> Result<(), Stop> {
    match (protection, contact) {
        (Protection::Available(_), _) => Ok(()),
        (Protection::Blocked, super::Motion::Driving) if unloaded => Ok(()),
        (Protection::Blocked, _) => Err(Stop::Limits),
    }
}

impl ImuReadHandler for Sample {
    type State = Session;
    fn read(ctx: &mut StatefulCallbackContext<'_, Session>, sample: ImuReadSample) {
        let fw = ctx.firmware();
        let mut attitude = ctx.with_state(|s| s.attitude);
        let (reading, fault) = ctx.with_state(|s| Reading::read(fw, sample, s, &mut attitude));
        ctx.with_state_mut(|s| {
            if s.generation != reading.config_generation {
                return;
            }
            s.firmware_fault = Some(fault);
            s.attitude = attitude;
            s.publish_at(reading, fw.clock().now(), &fw.motor());
        });
    }
}

#[cfg(test)]
mod tests;
