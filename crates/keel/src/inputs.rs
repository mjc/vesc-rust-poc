use super::{
    Firmware, Frame, HANDTEST_AMPS, Observation, Pads, Protection, Reading, Sample, Session,
    StatefulCallbackContext, now,
};
use keel_core::balance::Bounds;
use keel_core::lifecycle::{
    Electrical, Envelope, IMU_PERIOD, RawElectrical, RawEnvelope, RawSupply, Stop, Supply,
};
use vescpkg_rs::{
    AdcVoltage, AnalogPin, AttitudeEstimate, AttitudeStep, CentripetalAttitude, Current,
    FirmwareFault, FirmwareImu, ImuReadHandler, ImuReadSample, ImuReadiness, ReadyFirmwareImu,
    Temperature, Voltage,
};

const PAD_MIN_V: f32 = 0.0;
const PAD_MAX_V: f32 = 3.35;
const PAD_ACTIVE: Voltage = Voltage::from_volts(1.5);
const PAD_RELEASED: Voltage = Voltage::from_volts(0.6);

const MIN_RIDE_DUTY: f32 = 0.50;
const MAX_RIDE_DUTY: f32 = 0.95;
const MAX_MOTOR_TEMP_C: f32 = 85.0;
const MAX_FET_TEMP_C: f32 = 75.0;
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
    if !(PAD_MIN_V..=PAD_MAX_V).contains(&v.as_volts()) {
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
        crate::clamp_f32(configured, MIN_RIDE_DUTY, MAX_RIDE_DUTY)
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
    speed: f32,
    dt: f32,
}

enum ElectricalAssessment {
    Available { bounds: Bounds, margin: f32 },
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

    const fn into_frame_fields(self) -> (Protection, f32, bool) {
        match self.electrical {
            ElectricalAssessment::Available { bounds, margin } => {
                (Protection::Available(bounds), margin, false)
            }
            ElectricalAssessment::UnloadedSafe => (Protection::Blocked, 0.0, true),
            ElectricalAssessment::Blocked => (Protection::Blocked, 0.0, false),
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
        let _ = observer.sync(self.q, self.speed);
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
        let attitude = match observer.step(self.gyro, self.accel_g, self.speed, self.dt, self.q) {
            AttitudeStep::Updated(estimate) => estimate,
            AttitudeStep::Rejected => self.diagnostic(imu.as_imu(), observer),
        };
        let motor = fw.telemetry();
        let settings = &session.settings;
        let currents = match session.control.mode() {
            Some(super::ArmedMode::Ride) => (settings.drive_a(), settings.brake_a()),
            Some(super::ArmedMode::Handtest) | None => (HANDTEST_AMPS, HANDTEST_AMPS),
        };
        let configured_duty = motor.duty_cycle_limit().ratio().as_ratio();
        let limits = Envelope::parse(RawEnvelope {
            drive_a: cap_current(
                Current::from_amps(motor.drive_current_limit().as_amps()),
                Current::from_amps(currents.0),
            )
            .as_amps(),
            brake_a: cap_current(
                Current::from_amps(motor.brake_current_limit().as_amps()),
                Current::from_amps(currents.1),
            )
            .as_amps(),
            min_v: settings.min_v(),
            max_v: settings.max_v(),
            max_motor_c: cap_temp(
                motor.motor_temperature_limit_start().temperature(),
                Temperature::from_degrees_celsius(MAX_MOTOR_TEMP_C),
            )
            .as_degrees_celsius(),
            max_fet_c: cap_temp(
                motor.mosfet_temperature_limit_start().temperature(),
                Temperature::from_degrees_celsius(MAX_FET_TEMP_C),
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
                discharge_a: settings.discharge_a(),
                charge_a: settings.charge_a(),
                resistance_ohm: settings.resistance_ohm(),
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
    fn read(
        fw: Firmware,
        imu: ImuReadSample,
        session: &Session,
        observer: &mut CentripetalAttitude,
    ) -> (Self, FirmwareFault) {
        let acquired_us = now(fw);
        let imu_state = fw.imu();
        let readiness = imu_state.readiness();
        let motor = fw.telemetry();
        let firmware_fault = motor.firmware_fault();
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
        let inertial = InertialSample {
            q,
            accel_g,
            gyro,
            speed,
            dt,
        };
        let raw = RawElectrical {
            volts: motor.input_voltage().voltage().as_volts(),
            motor_c: motor.motor_temperature().temperature().as_degrees_celsius(),
            fet_c: motor
                .mosfet_temperature()
                .temperature()
                .as_degrees_celsius(),
            duty: motor.duty_cycle().ratio().as_ratio(),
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
        let sample = Observation {
            pitch: attitude.pitch_rad,
            rate: attitude.pitch_rate_rad_s,
            speed,
            // VESC applies motor inversion to current commands. Raw FOC Iq omits it.
            iq: motor.directional_motor_current().current().as_amps(),
            dt,
        };
        (
            Self {
                frame: Frame {
                    sample,
                    vertical: attitude.vertical_mps2,
                    roll: attitude.roll_rad,
                    acquired_us,
                    pads: pads(adc_typed),
                    protection,
                },
                adc,
                volts: raw.volts,
                erpm,
                margin,
                duty: raw.duty,
                motor_c: raw.motor_c,
                fet_c: raw.fet_c,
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
        check_finite(s.pitch)?;
        check_finite(f.vertical)?;
        check_bounded_abs(s.rate, MAX_RATE_RAD_S)?;
        check_finite(f.roll)?;
        check_bounded_abs(s.iq, MAX_IQ_AMPS)?;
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

fn check_imu_period(dt: f32) -> Result<(), Stop> {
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
            s.publish_at(reading, now(fw), &fw.motor());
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
            margin: 0.42,
        },
    };
    let (protection, margin, unloaded) = available.into_frame_fields();
    assert!(
        match protection {
            Protection::Available(_) => true,
            Protection::Blocked => false,
        },
        "expected Protection::Available, got {protection:?}"
    );
    assert_eq!(margin.to_bits(), 0.42_f32.to_bits());
    assert!(!unloaded);

    let unloaded_safe = Assessment {
        attitude,
        electrical: ElectricalAssessment::UnloadedSafe,
    };
    let (protection, margin, unloaded) = unloaded_safe.into_frame_fields();
    assert!(
        match protection {
            Protection::Blocked => true,
            Protection::Available(_) => false,
        },
        "expected Protection::Blocked, got {protection:?}"
    );
    assert_eq!(margin.to_bits(), 0.0_f32.to_bits());
    assert!(unloaded);

    let (protection, margin, unloaded) = Assessment::blocked(attitude).into_frame_fields();
    assert!(
        match protection {
            Protection::Blocked => true,
            Protection::Available(_) => false,
        },
        "expected Protection::Blocked, got {protection:?}"
    );
    assert_eq!(margin.to_bits(), 0.0_f32.to_bits());
    assert!(!unloaded);
}

#[test]
fn reject_validates_contact_sensors_and_protection_individually() {
    let base = Reading {
        frame: Frame {
            sample: Observation {
                pitch: 0.0,
                rate: 0.0,
                speed: 0.0,
                iq: 0.0,
                dt: 0.002,
            },
            vertical: 0.0,
            roll: 0.0,
            acquired_us: 0,
            pads: Pads::Both,
            protection: Protection::Available(Bounds::try_symmetric(10.0).unwrap()),
        },
        adc: [2.0; 2],
        volts: 58.0,
        erpm: 0.0,
        margin: 0.5,
        duty: 0.0,
        motor_c: 30.0,
        fet_c: 30.0,
        unloaded: false,
        config_generation: 0,
    };
    assert_eq!(base.reject(super::Motion::Idle), None);

    let mut invalid_pads = base;
    invalid_pads.frame.pads = Pads::Invalid;
    assert_eq!(
        invalid_pads.reject(super::Motion::Idle),
        Some(Stop::Contact)
    );

    let mut bad_rate = base;
    bad_rate.frame.sample.rate = MAX_RATE_RAD_S + 0.1;
    assert_eq!(bad_rate.reject(super::Motion::Idle), Some(Stop::Sensor));

    let mut bad_iq = base;
    bad_iq.frame.sample.iq = -(MAX_IQ_AMPS + 0.1);
    assert_eq!(bad_iq.reject(super::Motion::Idle), Some(Stop::Sensor));

    let mut bad_dt = base;
    bad_dt.frame.sample.dt = 0.01;
    assert_eq!(bad_dt.reject(super::Motion::Idle), Some(Stop::Sensor));

    let mut blocked = base;
    blocked.frame.protection = Protection::Blocked;
    assert_eq!(blocked.reject(super::Motion::Idle), Some(Stop::Limits));
    assert_eq!(blocked.reject(super::Motion::Driving), Some(Stop::Limits));

    blocked.unloaded = true;
    assert_eq!(blocked.reject(super::Motion::Idle), Some(Stop::Limits));
    assert_eq!(blocked.reject(super::Motion::Driving), None);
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
    assert!(firmware_faulted(false, false, false));
    assert!(!firmware_faulted(true, false, false));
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
