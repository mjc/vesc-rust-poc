use core::cell::Cell;

use keel_core::balance::Bounds;

use super::control::Command;
use super::*;

impl Session {
    fn can_edit_or_read_trace(&self) -> bool {
        matches!(self.control.panel_access(), PanelAccess::Available)
    }

    fn is_ride(&self) -> bool {
        self.armed_mode() == Some(ArmedMode::Ride)
    }

    fn challenge_token(&self) -> Option<SystemInstant> {
        match self.control {
            ControlState::Disarmed { challenge } => challenge,
            _ => None,
        }
    }
}

#[derive(Default)]
struct Recorder {
    calls: Cell<u32>,
    peak: Cell<f32>,
    last: Cell<Option<f32>>,
    releases: Cell<u32>,
    brakes: Cell<u32>,
    brake_amps: Cell<f32>,
    fail: Cell<bool>,
}
impl Output for Recorder {
    fn apply(&self, current: AuthorizedCurrent) -> Result<(), OutputFailed> {
        let amps = current.current().as_amps();
        self.calls.set(self.calls.get() + 1);
        self.peak.set(self.peak.get().max(amps.abs()));
        if self.fail.get() {
            Err(OutputFailed)
        } else {
            self.last.set(Some(amps));
            Ok(())
        }
    }
    fn brake(&self, current: crate::braking::AuthorizedBrake) -> Result<(), OutputFailed> {
        self.brakes.set(self.brakes.get() + 1);
        self.brake_amps.set(current.current().current().as_amps());
        if self.fail.get() {
            Err(OutputFailed)
        } else {
            Ok(())
        }
    }
    fn release(&self) {
        self.releases.set(self.releases.get() + 1);
    }
}
struct Rig {
    session: Session,
    motor: Recorder,
    input: Frame,
    worker: Worker,
}
impl Default for Rig {
    fn default() -> Self {
        let session = Session {
            trace: super::trace::Trace::new().unwrap(),
            ..Session::default()
        };
        let mut rig = Self {
            session,
            motor: Recorder::default(),
            worker: Worker::default(),
            input: Frame {
                sample: Observation {
                    pitch: Angle::from_radians(0.01),
                    rate: AngularVelocity::ZERO,
                    speed: Speed::ZERO,
                    iq: Current::ZERO,
                    dt: VescSeconds::from_seconds(0.002),
                },
                acquired: SystemInstant::from_ticks(u32::MAX - 1_500),
                vertical: Acceleration::ZERO,
                roll: Angle::ZERO,
                pads: Pads::Released,
                protection: Protection::Available(Bounds::try_symmetric(7.).unwrap()),
            },
        };
        rig.run(2, Pads::Released);
        rig
    }
}
impl Rig {
    fn arm(&mut self) {
        let t = self
            .input
            .acquired
            .wrapping_add(TickDuration::from_ticks(5));
        let status = self
            .session
            .packet(b"KEEL\x02\x00", t, &self.motor)
            .unwrap();
        let mut packet = *b"KEEL\x02\x04\0\0\0\0";
        packet[6..].copy_from_slice(&status[8..12]);
        self.session.packet(&packet, t, &self.motor).unwrap();
    }
    fn run(&mut self, n: usize, pads: Pads) {
        for _ in 0..n {
            self.input.acquired = self
                .input
                .acquired
                .wrapping_add(TickDuration::from_ticks(20));
            self.input.pads = pads;
            let time = self.input.acquired;
            self.session.publish(
                Reading {
                    frame: self.input,
                    adc: [Voltage::ZERO; 2],
                    volts: Voltage::from_volts(59.),
                    erpm: Rpm::ZERO,
                    margin: Ratio::FULL,
                    duty: SignedRatio::ZERO,
                    motor_temp: Temperature::from_degrees_celsius(25.),
                    fet_temp: Temperature::from_degrees_celsius(25.),
                    drive_current_limit: Current::ZERO,
                    firmware_fault: vescpkg_rs::FirmwareFault::None,
                    config_generation: self.session.generation,
                },
                time,
                &self.motor,
            );
            let Some(job) = self.worker.take(&mut self.session, time, &self.motor) else {
                if matches!(self.session.control, ControlState::Braking { .. }) {
                    continue;
                }
                // A callback stop invalidates the frame before the worker sees it.
                assert_ne!(
                    self.session.reading().unwrap().config_generation,
                    self.session.generation
                );
                assert!(!self.session.is_driving());
                continue;
            };
            let result = self.worker.solve(&job, time);
            self.session.finish(
                &job,
                result,
                time.wrapping_add(TickDuration::from_ticks(4)),
                VescSeconds::from_seconds(0.0003),
                Diagnostics::default(),
                &self.motor,
            );
        }
    }
    fn engaged() -> Self {
        let mut rig = Self::default();
        rig.arm();
        rig.run(54, Pads::Released);
        rig.run(85, Pads::Both);
        assert!(rig.session.is_driving());
        rig
    }

    fn arm_ride(&mut self) {
        let t = self
            .input
            .acquired
            .wrapping_add(TickDuration::from_ticks(5));
        let status = self
            .session
            .packet(b"KEEL\x02\x00", t, &self.motor)
            .unwrap();
        let mut request = *b"KEEL\x02\x09\0\0\0\0";
        request[6..10].copy_from_slice(&status[8..12]);
        self.session.packet(&request, t, &self.motor).unwrap();
        self.input.protection = Protection::Available(Bounds::try_symmetric(55.).unwrap());
    }
}

fn pitch_rate_imu_sample() -> vescpkg_rs::ImuReadSample {
    imu_sample_at_pitch_rate(1.0)
}

fn imu_sample_at_pitch_rate(degrees_per_second: f32) -> vescpkg_rs::ImuReadSample {
    use vescpkg_rs::*;
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::new(AccelerationG::from_g(0.0)),
            ImuAccelerationY::new(AccelerationG::from_g(0.0)),
            ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_degrees_per_second(0.0)),
            ImuAngularRatePitch::new(AngularVelocity::from_degrees_per_second(degrees_per_second)),
            ImuAngularRateYaw::new(AngularVelocity::from_degrees_per_second(0.0)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldY::new(MagneticFluxDensity::from_microteslas(0.0)),
            ImuMagneticFieldZ::new(MagneticFluxDensity::from_microteslas(0.0)),
        ),
        VescSeconds::from_seconds(0.002),
    )
}

mod braking;
mod config;
mod fault_replay;
mod handtest;
mod readiness;
mod replay;
mod ride;
mod timing;
mod trace;
mod worker;
