//! Host-only direction-aware corrections for transient rolling loads.

use vescpkg_rs_units::{Acceleration, Angle, Current, Speed, VescSeconds};

use super::observer::{Assistance, ContactInput, ValidatedSample};
use super::thresholds::attitude;

const SUPPORT_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(0.45);
const DRIVE_DISTURBANCE_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(1.0);
const OPPOSING_LOAD_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(2.0);
const ROLLING_SPEED_SMOOTHING_TIME: VescSeconds = VescSeconds::from_seconds(1.0);
const VERTICAL_MOTION_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(0.20);
const EQUILIBRIUM_BASELINE_SLEW_AMPS_PER_S: f32 = 5.0;

// Host simulation calibration only; these are not physical constants.
const DRIVE_PROPORTIONAL_AMPS_PER_DEG: f32 = 2.5;
const DRIVE_RATE_GAIN: f32 = 0.45;
const DRIVE_EQUILIBRIUM_GAIN: f32 = 8.0;
const DRIVE_CURRENT_THRESHOLD: Current = Current::from_amps(2.0);
const DRIVE_LAG_SCALE: Current = Current::from_amps(20.0);
const DRIVE_ASSISTANCE_LIMIT: Current = Current::from_amps(55.0);
const DRIVE_SPEED_START: Speed = Speed::from_meters_per_second(3.5);
const DRIVE_SPEED_FULL: Speed = Speed::from_meters_per_second(4.5);

const BRAKE_PROPORTIONAL_AMPS_PER_DEG: f32 = 10.0;
const BRAKE_RATE_GAIN: f32 = 0.55;
const BRAKE_EQUILIBRIUM_GAIN: f32 = 4.0;
const BRAKE_OPPOSING_LOAD_FULL_AMPS: Current = Current::from_amps(2.0);
const BRAKE_OPPOSING_LOAD_GAIN: f32 = 3.0;
const BRAKE_SPEED_START: Speed = Speed::from_meters_per_second(4.6);
const BRAKE_SPEED_FULL: Speed = Speed::from_meters_per_second(5.0);
const CREST_BRAKE_PROPORTIONAL_AMPS_PER_DEG: f32 = 2.0;
const CREST_BRAKE_RATE_GAIN: f32 = 0.70;
const CREST_NEGATIVE_VERTICAL_AMPS_PER_MPS2: f32 = 12.0;
const CREST_POSITIVE_VERTICAL_AMPS_PER_MPS2: f32 = 8.0;
const CREST_EQUILIBRIUM_LIMIT: Current = Current::from_amps(40.0);

const VERTICAL_DISTURBANCE_START: Acceleration = Acceleration::from_meters_per_second_squared(0.25);
const VERTICAL_DISTURBANCE_GAIN_PER_MPS2: f32 = 4.0;
const UNLOADING_START: Acceleration = Acceleration::from_meters_per_second_squared(6.0);
const UNLOADING_FULL: Acceleration = Acceleration::from_meters_per_second_squared(8.0);
const ROLLING_START: Speed = Speed::from_meters_per_second(1.0);
const ROLLING_FULL: Speed = Speed::from_meters_per_second(3.0);
const ROLLING_STOP: Speed = Speed::from_meters_per_second(6.0);

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct TransientSupport {
    equilibrium_baseline: Current,
    unloading: f32,
    drive_disturbance: f32,
    opposing_load: f32,
    vertical_motion: f32,
    rolling_speed: Option<Speed>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Corrections {
    pub(super) attitude: Current,
    pub(super) equilibrium: Current,
}

#[derive(Clone, Copy)]
pub(super) struct Feedback {
    pub(super) equilibrium: Current,
    pub(super) slip_active: bool,
    pub(super) recovery_weight: f32,
    pub(super) pitch_error: Angle,
    pub(super) rate_current: Current,
    pub(super) torque_scale: f32,
}

impl TransientSupport {
    #[must_use]
    pub(super) const fn new() -> Self {
        Self {
            equilibrium_baseline: Current::ZERO,
            unloading: 0.0,
            drive_disturbance: 0.0,
            opposing_load: 0.0,
            vertical_motion: 0.0,
            rolling_speed: None,
        }
    }

    #[cfg(test)]
    pub(super) const fn drive_disturbance(self) -> f32 {
        self.drive_disturbance
    }

    #[cfg(test)]
    pub(super) const fn opposing_load(self) -> f32 {
        self.opposing_load
    }

    #[cfg(test)]
    pub(super) const fn vertical_motion(self) -> f32 {
        self.vertical_motion
    }

    pub(super) fn update(&mut self, sample: ValidatedSample, feedback: Feedback) -> Corrections {
        let dt = sample.dt;
        self.update_unloading(sample.vertical, feedback.slip_active, dt);
        self.update_load_history(sample.vertical, feedback.equilibrium, sample.speed, dt);
        self.update_vertical_motion(sample.vertical, dt);

        let assistance = match sample.contact {
            ContactInput::Active(Assistance::Active(factor)) => factor.clamp(0.0, 1.0),
            ContactInput::Active(Assistance::Off) | ContactInput::Released => 0.0,
        };
        let loaded = 1.0 - self.unloading;
        let support_confidence = loaded * loaded * loaded;
        let share = rolling_share(sample.speed)
            * support_confidence
            * assistance
            * feedback.recovery_weight.clamp(0.0, 1.0);
        let direction = sample.speed.as_meters_per_second().signum();
        let drive = self.drive_share(sample.speed, feedback.equilibrium, direction, share);
        let brake = self.brake_share(share) * (1.0 - drive);
        let lagging_equilibrium = self.lagging_equilibrium(feedback.equilibrium, dt);

        let drive_attitude_correction = drive
            * (drive_pitch_correction(feedback.pitch_error, feedback.torque_scale)
                + rate_correction(DRIVE_RATE_GAIN, feedback.rate_current));
        let brake_rate_gain = brake_rate_gain(self.vertical_motion);
        let brake_proportional_gain = brake_proportional_gain(self.vertical_motion);
        let brake_attitude_correction = brake
            * (brake_pitch_correction(
                feedback.pitch_error,
                feedback.torque_scale,
                brake_proportional_gain,
            ) + rate_correction(brake_rate_gain, feedback.rate_current));
        let equilibrium_correction = drive * drive_load_correction(lagging_equilibrium)
            + brake
                * (brake_load_correction(lagging_equilibrium)
                    + crest_load_correction(sample.vertical, self.vertical_motion, direction)
                        .as_amps());

        Corrections {
            attitude: Current::from_amps(drive_attitude_correction + brake_attitude_correction),
            equilibrium: Current::from_amps(equilibrium_correction),
        }
    }

    fn update_unloading(&mut self, vertical: Acceleration, slip_active: bool, dt: VescSeconds) {
        let decay = (dt / SUPPORT_DECAY_TIME).clamp(0.0, 1.0);
        self.unloading *= 1.0 - decay;
        let vertical_unloading = ((vertical.abs() - UNLOADING_START)
            / (UNLOADING_FULL - UNLOADING_START))
            .clamp(0.0, 1.0);
        self.unloading =
            self.unloading
                .max(vertical_unloading)
                .max(if slip_active { 1.0 } else { 0.0 });
    }

    fn update_load_history(
        &mut self,
        vertical: Acceleration,
        equilibrium: Current,
        speed: Speed,
        dt: VescSeconds,
    ) {
        let direction = speed.as_meters_per_second().signum();
        let opposing_load = (-equilibrium.as_amps() * direction
            / BRAKE_OPPOSING_LOAD_FULL_AMPS.as_amps())
        .clamp(0.0, 1.0);
        let vertical_disruption = ((vertical.abs() - VERTICAL_DISTURBANCE_START)
            .as_meters_per_second_squared()
            * VERTICAL_DISTURBANCE_GAIN_PER_MPS2)
            .clamp(0.0, 1.0);
        let disturbance = vertical_disruption.max(opposing_load);
        self.drive_disturbance = (self.drive_disturbance
            * (1.0 - (dt / DRIVE_DISTURBANCE_DECAY_TIME).clamp(0.0, 1.0)))
        .max(disturbance);
        self.opposing_load = (self.opposing_load
            * (1.0 - (dt / OPPOSING_LOAD_DECAY_TIME).clamp(0.0, 1.0)))
        .max(opposing_load);

        let speed = speed.abs();
        self.rolling_speed = Some(match self.rolling_speed {
            None => speed,
            Some(previous) => {
                let alpha = dt / (ROLLING_SPEED_SMOOTHING_TIME + dt);
                previous + (speed - previous).scaled_by(alpha)
            }
        });
    }

    fn update_vertical_motion(&mut self, vertical: Acceleration, dt: VescSeconds) {
        let decay = (dt / VERTICAL_MOTION_DECAY_TIME).clamp(0.0, 1.0);
        let detected =
            ((vertical.abs() - VERTICAL_DISTURBANCE_START).as_meters_per_second_squared() * 2.0)
                .clamp(0.0, 1.0);
        self.vertical_motion = (self.vertical_motion * (1.0 - decay)).max(detected);
    }

    fn drive_share(&self, speed: Speed, equilibrium: Current, direction: f32, share: f32) -> f32 {
        let speed = self.rolling_speed.unwrap_or(speed).abs();
        let speed_ramp =
            ((speed - DRIVE_SPEED_START) / (DRIVE_SPEED_FULL - DRIVE_SPEED_START)).clamp(0.0, 1.0);
        let drive_load =
            (equilibrium.as_amps() * direction / DRIVE_CURRENT_THRESHOLD.as_amps()).clamp(0.0, 1.0);
        share * speed_ramp * (1.0 - (self.drive_disturbance * 4.0).min(1.0)) * drive_load
    }

    fn brake_share(&self, share: f32) -> f32 {
        let speed = self.rolling_speed.unwrap_or(Speed::ZERO);
        let braking_speed =
            ((speed - BRAKE_SPEED_START) / (BRAKE_SPEED_FULL - BRAKE_SPEED_START)).clamp(0.0, 1.0);
        let opposing_load = (self.opposing_load * BRAKE_OPPOSING_LOAD_GAIN).min(1.0);
        share * braking_speed * opposing_load
    }

    fn lagging_equilibrium(&mut self, equilibrium: Current, dt: VescSeconds) -> Current {
        let max_step = Current::from_amps(EQUILIBRIUM_BASELINE_SLEW_AMPS_PER_S * dt.as_seconds());
        let error = equilibrium - self.equilibrium_baseline;
        self.equilibrium_baseline += error.clamp(-max_step, max_step);
        (equilibrium - self.equilibrium_baseline).clamp(
            equilibrium.min(Current::ZERO),
            equilibrium.max(Current::ZERO),
        )
    }
}

fn rolling_share(speed: Speed) -> f32 {
    let speed = speed.abs();
    ((ROLLING_STOP - speed).as_meters_per_second()).clamp(0.0, 1.0)
        * ((speed - ROLLING_START) / (ROLLING_FULL - ROLLING_START)).clamp(0.0, 1.0)
}

fn drive_pitch_correction(pitch_error: Angle, torque_scale: f32) -> f32 {
    (DRIVE_PROPORTIONAL_AMPS_PER_DEG - attitude::PROPORTIONAL_AMPS_PER_DEG)
        * pitch_error.as_degrees()
        * torque_scale
}

fn brake_pitch_correction(pitch_error: Angle, torque_scale: f32, gain: f32) -> f32 {
    (gain - attitude::PROPORTIONAL_AMPS_PER_DEG) * pitch_error.as_degrees() * torque_scale
}

pub(super) fn brake_proportional_gain(vertical_motion: f32) -> f32 {
    BRAKE_PROPORTIONAL_AMPS_PER_DEG
        + (CREST_BRAKE_PROPORTIONAL_AMPS_PER_DEG - BRAKE_PROPORTIONAL_AMPS_PER_DEG)
            * vertical_motion
}

pub(super) fn brake_rate_gain(vertical_motion: f32) -> f32 {
    BRAKE_RATE_GAIN + (CREST_BRAKE_RATE_GAIN - BRAKE_RATE_GAIN) * vertical_motion
}

pub(super) fn crest_load_correction(
    vertical: Acceleration,
    vertical_motion: f32,
    direction: f32,
) -> Current {
    let vertical_mps2 = vertical.as_meters_per_second_squared();
    let amps = (CREST_NEGATIVE_VERTICAL_AMPS_PER_MPS2 * vertical_mps2.min(0.0)
        - CREST_POSITIVE_VERTICAL_AMPS_PER_MPS2 * vertical_mps2.max(0.0))
        * vertical_motion;
    Current::from_amps(
        direction
            * amps.clamp(
                -CREST_EQUILIBRIUM_LIMIT.as_amps(),
                CREST_EQUILIBRIUM_LIMIT.as_amps(),
            ),
    )
}

fn rate_correction(gain: f32, rate_current: Current) -> f32 {
    (gain / attitude::RATE_AMPS_PER_DEG_PER_S - 1.0) * rate_current.as_amps()
}

fn drive_load_correction(lagging_equilibrium: Current) -> f32 {
    let residual_amps = lagging_equilibrium.as_amps();
    ((DRIVE_EQUILIBRIUM_GAIN - 1.0)
        * residual_amps
        * (DRIVE_LAG_SCALE.as_amps() / (DRIVE_LAG_SCALE.as_amps() + residual_amps.abs())))
    .clamp(
        -DRIVE_ASSISTANCE_LIMIT.as_amps(),
        DRIVE_ASSISTANCE_LIMIT.as_amps(),
    )
}

fn brake_load_correction(lagging_equilibrium: Current) -> f32 {
    ((BRAKE_EQUILIBRIUM_GAIN - 1.0) * lagging_equilibrium.as_amps()).clamp(
        -DRIVE_ASSISTANCE_LIMIT.as_amps(),
        DRIVE_ASSISTANCE_LIMIT.as_amps(),
    )
}
