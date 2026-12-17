//! Direction-aware corrections for transient rolling loads.

use vescpkg_rs_units::{Acceleration, Angle, Current, Speed, VescSeconds};

use super::observer::{Assistance, ContactInput, ValidatedSample};
use super::thresholds::{attitude, slip};

const SUPPORT_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(0.45);
const DRIVE_DISTURBANCE_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(1.0);
const DRIVE_HISTORY_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(1.2);
const BRAKE_DAMPING_DECAY_TIME: VescSeconds = VescSeconds::from_seconds(0.40);
const ROLLING_SPEED_SMOOTHING_TIME: VescSeconds = VescSeconds::from_seconds(1.0);
const CURRENT_FILTER_TIME: VescSeconds = VescSeconds::from_seconds(0.10);
const VERTICAL_FILTER_TIME: VescSeconds = VescSeconds::from_seconds(0.04);
const EQUILIBRIUM_BASELINE_SLEW_AMPS_PER_S: f32 = 5.0;

// Calibrated against the coupled rolling simulation suite; not physical constants.
const DRIVE_PROPORTIONAL_AMPS_PER_DEG: f32 = 2.5;
const DRIVE_RATE_GAIN: f32 = 0.45;
const DRIVE_EQUILIBRIUM_GAIN: f32 = 8.0;
const DRIVE_CURRENT_THRESHOLD: Current = Current::from_amps(2.0);
const DRIVE_LAG_SCALE: Current = Current::from_amps(20.0);
const DRIVE_ASSISTANCE_LIMIT: Current = Current::from_amps(55.0);
const DRIVE_SPEED_START: Speed = Speed::from_meters_per_second(3.5);
const DRIVE_SPEED_FULL: Speed = Speed::from_meters_per_second(4.5);
const DRIVE_HISTORY_START_AMPS: Current = Current::from_amps(4.0);
const DRIVE_HISTORY_SPAN_AMPS: Current = Current::from_amps(6.0);

const BRAKE_PROPORTIONAL_AMPS_PER_DEG: f32 = 3.0;
const BRAKE_RATE_GAIN: f32 = 1.10;
const BRAKE_SPEED_START: Speed = Speed::from_meters_per_second(2.2);
const BRAKE_SPEED_FULL: Speed = Speed::from_meters_per_second(3.0);
const BRAKE_OPPOSING_LOAD_START: Current = Current::from_amps(4.0);
const BRAKE_OPPOSING_LOAD_SPAN: Current = Current::from_amps(6.0);
const BRAKE_SETTLE_PITCH_DEG: f32 = 1.2;
const BRAKE_SETTLE_RATE_DEG_PER_S: f32 = 20.0;
const BRAKE_ACTIVE_CURRENT_AMPS: Current = Current::from_amps(4.0);
const BRAKE_ACTIVE_CURRENT_SPAN: Current = Current::from_amps(8.0);
const BRAKE_FORWARD_RELEASE_AMPS: Current = Current::from_amps(22.0);
const BRAKE_TORQUE_TILT_GAIN: f32 = 2.2;
const BRAKE_TORQUE_TILT_LIMIT: Current = Current::from_amps(34.0);
const CREST_NEGATIVE_VERTICAL_AMPS_PER_MPS2: f32 = 10.0;
const BRAKE_MIN_SHARE: f32 = 0.05;
const ANTI_WINDUP_ACTIVATION_SHARE: f32 = 0.1;
const ANTI_WINDUP_MARGIN_AMPS: Current = Current::from_amps(1.5);
const DRIVE_HISTORY_BRAKE_GUARD: f32 = 0.2;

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
    drive_unloading: f32,
    brake_unloading: f32,
    drive_disturbance: f32,
    drive_history: f32,
    brake_damping: f32,
    filtered_current: Current,
    filtered_vertical: Acceleration,
    rolling_speed: Option<Speed>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Corrections {
    pub(super) attitude: Current,
    pub(super) equilibrium: Current,
    pub(super) anti_windup: bool,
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
            drive_unloading: 0.0,
            brake_unloading: 0.0,
            drive_disturbance: 0.0,
            drive_history: 0.0,
            brake_damping: 0.0,
            filtered_current: Current::ZERO,
            filtered_vertical: Acceleration::ZERO,
            rolling_speed: None,
        }
    }

    #[cfg(test)]
    pub(super) const fn drive_disturbance(self) -> f32 {
        self.drive_disturbance
    }

    #[cfg(test)]
    pub(super) const fn drive_history(self) -> f32 {
        self.drive_history
    }

    #[cfg(test)]
    pub(super) const fn brake_damping(self) -> f32 {
        self.brake_damping
    }

    #[cfg(test)]
    pub(super) const fn brake_unloading(self) -> f32 {
        self.brake_unloading
    }

    pub(super) fn update(&mut self, sample: ValidatedSample, feedback: Feedback) -> Corrections {
        let dt = sample.dt;
        let direction = sample.speed.as_meters_per_second().signum();
        let eq_signed = feedback.equilibrium.as_amps() * direction;

        self.update_unloading(sample.vertical, feedback.slip_active, dt);
        self.update_filters(sample, direction, dt);
        self.update_drive_state(sample.vertical, eq_signed, dt);

        let assistance = match sample.contact {
            ContactInput::Active(Assistance::Active(factor)) => factor.clamp(0.0, 1.0),
            ContactInput::Active(Assistance::Off) | ContactInput::Released => 0.0,
        };
        let base_share =
            rolling_share(sample.speed) * assistance * feedback.recovery_weight.clamp(0.0, 1.0);
        let drive_share_cap = base_share * confidence_cube(self.drive_unloading);
        let brake_share_cap = base_share * confidence_cube(self.brake_unloading);

        self.update_brake_damping(sample, feedback, eq_signed, brake_share_cap);

        let drive = self.drive_share(sample.speed, eq_signed, drive_share_cap);
        let brake = brake_share_cap * self.brake_damping * (1.0 - drive);
        let lagging_equilibrium = self.lagging_equilibrium(feedback.equilibrium, dt);

        let drive_attitude = drive
            * (pitch_correction(
                DRIVE_PROPORTIONAL_AMPS_PER_DEG,
                feedback.pitch_error,
                feedback.torque_scale,
            ) + rate_correction(DRIVE_RATE_GAIN, feedback.rate_current));
        let brake_attitude = brake
            * (pitch_correction(
                BRAKE_PROPORTIONAL_AMPS_PER_DEG,
                feedback.pitch_error,
                feedback.torque_scale,
            ) + rate_correction(BRAKE_RATE_GAIN, feedback.rate_current));

        let drive_equilibrium = drive * drive_load_correction(lagging_equilibrium);
        let brake_equilibrium = brake
            * brake_load_correction(
                eq_signed,
                self.filtered_current,
                self.filtered_vertical,
                direction,
            );

        Corrections {
            attitude: Current::from_amps(drive_attitude + brake_attitude),
            equilibrium: Current::from_amps(drive_equilibrium + brake_equilibrium),
            anti_windup: brake > ANTI_WINDUP_ACTIVATION_SHARE,
        }
    }

    fn update_unloading(&mut self, vertical: Acceleration, slip_active: bool, dt: VescSeconds) {
        let decay = (dt / SUPPORT_DECAY_TIME).clamp(0.0, 1.0);
        let vertical_unloading = ((vertical.abs() - UNLOADING_START)
            / (UNLOADING_FULL - UNLOADING_START))
            .clamp(0.0, 1.0);
        self.drive_unloading = (self.drive_unloading * (1.0 - decay))
            .max(vertical_unloading)
            .max(if slip_active { 1.0 } else { 0.0 });
        // Solid-ground braking reversals can briefly exceed the wheel-accel slip
        // threshold with near-zero vertical unloading; gate braking confidence on
        // confirmed support loss so damping never snaps off mid-swing.
        let confirmed_support_loss = slip_active && vertical < slip::SUPPORT_LOSS_ACCEL;
        self.brake_unloading = (self.brake_unloading * (1.0 - decay))
            .max(vertical_unloading)
            .max(if confirmed_support_loss { 1.0 } else { 0.0 });
    }

    fn update_filters(&mut self, sample: ValidatedSample, direction: f32, dt: VescSeconds) {
        let speed = sample.speed.abs();
        self.rolling_speed = Some(match self.rolling_speed {
            None => speed,
            Some(previous) => {
                let alpha = dt / (ROLLING_SPEED_SMOOTHING_TIME + dt);
                previous + (speed - previous).scaled_by(alpha)
            }
        });

        let iq_signed = Current::from_amps(sample.iq.as_amps() * direction);
        let current_alpha = dt / (CURRENT_FILTER_TIME + dt);
        self.filtered_current += (iq_signed - self.filtered_current).scaled_by(current_alpha);

        let vertical_alpha = dt / (VERTICAL_FILTER_TIME + dt);
        self.filtered_vertical +=
            (sample.vertical - self.filtered_vertical).scaled_by(vertical_alpha);
    }

    fn update_drive_state(&mut self, vertical: Acceleration, eq_signed: f32, dt: VescSeconds) {
        let drive_signal = if self.brake_damping < DRIVE_HISTORY_BRAKE_GUARD {
            ((eq_signed - DRIVE_HISTORY_START_AMPS.as_amps()) / DRIVE_HISTORY_SPAN_AMPS.as_amps())
                .clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.drive_history = (self.drive_history
            * (1.0 - (dt / DRIVE_HISTORY_DECAY_TIME).clamp(0.0, 1.0)))
        .max(drive_signal);

        let opposing_load = (-eq_signed / DRIVE_CURRENT_THRESHOLD.as_amps()).clamp(0.0, 1.0);
        let vertical_disruption = ((vertical.abs() - VERTICAL_DISTURBANCE_START)
            .as_meters_per_second_squared()
            * VERTICAL_DISTURBANCE_GAIN_PER_MPS2)
            .clamp(0.0, 1.0);
        let disturbance = vertical_disruption.max(opposing_load);
        self.drive_disturbance = (self.drive_disturbance
            * (1.0 - (dt / DRIVE_DISTURBANCE_DECAY_TIME).clamp(0.0, 1.0)))
        .max(disturbance);
    }

    fn update_brake_damping(
        &mut self,
        sample: ValidatedSample,
        feedback: Feedback,
        eq_signed: f32,
        brake_share_cap: f32,
    ) {
        let smooth_speed = self.rolling_speed.unwrap_or_else(|| sample.speed.abs());
        let brake_speed_gate = ((smooth_speed - BRAKE_SPEED_START)
            / (BRAKE_SPEED_FULL - BRAKE_SPEED_START))
            .clamp(0.0, 1.0);
        let trigger = if brake_share_cap > BRAKE_MIN_SHARE {
            ((-eq_signed - BRAKE_OPPOSING_LOAD_START.as_amps())
                / BRAKE_OPPOSING_LOAD_SPAN.as_amps())
            .clamp(0.0, 1.0)
                * brake_speed_gate
                * (1.0 - self.drive_history)
        } else {
            0.0
        };

        let active_motion = feedback.pitch_error.as_degrees().abs() > BRAKE_SETTLE_PITCH_DEG
            || sample.rate.as_degrees_per_second().abs() > BRAKE_SETTLE_RATE_DEG_PER_S
            || self.filtered_current < -BRAKE_ACTIVE_CURRENT_AMPS;
        let forward_recovery = self.filtered_current > BRAKE_FORWARD_RELEASE_AMPS;
        let decay = if active_motion && !forward_recovery && brake_share_cap > BRAKE_MIN_SHARE {
            0.0
        } else {
            (sample.dt / BRAKE_DAMPING_DECAY_TIME).clamp(0.0, 1.0)
        };
        self.brake_damping = (self.brake_damping * (1.0 - decay)).max(trigger);
    }

    fn drive_share(&self, speed: Speed, eq_signed: f32, drive_share_cap: f32) -> f32 {
        let speed = self.rolling_speed.unwrap_or(speed).abs();
        let speed_ramp =
            ((speed - DRIVE_SPEED_START) / (DRIVE_SPEED_FULL - DRIVE_SPEED_START)).clamp(0.0, 1.0);
        let drive_load = (eq_signed / DRIVE_CURRENT_THRESHOLD.as_amps()).clamp(0.0, 1.0);
        drive_share_cap
            * speed_ramp
            * (1.0 - (self.drive_disturbance * 4.0).min(1.0))
            * drive_load
            * (1.0 - self.brake_damping)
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

/// Remove filter windup past an external current limit when reversing or backing off.
#[must_use]
pub(super) fn backoff_filter_base(
    filtered: Current,
    target: Current,
    measured_iq: Current,
    active: bool,
) -> Current {
    if !active {
        return filtered;
    }
    let filtered_a = filtered.as_amps();
    let target_a = target.as_amps();
    let measured_a = measured_iq.as_amps();
    let limit_a = measured_a.abs() + ANTI_WINDUP_MARGIN_AMPS.as_amps();
    if filtered_a * measured_a > 0.0
        && filtered_a.abs() > limit_a
        && (target_a - filtered_a) * filtered_a < 0.0
    {
        Current::from_amps(limit_a.copysign(filtered_a))
    } else {
        filtered
    }
}

fn confidence_cube(unloading: f32) -> f32 {
    let loaded = 1.0 - unloading;
    loaded * loaded * loaded
}

fn rolling_share(speed: Speed) -> f32 {
    let speed = speed.abs();
    ((ROLLING_STOP - speed).as_meters_per_second()).clamp(0.0, 1.0)
        * ((speed - ROLLING_START) / (ROLLING_FULL - ROLLING_START)).clamp(0.0, 1.0)
}

fn pitch_correction(gain: f32, pitch_error: Angle, torque_scale: f32) -> f32 {
    (gain - attitude::PROPORTIONAL_AMPS_PER_DEG) * pitch_error.as_degrees() * torque_scale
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

pub(super) fn brake_load_correction(
    eq_signed: f32,
    filtered_current: Current,
    filtered_vertical: Acceleration,
    direction: f32,
) -> f32 {
    let sustained_brake_a =
        (-filtered_current.as_amps() - BRAKE_ACTIVE_CURRENT_AMPS.as_amps()).max(0.0);
    let sustained_weight =
        (sustained_brake_a / BRAKE_ACTIVE_CURRENT_SPAN.as_amps()).clamp(0.0, 1.0);
    let torque_tilt_a = -(sustained_brake_a * BRAKE_TORQUE_TILT_GAIN)
        .min(BRAKE_TORQUE_TILT_LIMIT.as_amps())
        * direction;
    let braking_weight =
        (-filtered_current.as_amps() / BRAKE_ACTIVE_CURRENT_AMPS.as_amps()).clamp(0.0, 1.0);
    let cancel_forward_eq = -(eq_signed.max(0.0)) * braking_weight * direction;
    let crest_feedforward = direction
        * CREST_NEGATIVE_VERTICAL_AMPS_PER_MPS2
        * filtered_vertical.as_meters_per_second_squared().min(0.0)
        * sustained_weight;
    (torque_tilt_a + cancel_forward_eq + crest_feedforward).clamp(
        -DRIVE_ASSISTANCE_LIMIT.as_amps(),
        DRIVE_ASSISTANCE_LIMIT.as_amps(),
    )
}
