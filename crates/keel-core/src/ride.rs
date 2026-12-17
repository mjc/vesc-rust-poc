//! Shared deck control. The caller supplies actuator authority, never a mode.

mod board_params;
mod observer;
#[cfg(test)]
mod tests;
mod thresholds;
mod transient;

use core::f32::consts::TAU;

use vescpkg_rs_units::{Acceleration, Angle, AngularVelocity, Current, Ratio, VescSeconds};

use crate::balance::{Bounds, Observation, relax};
pub(crate) use board_params::KT;
pub use board_params::{
    BoardParams, BoardParamsError, EquilibriumMode, PostureGain, RADIUS, RawBoardParams,
    RawVehicleProfile, VehicleProfile,
};
pub(crate) use observer::{Assistance, ContactInput};
use observer::{EquilibriumTracker, ValidatedSample};
use thresholds::attitude;
#[cfg(test)]
use transient::TransientSupport;
use transient::backoff_filter_base;

#[derive(Clone, Copy)]
pub(crate) struct ControlContext {
    pub(crate) vertical: Acceleration,
    pub(crate) roll: Angle,
    pub(crate) contact: ContactInput,
    pub(crate) bounds: Bounds,
    pub(crate) pushback: Angle,
}

#[derive(Clone, Copy, Debug)]
struct SoftStart {
    center: Option<Angle>,
    rate_limit: Current,
}

impl SoftStart {
    const fn new() -> Self {
        Self {
            center: None,
            rate_limit: Current::ZERO,
        }
    }

    fn advance_center(&mut self, pitch: Angle, dt: VescSeconds) -> (Angle, bool) {
        let (center, is_first) = match self.center {
            Some(previous) => {
                let prev_deg = previous.as_degrees();
                let next_deg = (prev_deg.abs() - attitude::CENTER_SLEW_DEG_PER_S * dt.as_seconds())
                    .max(0.0)
                    .copysign(prev_deg);
                (Angle::from_degrees(next_deg), false)
            }
            None => (pitch, true),
        };
        self.center = Some(center);
        (center, is_first)
    }

    fn damped_rate_current(
        &mut self,
        rate: AngularVelocity,
        torque_scale: f32,
        dt: VescSeconds,
    ) -> Current {
        let damped = Current::from_amps(
            attitude::RATE_AMPS_PER_DEG_PER_S * rate.as_degrees_per_second() * torque_scale,
        )
        .clamp(-self.rate_limit, self.rate_limit);
        self.rate_limit = (self.rate_limit
            + Current::from_amps(attitude::RATE_SOFT_START_AMPS_PER_S * dt.as_seconds()))
        .min(attitude::RATE_MAX);
        damped
    }
}

fn attitude_feedback_current(
    pitch: Angle,
    center: Angle,
    pushback: Angle,
    posture: Angle,
    rate_current: Current,
    torque_scale: f32,
    proportional_scale: f32,
) -> Current {
    let error = if proportional_scale >= 1.0 {
        pitch - center + pushback + posture
    } else {
        Angle::from_degrees((pitch - center + posture).as_degrees() * proportional_scale) + pushback
    };
    Current::from_amps(attitude::PROPORTIONAL_AMPS_PER_DEG * error.as_degrees() * torque_scale)
        + rate_current
}

/// Contributions before output filtering and projection onto current bounds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlAllocation {
    /// Sustaining-load equilibrium phase current.
    pub equilibrium: Current,
    /// Attitude feedback phase current, including rate damping.
    pub attitude: Current,
    /// Nose-up offset subtracted from the nose-down pitch reference.
    pub posture_target: Angle,
    /// Total sustaining resistance divided by weight, in equivalent grade units.
    pub total_load_grade: f32,
    /// Fraction of load supported by grade evidence, or one when posture is disabled.
    pub grade_confidence: Ratio,
}

/// One continuous engagement. All observations use the nose-down positive frame.
#[derive(Clone, Copy, Debug)]
pub struct Ride {
    #[cfg(all(feature = "host-replay", not(target_arch = "arm")))]
    replay_controller: Option<fn(Observation) -> Current>,
    params: BoardParams,
    soft_start: SoftStart,
    equilibrium: EquilibriumTracker,
    filtered: Current,
    last_equilibrium: Current,
    last_attitude: Current,
    last_posture: Angle,
    last_pitch_target: Option<Angle>,
}

impl Default for Ride {
    fn default() -> Self {
        Self::new(EquilibriumMode::Physical)
    }
}

impl Ride {
    /// Largest absolute pitch rate accepted in a sample, in radians per second.
    pub const MAX_RATE_RAD_S: f32 = thresholds::sample_envelope::MAX_RATE_RAD_S;

    /// Create a fresh controller using the chosen equilibrium torque strategy.
    #[must_use]
    pub const fn new(mode: EquilibriumMode) -> Self {
        Self::with_params(BoardParams::pint().with_mode(mode))
    }

    /// Create a controller using a proven-valid board profile.
    #[must_use]
    pub const fn with_params(params: BoardParams) -> Self {
        Self {
            params,
            #[cfg(all(feature = "host-replay", not(target_arch = "arm")))]
            replay_controller: None,
            soft_start: SoftStart::new(),
            equilibrium: EquilibriumTracker::for_mode(params.mode()),
            filtered: Current::ZERO,
            last_equilibrium: Current::ZERO,
            last_attitude: Current::ZERO,
            last_posture: Angle::ZERO,
            last_pitch_target: None,
        }
    }

    /// Replace the current calculation for a host replay. The lifecycle still
    /// controls engagement and checks the requested current before output.
    #[cfg(all(feature = "host-replay", not(target_arch = "arm")))]
    #[must_use]
    pub const fn with_replay_controller(mut self, decide: fn(Observation) -> Current) -> Self {
        self.replay_controller = Some(decide);
        self
    }

    /// Static physical configuration.
    #[must_use]
    pub const fn params(&self) -> BoardParams {
        self.params
    }

    /// Configure an independent nose-up posture offset (degrees per 100% grade,
    /// i.e. per `1.0` of `sin(grade)`). Zero keeps the deck level on steady climbs.
    #[must_use]
    pub fn with_posture_gain(self, gain: PostureGain) -> Self {
        Self {
            params: self.params.with_posture_gain_value(gain),
            ..self
        }
    }

    /// Enable direction-aware transient load support during rolling drive and braking.
    ///
    /// Off by default on bare [`Ride::default`] / [`Ride::with_params`] so paired baseline
    /// comparisons remain explicit; enabled by [`crate::lifecycle::Rolling::with_params`].
    /// Ignored for [`EquilibriumMode::Integral`], which has no physical observer state.
    #[must_use]
    pub const fn with_transient_support(mut self) -> Self {
        self.equilibrium = self.equilibrium.with_transient_support();
        self
    }

    /// Whether transient load support is enabled on this controller.
    #[must_use]
    pub const fn has_transient_support(&self) -> bool {
        self.equilibrium.has_transient_support()
    }

    /// Equilibrium torque strategy active on this controller.
    #[must_use]
    pub const fn mode(&self) -> EquilibriumMode {
        self.params.mode()
    }

    /// Configured posture gain in degrees per unit grade (`sin(grade)`).
    #[must_use]
    pub const fn posture_gain(&self) -> f32 {
        self.params.posture_gain_deg_per_grade()
    }

    /// Return a fresh controller with identical static configuration (`mode`
    /// and `posture_gain`) and all dynamic history cleared.
    #[must_use]
    pub const fn cleared(&self) -> Self {
        let mut fresh = Self::with_params(self.params);
        #[cfg(all(feature = "host-replay", not(target_arch = "arm")))]
        {
            fresh.replay_controller = self.replay_controller;
        }
        if self.has_transient_support() {
            fresh = fresh.with_transient_support();
        }
        fresh
    }

    /// Clear engagement history while retaining the vehicle and controller settings.
    pub fn clear(&mut self) {
        *self = self.cleared();
    }

    /// Contributions from the most recent validated balance step.
    #[must_use]
    pub const fn last_allocation(&self) -> ControlAllocation {
        ControlAllocation {
            equilibrium: self.last_equilibrium,
            attitude: self.last_attitude,
            posture_target: self.last_posture,
            total_load_grade: self.estimated_load_ratio(),
            grade_confidence: self.equilibrium.grade_confidence(self.posture_gain()),
        }
    }

    /// Last equilibrium current before output filtering.
    #[must_use]
    pub const fn last_equilibrium(&self) -> Current {
        self.equilibrium_current()
    }

    /// Last attitude current before output filtering.
    #[must_use]
    pub const fn last_attitude(&self) -> Current {
        self.attitude_current()
    }

    /// Last equilibrium current contribution (physical load estimate or
    /// accumulated integral current).
    #[must_use]
    pub const fn equilibrium_current(&self) -> Current {
        self.last_equilibrium
    }

    /// Last equilibrium current contribution in amps (physical load estimate or
    /// accumulated integral current).
    #[must_use]
    pub const fn equilibrium_amps(&self) -> f32 {
        self.last_equilibrium.as_amps()
    }

    /// Last attitude PD feedback demand before equilibrium summation.
    #[must_use]
    pub const fn attitude_current(&self) -> Current {
        self.last_attitude
    }

    /// Last attitude PD feedback demand in amps before equilibrium summation.
    #[must_use]
    pub const fn attitude_amps(&self) -> f32 {
        self.last_attitude.as_amps()
    }

    /// Pitch reference used by the last validated command, in the nose-down positive frame.
    #[must_use]
    pub const fn pitch_target(&self) -> Option<Angle> {
        self.last_pitch_target
    }

    pub(crate) const fn clear_pitch_target(&mut self) {
        self.last_pitch_target = None;
    }

    /// Estimated signed external longitudinal load in newtons.
    #[must_use]
    pub const fn estimated_load_n(&self) -> f32 {
        self.equilibrium.load_n()
    }

    /// Estimated load normalized by nominal weight; this is equivalent longitudinal load, not proven geometric grade.
    #[must_use]
    pub const fn estimated_load_ratio(&self) -> f32 {
        self.equilibrium.load_n() / self.params.weight()
    }

    /// Compatibility accessor for estimated longitudinal load ratio, not geometric grade.
    #[must_use]
    pub const fn estimated_grade(&self) -> f32 {
        self.estimated_load_ratio()
    }

    /// Whether the wheel-slip reacquisition hold is active.
    #[must_use]
    pub const fn slip_active(&self) -> bool {
        self.equilibrium.slip_active()
    }

    #[cfg(test)]
    #[must_use]
    pub(super) const fn vertical_bias_mps2(&self) -> f32 {
        self.equilibrium.vertical_bias_mps2()
    }

    #[cfg(test)]
    #[must_use]
    const fn transient_support(&self) -> Option<TransientSupport> {
        self.equilibrium.transient_support()
    }

    #[cfg(test)]
    pub(super) const fn reset_transient_support(&mut self) {
        self.equilibrium.reset_transient_support();
    }

    /// Return a phase-current proposal. Vertical acceleration is in
    /// world m/s², gravity removed. Invalid samples discard the entire history.
    pub fn update(
        &mut self,
        s: Observation,
        vertical: Acceleration,
        bounds: Bounds,
    ) -> Option<Current> {
        self.control(
            s,
            ControlContext {
                vertical,
                bounds,
                contact: ContactInput::Active(Assistance::Active(Ratio::from_ratio_const(1.0))),
                pushback: Angle::ZERO,
                roll: Angle::ZERO,
            },
        )
    }

    pub(crate) fn control(&mut self, s: Observation, context: ControlContext) -> Option<Current> {
        if let Ok(sample) = ValidatedSample::parse(s, context) {
            #[cfg(all(feature = "host-replay", not(target_arch = "arm")))]
            if let Some(decide) = self.replay_controller {
                return Some(decide(s));
            }
            Some(self.step_validated(sample, context))
        } else {
            self.clear();
            None
        }
    }

    fn step_validated(&mut self, sample: ValidatedSample, context: ControlContext) -> Current {
        let torque_scale = self.params.attitude_torque_scale();
        let pitch = sample.pitch;
        let dt = sample.dt;
        let pushback = context.pushback;
        let bounds = context.bounds;
        let (center, is_first) = self.soft_start.advance_center(pitch, dt);
        if is_first {
            self.equilibrium.on_initial_sample(sample.speed);
        }
        let equilibrium = self.equilibrium.update(self.params, sample, center);
        let recovery_weight = self.equilibrium.recovery_weight();
        let proportional_scale =
            1.0 - (1.0 - attitude::RECOVERY_PROPORTIONAL_SCALE) * (1.0 - recovery_weight);
        let recovery_rate_scale =
            1.0 + (attitude::RECOVERY_RATE_SCALE - 1.0) * (1.0 - recovery_weight);
        let rate_current = self.soft_start.damped_rate_current(
            sample.rate,
            torque_scale * recovery_rate_scale,
            dt,
        );
        self.last_pitch_target = Some(center - pushback - equilibrium.posture);
        let attitude = attitude_feedback_current(
            pitch,
            center,
            pushback,
            equilibrium.posture,
            rate_current,
            torque_scale,
            proportional_scale,
        );
        let (attitude, equilibrium_current, anti_windup) = self.equilibrium.apply_transient(
            sample,
            attitude,
            equilibrium,
            center,
            rate_current,
            torque_scale,
        );
        self.last_posture = equilibrium.posture;
        self.last_attitude = attitude;
        self.last_equilibrium = equilibrium_current;

        let alpha = relax(TAU * attitude::OUTPUT_CUTOFF.as_hertz() * dt.as_seconds());
        let target = Current::from_amps(bounds.project((attitude + equilibrium_current).as_amps()));
        let filter_base = backoff_filter_base(self.filtered, target, sample.iq, anti_windup);
        self.filtered =
            Current::from_amps(bounds.project(filter_base.lerp(target, alpha).as_amps()));
        self.filtered
    }
}
