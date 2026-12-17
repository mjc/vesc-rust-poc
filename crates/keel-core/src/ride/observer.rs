//! Validated ride inputs, slip/bias state machines, and equilibrium observers.

use super::ControlContext;
use super::board_params::{BoardParams, EquilibriumMode};
use super::thresholds::{
    attitude, bank, integral, observer, rolling_gate, sample_envelope, slip, vertical_bias,
};
use super::transient::{Feedback, TransientSupport};
use crate::balance::{Bounds, Observation, relax};
use vescpkg_rs_units::Ratio;
use vescpkg_rs_units::{Acceleration, Angle, AngularVelocity, Current, Speed, VescSeconds};

/// Rider-assistance authority for one active-contact ride tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Assistance {
    /// Terrain and posture assistance disabled for this tick.
    Off,
    /// Terrain and posture assistance active with the supplied factor.
    Active(Ratio),
}

impl Assistance {
    #[must_use]
    pub(crate) fn from_factor(factor: f32) -> Self {
        if factor.is_finite() && factor > 0.0 {
            Self::Active(Ratio::clamped(factor))
        } else {
            Self::Off
        }
    }
}

/// Footpad contact and rider-assistance input for one ride tick.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum ContactInput {
    /// Footpad contact is lost for this tick.
    Released,
    /// Footpad contact is active with the caller-supplied assistance mode.
    Active(Assistance),
}

/// Reason a ride sample or context value could not be parsed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[expect(
    clippy::enum_variant_names,
    reason = "each variant names the specific sample field that failed range validation"
)]
pub(super) enum SampleError {
    DtOutOfRange,
    PitchOutOfRange,
    RateOutOfRange,
    CurrentOutOfRange,
    SpeedOutOfRange,
    VerticalOutOfRange,
    ContextOutOfRange,
}

fn parse_imu_period(dt: VescSeconds) -> Result<VescSeconds, SampleError> {
    if dt.is_finite() && crate::lifecycle::IMU_PERIOD.contains(&dt) {
        Ok(dt)
    } else {
        Err(SampleError::DtOutOfRange)
    }
}

fn parse_pitch(pitch: Angle) -> Result<Angle, SampleError> {
    if pitch.is_finite() && pitch.as_radians().abs() <= sample_envelope::MAX_PITCH_RAD {
        Ok(pitch)
    } else {
        Err(SampleError::PitchOutOfRange)
    }
}

fn parse_rate(rate: AngularVelocity) -> Result<AngularVelocity, SampleError> {
    if rate.is_finite() && rate.as_radians_per_second().abs() <= sample_envelope::MAX_RATE_RAD_S {
        Ok(rate)
    } else {
        Err(SampleError::RateOutOfRange)
    }
}

fn parse_iq(iq: Current) -> Result<Current, SampleError> {
    if iq.is_finite() && iq.abs() <= sample_envelope::MAX_IQ {
        Ok(iq)
    } else {
        Err(SampleError::CurrentOutOfRange)
    }
}

fn parse_speed(speed: Speed) -> Result<Speed, SampleError> {
    if speed.is_finite() && speed.abs() <= sample_envelope::MAX_SPEED {
        Ok(speed)
    } else {
        Err(SampleError::SpeedOutOfRange)
    }
}

fn parse_vertical(vertical: Acceleration) -> Result<Acceleration, SampleError> {
    if vertical.is_finite() && vertical.abs() <= sample_envelope::MAX_VERTICAL {
        Ok(vertical)
    } else {
        Err(SampleError::VerticalOutOfRange)
    }
}

/// Validated ride sample parsed once at the controller boundary.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct ValidatedSample {
    pub(super) pitch: Angle,
    pub(super) rate: AngularVelocity,
    pub(super) speed: Speed,
    pub(super) iq: Current,
    pub(super) dt: VescSeconds,
    pub(super) vertical: Acceleration,
    pub(super) roll: Angle,
    pub(super) bounds: Bounds,
    pub(super) contact: ContactInput,
    pub(super) pushback: Angle,
}

impl ValidatedSample {
    /// Validate and parse raw sensor observations and control context.
    pub(super) fn parse(s: Observation, context: ControlContext) -> Result<Self, SampleError> {
        Ok(Self {
            dt: parse_imu_period(s.dt)?,
            pitch: parse_pitch(s.pitch)?,
            rate: parse_rate(s.rate)?,
            iq: parse_iq(s.iq)?,
            speed: parse_speed(s.speed)?,
            vertical: parse_vertical(context.vertical)?,
            roll: if context.roll.is_finite() {
                context.roll
            } else {
                return Err(SampleError::ContextOutOfRange);
            },
            bounds: context.bounds,
            contact: context.contact,
            pushback: if context.pushback.is_finite() {
                context.pushback
            } else {
                return Err(SampleError::ContextOutOfRange);
            },
        })
    }
}

/// Wheel-slip detection and reacquisition hold state machine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum SlipState {
    /// Normal traction; load and vertical bias observers update freely.
    Tracking,
    /// Unloaded spin or slip spike detected; hold observers frozen until decay completes.
    Reacquiring { remaining: VescSeconds },
}

impl SlipState {
    #[must_use]
    pub(super) const fn is_active(self) -> bool {
        match self {
            Self::Reacquiring { .. } => true,
            Self::Tracking => false,
        }
    }

    #[must_use]
    pub(super) fn on_trigger(self, wheel_accel: Acceleration) -> Self {
        if wheel_accel > slip::TRIGGER_WHEEL_ACCEL {
            Self::Reacquiring {
                remaining: slip::REACQUIRE_HOLD,
            }
        } else {
            self
        }
    }

    #[must_use]
    pub(super) fn decay(self, wheel_accel: Acceleration, dt: VescSeconds) -> Self {
        match self {
            Self::Reacquiring { remaining } if wheel_accel < slip::CLEAR_WHEEL_ACCEL => {
                let next = remaining - dt;
                if next <= VescSeconds::ZERO {
                    Self::Tracking
                } else {
                    Self::Reacquiring { remaining: next }
                }
            }
            Self::Tracking | Self::Reacquiring { .. } => self,
        }
    }
}

/// Slow DC vertical accelerometer bias tracker.
#[derive(Clone, Copy, Debug)]
pub(super) struct VerticalBiasTracker {
    bias: Acceleration,
}

impl VerticalBiasTracker {
    #[must_use]
    pub(super) const fn new() -> Self {
        Self {
            bias: Acceleration::ZERO,
        }
    }

    #[cfg(test)]
    #[must_use]
    pub(super) const fn bias(self) -> Acceleration {
        self.bias
    }

    #[must_use]
    pub(super) fn remove_from(self, vertical: Acceleration) -> Acceleration {
        vertical - self.bias
    }

    pub(super) fn update(
        &mut self,
        vertical: Acceleration,
        wheel_accel: Acceleration,
        roll: Angle,
        roll_rate_rad_s: f32,
        dt: VescSeconds,
    ) -> Acceleration {
        if wheel_accel <= vertical_bias::MAX_WHEEL_ACCEL
            && vertical.abs() <= vertical_bias::MAX_VERTICAL_ACCEL
            && roll.abs() <= vertical_bias::MAX_ROLL
            && roll_rate_rad_s <= vertical_bias::MAX_ROLL_RATE_RAD_S
        {
            let bias_alpha = relax(dt / vertical_bias::TIME_CONSTANT);
            self.bias = self
                .bias
                .lerp(vertical, bias_alpha)
                .clamp(-vertical_bias::MAX_ABS, vertical_bias::MAX_ABS);
        }
        self.remove_from(vertical)
    }
}

/// Equilibrium feedforward current and independent posture offset.
#[derive(Clone, Copy, Debug)]
pub(super) struct EquilibriumOutput {
    pub(super) amps: Current,
    pub(super) posture: Angle,
}

/// Physical disturbance observer combining wheel momentum and vertical acceleration.
#[derive(Clone, Copy, Debug)]
pub(super) struct PhysicalObserver {
    speed: Speed,
    load_n: f32,
    terrain_n: f32,
    vertical_bias: VerticalBiasTracker,
    slip: SlipState,
    last_roll_rad: Option<f32>,
    equilibrium_weight: f32,
}

#[derive(Clone, Copy)]
struct KinematicsInput {
    weight_n: f32,
    load_n: f32,
    az_mps2: f32,
    dv_mps: f32,
    dt_s: f32,
    rolling: f32,
    speed_mps: f32,
    vertical_conf: f32,
    bank_stable: f32,
}

fn smoothstep(x: f32, edge0: f32, edge1: f32) -> f32 {
    let u = crate::clamp_f32((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

fn rolling_authority(speed: Speed) -> f32 {
    smoothstep(
        speed.abs().as_meters_per_second(),
        rolling_gate::START_SPEED.as_meters_per_second(),
        rolling_gate::FULL_SPEED.as_meters_per_second(),
    )
}

fn vertical_confidence(roll: Angle) -> f32 {
    1.0 - smoothstep(
        roll.abs().as_degrees(),
        bank::VERTICAL_CONFIDENCE_START.as_degrees(),
        bank::VERTICAL_CONFIDENCE_END.as_degrees(),
    )
}

fn bank_stability(roll_rate_rad_s: f32) -> f32 {
    1.0 - smoothstep(
        roll_rate_rad_s,
        bank::STABILITY_RATE_START_RAD_S,
        bank::STABILITY_RATE_END_RAD_S,
    )
}

fn kinematic_load_change(input: KinematicsInput) -> f32 {
    let inv_v = if input.rolling > 0.0 {
        input.rolling / input.speed_mps
    } else {
        0.0
    };
    let max_change = input.weight_n * observer::MAX_GRADE_RATE_PER_S * input.dt_s;
    crate::clamp_f32(
        (input.weight_n * input.az_mps2 * input.dt_s - input.load_n * input.dv_mps) * inv_v,
        -max_change,
        max_change,
    ) * input.vertical_conf
        * input.bank_stable
}

fn wheel_momentum_load(
    params: BoardParams,
    iq: Current,
    dv_mps: f32,
    dt_s: f32,
    rolling: f32,
) -> f32 {
    rolling * (params.current_to_wheel_force_n(iq) - params.effective_mass() * (dv_mps / dt_s))
}

fn authority_load_bounds(params: BoardParams, bounds: Bounds) -> (f32, f32) {
    let phys_limit_n = params.weight() * observer::MAX_EQUIVALENT_GRADE;
    let low_n = params
        .current_to_wheel_force_n(Current::from_amps(observer::AUTHORITY_SHARE * bounds.low()))
        .max(-phys_limit_n);
    let high_n = params
        .current_to_wheel_force_n(Current::from_amps(
            observer::AUTHORITY_SHARE * bounds.high(),
        ))
        .min(phys_limit_n);
    (low_n, high_n)
}

fn kinematic_lead_current(
    params: BoardParams,
    change_n: f32,
    dt_s: f32,
    vertical_conf: f32,
) -> Current {
    let max_lead_n = params.weight() * observer::MAX_LEAD_GRADE;
    let lead_n = crate::clamp_f32(
        observer::LEAD_HORIZON.as_seconds() * change_n / dt_s,
        -max_lead_n,
        max_lead_n,
    ) * vertical_conf;
    params.wheel_force_n_to_current(lead_n)
}

impl PhysicalObserver {
    #[must_use]
    pub(super) const fn new() -> Self {
        Self {
            speed: Speed::ZERO,
            load_n: 0.0,
            terrain_n: 0.0,
            vertical_bias: VerticalBiasTracker::new(),
            slip: SlipState::Tracking,
            last_roll_rad: None,
            equilibrium_weight: 1.0,
        }
    }

    const fn grade_confidence(&self, gain: f32) -> Ratio {
        if gain == 0.0 || self.load_n == 0.0 {
            Ratio::FULL
        } else {
            Ratio::clamped(self.terrain_n / self.load_n)
        }
    }

    fn track_terrain(&mut self, input: KinematicsInput, measured: f32, initial: bool) {
        // A rolling start has no preceding vertical history. Preserve the initial
        // climb assumption, then use only vertical motion to add terrain load.
        // The torque observer may reduce this estimate as resistance disappears.
        let terrain = if initial {
            measured
        } else {
            self.terrain_n
                + kinematic_load_change(KinematicsInput {
                    load_n: self.terrain_n,
                    ..input
                })
        };
        let limit = input.weight_n * observer::MAX_EQUIVALENT_GRADE;
        self.terrain_n = crate::clamp_f32(
            terrain,
            measured.min(self.load_n).min(0.0).max(-limit),
            measured.max(self.load_n).max(0.0).min(limit),
        );
    }

    pub(super) fn seed_speed(&mut self, speed: Speed) {
        self.speed = speed;
    }

    pub(super) fn reset_load(&mut self, speed: Speed) {
        self.speed = speed;
        self.load_n = 0.0;
        self.terrain_n = 0.0;
        self.equilibrium_weight = 1.0;
    }

    #[must_use]
    pub(super) const fn load_n(&self) -> f32 {
        self.load_n
    }

    #[must_use]
    pub(super) const fn slip_active(&self) -> bool {
        self.slip.is_active()
    }

    pub(super) const fn recovery_weight(&self) -> f32 {
        self.equilibrium_weight
    }

    #[cfg(test)]
    #[must_use]
    pub(super) const fn vertical_bias_mps2(&self) -> f32 {
        self.vertical_bias.bias().as_meters_per_second_squared()
    }

    pub(super) fn update(
        &mut self,
        params: BoardParams,
        sample: ValidatedSample,
        assistance: Assistance,
    ) -> EquilibriumOutput {
        let weight_n = params.weight();
        let dt_s = sample.dt.as_seconds();
        let v = sample.speed;
        let max_dv = rolling_gate::MAX_SPEED_STEP_ACCEL * sample.dt;
        let dv = (v - self.speed).clamp(-max_dv, max_dv);
        self.speed = v;
        let dv_mps = dv.as_meters_per_second();

        let rolling = rolling_authority(v);
        let wheel_accel = (dv / sample.dt).abs();
        let roll_rad = sample.roll.as_radians();
        let roll_rate_rad_s = self
            .last_roll_rad
            .map_or(0.0, |prev| ((roll_rad - prev) / dt_s).abs());
        let initial = self.last_roll_rad.is_none();
        self.last_roll_rad = Some(roll_rad);

        let vertical_conf = vertical_confidence(sample.roll);
        let bank_stable = bank_stability(roll_rate_rad_s);
        let opt = match assistance {
            Assistance::Active(factor) => factor.as_ratio(),
            Assistance::Off => 0.0,
        };

        self.slip = self.slip.on_trigger(wheel_accel);
        let (change_n, measured_n, lead) = match self.slip {
            SlipState::Reacquiring { .. } => (0.0, self.load_n, Current::ZERO),
            SlipState::Tracking => {
                let az = self.vertical_bias.update(
                    sample.vertical,
                    wheel_accel,
                    sample.roll,
                    roll_rate_rad_s,
                    sample.dt,
                );
                let input = KinematicsInput {
                    weight_n,
                    load_n: self.load_n,
                    az_mps2: az.as_meters_per_second_squared(),
                    dv_mps,
                    dt_s,
                    rolling,
                    speed_mps: v.as_meters_per_second(),
                    vertical_conf,
                    bank_stable,
                };
                let change = kinematic_load_change(input);
                let measured = wheel_momentum_load(params, sample.iq, dv_mps, dt_s, rolling);
                if params.posture_gain_deg_per_grade() > 0.0 {
                    self.track_terrain(input, measured, initial);
                }
                let lead = match assistance {
                    Assistance::Active(_) => {
                        kinematic_lead_current(params, change, dt_s, vertical_conf).scaled_by(opt)
                    }
                    Assistance::Off => Current::ZERO,
                };
                (change, measured, lead)
            }
        };
        self.slip = self.slip.decay(wheel_accel, sample.dt);

        let prediction = self.load_n + change_n;
        let confirmed_support_loss =
            self.slip.is_active() && sample.vertical < slip::SUPPORT_LOSS_ACCEL;
        if confirmed_support_loss {
            self.equilibrium_weight = 0.0;
        } else if !self.slip.is_active() {
            let alpha = relax(sample.dt / attitude::RECOVERY_BLEND);
            self.equilibrium_weight += (1.0 - self.equilibrium_weight) * alpha;
        }
        let obs_alpha = relax(sample.dt / observer::TIME_CONSTANT) * bank_stable;
        let (low_n, high_n) = authority_load_bounds(params, sample.bounds);
        self.load_n = crate::clamp_f32(
            prediction + obs_alpha * (measured_n - prediction),
            low_n,
            high_n,
        );

        let eq_low = observer::AUTHORITY_SHARE * sample.bounds.low();
        let eq_high = observer::AUTHORITY_SHARE * sample.bounds.high();
        let eq_amps = crate::clamp_f32(
            params.wheel_force_n_to_current(self.load_n).as_amps(),
            eq_low,
            eq_high,
        );
        let amps = Current::from_amps(
            crate::clamp_f32(eq_amps + lead.as_amps(), eq_low, eq_high) * self.equilibrium_weight,
        );
        let gain = params.posture_gain_deg_per_grade();
        let posture = Angle::from_degrees(
            gain * (self.load_n / weight_n)
                * self.grade_confidence(gain).as_ratio()
                * opt
                * self.equilibrium_weight,
        );
        EquilibriumOutput { amps, posture }
    }
}

/// Conventional pitch-error integral equilibrium tracker.
#[derive(Clone, Copy, Debug)]
pub(super) struct IntegralTracker {
    integral_a: f32,
}

impl IntegralTracker {
    #[must_use]
    pub(super) const fn new() -> Self {
        Self { integral_a: 0.0 }
    }

    pub(super) fn update(
        &mut self,
        params: BoardParams,
        sample: ValidatedSample,
        center: Angle,
        assistance: Assistance,
    ) -> EquilibriumOutput {
        let scale = params.attitude_torque_scale();
        let amps = match assistance {
            Assistance::Active(factor) => {
                let error_deg = (sample.pitch - center + sample.pushback).as_degrees();
                let max_i = integral::MAX_REFERENCE_AMPS * scale;
                let low_i = (integral::AUTHORITY_SHARE * sample.bounds.low()).max(-max_i);
                let high_i = (integral::AUTHORITY_SHARE * sample.bounds.high()).min(max_i);
                self.integral_a = crate::clamp_f32(
                    self.integral_a
                        + error_deg * integral::GAIN_PER_DEG_PER_S * scale * sample.dt.as_seconds(),
                    low_i,
                    high_i,
                );
                Current::from_amps(factor.as_ratio() * self.integral_a)
            }
            Assistance::Off => {
                self.integral_a = crate::clamp_f32(
                    self.integral_a,
                    integral::AUTHORITY_SHARE * sample.bounds.low(),
                    integral::AUTHORITY_SHARE * sample.bounds.high(),
                );
                Current::ZERO
            }
        };
        EquilibriumOutput {
            amps,
            posture: Angle::ZERO,
        }
    }

    pub(super) fn reset(&mut self) {
        self.integral_a = 0.0;
    }
}

/// Strategy-dispatched equilibrium estimator.
#[derive(Clone, Copy, Debug)]
pub(super) enum EquilibriumTracker {
    Physical {
        observer: PhysicalObserver,
        transient: Option<TransientSupport>,
    },
    Integral(IntegralTracker),
}

impl EquilibriumTracker {
    #[must_use]
    pub(super) const fn grade_confidence(&self, gain: f32) -> Ratio {
        match self {
            Self::Physical { observer, .. } => observer.grade_confidence(gain),
            Self::Integral(_) => Ratio::FULL,
        }
    }

    #[must_use]
    pub(super) const fn for_mode(mode: EquilibriumMode) -> Self {
        match mode {
            EquilibriumMode::Physical => Self::Physical {
                observer: PhysicalObserver::new(),
                transient: None,
            },
            EquilibriumMode::Integral => Self::Integral(IntegralTracker::new()),
        }
    }

    #[must_use]
    pub(super) const fn with_transient_support(self) -> Self {
        match self {
            Self::Physical { observer, .. } => Self::Physical {
                observer,
                transient: Some(TransientSupport::new()),
            },
            Self::Integral(tracker) => Self::Integral(tracker),
        }
    }

    #[must_use]
    pub(super) const fn has_transient_support(&self) -> bool {
        match self {
            Self::Physical { transient, .. } => transient.is_some(),
            Self::Integral(_) => false,
        }
    }

    #[cfg(test)]
    #[must_use]
    pub(super) const fn transient_support(&self) -> Option<TransientSupport> {
        match self {
            Self::Physical { transient, .. } => *transient,
            Self::Integral(_) => None,
        }
    }

    #[cfg(test)]
    pub(super) const fn reset_transient_support(&mut self) {
        if let Self::Physical {
            transient: Some(state),
            ..
        } = self
        {
            *state = TransientSupport::new();
        }
    }

    pub(super) fn on_initial_sample(&mut self, speed: Speed) {
        if let Self::Physical { observer, .. } = self {
            observer.seed_speed(speed);
        }
    }

    pub(super) fn update(
        &mut self,
        params: BoardParams,
        sample: ValidatedSample,
        center: Angle,
    ) -> EquilibriumOutput {
        match (self, sample.contact) {
            (Self::Physical { observer, .. }, ContactInput::Active(assistance)) => {
                observer.update(params, sample, assistance)
            }
            (Self::Physical { observer, .. }, ContactInput::Released) => {
                observer.reset_load(sample.speed);
                EquilibriumOutput {
                    amps: Current::ZERO,
                    posture: Angle::ZERO,
                }
            }
            (Self::Integral(tracker), ContactInput::Active(assistance)) => {
                tracker.update(params, sample, center, assistance)
            }
            (Self::Integral(tracker), ContactInput::Released) => {
                tracker.reset();
                EquilibriumOutput {
                    amps: Current::ZERO,
                    posture: Angle::ZERO,
                }
            }
        }
    }

    pub(super) fn apply_transient(
        &mut self,
        sample: ValidatedSample,
        attitude: Current,
        equilibrium: EquilibriumOutput,
        center: Angle,
        rate_current: Current,
        torque_scale: f32,
    ) -> (Current, Current, bool) {
        match self {
            Self::Physical {
                observer,
                transient: Some(state),
            } => match sample.contact {
                ContactInput::Released => {
                    *state = TransientSupport::new();
                    (attitude, equilibrium.amps, false)
                }
                ContactInput::Active(_) => {
                    let corrections = state.update(
                        sample,
                        Feedback {
                            equilibrium: equilibrium.amps,
                            slip_active: observer.slip_active(),
                            recovery_weight: observer.recovery_weight(),
                            pitch_error: sample.pitch - center + equilibrium.posture,
                            rate_current,
                            torque_scale,
                        },
                    );
                    (
                        attitude + corrections.attitude,
                        equilibrium.amps + corrections.equilibrium,
                        corrections.anti_windup,
                    )
                }
            },
            Self::Physical {
                transient: None, ..
            }
            | Self::Integral(_) => (attitude, equilibrium.amps, false),
        }
    }

    #[must_use]
    pub(super) const fn load_n(&self) -> f32 {
        match self {
            Self::Physical { observer, .. } => observer.load_n(),
            Self::Integral(_) => 0.0,
        }
    }

    #[must_use]
    pub(super) const fn slip_active(&self) -> bool {
        match self {
            Self::Physical { observer, .. } => observer.slip_active(),
            Self::Integral(_) => false,
        }
    }

    #[must_use]
    pub(super) const fn recovery_weight(&self) -> f32 {
        match self {
            Self::Physical { observer, .. } => observer.recovery_weight(),
            Self::Integral(_) => 1.0,
        }
    }

    #[cfg(test)]
    #[must_use]
    pub(super) const fn vertical_bias_mps2(&self) -> f32 {
        match self {
            Self::Physical { observer, .. } => observer.vertical_bias_mps2(),
            Self::Integral(_) => 0.0,
        }
    }
}
