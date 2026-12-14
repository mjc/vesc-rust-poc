//! Validated plant state, held loads, integration steps, and solver outputs.

use core::fmt;

use vescpkg_rs_units::mechanics::{
    Acceleration, Angle, AngularAcceleration, AngularVelocity, Distance, Force, Seconds, Speed,
    Torque,
};

/// Maximum rider lean or deck pitch magnitude inside the comparison envelope (`15°`).
pub const ENVELOPE_ANGLE_LIMIT: Angle = Angle::from_degrees(15.0);

/// Error returned when constructing or advancing invalid simulation state or inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateError {
    /// Position along the axle path is non-finite.
    NonFinitePosition,
    /// Axle speed is non-finite.
    NonFiniteSpeed,
    /// Deck pitch angle is non-finite.
    NonFiniteDeckAngle,
    /// Deck pitch angular velocity is non-finite.
    NonFiniteDeckRate,
    /// Rider lean angle is non-finite.
    NonFiniteRiderAngle,
    /// Rider lean angular velocity is non-finite.
    NonFiniteRiderRate,
    /// Motor torque is non-finite.
    NonFiniteMotorTorque,
    /// Active ankle torque is non-finite.
    NonFiniteAnkleTorque,
    /// External axle force is non-finite.
    NonFiniteExternalForce,
    /// Surface friction coefficient must be finite and non-negative.
    InvalidFrictionLimit,
    /// Integration time step must be finite and strictly positive.
    InvalidTimeStep,
}

impl fmt::Display for StateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFinitePosition => f.write_str("position must be finite"),
            Self::NonFiniteSpeed => f.write_str("speed must be finite"),
            Self::NonFiniteDeckAngle => f.write_str("deck angle must be finite"),
            Self::NonFiniteDeckRate => f.write_str("deck angular rate must be finite"),
            Self::NonFiniteRiderAngle => f.write_str("rider angle must be finite"),
            Self::NonFiniteRiderRate => f.write_str("rider angular rate must be finite"),
            Self::NonFiniteMotorTorque => f.write_str("motor torque must be finite"),
            Self::NonFiniteAnkleTorque => f.write_str("ankle torque must be finite"),
            Self::NonFiniteExternalForce => f.write_str("external force must be finite"),
            Self::InvalidFrictionLimit => {
                f.write_str("friction coefficient must be finite and non-negative")
            }
            Self::InvalidTimeStep => f.write_str("time step must be finite and positive"),
        }
    }
}

impl core::error::Error for StateError {}

fn require_finite(is_finite: bool, error: StateError) -> Result<(), StateError> {
    if is_finite { Ok(()) } else { Err(error) }
}

/// Validated instantaneous mechanical state.
///
/// World-referenced angles increase clockwise; a positive deck angle is nose down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantState {
    position: Distance,
    speed: Speed,
    deck: Angle,
    deck_rate: AngularVelocity,
    rider: Angle,
    rider_rate: AngularVelocity,
}

impl PlantState {
    /// Equilibrium state at the origin with zero linear and angular velocity.
    #[must_use]
    pub const fn at_rest() -> Self {
        Self {
            position: Distance::ZERO,
            speed: Speed::ZERO,
            deck: Angle::ZERO,
            deck_rate: AngularVelocity::ZERO,
            rider: Angle::ZERO,
            rider_rate: AngularVelocity::ZERO,
        }
    }

    /// Construct a validated plant state.
    ///
    /// # Errors
    ///
    /// Returns [`StateError`] if any coordinate or velocity component is non-finite.
    pub fn try_new(
        position: Distance,
        speed: Speed,
        deck: Angle,
        deck_rate: AngularVelocity,
        rider: Angle,
        rider_rate: AngularVelocity,
    ) -> Result<Self, StateError> {
        require_finite(position.is_finite(), StateError::NonFinitePosition)?;
        require_finite(speed.is_finite(), StateError::NonFiniteSpeed)?;
        require_finite(deck.is_finite(), StateError::NonFiniteDeckAngle)?;
        require_finite(deck_rate.is_finite(), StateError::NonFiniteDeckRate)?;
        require_finite(rider.is_finite(), StateError::NonFiniteRiderAngle)?;
        require_finite(rider_rate.is_finite(), StateError::NonFiniteRiderRate)?;
        Ok(Self {
            position,
            speed,
            deck,
            deck_rate,
            rider,
            rider_rate,
        })
    }

    /// Signed arc length along the axle path (`m`).
    #[must_use]
    pub const fn position(self) -> Distance {
        self.position
    }

    /// Signed axle velocity along the path (`m/s`).
    #[must_use]
    pub const fn speed(self) -> Speed {
        self.speed
    }

    /// Deck pitch angle from horizontal (`rad`).
    #[must_use]
    pub const fn deck(self) -> Angle {
        self.deck
    }

    /// Deck pitch angular velocity (`rad/s`).
    #[must_use]
    pub const fn deck_rate(self) -> AngularVelocity {
        self.deck_rate
    }

    /// Rider lean angle from vertical (`rad`).
    #[must_use]
    pub const fn rider(self) -> Angle {
        self.rider
    }

    /// Rider lean angular velocity (`rad/s`).
    #[must_use]
    pub const fn rider_rate(self) -> AngularVelocity {
        self.rider_rate
    }

    /// Return a copy with an updated arc-length position.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFinitePosition`] if `position` is non-finite.
    pub fn try_with_position(self, position: Distance) -> Result<Self, StateError> {
        Self::try_new(
            position,
            self.speed,
            self.deck,
            self.deck_rate,
            self.rider,
            self.rider_rate,
        )
    }

    /// Return a copy with an updated axle speed.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteSpeed`] if `speed` is non-finite.
    pub fn try_with_speed(self, speed: Speed) -> Result<Self, StateError> {
        Self::try_new(
            self.position,
            speed,
            self.deck,
            self.deck_rate,
            self.rider,
            self.rider_rate,
        )
    }

    /// Return a copy with an updated deck pitch angle.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteDeckAngle`] if `deck` is non-finite.
    pub fn try_with_deck(self, deck: Angle) -> Result<Self, StateError> {
        Self::try_new(
            self.position,
            self.speed,
            deck,
            self.deck_rate,
            self.rider,
            self.rider_rate,
        )
    }

    /// Return a copy with an updated deck pitch angular velocity.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteDeckRate`] if `deck_rate` is non-finite.
    pub fn try_with_deck_rate(self, deck_rate: AngularVelocity) -> Result<Self, StateError> {
        Self::try_new(
            self.position,
            self.speed,
            self.deck,
            deck_rate,
            self.rider,
            self.rider_rate,
        )
    }

    /// Return a copy with an updated rider lean angle.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteRiderAngle`] if `rider` is non-finite.
    pub fn try_with_rider(self, rider: Angle) -> Result<Self, StateError> {
        Self::try_new(
            self.position,
            self.speed,
            self.deck,
            self.deck_rate,
            rider,
            self.rider_rate,
        )
    }

    /// Return a copy with an updated rider lean angular velocity.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteRiderRate`] if `rider_rate` is non-finite.
    pub fn try_with_rider_rate(self, rider_rate: AngularVelocity) -> Result<Self, StateError> {
        Self::try_new(
            self.position,
            self.speed,
            self.deck,
            self.deck_rate,
            self.rider,
            rider_rate,
        )
    }

    /// Return a copy with all six state coordinates and rates negated.
    #[must_use]
    pub const fn mirrored(self) -> Self {
        Self {
            position: Distance::from_meters(-self.position.as_meters()),
            speed: Speed::from_meters_per_second(-self.speed.as_meters_per_second()),
            deck: Angle::from_radians(-self.deck.as_radians()),
            deck_rate: AngularVelocity::from_radians_per_second(
                -self.deck_rate.as_radians_per_second(),
            ),
            rider: Angle::from_radians(-self.rider.as_radians()),
            rider_rate: AngularVelocity::from_radians_per_second(
                -self.rider_rate.as_radians_per_second(),
            ),
        }
    }

    /// Advance this state by `derivative * dt` and validate finiteness.
    ///
    /// Negative `dt` values are permitted for finite-difference checks.
    ///
    /// # Errors
    ///
    /// Returns [`StateError`] if any resulting component is non-finite.
    pub fn advance_by(self, derivative: StateDerivative, dt: Seconds) -> Result<Self, StateError> {
        Self::try_new(
            self.position + derivative.velocity() * dt,
            self.speed + derivative.axle_accel() * dt,
            self.deck + derivative.deck_rate() * dt,
            self.deck_rate + derivative.deck_accel() * dt,
            self.rider + derivative.rider_rate() * dt,
            self.rider_rate + derivative.rider_accel() * dt,
        )
    }
}

/// Time derivative of [`PlantState`] in typed SI units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateDerivative {
    velocity: Speed,
    axle_accel: Acceleration,
    deck_rate: AngularVelocity,
    deck_accel: AngularAcceleration,
    rider_rate: AngularVelocity,
    rider_accel: AngularAcceleration,
}

impl StateDerivative {
    #[must_use]
    pub(crate) const fn new(
        velocity: Speed,
        axle_accel: Acceleration,
        deck_rate: AngularVelocity,
        deck_accel: AngularAcceleration,
        rider_rate: AngularVelocity,
        rider_accel: AngularAcceleration,
    ) -> Self {
        Self {
            velocity,
            axle_accel,
            deck_rate,
            deck_accel,
            rider_rate,
            rider_accel,
        }
    }

    /// Time derivative of arc-length position (`m/s`).
    #[must_use]
    pub const fn velocity(self) -> Speed {
        self.velocity
    }

    /// Tangential axle acceleration (`m/s²`).
    #[must_use]
    pub const fn axle_accel(self) -> Acceleration {
        self.axle_accel
    }

    /// Time derivative of deck pitch angle (`rad/s`).
    #[must_use]
    pub const fn deck_rate(self) -> AngularVelocity {
        self.deck_rate
    }

    /// Deck pitch angular acceleration (`rad/s²`).
    #[must_use]
    pub const fn deck_accel(self) -> AngularAcceleration {
        self.deck_accel
    }

    /// Time derivative of rider lean angle (`rad/s`).
    #[must_use]
    pub const fn rider_rate(self) -> AngularVelocity {
        self.rider_rate
    }

    /// Rider lean angular acceleration (`rad/s²`).
    #[must_use]
    pub const fn rider_accel(self) -> AngularAcceleration {
        self.rider_accel
    }
}

/// Validated held loads applied to the mechanical plant.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AppliedLoads {
    motor: Torque,
    ankle: Torque,
    force: Force,
}

impl AppliedLoads {
    /// Zero motor torque, ankle torque, and external axle force.
    #[must_use]
    pub const fn zero() -> Self {
        Self {
            motor: Torque::ZERO,
            ankle: Torque::ZERO,
            force: Force::ZERO,
        }
    }

    /// Construct validated applied loads.
    ///
    /// # Errors
    ///
    /// Returns [`StateError`] if any load component is non-finite.
    pub fn try_new(motor: Torque, ankle: Torque, force: Force) -> Result<Self, StateError> {
        require_finite(motor.is_finite(), StateError::NonFiniteMotorTorque)?;
        require_finite(ankle.is_finite(), StateError::NonFiniteAnkleTorque)?;
        require_finite(force.is_finite(), StateError::NonFiniteExternalForce)?;
        Ok(Self {
            motor,
            ankle,
            force,
        })
    }

    /// Actual wheel torque, with the opposite reaction on the deck (`Nm`).
    #[must_use]
    pub const fn motor(self) -> Torque {
        self.motor
    }

    /// Active torque applied by the rider to their body against the deck (`Nm`).
    #[must_use]
    pub const fn ankle(self) -> Torque {
        self.ankle
    }

    /// Signed external force along the track applied at the axle (`N`).
    #[must_use]
    pub const fn force(self) -> Force {
        self.force
    }

    /// Return a copy with an updated motor torque.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteMotorTorque`] if `motor` is non-finite.
    pub fn try_with_motor(self, motor: Torque) -> Result<Self, StateError> {
        Self::try_new(motor, self.ankle, self.force)
    }

    /// Return a copy with an updated active ankle torque.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteAnkleTorque`] if `ankle` is non-finite.
    pub fn try_with_ankle(self, ankle: Torque) -> Result<Self, StateError> {
        Self::try_new(self.motor, ankle, self.force)
    }

    /// Return a copy with an updated external axle force.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::NonFiniteExternalForce`] if `force` is non-finite.
    pub fn try_with_force(self, force: Force) -> Result<Self, StateError> {
        Self::try_new(self.motor, self.ankle, force)
    }

    /// Return a copy with all three load components negated.
    #[must_use]
    pub const fn negated(self) -> Self {
        Self {
            motor: Torque::from_newton_meters(-self.motor.as_newton_meters()),
            ankle: Torque::from_newton_meters(-self.ankle.as_newton_meters()),
            force: Force::from_newtons(-self.force.as_newtons()),
        }
    }
}

/// Validated strictly positive finite integration time step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimeStep(Seconds);

impl TimeStep {
    /// Construct a validated integration time step.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::InvalidTimeStep`] if `duration` is non-finite or not strictly positive.
    pub fn try_new(duration: Seconds) -> Result<Self, StateError> {
        if duration.is_finite() && duration.is_positive() {
            Ok(Self(duration))
        } else {
            Err(StateError::InvalidTimeStep)
        }
    }

    /// Full step duration (`s`).
    #[must_use]
    pub const fn duration(self) -> Seconds {
        self.0
    }

    /// Half step duration (`dt * 0.5`).
    #[must_use]
    pub const fn half(self) -> Seconds {
        Seconds::from_seconds(self.0.as_seconds() * 0.5)
    }

    /// One-sixth step duration (`dt / 6`).
    #[must_use]
    pub const fn sixth(self) -> Seconds {
        Seconds::from_seconds(self.0.as_seconds() / 6.0)
    }

    /// One-third step duration (`dt / 3`).
    #[must_use]
    pub const fn third(self) -> Seconds {
        Seconds::from_seconds(self.0.as_seconds() / 3.0)
    }
}

/// Validated non-negative finite Coulomb friction limit coefficient (`μ`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrictionLimit(f64);

impl FrictionLimit {
    /// Construct a validated surface friction coefficient.
    ///
    /// # Errors
    ///
    /// Returns [`StateError::InvalidFrictionLimit`] if `coefficient` is non-finite or negative.
    pub fn try_new(coefficient: f64) -> Result<Self, StateError> {
        if coefficient.is_finite() && coefficient >= 0.0 {
            Ok(Self(coefficient))
        } else {
            Err(StateError::InvalidFrictionLimit)
        }
    }

    /// Dimensionless static friction coefficient (`μ`).
    #[must_use]
    pub const fn coefficient(self) -> f64 {
        self.0
    }
}

/// First violated premise of the rolling comparison envelope.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EnvelopeExit {
    /// Normal contact force is zero or negative.
    Lift,
    /// Tangential friction demand exceeds the surface friction limit.
    Slip,
    /// Rider lean or deck pitch exceeds [`ENVELOPE_ANGLE_LIMIT`].
    Angle,
}

/// Instantaneous accelerations and tire contact forces required to realize them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Response {
    axle: Acceleration,
    deck: AngularAcceleration,
    rider: AngularAcceleration,
    friction: Force,
    normal: Force,
}

impl Response {
    #[must_use]
    pub(crate) fn try_new(
        axle: Acceleration,
        deck: AngularAcceleration,
        rider: AngularAcceleration,
        friction: Force,
        normal: Force,
    ) -> Option<Self> {
        let all_finite = axle.is_finite()
            && deck.is_finite()
            && rider.is_finite()
            && friction.is_finite()
            && normal.is_finite();
        all_finite.then_some(Self {
            axle,
            deck,
            rider,
            friction,
            normal,
        })
    }

    /// Tangential axle acceleration (`m/s²`).
    #[must_use]
    pub const fn axle(self) -> Acceleration {
        self.axle
    }

    /// Deck pitch angular acceleration (`rad/s²`).
    #[must_use]
    pub const fn deck(self) -> AngularAcceleration {
        self.deck
    }

    /// Rider lean angular acceleration (`rad/s²`).
    #[must_use]
    pub const fn rider(self) -> AngularAcceleration {
        self.rider
    }

    /// Tangential tire contact force (`N`).
    #[must_use]
    pub const fn friction(self) -> Force {
        self.friction
    }

    /// Normal tire contact force (`N`).
    #[must_use]
    pub const fn normal(self) -> Force {
        self.normal
    }

    /// Check whether this response and `state` remain within the rolling comparison envelope.
    ///
    /// # Errors
    ///
    /// Returns the first violated premise as [`EnvelopeExit`]: [`EnvelopeExit::Lift`] if normal
    /// force is non-positive, [`EnvelopeExit::Slip`] if friction demand exceeds
    /// `friction_limit * normal`, or [`EnvelopeExit::Angle`] if rider or deck angle exceeds
    /// [`ENVELOPE_ANGLE_LIMIT`].
    pub fn check_envelope(
        self,
        state: PlantState,
        friction_limit: FrictionLimit,
    ) -> Result<(), EnvelopeExit> {
        if self.normal.as_newtons() <= 0.0 {
            Err(EnvelopeExit::Lift)
        } else if self.friction.abs().as_newtons()
            > friction_limit.coefficient() * self.normal.as_newtons()
        {
            Err(EnvelopeExit::Slip)
        } else if state.rider().abs().max(state.deck().abs()) > ENVELOPE_ANGLE_LIMIT {
            Err(EnvelopeExit::Angle)
        } else {
            Ok(())
        }
    }
}

/// Board observations at the axle, before calibration, quantization, and delay.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxleObservation {
    forward: Acceleration,
    up: Acceleration,
    gyro: AngularVelocity,
    rotor_rate: AngularVelocity,
}

impl AxleObservation {
    #[must_use]
    pub(crate) fn try_new(
        forward: Acceleration,
        up: Acceleration,
        gyro: AngularVelocity,
        rotor_rate: AngularVelocity,
    ) -> Option<Self> {
        let all_finite =
            forward.is_finite() && up.is_finite() && gyro.is_finite() && rotor_rate.is_finite();
        all_finite.then_some(Self {
            forward,
            up,
            gyro,
            rotor_rate,
        })
    }

    /// Specific force along the deck (`m/s²`).
    #[must_use]
    pub const fn forward(self) -> Acceleration {
        self.forward
    }

    /// Specific force normal to the deck (`m/s²`).
    #[must_use]
    pub const fn up(self) -> Acceleration {
        self.up
    }

    /// Deck pitch angular rate (`rad/s`).
    #[must_use]
    pub const fn gyro(self) -> AngularVelocity {
        self.gyro
    }

    /// Mechanical angular velocity of the wheel relative to the deck (`rad/s`).
    #[must_use]
    pub const fn rotor_rate(self) -> AngularVelocity {
        self.rotor_rate
    }
}
