//! Validated mechanical parameters for the board, rider, and coupled plant.

use core::fmt;

use vescpkg_rs_units::mechanics::{
    Acceleration, Distance, Mass, MomentOfInertia, RotationalDamping, RotationalStiffness,
};

use crate::terrain::TerrainProfile;

/// Standard gravitational acceleration (`m/s²`).
pub const GRAVITY: Acceleration = Acceleration::from_meters_per_second_squared(9.81);

/// Error returned when constructing invalid board or rider mechanics.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VehicleError {
    /// Board mass must be finite and strictly positive.
    InvalidBoardMass,
    /// Wheel rolling radius must be finite and strictly positive.
    InvalidWheelRadius,
    /// Wheel axial moment of inertia must be finite and strictly positive.
    InvalidWheelInertia,
    /// Deck pitch moment of inertia must be finite and strictly positive.
    InvalidDeckInertia,
    /// Rider mass must be finite and strictly positive.
    InvalidRiderMass,
    /// Rider center-of-mass height above the axle must be finite and strictly positive.
    InvalidRiderHeight,
    /// Rider moment of inertia about the center of mass must be finite and strictly positive.
    InvalidRiderInertia,
    /// Passive ankle stiffness must be finite and non-negative.
    InvalidAnkleStiffness,
    /// Passive ankle damping must be finite and non-negative.
    InvalidAnkleDamping,
}

impl fmt::Display for VehicleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidBoardMass => f.write_str("board mass must be finite and positive"),
            Self::InvalidWheelRadius => f.write_str("wheel radius must be finite and positive"),
            Self::InvalidWheelInertia => f.write_str("wheel inertia must be finite and positive"),
            Self::InvalidDeckInertia => f.write_str("deck inertia must be finite and positive"),
            Self::InvalidRiderMass => f.write_str("rider mass must be finite and positive"),
            Self::InvalidRiderHeight => f.write_str("rider height must be finite and positive"),
            Self::InvalidRiderInertia => f.write_str("rider inertia must be finite and positive"),
            Self::InvalidAnkleStiffness => {
                f.write_str("ankle stiffness must be finite and non-negative")
            }
            Self::InvalidAnkleDamping => {
                f.write_str("ankle damping must be finite and non-negative")
            }
        }
    }
}

impl core::error::Error for VehicleError {}

fn require_positive(value: f64, error: VehicleError) -> Result<(), VehicleError> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

fn require_non_negative(value: f64, error: VehicleError) -> Result<(), VehicleError> {
    if value.is_finite() && value >= 0.0 {
        Ok(())
    } else {
        Err(error)
    }
}

/// Validated rigid-wheel and deck mechanical parameters.
///
/// The board center of mass and effective ankle pivot coincide with the axle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoardMechanics {
    mass: Mass,
    radius: Distance,
    wheel_inertia: MomentOfInertia,
    deck_inertia: MomentOfInertia,
}

impl BoardMechanics {
    /// Construct validated board mechanics.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError`] if any parameter is non-finite or not strictly positive.
    pub fn try_new(
        mass: Mass,
        radius: Distance,
        wheel_inertia: MomentOfInertia,
        deck_inertia: MomentOfInertia,
    ) -> Result<Self, VehicleError> {
        require_positive(mass.as_kilograms(), VehicleError::InvalidBoardMass)?;
        require_positive(radius.as_meters(), VehicleError::InvalidWheelRadius)?;
        require_positive(
            wheel_inertia.as_kilogram_meters_squared(),
            VehicleError::InvalidWheelInertia,
        )?;
        require_positive(
            deck_inertia.as_kilogram_meters_squared(),
            VehicleError::InvalidDeckInertia,
        )?;
        Ok(Self {
            mass,
            radius,
            wheel_inertia,
            deck_inertia,
        })
    }

    /// Synthetic sensitivity fixture. No board calibration is implied.
    #[must_use]
    pub const fn default_fixture() -> Self {
        Self {
            mass: Mass::from_kilograms(15.0),
            radius: Distance::from_meters(0.1325),
            wheel_inertia: MomentOfInertia::from_kilogram_meters_squared(0.06),
            deck_inertia: MomentOfInertia::from_kilogram_meters_squared(0.5),
        }
    }

    /// Board mass excluding the rider (`kg`).
    #[must_use]
    pub const fn mass(self) -> Mass {
        self.mass
    }

    /// Wheel rolling radius (`m`).
    #[must_use]
    pub const fn radius(self) -> Distance {
        self.radius
    }

    /// Axial moment of inertia of the rotating wheel assembly (`kg m²`).
    #[must_use]
    pub const fn wheel_inertia(self) -> MomentOfInertia {
        self.wheel_inertia
    }

    /// Deck pitch moment of inertia about the axle (`kg m²`).
    #[must_use]
    pub const fn deck_inertia(self) -> MomentOfInertia {
        self.deck_inertia
    }

    /// Effective translational mass contributed by wheel rotational inertia (`I_w / R²`).
    #[must_use]
    pub fn reflected_wheel_mass(self) -> Mass {
        Mass::from_kilograms(
            self.wheel_inertia.as_kilogram_meters_squared() / self.radius.as_meters().powi(2),
        )
    }

    /// Return a copy with an updated board mass.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidBoardMass`] if `mass` is non-finite or not strictly positive.
    pub fn try_with_mass(self, mass: Mass) -> Result<Self, VehicleError> {
        Self::try_new(mass, self.radius, self.wheel_inertia, self.deck_inertia)
    }

    /// Return a copy with an updated wheel rolling radius.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidWheelRadius`] if `radius` is non-finite or not strictly positive.
    pub fn try_with_radius(self, radius: Distance) -> Result<Self, VehicleError> {
        Self::try_new(self.mass, radius, self.wheel_inertia, self.deck_inertia)
    }

    /// Return a copy with an updated wheel moment of inertia.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidWheelInertia`] if `wheel_inertia` is non-finite or not strictly positive.
    pub fn try_with_wheel_inertia(
        self,
        wheel_inertia: MomentOfInertia,
    ) -> Result<Self, VehicleError> {
        Self::try_new(self.mass, self.radius, wheel_inertia, self.deck_inertia)
    }

    /// Return a copy with an updated deck pitch moment of inertia.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidDeckInertia`] if `deck_inertia` is non-finite or not strictly positive.
    pub fn try_with_deck_inertia(
        self,
        deck_inertia: MomentOfInertia,
    ) -> Result<Self, VehicleError> {
        Self::try_new(self.mass, self.radius, self.wheel_inertia, deck_inertia)
    }
}

impl Default for BoardMechanics {
    fn default() -> Self {
        Self::default_fixture()
    }
}

/// Validated rider body and passive ankle-joint parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RiderMechanics {
    mass: Mass,
    height: Distance,
    inertia: MomentOfInertia,
    stiffness: RotationalStiffness,
    damping: RotationalDamping,
}

impl RiderMechanics {
    /// Construct validated rider mechanics.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError`] if `mass`, `height`, or `inertia` is non-finite or not strictly
    /// positive, or if `stiffness` or `damping` is non-finite or negative.
    pub fn try_new(
        mass: Mass,
        height: Distance,
        inertia: MomentOfInertia,
        stiffness: RotationalStiffness,
        damping: RotationalDamping,
    ) -> Result<Self, VehicleError> {
        require_positive(mass.as_kilograms(), VehicleError::InvalidRiderMass)?;
        require_positive(height.as_meters(), VehicleError::InvalidRiderHeight)?;
        require_positive(
            inertia.as_kilogram_meters_squared(),
            VehicleError::InvalidRiderInertia,
        )?;
        require_non_negative(
            stiffness.as_newton_meters_per_radian(),
            VehicleError::InvalidAnkleStiffness,
        )?;
        require_non_negative(
            damping.as_newton_meter_seconds_per_radian(),
            VehicleError::InvalidAnkleDamping,
        )?;
        Ok(Self {
            mass,
            height,
            inertia,
            stiffness,
            damping,
        })
    }

    /// Synthetic sensitivity fixture. No rider calibration is implied.
    #[must_use]
    pub const fn default_fixture() -> Self {
        Self {
            mass: Mass::from_kilograms(70.0),
            height: Distance::from_meters(1.0),
            inertia: MomentOfInertia::from_kilogram_meters_squared(8.0),
            stiffness: RotationalStiffness::from_newton_meters_per_radian(120.0),
            damping: RotationalDamping::from_newton_meter_seconds_per_radian(6.0),
        }
    }

    /// Rider mass (`kg`).
    #[must_use]
    pub const fn mass(self) -> Mass {
        self.mass
    }

    /// Distance from the axle to the rider center of mass (`m`).
    #[must_use]
    pub const fn height(self) -> Distance {
        self.height
    }

    /// Rider moment of inertia about the rider center of mass (`kg m²`).
    #[must_use]
    pub const fn inertia(self) -> MomentOfInertia {
        self.inertia
    }

    /// Passive ankle rotational stiffness (`Nm/rad`).
    #[must_use]
    pub const fn stiffness(self) -> RotationalStiffness {
        self.stiffness
    }

    /// Passive ankle rotational damping (`Nm·s/rad`).
    #[must_use]
    pub const fn damping(self) -> RotationalDamping {
        self.damping
    }

    /// Rider mass-height product (`m_r * h`) in `kg m`.
    #[must_use]
    pub fn lever_arm_kg_m(self) -> f64 {
        self.mass.as_kilograms() * self.height.as_meters()
    }

    /// Rider moment of inertia about the axle (`I_r + m_r * h²`).
    #[must_use]
    pub fn inertia_about_axle(self) -> MomentOfInertia {
        MomentOfInertia::from_kilogram_meters_squared(
            self.inertia.as_kilogram_meters_squared()
                + self.lever_arm_kg_m() * self.height.as_meters(),
        )
    }

    /// Return a copy with an updated rider mass.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidRiderMass`] if `mass` is non-finite or not strictly positive.
    pub fn try_with_mass(self, mass: Mass) -> Result<Self, VehicleError> {
        Self::try_new(
            mass,
            self.height,
            self.inertia,
            self.stiffness,
            self.damping,
        )
    }

    /// Return a copy with an updated rider center-of-mass height.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidRiderHeight`] if `height` is non-finite or not strictly positive.
    pub fn try_with_height(self, height: Distance) -> Result<Self, VehicleError> {
        Self::try_new(
            self.mass,
            height,
            self.inertia,
            self.stiffness,
            self.damping,
        )
    }

    /// Return a copy with an updated rider moment of inertia.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidRiderInertia`] if `inertia` is non-finite or not strictly positive.
    pub fn try_with_inertia(self, inertia: MomentOfInertia) -> Result<Self, VehicleError> {
        Self::try_new(
            self.mass,
            self.height,
            inertia,
            self.stiffness,
            self.damping,
        )
    }

    /// Return a copy with an updated passive ankle stiffness.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidAnkleStiffness`] if `stiffness` is non-finite or negative.
    pub fn try_with_stiffness(self, stiffness: RotationalStiffness) -> Result<Self, VehicleError> {
        Self::try_new(
            self.mass,
            self.height,
            self.inertia,
            stiffness,
            self.damping,
        )
    }

    /// Return a copy with an updated passive ankle damping.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::InvalidAnkleDamping`] if `damping` is non-finite or negative.
    pub fn try_with_damping(self, damping: RotationalDamping) -> Result<Self, VehicleError> {
        Self::try_new(
            self.mass,
            self.height,
            self.inertia,
            self.stiffness,
            damping,
        )
    }
}

impl Default for RiderMechanics {
    fn default() -> Self {
        Self::default_fixture()
    }
}

/// Coupled board, rider, and terrain mechanical plant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plant {
    board: BoardMechanics,
    rider: RiderMechanics,
    terrain: TerrainProfile,
}

impl Plant {
    /// Assemble a plant from validated board, rider, and terrain components.
    #[must_use]
    pub const fn new(
        board: BoardMechanics,
        rider: RiderMechanics,
        terrain: TerrainProfile,
    ) -> Self {
        Self {
            board,
            rider,
            terrain,
        }
    }

    /// Synthetic sensitivity fixture on flat terrain.
    #[must_use]
    pub const fn default_fixture() -> Self {
        Self::new(
            BoardMechanics::default_fixture(),
            RiderMechanics::default_fixture(),
            TerrainProfile::flat(),
        )
    }

    /// Board mechanical parameters.
    #[must_use]
    pub const fn board(self) -> BoardMechanics {
        self.board
    }

    /// Rider mechanical parameters.
    #[must_use]
    pub const fn rider(self) -> RiderMechanics {
        self.rider
    }

    /// Prescribed axle-path terrain profile.
    #[must_use]
    pub const fn terrain(self) -> TerrainProfile {
        self.terrain
    }

    /// Combined translating mass of the board and rider (`kg`).
    #[must_use]
    pub fn total_mass(self) -> Mass {
        self.board.mass() + self.rider.mass()
    }

    /// Effective translating mass including reflected wheel inertia (`m_total + I_w / R²`).
    #[must_use]
    pub fn effective_translating_mass(self) -> Mass {
        self.total_mass() + self.board.reflected_wheel_mass()
    }

    /// Return a copy with replaced board mechanics.
    #[must_use]
    pub const fn with_board(self, board: BoardMechanics) -> Self {
        Self { board, ..self }
    }

    /// Return a copy with replaced rider mechanics.
    #[must_use]
    pub const fn with_rider(self, rider: RiderMechanics) -> Self {
        Self { rider, ..self }
    }

    /// Return a copy with replaced terrain profile.
    #[must_use]
    pub const fn with_terrain(self, terrain: TerrainProfile) -> Self {
        Self { terrain, ..self }
    }

    /// Return a copy with the terrain grade mirrored across zero.
    #[must_use]
    pub const fn mirrored_grade(self) -> Self {
        Self {
            terrain: self.terrain.mirrored_grade(),
            ..self
        }
    }
}

impl Default for Plant {
    fn default() -> Self {
        Self::default_fixture()
    }
}
